//! 입체 읽기: STL. DWG 와 STEP 은 공개판에 들어 있지 않다. DXF 로 저장해 열거나 이 두 함수를 채워 쓴다
use crate::dxf::Drawing;
use crate::surf::P3;

pub fn dwg(_: &[u8]) -> Result<Drawing, String> { Err("공개판은 DWG 를 바로 열지 못합니다. DXF 로 저장해 열어 주십시오.".into()) }

pub fn solid(name: &str, bytes: &[u8]) -> Result<Vec<[P3; 3]>, String> {
    if !name.to_lowercase().ends_with(".stl") { return Err("공개판의 입체 열기는 STL 만 됩니다.".into()) }
    let n = if bytes.len() >= 84 { u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize } else { 0 };
    // 이진 STL 은 길이가 삼각형 수와 꼭 맞는다
    if n > 0 && bytes.len() == 84 + n * 50 {
        let f = |o: usize| f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]) as f64;
        return Ok((0..n).map(|i| [0, 1, 2].map(|k| { let o = 84 + i * 50 + 12 + k * 12; [f(o), f(o + 4), f(o + 8)] })).collect());
    }
    let t = String::from_utf8_lossy(bytes);
    let mut v: Vec<P3> = vec![];
    for l in t.lines() {
        let mut w = l.split_whitespace();
        if w.next() != Some("vertex") { continue }
        let p: Vec<f64> = w.filter_map(|x| x.parse().ok()).collect();
        if p.len() != 3 { return Err("STL 의 점을 읽을 수 없습니다.".into()) }
        v.push([p[0], p[1], p[2]]);
    }
    if v.len() < 3 { return Err("STL 을 읽을 수 없습니다.".into()) }
    Ok(v.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect())
}
