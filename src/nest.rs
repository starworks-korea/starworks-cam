//! 판재 배치: 부품 외곽을 칸으로 바꿔 왼쪽 앞부터 채운다. 0·90·180·270도로 돌려 가장 낮게 들어가는 자리를 고른다
use crate::geom::*;
use crate::model::Mv;
use crate::sim::spans;
use serde::{Deserialize, Serialize};

#[derive(Deserialize)]
pub struct Req { pub sheet: [f64; 2], pub qty: usize, pub gap: f64, pub edge: f64, pub rot: bool }
/// 자리: 도면 점을 deg 만큼 돌리고 dx, dy 를 더한다
#[derive(Serialize, Debug, Clone)]
pub struct Res { pub copies: Vec<[f64; 3]>, pub used: f64, pub sig: f64 }

struct Shape { deg: f64, min: P2, nx: usize, ny: usize, edge: Vec<(usize, usize)>, fat: Vec<(i32, i32)>, at: (usize, usize) }

pub fn turn(p: P2, c: [f64; 3]) -> P2 {
    // 직각은 오차 없이
    let (s, k) = match c[2].rem_euclid(360.0) { v if v == 0.0 => (0.0, 1.0), v if v == 90.0 => (1.0, 0.0), v if v == 180.0 => (0.0, -1.0), v if v == 270.0 => (-1.0, 0.0), v => v.to_radians().sin_cos() };
    [p[0] * k - p[1] * s + c[0], p[0] * s + p[1] * k + c[1]]
}

fn shape(outer: &[Vec<P2>], deg: f64, c: f64, gap: f64) -> Shape {
    let v: Vec<Vec<P2>> = outer.iter().map(|q| q.iter().map(|&p| turn(p, [0.0, 0.0, deg])).collect()).collect();
    let b = bbox_pts(&v.concat());
    let (nx, ny) = (((b[2] - b[0]) / c).ceil() as usize + 1, ((b[3] - b[1]) / c).ceil() as usize + 1);
    let mut on = vec![false; nx * ny];
    for j in 0..ny { for w in spans(&v, b[1] + (j as f64 + 0.5) * c).chunks_exact(2) {
        for i in ((w[0] - b[0]) / c).floor().max(0.0) as usize..=((w[1] - b[0]) / c).floor() as usize { if i < nx { on[j * nx + i] = true } }
    } }
    // 외곽선이 스치는 칸도 부품으로 본다
    for q in &v { for k in 0..q.len() {
        let (a, e) = (q[k], q[(k + 1) % q.len()]);
        let n = (dist(a, e) / (c * 0.4)).ceil().max(1.0) as usize;
        for i in 0..=n { let u = i as f64 / n as f64; let p = [a[0] + (e[0] - a[0]) * u - b[0], a[1] + (e[1] - a[1]) * u - b[1]]; on[((p[1] / c) as usize).min(ny - 1) * nx + ((p[0] / c) as usize).min(nx - 1)] = true }
    } }
    let is = |i: i32, j: i32| i >= 0 && j >= 0 && (i as usize) < nx && (j as usize) < ny && on[j as usize * nx + i as usize];
    let mut edge = vec![];
    for j in 0..ny as i32 { for i in 0..nx as i32 { if is(i, j) && !(is(i - 1, j) && is(i + 1, j) && is(i, j - 1) && is(i, j + 1)) { edge.push((i as usize, j as usize)) } } }
    // 틈만큼 살찌운 모양
    let g = (gap / c).ceil() as i32 + 1;
    let (w, h) = (nx as i32 + 2 * g, ny as i32 + 2 * g);
    let mut f = vec![false; (w * h) as usize];
    for j in 0..ny as i32 { for i in 0..nx as i32 { if is(i, j) { f[((j + g) * w + i + g) as usize] = true } } }
    let ring: Vec<(i32, i32)> = (-g..=g).flat_map(|y| (-g..=g).map(move |x| (x, y))).filter(|(x, y)| x * x + y * y <= g * g).collect();
    for &(i, j) in &edge { for (x, y) in &ring { f[((j as i32 + g + y) * w + i as i32 + g + x) as usize] = true } }
    let fat = (0..w * h).filter(|k| f[*k as usize]).map(|k| (k % w - g, k / w - g)).collect();
    Shape { deg, min: [b[0], b[1]], nx, ny, edge, fat, at: (0, 0) }
}

/// 외곽이 배치한 뒤에 바뀌었는지 알아보는 수
pub fn sig(outer: &[Path]) -> f64 {
    let mut h = 0.0;
    for q in outer.iter().flat_map(|p| p.flatten(0.02)) { h = (h * 31.0 + (q[0] * 1000.0).round() + (q[1] * 1000.0).round() * 7.0) % 1e9 }
    h
}

/// 경로가 부품 바깥으로 가장 멀리 나가는 거리(공구 반지름 포함). 배치 틈은 이보다 넓어야 옆 부품을 깎지 않는다
pub fn reach(outer: &[Path], mv: &[Mv], r: f64) -> f64 {
    let v: Vec<Vec<P2>> = outer.iter().map(|p| p.flatten(0.02)).collect();
    let far = |q: P2| {
        let mut odd = false;
        let mut d = f64::MAX;
        for w in &v { for k in 0..w.len() {
            let (a, b) = (w[k], w[(k + 1) % w.len()]);
            if (a[1] > q[1]) != (b[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) { odd = !odd }
            let e = [b[0] - a[0], b[1] - a[1]];
            let u = (((q[0] - a[0]) * e[0] + (q[1] - a[1]) * e[1]) / (e[0] * e[0] + e[1] * e[1]).max(1e-18)).clamp(0.0, 1.0);
            d = d.min(dist(q, [a[0] + e[0] * u, a[1] + e[1] * u]));
        } }
        if odd { -d } else { d }
    };
    let mut m = 0.0f64;
    let mut p = [f64::NAN; 2];
    for k in mv {
        match *k {
            Mv::Rapid(q) => { p = [q[0], q[1]]; continue }
            Mv::Hole { p: q, .. } => { p = q; m = m.max(far(q) + r) }
            Mv::Line(q, _) => { let e = [q[0], q[1]]; if !p[0].is_nan() { let n = dist(p, e).ceil().max(1.0) as usize; for i in 0..=n { let u = i as f64 / n as f64; m = m.max(far([p[0] + (e[0] - p[0]) * u, p[1] + (e[1] - p[1]) * u]) + r) } } p = e }
            Mv::Arc(q, c, ccw, _) => {
                let e = [q[0], q[1]];
                let (a0, a1) = ((p[1] - c[1]).atan2(p[0] - c[0]), (e[1] - c[1]).atan2(e[0] - c[0]));
                let t = std::f64::consts::TAU;
                let w = if ccw { (a1 - a0).rem_euclid(t) } else { -(a0 - a1).rem_euclid(t) };
                let w = if w.abs() < 1e-9 { if ccw { t } else { -t } } else { w };
                let l = dist(p, c);
                for i in 0..=16 { let a = a0 + w * i as f64 / 16.0; m = m.max(far([c[0] + l * a.cos(), c[1] + l * a.sin()]) + r) }
                p = e;
            }
        }
    }
    m
}

pub fn nest(outer: &[Path], q: &Req) -> Result<Res, String> {
    if outer.is_empty() || outer.iter().any(|p| !p.closed) { return Err("부품의 바깥 외곽(닫힌 선)을 골라 주십시오.".into()) }
    if q.qty == 0 || q.qty > 2000 { return Err("수량은 1에서 2000 사이로 넣어 주십시오.".into()) }
    if !(q.gap >= 0.0 && q.edge >= 0.0) { return Err("틈과 가장자리 여유는 0 이상이어야 합니다.".into()) }
    let (w, h) = (q.sheet[0] - 2.0 * q.edge, q.sheet[1] - 2.0 * q.edge);
    if !(w > 0.0 && h > 0.0) { return Err("판 크기가 가장자리 여유보다 작습니다.".into()) }
    let c = (w * h / 4e5).sqrt().max(0.25);
    let (nx, ny) = ((w / c).floor() as usize, (h / c).floor() as usize);
    let polys: Vec<Vec<P2>> = outer.iter().map(|p| p.flatten(0.02)).collect();
    // 돌리는 방법마다 채워 보고 가장 많이, 같으면 가장 낮게 들어간 것을 쓴다
    let sets: &[&[f64]] = if q.rot { &[&[0.0, 90.0, 180.0, 270.0], &[0.0, 180.0], &[90.0, 270.0]] } else { &[&[0.0]] };
    let mut best = (Res { copies: vec![], used: 0.0, sig: 0.0 }, 0);
    for s in sets { let r = fill(&polys, q, c, nx, ny, s); if r.0.copies.len() > best.0.copies.len() || r.0.copies.len() == best.0.copies.len() && r.1 < best.1 { best = r } }
    let mut out = best.0;
    out.sig = sig(outer);
    if out.copies.is_empty() { return Err("부품이 판에 들어가지 않습니다.".into()) }
    out.used = out.copies.len() as f64 * outer.iter().map(|p| p.area().abs()).sum::<f64>() / (q.sheet[0] * q.sheet[1]);
    for c in &mut out.copies { for k in 0..2 { c[k] = (c[k] * 1000.0).round() / 1000.0 } }
    Ok(out)
}

/// 정한 각도들로만 채운다. 돌려주는 수는 가장 높은 칸
fn fill(polys: &[Vec<P2>], q: &Req, c: f64, nx: usize, ny: usize, degs: &[f64]) -> (Res, usize) {
    let mut top = 0;
    let mut sh: Vec<Shape> = degs.iter().map(|&d| shape(polys, d, c, q.gap)).collect();
    let mut occ = vec![false; nx * ny];
    let mut out = Res { copies: vec![], used: 0.0, sig: 0.0 };
    for _ in 0..q.qty {
        let mut best: Option<(usize, usize, usize, usize)> = None; // 위쪽 끝, x, 모양, y
        for (k, s) in sh.iter_mut().enumerate() {
            if s.nx > nx || s.ny > ny { continue }
            let (mut i, mut j) = s.at;
            'f: while j + s.ny <= ny {
                while i + s.nx <= nx {
                    match s.edge.iter().find(|(x, y)| occ[(j + y) * nx + i + x]) { None => break 'f, Some(_) => i += 1 }
                }
                i = 0; j += 1;
            }
            s.at = (i, j);
            if j + s.ny <= ny { let v = (j + s.ny, i, k, j); if best.is_none_or(|b| v < b) { best = Some(v) } }
        }
        let Some((t, i, k, j)) = best else { break };
        top = top.max(t);
        let s = &sh[k];
        for (x, y) in &s.fat { let (x, y) = (i as i32 + x, j as i32 + y); if x >= 0 && y >= 0 && (x as usize) < nx && (y as usize) < ny { occ[y as usize * nx + x as usize] = true } }
        out.copies.push([q.edge + i as f64 * c - s.min[0], q.edge + j as f64 * c - s.min[1], s.deg]);
    }
    (out, top)
}
