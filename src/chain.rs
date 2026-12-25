//! 끝점이 이어진 선들을 차례로 묶는다 (마스터캠의 Chain)
use crate::dxf::{Drawing, Kind};
use crate::geom::*;

/// 끝점이 이 거리 안이면 이어진 것으로 본다 (도면 작성 기준: 0.1 mm 이하 틈은 연결)
pub const GAP: f64 = 0.1;

#[derive(Debug, Clone)]
pub struct Chain {
    pub ids: Vec<String>,
    pub path: Path,
    pub branch: bool,
}

fn usable(d: &Drawing, i: usize) -> bool {
    !d.ents[i].path.segs.is_empty() && !matches!(d.ents[i].kind, Kind::Text { .. } | Kind::Point(_))
}

fn build(d: &Drawing, pool: &[usize], first: usize, both: bool) -> Chain {
    let one = |i: usize| d.ents[i].path.clone();
    let p0 = one(first);
    if p0.closed || dist(p0.start(), p0.end()) < 1e-6 {
        return Chain { ids: vec![d.ents[first].handle.clone()], path: Path { closed: true, ..p0 }, branch: false };
    }
    let mut used = vec![first];
    let mut parts = std::collections::VecDeque::from([(first, p0)]);
    let mut branch = false;
    let mut closed = false;
    // 끝 e, 진행 방향 t 에서 이어지는 선 가운데 가장 덜 꺾이는 것
    let next = |used: &[usize], e: P2, t: P2, layer: &str| -> (Option<(usize, bool)>, bool) {
        let mut c: Vec<(f64, usize, bool)> = Vec::new();
        for &i in pool {
            if used.contains(&i) || !usable(d, i) || d.ents[i].path.closed { continue }
            let p = &d.ents[i].path;
            for rev in [false, true] {
                let s = if rev { p.end() } else { p.start() };
                if dist(s, e) <= GAP {
                    let u = if rev { p.rev().segs[0].tan(0.0) } else { p.segs[0].tan(0.0) };
                    let turn = 1.0 - (t[0] * u[0] + t[1] * u[1]);
                    let gap = dist(s, e) * 10.0;
                    c.push((turn + gap + if d.ents[i].layer == layer { 0.0 } else { 5.0 }, i, rev));
                }
            }
        }
        c.sort_by(|a, b| a.0.total_cmp(&b.0));
        (c.first().map(|x| (x.1, x.2)), c.len() > 1)
    };
    let layer = d.ents[first].layer.clone();
    for dir in 0..if both { 2 } else { 1 } {
        while used.len() <= pool.len() {
            let (h, t) = (parts.front().unwrap().1.clone(), parts.back().unwrap().1.clone());
            if used.len() > 1 && dist(h.start(), t.end()) <= GAP { closed = true; break }
            let (e, tn) = if dir == 0 {
                (t.end(), t.segs[t.segs.len() - 1].tan(1.0))
            } else {
                let v = h.segs[0].tan(0.0);
                (h.start(), [-v[0], -v[1]])
            };
            let (n, b) = next(&used, e, tn, &layer);
            branch |= b;
            let Some((i, rev)) = n else { break };
            used.push(i);
            let p = if rev { one(i).rev() } else { one(i) };
            if dir == 0 { parts.push_back((i, p)) } else { parts.push_front((i, p.rev())) }
        }
        if closed { break }
    }
    let ids = parts.iter().map(|x| d.ents[x.0].handle.clone()).collect();
    let mut segs: Vec<Seg> = Vec::new();
    for (_, p) in parts {
        for mut s in p.segs {
            // 작은 틈은 끝점을 맞춰 없앤다
            if let Some(l) = segs.last() { if s.is_arc() || dist(l.b, s.a) < 1e-9 { if dist(l.b, s.a) > 1e-6 { segs.push(Seg::line(l.b, s.a)) } } else { s.a = l.b } }
            segs.push(s);
        }
    }
    if closed {
        let (e, s) = (segs[segs.len() - 1].b, segs[0].a);
        if dist(e, s) > 1e-6 { segs.push(Seg::line(e, s)) } else { let n = segs.len(); segs[n - 1].b = s }
    }
    Chain { ids, path: Path { segs, closed }, branch }
}

/// 선 하나를 눌렀을 때 이어진 줄 전체
pub fn at(d: &Drawing, i: usize) -> Option<Chain> {
    if !usable(d, i) { return None }
    let on: Vec<usize> = (0..d.ents.len()).filter(|&k| d.layers.iter().find(|l| l.0 == d.ents[k].layer).map_or(true, |l| l.2)).collect();
    Some(build(d, &on, i, true))
}

/// 고른 선들만으로 줄을 만듦 (창으로 고르기, 저장한 작업 되살리기)
pub fn from_ids(d: &Drawing, ids: &[String]) -> Result<Vec<Chain>, String> {
    let mut pool = Vec::new();
    for h in ids {
        match d.ents.iter().position(|e| &e.handle == h) {
            Some(i) if usable(d, i) => pool.push(i),
            Some(_) => {}
            None => return Err(format!("도면에서 선 {h} 이(가) 없어졌습니다. 선을 다시 골라 주십시오.")),
        }
    }
    let mut left = pool.clone();
    let mut out = Vec::new();
    while !left.is_empty() {
        let c = build(d, &left, left[0], true);
        left.retain(|&i| !c.ids.contains(&d.ents[i].handle));
        out.push(c);
    }
    Ok(out)
}
