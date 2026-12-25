//! 화면에 넘길 선과 고르기
use crate::dxf::{Drawing, Kind};
use crate::geom::*;

pub fn draw_lines(d: &Drawing) -> (Vec<f32>, Vec<u32>) {
    let (mut v, mut ix) = (vec![], vec![0]);
    for e in &d.ents {
        if !e.path.segs.is_empty() {
            let p = e.path.flatten(0.02);
            for w in p.windows(2) { v.extend([w[0][0] as f32, w[0][1] as f32, w[1][0] as f32, w[1][1] as f32]) }
        }
        ix.push((v.len() / 4) as u32);
    }
    (v, ix)
}

pub fn pick(d: &Drawing, p: P2, tol: f64) -> i32 {
    let (mut best, mut k) = (tol, -1);
    for (i, e) in d.ents.iter().enumerate() {
        if !d.layers.iter().find(|l| l.0 == e.layer).map_or(true, |l| l.2) { continue }
        let q = match &e.kind { Kind::Point(q) => dist(*q, p), Kind::Text { .. } => continue, _ => e.path.dist_to(p) };
        if q < best { best = q; k = i as i32 }
    }
    k
}

pub fn tool_tris(t: &crate::model::Tool) -> Vec<f32> {
    let p = t.prof();
    let r = p.r();
    let mut pr: Vec<(f64, f64)> = (0..=16).map(|i| { let d = r * (i as f64 / 16.0).sqrt(); (d, p.h(d)) }).collect();
    pr.push((r, p.h(r).max(t.fl)));
    let sh = r.min(if t.kind == "face" { 20.0 } else { r });
    pr.push((sh, p.h(r).max(t.fl)));
    pr.push((sh, p.h(r).max(t.fl) + 25.0));
    pr.push((0.0, p.h(r).max(t.fl) + 25.0));
    let n = 32;
    let mut o = vec![];
    let at = |q: (f64, f64), i: usize| { let a = i as f64 / n as f64 * std::f64::consts::TAU; [(q.0 * a.cos()) as f32, (q.0 * a.sin()) as f32, q.1 as f32] };
    for w in pr.windows(2) { for i in 0..n { for v in [at(w[0], i), at(w[0], i + 1), at(w[1], i + 1), at(w[0], i), at(w[1], i + 1), at(w[1], i)] { o.extend(v) } } }
    o
}
