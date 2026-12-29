//! 입체 면: 선으로 만든 면, 공구를 면에 내려놓기(드롭커터), 황삭·평행 정삭·등고선 정삭·잔삭
use crate::geom::*;
use crate::model::*;
use crate::ops2d::{levels, ramp_line};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

pub type P3 = [f64; 3];
pub const LOW: f64 = -1e9;

#[derive(Default)]
pub struct Mesh {
    pub tri: Vec<[P3; 3]>,
    /// 한쪽에만 면이 있는 모서리를 이 높이의 윗면으로 본다 (움푹한 면 둘레)
    pub edge: Vec<[P3; 2]>,
    pub cap: Option<f64>,
    pub bb: [f64; 6],
    g: f64,
    n: [usize; 2],
    cell: Vec<Vec<u32>>,
    ecell: Vec<Vec<u32>>,
    hi: Vec<f64>,
}

/// 선분 위에서 (z(t) - 공구 옆모습) 의 가장 큰 값. 공구 중심에서 본 좌표
pub fn edge_max(p: Prof, a: P3, b: P3) -> f64 { edge_over(p, a, b, LOW) }
/// 이미 아는 높이 z 를 넘지 못하면 자세히 풀지 않고 LOW
fn edge_over(p: Prof, a: P3, b: P3, z: f64) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l = dx.hypot(dy);
    let r = p.r();
    if l < 1e-9 {
        let d = a[0].hypot(a[1]);
        return if d <= r { a[2].max(b[2]) - p.h(d) } else { LOW };
    }
    let (ux, uy) = (dx / l, dy / l);
    let t0 = -(a[0] * ux + a[1] * uy);
    let h = (a[0] * uy - a[1] * ux).abs();
    if h > r || a[2].max(b[2]) - p.h(h) <= z { return LOW }
    let half = (r * r - h * h).max(0.0).sqrt();
    let (lo, hi) = ((t0 - half).max(0.0), (t0 + half).min(l));
    if lo > hi { return LOW }
    let m = (b[2] - a[2]) / l;
    let f = |t: f64| a[2] + m * t - p.h(((t - t0).powi(2) + h * h).sqrt().min(r));
    let t = match p {
        Prof::Flat { .. } => if m > 0.0 { hi } else { lo },
        Prof::Ball { .. } => t0 + m * half / (1.0 + m * m).sqrt(),
        Prof::Cone { k, .. } => if m.abs() < k { t0 + m * h / (k * k - m * m).sqrt() } else if m > 0.0 { hi } else { lo },
        Prof::Bull { .. } => {
            let (mut x, mut y) = (lo, hi);
            for _ in 0..26 {
                let (u, v) = (x + (y - x) * 0.382, x + (y - x) * 0.618);
                if f(u) < f(v) { x = u } else { y = v }
            }
            (x + y) / 2.0
        }
    };
    f(t.clamp(lo, hi))
}

impl Mesh {
    pub fn new(tri: Vec<[P3; 3]>, cap: Option<f64>) -> Self {
        let mut bb = [f64::MAX, f64::MAX, f64::MAX, f64::MIN, f64::MIN, f64::MIN];
        for t in &tri { for v in t { for k in 0..3 { bb[k] = bb[k].min(v[k]); bb[k + 3] = bb[k + 3].max(v[k]) } } }
        let mut m = Mesh { cap, bb, ..Default::default() };
        if tri.is_empty() { return m }
        if let Some(c) = cap {
            let key = |v: P3| ((v[0] * 1e4).round() as i64, (v[1] * 1e4).round() as i64, (v[2] * 1e4).round() as i64);
            let mut e: HashMap<_, (i32, [P3; 2])> = HashMap::new();
            for t in &tri { for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let (ka, kb) = (key(a), key(b));
                if ka == kb { continue }
                e.entry(if ka < kb { (ka, kb) } else { (kb, ka) }).or_insert((0, [[a[0], a[1], c], [b[0], b[1], c]])).0 += 1;
            } }
            m.edge = e.into_values().filter(|x| x.0 == 1).map(|x| x.1).collect();
        }
        let (w, h) = (bb[3] - bb[0], bb[4] - bb[1]);
        m.g = (w * h / tri.len() as f64 * 2.0).sqrt().max(w.max(h) / 400.0).max(0.2);
        m.n = [(w / m.g) as usize + 1, (h / m.g) as usize + 1];
        m.cell = vec![vec![]; m.n[0] * m.n[1]];
        m.ecell = vec![vec![]; m.n[0] * m.n[1]];
        m.hi = vec![LOW; m.n[0] * m.n[1]];
        m.tri = tri;
        for i in 0..m.tri.len() { let t = m.tri[i]; m.put(&t, i as u32, false) }
        for i in 0..m.edge.len() { let t = m.edge[i]; m.put(&t, i as u32, true) }
        m
    }
    fn put(&mut self, v: &[P3], i: u32, e: bool) {
        let b = bbox_pts(&v.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>());
        let (x0, x1, y0, y1) = self.span(b[0], b[2], b[1], b[3]);
        for y in y0..=y1 { for x in x0..=x1 { let c = y * self.n[0] + x; for q in v { self.hi[c] = self.hi[c].max(q[2]) } if e { self.ecell[c].push(i) } else { self.cell[c].push(i) } } }
    }
    fn span(&self, x0: f64, x1: f64, y0: f64, y1: f64) -> (usize, usize, usize, usize) {
        let f = |v: f64, k: usize| (((v - self.bb[k]) / self.g).floor().max(0.0) as usize).min(self.n[k] - 1);
        (f(x0, 0), f(x1, 0), f(y0, 1), f(y1, 1))
    }
    /// 공구 중심이 (x, y) 일 때 면에 닿는 공구 끝 높이. 닿는 면이 없으면 LOW
    pub fn drop(&self, p: Prof, x: f64, y: f64) -> f64 {
        let r = p.r();
        let mut z = LOW;
        if self.tri.is_empty() || x + r < self.bb[0] || x - r > self.bb[3] || y + r < self.bb[1] || y - r > self.bb[4] {
            return self.cap.unwrap_or(LOW);
        }
        let (x0, x1, y0, y1) = self.span(x - r, x + r, y - r, y + r);
        let mut cover = self.cap.is_none();
        // 가운데 칸을 먼저 보면 나머지는 대부분 높이만 보고 거를 수 있다
        let (mx, _, my, _) = self.span(x, x, y, y);
        let mid = std::iter::once((mx, my));
        for (cx, cy) in mid.chain((y0..=y1).flat_map(|b| (x0..=x1).map(move |a| (a, b)))) {
            // 칸이 원 밖이거나 닿을 수 없게 낮으면 건너뜀
            let (gx, gy) = (self.bb[0] + cx as f64 * self.g, self.bb[1] + cy as f64 * self.g);
            let (ex, ey) = ((gx - x).max(x - gx - self.g).max(0.0), (gy - y).max(y - gy - self.g).max(0.0));
            let e2 = ex * ex + ey * ey;
            if e2 > r * r { continue }
            let c = cy * self.n[0] + cx;
            if (cover || e2 > 0.0) && self.hi[c] - p.h(e2.sqrt()) <= z { continue }
            for &i in &self.cell[c] {
                let t = &self.tri[i as usize];
                let hi = t[0][2].max(t[1][2]).max(t[2][2]);
                if cover {
                    if hi <= z { continue }
                    let f = |k: usize, q: f64| (t[0][k].min(t[1][k]).min(t[2][k]) - q).max(q - t[0][k].max(t[1][k]).max(t[2][k])).max(0.0);
                    let e = f(0, x).hypot(f(1, y));
                    if e > r || hi - p.h(e) <= z { continue }
                }
                let v = [[t[0][0] - x, t[0][1] - y, t[0][2]], [t[1][0] - x, t[1][1] - y, t[1][2]], [t[2][0] - x, t[2][1] - y, t[2][2]]];
                let (u, w) = ([v[1][0] - v[0][0], v[1][1] - v[0][1], v[1][2] - v[0][2]], [v[2][0] - v[0][0], v[2][1] - v[0][1], v[2][2] - v[0][2]]);
                let nz = u[0] * w[1] - u[1] * w[0];
                if nz.abs() > 1e-12 {
                    let g = [-(u[1] * w[2] - u[2] * w[1]) / nz, -(u[2] * w[0] - u[0] * w[2]) / nz];
                    let s = g[0].hypot(g[1]);
                    let q = if s < 1e-9 { [0.0, 0.0] } else { let d = p.touch(s); [g[0] / s * d, g[1] / s * d] };
                    let hit = |q: P2| {
                        let c = |a: P3, b: P3| (b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0]);
                        let (a, b, c) = (c(v[0], v[1]) * nz, c(v[1], v[2]) * nz, c(v[2], v[0]) * nz);
                        a >= -1e-12 && b >= -1e-12 && c >= -1e-12
                    };
                    if hit(q) { z = z.max(v[0][2] + g[0] * (q[0] - v[0][0]) + g[1] * (q[1] - v[0][1]) - p.h(q[0].hypot(q[1]))) }
                    if !cover && hit([0.0, 0.0]) { cover = true }
                }
                if hi > z { for k in 0..3 {
                    let (a, b) = (v[k], v[(k + 1) % 3]);
                    if a[2].max(b[2]) > z { z = z.max(edge_over(p, a, b, z)) }
                } }
            }
            for &i in &self.ecell[c] {
                let e = &self.edge[i as usize];
                if e[0][2] > z { z = z.max(edge_over(p, [e[0][0] - x, e[0][1] - y, e[0][2]], [e[1][0] - x, e[1][1] - y, e[1][2]], z)) }
            }
        }
        if !cover { z = z.max(self.cap.unwrap()) }
        z
    }
    /// 점에서 면까지의 거리 (r 안에서만 찾음)
    pub fn dist(&self, q: P3, r: f64) -> f64 {
        let (x0, x1, y0, y1) = self.span(q[0] - r, q[0] + r, q[1] - r, q[1] + r);
        let mut m = r;
        for cy in y0..=y1 { for cx in x0..=x1 { for &i in &self.cell[cy * self.n[0] + cx] { m = m.min(tri_dist(&self.tri[i as usize], q)) } } }
        m
    }
    /// 위에서 본 면 높이
    pub fn height(&self, x: f64, y: f64) -> f64 { self.drop(Prof::Flat { r: 1e-7 }, x, y) }
}

fn tri_dist(t: &[P3; 3], q: P3) -> f64 {
    let sub = |a: P3, b: P3| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let dot = |a: P3, b: P3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let crs = |a: P3, b: P3| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let n = crs(sub(t[1], t[0]), sub(t[2], t[0]));
    let l = dot(n, n);
    if l > 1e-18 && (0..3).all(|k| dot(crs(sub(t[(k + 1) % 3], t[k]), sub(q, t[k])), n) >= 0.0) { return dot(sub(q, t[0]), n).abs() / l.sqrt() }
    (0..3).map(|k| {
        let (a, b) = (t[k], t[(k + 1) % 3]);
        let (d, w) = (sub(b, a), sub(q, a));
        let u = (dot(w, d) / dot(d, d).max(1e-18)).clamp(0.0, 1.0);
        let e = [w[0] - d[0] * u, w[1] - d[1] * u, w[2] - d[2] * u];
        dot(e, e).sqrt()
    }).fold(f64::MAX, f64::min)
}

/// 평평한 다각형(반시계)을 삼각형으로 (귀 자르기)
fn fill(v: &[P2], z: f64, out: &mut Vec<[P3; 3]>) {
    let mut ix: Vec<usize> = (0..v.len()).collect();
    let cr = |a: P2, b: P2, c: P2| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let mut miss = 0;
    let mut k = 0;
    while ix.len() > 2 && miss <= ix.len() {
        let n = ix.len();
        let (a, b, c) = (v[ix[k % n]], v[ix[(k + 1) % n]], v[ix[(k + 2) % n]]);
        let w = cr(a, b, c);
        let ear = w > 0.0 && !ix.iter().any(|&i| { let q = v[i]; q != a && q != b && q != c && cr(a, b, q) >= 0.0 && cr(b, c, q) >= 0.0 && cr(c, a, q) >= 0.0 });
        if ear || w.abs() < 1e-12 {
            if ear { out.push([[a[0], a[1], z], [b[0], b[1], z], [c[0], c[1], z]]) }
            ix.remove((k + 1) % n);
            miss = 0;
            k = k % ix.len();
        } else { miss += 1; k = (k + 1) % n }
    }
}

// ───────── 선으로 만드는 면 ─────────

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct WireSurf {
    /// loft revolve dome sweep
    pub kind: String,
    pub name: String,
    pub chains: Vec<ChainRef>,
    /// 회전축·꼭대기 높이
    pub z: f64,
    pub convex: bool,
    pub center: P2,
    /// 둘레를 평평한 윗면으로 볼지
    pub cap: bool,
    pub on: bool,
}
impl Default for WireSurf {
    fn default() -> Self { WireSurf { kind: "loft".into(), name: String::new(), chains: vec![], z: 0.0, convex: false, center: [0.0, 0.0], cap: true, on: true } }
}

fn strip(rows: &[Vec<P3>], out: &mut Vec<[P3; 3]>) {
    for w in rows.windows(2) {
        for i in 0..w[0].len().min(w[1].len()) - 1 {
            let (a, b, c, d) = (w[0][i], w[0][i + 1], w[1][i + 1], w[1][i]);
            for t in [[a, b, c], [a, c, d]] {
                let u = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
                let v = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
                let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
                if n[0].abs() + n[1].abs() + n[2].abs() > 1e-10 { out.push(t) }
            }
        }
    }
}

/// 길이 비율 u 자리들에서 점
fn sample(p: &Path, us: &[f64]) -> Vec<P2> {
    let l = p.len();
    let mut out = Vec::new();
    let (mut k, mut acc) = (0, 0.0);
    for u in us {
        let s = u * l;
        while k + 1 < p.segs.len() && acc + p.segs[k].len() < s - 1e-9 { acc += p.segs[k].len(); k += 1 }
        out.push(p.segs[k].at(((s - acc) / p.segs[k].len()).clamp(0.0, 1.0)));
    }
    out
}
fn knots(ps: &[Path], ds: f64) -> Vec<f64> {
    let mut us = vec![0.0, 1.0];
    let n = ps.iter().map(|p| (p.len() / ds).ceil() as usize).max().unwrap().clamp(8, 1500);
    us.extend((1..n).map(|i| i as f64 / n as f64));
    for p in ps { let l = p.len(); let mut a = 0.0; for s in &p.segs { a += s.len(); us.push((a / l).min(1.0)) } }
    us.sort_by(f64::total_cmp);
    us.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    us
}

pub fn wire(s: &WireSurf, ch: &[Path]) -> Result<Vec<[P3; 3]>, String> {
    let mut out = Vec::new();
    match s.kind.as_str() {
        "loft" => {
            if ch.len() < 2 { return Err("이을 선 묶음을 두 개 이상 골라 주십시오.".into()) }
            if ch.iter().any(|c| c.closed != ch[0].closed) { return Err("닫힌 선은 닫힌 선끼리, 열린 선은 열린 선끼리만 이을 수 있습니다.".into()) }
            let mut v: Vec<Path> = Vec::new();
            for c in ch {
                let mut c = c.clone();
                if let Some(l) = v.last() {
                    if c.closed { c = c.oriented(true); c = c.start_at(c.nearest_s(l.start())) }
                    else if dist(l.start(), c.start()) + dist(l.end(), c.end()) > dist(l.start(), c.end()) + dist(l.end(), c.start()) { c = c.rev() }
                } else if c.closed { c = c.oriented(true) }
                v.push(c);
            }
            let us = knots(&v, 0.5);
            let rows: Vec<Vec<P3>> = v.iter().zip(&s.chains).map(|(p, r)| sample(p, &us).into_iter().map(|q| [q[0], q[1], r.z]).collect()).collect();
            strip(&rows, &mut out);
            // 닫힌 선이면 바닥(볼록은 꼭대기)을 평평하게 막는다
            if v[0].closed {
                let k = (0..rows.len()).min_by(|&a, &b| { let (p, q) = (s.chains[a].z, s.chains[b].z); if s.convex { q.total_cmp(&p) } else { p.total_cmp(&q) } }).unwrap();
                let mut f: Vec<P2> = rows[k].iter().map(|q| [q[0], q[1]]).collect();
                f.pop();
                fill(&f, s.chains[k].z, &mut out);
            }
        }
        "revolve" | "dome" => {
            if ch.len() != 2 { return Err("단면 선과 회전축(직선)을 차례로 골라 주십시오.".into()) }
            let (a, e) = (ch[1].start(), ch[1].end());
            let l = dist(a, e);
            if l < 1e-6 || ch[1].segs.len() != 1 || ch[1].segs[0].is_arc() { return Err("두 번째로 고른 것이 직선이 아닙니다. 회전축은 직선 하나여야 합니다.".into()) }
            let mut u = [(e[0] - a[0]) / l, (e[1] - a[1]) / l];
            let pts = { let us = knots(&ch[..1], 0.4); sample(&ch[0], &us) };
            if s.kind == "dome" && (u[1] < -1e-9 || (u[1].abs() <= 1e-9 && u[0] < 0.0)) { u = [-u[0], -u[1]] }
            let sr: Vec<P2> = pts.iter().map(|p| { let d = [p[0] - a[0], p[1] - a[1]]; [d[0] * u[0] + d[1] * u[1], d[0] * -u[1] + d[1] * u[0]] }).collect();
            if sr.iter().any(|x| x[1] > 1e-3) && sr.iter().any(|x| x[1] < -1e-3) { return Err("단면 선이 회전축을 가로지릅니다.".into()) }
            let rmax = sr.iter().map(|x| x[1].abs()).fold(0.0, f64::max);
            let full = std::f64::consts::PI * if s.kind == "dome" { 2.0 } else { 1.0 };
            let n = ((full / (2.0 * (1.0 - 0.002 / rmax.max(0.01)).max(0.5).acos())).ceil() as usize).clamp(32, 720);
            let hi = sr.iter().map(|x| x[0]).fold(f64::MIN, f64::max);
            let rows: Vec<Vec<P3>> = sr.iter().map(|x| (0..=n).map(|i| {
                let w = full * i as f64 / n as f64;
                let r = x[1].abs();
                if s.kind == "dome" { [s.center[0] + r * w.cos(), s.center[1] + r * w.sin(), s.z + x[0] - hi] }
                else {
                    let (c, h) = (r * w.cos(), r * w.sin() * if s.convex { 1.0 } else { -1.0 });
                    [a[0] + u[0] * x[0] - u[1] * c, a[1] + u[1] * x[0] + u[0] * c, s.z + h]
                }
            }).collect()).collect();
            strip(&rows, &mut out);
        }
        "sweep" => {
            if ch.len() != 2 { return Err("단면 선과 따라갈 선을 차례로 골라 주십시오.".into()) }
            let sec = { let us = knots(&ch[..1], 0.4); sample(&ch[0], &us) };
            let (p, q) = (sec[0], sec[sec.len() - 1]);
            let (ux, vy) = ((p[0] + q[0]) / 2.0, p[1].max(q[1]));
            let mut path = Vec::new();
            for (i, g) in ch[1].segs.iter().enumerate() {
                if i == 0 { path.push(g.a) }
                let n = if g.is_arc() { ((g.len() / 0.5).ceil() as usize).max(4) } else { 1 };
                for k in 1..=n { path.push(g.at(k as f64 / n as f64)) }
            }
            let n = path.len();
            let cl = ch[1].closed;
            let dirs: Vec<P2> = path.windows(2).map(|w| Seg::line(w[0], w[1]).tan(0.0)).collect();
            let rows: Vec<Vec<P3>> = (0..n).map(|i| {
                let a = if i > 0 { dirs[i - 1] } else if cl { dirs[n - 2] } else { dirs[0] };
                let b = if i < n - 1 { dirs[i] } else if cl { dirs[0] } else { dirs[n - 2] };
                let m = [a[0] + b[0], a[1] + b[1]];
                let l = m[0].hypot(m[1]).max(1e-6);
                let m = [m[0] / l, m[1] / l];
                let k = 1.0 / (m[0] * a[0] + m[1] * a[1]).max(0.2);
                sec.iter().map(|q| { let w = (q[0] - ux) * k; [path[i][0] + m[1] * w, path[i][1] - m[0] * w, s.z + q[1] - vy] }).collect()
            }).collect();
            strip(&rows, &mut out);
        }
        k => return Err(format!("모르는 면 종류: {k}")),
    }
    if out.len() > 3_000_000 { return Err("면이 너무 잘게 나뉩니다.".into()) }
    Ok(out)
}

// ───────── 면 가공 ─────────

pub struct Dom { polys: Vec<Vec<P2>>, pub bb: [f64; 4] }
impl Dom {
    fn has(&self, p: P2) -> bool {
        p[0] >= self.bb[0] - 1e-9 && p[0] <= self.bb[2] + 1e-9 && p[1] >= self.bb[1] - 1e-9 && p[1] <= self.bb[3] + 1e-9 && (self.polys.is_empty() || inside(&self.polys, p))
    }
}
pub fn domain(op: &Op, t: &Tool, m: &Mesh, paths: &[Path], stock: [f64; 4]) -> Result<Dom, String> {
    if paths.iter().any(|p| !p.closed) { return Err("가공 범위로 고른 선이 닫혀 있지 않습니다.".into()) }
    if !paths.is_empty() {
        let polys: Vec<Vec<P2>> = paths.iter().map(|p| p.flatten(0.01)).collect();
        return Ok(Dom { bb: bbox_pts(&polys.concat()), polys });
    }
    let e = op.margin;
    let b = if op.kind == "rough" && m.cap.is_none() { let r = t.d * 0.35 + e; [stock[0] - r, stock[1] - r, stock[2] + r, stock[3] + r] }
    else { [m.bb[0] - e, m.bb[1] - e, m.bb[3] + e, m.bb[4] + e] };
    Ok(Dom { polys: vec![], bb: b })
}

struct Cl<'a> { m: &'a Mesh, p: Prof, e: f64, lo: f64, d: &'a Dom }
impl Cl<'_> {
    fn z(&self, x: f64, y: f64) -> f64 { (self.m.drop(self.p, x, y) + self.e).max(self.lo) }
    /// 영역 밖은 못 가는 곳
    fn zd(&self, x: f64, y: f64) -> f64 { if self.d.has([x, y]) { self.z(x, y) } else { 1e9 } }
    fn ok(&self, a: P2, b: P2, z: f64, g: f64) -> bool {
        let n = ((dist(a, b) / g).ceil() as usize).clamp(1, 3000);
        (0..=n).all(|i| { let t = i as f64 / n as f64; self.zd(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) <= z + 1e-4 })
    }
    /// 안(ok)에서 밖으로 가며 경계 찾기
    fn cross(&self, i: P2, o: P2, z: f64) -> P2 {
        let (mut a, mut b) = (0.0, 1.0);
        for _ in 0..12 {
            let t = (a + b) / 2.0;
            if self.zd(i[0] + (o[0] - i[0]) * t, i[1] + (o[1] - i[1]) * t) <= z { a = t } else { b = t }
        }
        [i[0] + (o[0] - i[0]) * a, i[1] + (o[1] - i[1]) * a]
    }
}

struct Grid { x0: f64, y0: f64, g: f64, nx: usize, ny: usize, v: Vec<f64> }
impl Grid {
    fn new(c: &Cl, g: f64) -> Result<Self, String> {
        let b = c.d.bb;
        let (nx, ny) = (((b[2] - b[0]) / g).ceil() as usize + 1, ((b[3] - b[1]) / g).ceil() as usize + 1);
        if nx * ny > 6_000_000 { return Err("가공 범위에 비해 간격이 너무 작습니다.".into()) }
        let mut v = Vec::with_capacity(nx * ny);
        for j in 0..ny { for i in 0..nx { v.push(c.zd((b[0] + i as f64 * g).min(b[2]), (b[1] + j as f64 * g).min(b[3]))) } }
        Ok(Grid { x0: b[0], y0: b[1], g, nx, ny, v })
    }
    fn p(&self, i: usize, j: usize, b: &[f64; 4]) -> P2 { [(self.x0 + i as f64 * self.g).min(b[2]), (self.y0 + j as f64 * self.g).min(b[3])] }

    /// 높이 z 에서 공구가 갈 수 있는 곳의 둘레. 범위 끝에 닿은 부분은 빼고 끊어 준다. 갈 수 있는 쪽이 왼쪽
    fn outline(&self, c: &Cl, z: f64, tol: f64) -> Vec<(Vec<P2>, bool)> {
        let (w, h) = (self.nx + 2, self.ny + 2);
        let inn = |i: usize, j: usize| i > 0 && j > 0 && i <= self.nx && j <= self.ny && self.v[(j - 1) * self.nx + i - 1] <= z;
        let node = |i: usize, j: usize| self.p(i.clamp(1, self.nx) - 1, j.clamp(1, self.ny) - 1, &c.d.bb);
        let real = |i: usize, j: usize| i > 0 && j > 0 && i <= self.nx && j <= self.ny;
        // 모서리 번호: 가로 (i,j)-(i+1,j) = 2k, 세로 (i,j)-(i,j+1) = 2k+1
        let mut pts: HashMap<usize, (P2, bool)> = HashMap::new();
        let mut nxt: HashMap<usize, usize> = HashMap::new();
        let mut edge = |a: (usize, usize), b: (usize, usize), id: usize| {
            pts.entry(id).or_insert_with(|| {
                let (i, o) = if inn(a.0, a.1) { (a, b) } else { (b, a) };
                if real(o.0, o.1) { (c.cross(node(i.0, i.1), node(o.0, o.1), z), false) } else { (node(i.0, i.1), true) }
            });
            id
        };
        for j in 0..h - 1 { for i in 0..w - 1 {
            let q = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
            let s: Vec<bool> = q.iter().map(|x| inn(x.0, x.1)).collect();
            let k = s.iter().filter(|x| **x).count();
            if k == 0 || k == 4 { continue }
            let ids = [2 * (j * w + i), 2 * (j * w + i + 1) + 1, 2 * ((j + 1) * w + i), 2 * (j * w + i) + 1];
            // 반시계로 돌며 안→밖으로 나가는 모서리에서 밖→안으로 들어오는 모서리로 이으면 안이 왼쪽
            let ex: Vec<usize> = (0..4).filter(|&e| s[e] && !s[(e + 1) % 4]).collect();
            let en: Vec<usize> = (0..4).filter(|&e| !s[e] && s[(e + 1) % 4]).collect();
            for &e in &ex {
                // 두 갈래면 바로 다음 들어오는 모서리 (안쪽 두 점을 이어진 것으로 보지 않음 = 안전 쪽은 떨어진 것으로)
                let t = if ex.len() == 1 { en[0] } else { *en.iter().max_by_key(|&&t| (t + 4 - e) % 4).unwrap() };
                let a = edge(q[e], q[(e + 1) % 4], ids[e]);
                let b = edge(q[t], q[(t + 1) % 4], ids[t]);
                nxt.insert(a, b);
            }
        } }
        let mut out = Vec::new();
        let mut keys: Vec<usize> = nxt.keys().copied().collect();
        keys.sort();
        let mut used = std::collections::HashSet::new();
        for k in keys {
            if used.contains(&k) { continue }
            let mut lp = Vec::new();
            let mut c0 = k;
            while used.insert(c0) { lp.push(pts[&c0]); match nxt.get(&c0) { Some(&n) => c0 = n, None => break } }
            let n = lp.len();
            if n < 3 { continue }
            let cuts: Vec<usize> = (0..n).filter(|&i| lp[i].1).collect();
            if cuts.is_empty() {
                let mut v: Vec<P2> = lp.iter().map(|x| x.0).collect();
                v.push(v[0]);
                out.push((self.refine(c, &v, z, tol), true));
            } else {
                let mut cur: Vec<P2> = Vec::new();
                for t in 1..=n {
                    let q = lp[(cuts[0] + t) % n];
                    if q.1 { if cur.len() > 1 { out.push((self.refine(c, &cur, z, tol), false)) } cur.clear() } else { cur.push(q.0) }
                }
            }
        }
        out
    }
    fn refine(&self, c: &Cl, v: &[P2], z: f64, tol: f64) -> Vec<P2> {
        fn rec(c: &Cl, a: P2, b: P2, z: f64, tol: f64, dep: usize, out: &mut Vec<P2>) {
            let l = dist(a, b);
            if dep < 5 && l > tol * 4.0 {
                let m = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
                let n = [-(b[1] - a[1]) / l, (b[0] - a[0]) / l]; // 갈 수 있는 쪽
                let at = |s: f64| [m[0] + n[0] * s, m[1] + n[1] * s];
                // 양쪽 tol 자리의 답이 다르면 경계가 그 사이에 있으니 더 볼 것이 없다
                let (o, i) = (at(-tol), at(tol));
                if c.zd(o[0], o[1]) > z && c.zd(i[0], i[1]) <= z { out.push(b); return }
                let ok = c.zd(m[0], m[1]) <= z;
                let mut s = tol;
                let mut q = None;
                for _ in 0..7 {
                    let p = at(if ok { -s } else { s });
                    if (c.zd(p[0], p[1]) <= z) != ok { q = Some(p); break }
                    s *= 2.0;
                }
                if let Some(p) = q {
                    let x = if ok { c.cross(m, p, z) } else { c.cross(p, m, z) };
                    if dist(x, m) > tol * 0.5 || !ok { rec(c, a, x, z, tol, dep + 1, out); rec(c, x, b, z, tol, dep + 1, out); return }
                }
            }
            out.push(b);
        }
        let mut out = vec![v[0]];
        for w in v.windows(2) { if dist(w[0], w[1]) > 1e-7 { rec(c, w[0], w[1], z, tol, 0, &mut out) } }
        out
    }
}

fn need_mesh(m: &Mesh) -> Result<(), String> {
    if m.tri.is_empty() { Err("입체가 없습니다. STEP·STL 을 열거나 선으로 입체를 만들어 주십시오.".into()) } else { Ok(()) }
}

/// 평평한 면들의 높이
fn flats(m: &Mesh) -> Vec<f64> {
    let mut h: HashMap<i64, f64> = HashMap::new();
    for t in &m.tri {
        if (t[0][2] - t[1][2]).abs() < 1e-5 && (t[0][2] - t[2][2]).abs() < 1e-5 {
            let a = ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0])).abs() / 2.0;
            *h.entry((t[0][2] * 1000.0).round() as i64).or_default() += a;
        }
    }
    h.into_iter().filter(|x| x.1 > 4.0).map(|x| x.0 as f64 / 1000.0).collect()
}

pub fn rough(op: &Op, t: &Tool, m: &Mesh, d: &Dom) -> Result<Bld, String> {
    need_mesh(m)?;
    let mut b = Bld::new(op);
    let over = op.over.clamp(0.1, t.d * 0.85);
    let c = Cl { m, p: t.prof().grow(op.leave), e: op.leave, lo: op.depth, d };
    let k = (over / (t.d / 10.0).clamp(0.15, 0.6)).ceil().max(1.0);
    let gr = Grid::new(&c, over / k)?;
    let k = k as usize;
    let mut zs = levels(op.top, op.depth, op.step);
    for f in flats(m) { let f = f + op.leave; if f < op.top - 0.05 && f > op.depth { zs.push(f) } }
    zs.sort_by(|a, b| b.total_cmp(a));
    zs.dedup_by(|a, b| (*a - *b).abs() < 0.05);
    let up = op.top + op.retract;
    let tan = op.angle.clamp(0.2, 45.0).to_radians().tan();
    let mut z0 = op.top;
    for z in zs {
        // 가로줄 구간
        let mut open: Vec<(Vec<P2>, usize)> = vec![];
        let mut lines: Vec<Vec<P2>> = vec![];
        let mut row = 0;
        let mut j = 0;
        loop {
            let mut iv = Vec::new();
            let mut st: Option<P2> = None;
            for i in 0..gr.nx {
                let ok = gr.v[j * gr.nx + i] <= z;
                let p = gr.p(i, j, &d.bb);
                if ok && st.is_none() { st = Some(if i > 0 { c.cross(p, gr.p(i - 1, j, &d.bb), z) } else { p }) }
                if let Some(s) = st {
                    if !ok { iv.push((s, c.cross(gr.p(i - 1, j, &d.bb), p, z))); st = None }
                    else if i == gr.nx - 1 { iv.push((s, p)) }
                }
            }
            let mut next = vec![];
            for (l, r) in iv {
                if r[0] - l[0] < 0.02 { continue }
                let f = open.iter().position(|o: &(Vec<P2>, usize)| { let q = *o.0.last().unwrap(); let a = if dist(q, l) < dist(q, r) { l } else { r }; dist(q, a) < over * 4.0 && c.ok(q, a, z, gr.g * 0.5) });
                match f {
                    Some(k) => { let mut o = open.swap_remove(k); let q = *o.0.last().unwrap(); if dist(q, l) < dist(q, r) { o.0.extend([l, r]) } else { o.0.extend([r, l]) } next.push(o) }
                    None => next.push((vec![l, r], row)),
                }
            }
            lines.extend(open.drain(..).map(|o| o.0));
            open = next;
            if j == gr.ny - 1 { break }
            j = (j + k).min(gr.ny - 1);
            row += 1;
        }
        lines.extend(open.into_iter().map(|o| o.0));
        // 가까운 묶음부터
        while !lines.is_empty() {
            let cur = [b.p[0], b.p[1]];
            let i = if cur[0].is_nan() { 0 } else { (0..lines.len()).min_by(|&i, &j| dist(lines[i][0], cur).total_cmp(&dist(lines[j][0], cur))).unwrap() };
            let ln = lines.swap_remove(i);
            if !cur[0].is_nan() && (b.p[2] - z).abs() < 1e-9 && dist(cur, ln[0]) < t.d * 3.0 && c.ok(cur, ln[0], z, gr.g * 0.5) { b.line([ln[0][0], ln[0][1], z], b.f) }
            else {
                b.over(ln[0], up, (z0 + 1.0).min(up));
                b.line([ln[0][0], ln[0][1], z0], b.fp);
                ramp_line(&mut b, ln[0], ln[1], z0, z, tan);
            }
            for q in &ln[1..] { b.line([q[0], q[1], z], b.f) }
        }
        // 둘레 한 바퀴
        for (v, _) in gr.outline(&c, z, (op.leave * 0.2).clamp(0.005, 0.04)) {
            let v: Vec<P2> = if op.climb { v } else { v.into_iter().rev().collect() };
            contour_at(&mut b, &c, &v, z, z0, up, t, gr.g);
        }
        z0 = z;
    }
    b.end();
    Ok(b)
}

fn contour_at(b: &mut Bld, c: &Cl, v: &[P2], z: f64, z0: f64, up: f64, t: &Tool, g: f64) {
    let cur = [b.p[0], b.p[1]];
    let a = v[0];
    if !cur[0].is_nan() && (b.p[2] - z).abs() < 1e-9 && dist(cur, a) < t.d * 2.0 && c.ok(cur, a, z, g * 0.5) { b.line([a[0], a[1], z], b.f) }
    else { b.over(a, up, (z0 + 1.0).min(up)); b.line([a[0], a[1], z], b.fp) }
    for s in fit_path(v, 0.003, 0.02) { b.seg(&s, z, b.f) }
}

pub fn waterline(op: &Op, t: &Tool, m: &Mesh, d: &Dom) -> Result<Bld, String> {
    need_mesh(m)?;
    let mut b = Bld::new(op);
    let c = Cl { m, p: t.prof().grow(op.leave), e: op.leave, lo: LOW, d };
    let gr = Grid::new(&c, (t.d / 16.0).clamp(0.12, 0.4))?;
    let up = op.top + op.retract;
    let mut z0 = op.top;
    for z in levels(op.top, op.depth, op.step) {
        let mut ls = gr.outline(&c, z, op.tol.max(0.003));
        while !ls.is_empty() {
            let cur = [b.p[0], b.p[1]];
            let near = |l: &(Vec<P2>, bool)| if l.1 { l.0.iter().map(|q| dist(*q, cur)).fold(f64::MAX, f64::min) } else { dist(l.0[0], cur).min(dist(l.0[l.0.len() - 1], cur)) };
            let i = if cur[0].is_nan() { 0 } else { (0..ls.len()).min_by(|&i, &j| near(&ls[i]).total_cmp(&near(&ls[j]))).unwrap() };
            let (mut v, cl) = ls.swap_remove(i);
            if cl && !cur[0].is_nan() {
                v.pop();
                let k = (0..v.len()).min_by(|&i, &j| dist(v[i], cur).total_cmp(&dist(v[j], cur))).unwrap();
                v.rotate_left(k);
                v.push(v[0]);
            }
            if op.climb == false { v.reverse() }
            let a = v[0];
            // 바로 옆 단이면 떼지 않고 내려감
            if !cur[0].is_nan() && b.p[2] < up - 1e-6 && dist(cur, a) < t.d * 0.5 && c.ok(cur, a, b.p[2], 0.1) {
                let h = b.p[2];
                b.line([a[0], a[1], h], b.f);
                b.line([a[0], a[1], z], b.fp);
                for s in fit_path(&v, 0.003, 0.02) { b.seg(&s, z, b.f) }
            } else { contour_at(&mut b, &c, &v, z, z0, up, t, gr.g) }
        }
        z0 = z;
    }
    if b.mv.is_empty() { return Err("이 높이 범위에는 등고선으로 깎을 벽이 없습니다.".into()) }
    b.end();
    Ok(b)
}

/// 평행 정삭. rest 가 있으면 앞 공구(볼 지름 rest)가 못 깎은 곳만
pub fn finish(op: &Op, t: &Tool, m: &Mesh, d: &Dom) -> Result<Bld, String> {
    need_mesh(m)?;
    let mut b = Bld::new(op);
    let c = Cl { m, p: t.prof().grow(op.leave), e: op.leave, lo: op.depth, d };
    let over = op.over.max(0.02);
    let ds = (t.d / 12.0).clamp(0.08, 0.5);
    let up = op.top + op.retract;
    let tol = op.tol.clamp(0.001, 0.1);
    let left = if op.rest > t.d { Some(leftover(m, op, d, op.rest / 2.0)?) } else { None };
    for pass in 0..if op.cross { 2 } else { 1 } {
        let (s, co) = (op.dir + 90.0 * pass as f64).to_radians().sin_cos();
        let to = |u: f64, v: f64| [u * co - v * s, u * s + v * co];
        let bb = d.bb;
        let q: Vec<P2> = [[bb[0], bb[1]], [bb[2], bb[1]], [bb[2], bb[3]], [bb[0], bb[3]]].iter().map(|p| [p[0] * co + p[1] * s, -p[0] * s + p[1] * co]).collect();
        let r = bbox_pts(&q);
        let n = ((r[3] - r[1]) / over).ceil().max(1.0) as usize;
        let nu = ((r[2] - r[0]) / ds).ceil().max(1.0) as usize;
        if n * nu > 20_000_000 { return Err("간격이 너무 작아 계산이 오래 걸립니다. 옆 간격을 키워 주십시오.".into()) }
        let mut fwd = true;
        for i in 0..=n {
            let v = r[1] + (r[3] - r[1]) * i as f64 / n as f64;
            let mut runs: Vec<Vec<P3>> = vec![];
            let mut on = false;
            for k in 0..=nu {
                let u = r[0] + (r[2] - r[0]) * k as f64 / nu as f64;
                let p = to(u, v);
                let ok = d.has(p) && left.as_ref().map_or(true, |l| l.at(p));
                if ok {
                    let q = [p[0], p[1], c.z(p[0], p[1])];
                    if !on { runs.push(vec![q]) } else { let l = runs.last_mut().unwrap(); let a = l[l.len() - 1]; fine(&c, a, q, tol, l) }
                }
                on = ok;
            }
            if !fwd { runs.reverse(); for r in &mut runs { r.reverse() } }
            for r in runs {
                if r.len() < 2 { continue }
                let r = simplify3(&r, tol * 0.5);
                let a = r[0];
                let cur = b.p;
                let h = dist([cur[0], cur[1]], [a[0], a[1]]);
                if !cur[0].is_nan() && h < (over * 3.0).max(t.d) {
                    // 면을 따라 옆 줄로
                    let mut v = vec![cur];
                    let n = (h / ds).ceil().max(1.0) as usize;
                    for k in 1..=n { let w = k as f64 / n as f64; let (x, y) = (cur[0] + (a[0] - cur[0]) * w, cur[1] + (a[1] - cur[1]) * w); let e = v[v.len() - 1]; fine(&c, e, [x, y, c.z(x, y)], tol, &mut v) }
                    for q in simplify3(&v, tol * 0.5) { b.line(q, b.f) }
                } else {
                    let zz = (a[2] + op.leave_z.max(0.0) + 2.0).min(up);
                    b.over([a[0], a[1]], up, zz);
                    b.line(a, b.fp);
                }
                for q in &r[1..] { b.line(*q, b.f) }
            }
            fwd = !fwd;
        }
        if !b.p[0].is_nan() { let p = b.p; b.rapid([p[0], p[1], up]) }
    }
    if b.mv.is_empty() { return Err(if left.is_some() { "앞 공구가 남긴 살이 없습니다.".into() } else { "가공 범위에 면이 없습니다.".to_string() }) }
    b.end();
    Ok(b)
}

/// a 다음 점 q 를 넣되 사이가 면에서 벗어나면 더 나눔
fn fine(c: &Cl, a: P3, q: P3, tol: f64, out: &mut Vec<P3>) {
    let l = dist([a[0], a[1]], [q[0], q[1]]);
    if l > 0.004 {
        let bad = [0.5, 0.25, 0.75].iter().find_map(|&w| {
            let (x, y) = (a[0] + (q[0] - a[0]) * w, a[1] + (q[1] - a[1]) * w);
            let z = c.z(x, y);
            ((z - (a[2] + (q[2] - a[2]) * w)).abs() > tol * 0.5).then_some(())
        });
        if bad.is_some() {
            let (x, y) = ((a[0] + q[0]) / 2.0, (a[1] + q[1]) / 2.0);
            let m = [x, y, c.z(x, y)];
            fine(c, a, m, tol, out);
            fine(c, m, q, tol, out);
            return;
        }
    }
    out.push(q);
}

struct Left { x0: f64, y0: f64, g: f64, nx: usize, v: Vec<bool>, ny: usize }
impl Left {
    fn at(&self, p: P2) -> bool {
        let (i, j) = (((p[0] - self.x0) / self.g).round(), ((p[1] - self.y0) / self.g).round());
        i >= 0.0 && j >= 0.0 && (i as usize) < self.nx && (j as usize) < self.ny && self.v[j as usize * self.nx + i as usize]
    }
}
/// 반지름 r 볼이 지나간 뒤 살이 0.015 넘게 남는 곳을 1 mm 넓혀서
fn leftover(m: &Mesh, op: &Op, d: &Dom, r: f64) -> Result<Left, String> {
    let bb = [d.bb[0] - r, d.bb[1] - r, d.bb[2] + r, d.bb[3] + r];
    let g = (r / 12.0).clamp(0.15, 0.5);
    let (nx, ny) = (((bb[2] - bb[0]) / g) as usize + 1, ((bb[3] - bb[1]) / g) as usize + 1);
    if nx * ny > 2_000_000 { return Err("잔삭 범위가 너무 넓습니다. 가공 범위를 선으로 좁혀 주십시오.".into()) }
    let p = Prof::Ball { r };
    let at = |i: usize, j: usize| (bb[0] + i as f64 * g, bb[1] + j as f64 * g);
    let cl: Vec<f64> = (0..nx * ny).map(|k| { let (x, y) = at(k % nx, k / nx); m.drop(p, x, y).max(op.depth) }).collect();
    let n = (r / g).ceil() as i64;
    let ker: Vec<(i64, i64, f64)> = (-n..=n).flat_map(|j| (-n..=n).map(move |i| (i, j))).filter_map(|(i, j)| { let e = ((i * i + j * j) as f64).sqrt() * g; (e <= r).then(|| (i, j, p.h(e))) }).collect();
    let mut v = vec![false; nx * ny];
    let grow = (1.0 / g).ceil() as i64;
    for j in 0..ny as i64 { for i in 0..nx as i64 {
        let (x, y) = at(i as usize, j as usize);
        if !d.has([x, y]) { continue }
        let s = m.height(x, y).max(op.depth);
        let mut e = f64::MAX;
        for &(a, b, h) in &ker { let (a, b) = (i + a, j + b); if a >= 0 && b >= 0 && a < nx as i64 && b < ny as i64 { e = e.min(cl[b as usize * nx + a as usize] + h) } }
        // 격자 간격 때문에 생기는 오차만큼은 봐준다
        if e - s > 0.015 + g * g / (8.0 * r) * 4.0 {
            for b in -grow..=grow { for a in -grow..=grow { let (a, b) = (i + a, j + b); if a >= 0 && b >= 0 && a < nx as i64 && b < ny as i64 { v[b as usize * nx + a as usize] = true } } }
        }
    } }
    Ok(Left { x0: bb[0], y0: bb[1], g, nx, ny, v })
}
