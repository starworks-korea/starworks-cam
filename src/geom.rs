//! 선·원호 경로. 꼭짓점마다 다음 꼭짓점까지의 bulge(= tan(각/4), 왼쪽으로 돌면 +)를 둔다.
use cavalier_contours::polyline::{PlineSource, PlineSourceMut, PlineVertex, Polyline};
use cavalier_contours::shape_algorithms::{Shape, ShapeOffsetOptions};
use std::f64::consts::PI;

pub type P2 = [f64; 2];

pub fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// 선분 또는 원호 하나
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seg {
    pub a: P2,
    pub b: P2,
    pub bulge: f64,
}

impl Seg {
    pub fn line(a: P2, b: P2) -> Self {
        Seg { a, b, bulge: 0.0 }
    }
    pub fn is_arc(&self) -> bool {
        self.bulge.abs() > 1e-9
    }
    /// (중심, 반지름, 시작 각, 도는 각)
    pub fn arc(&self) -> (P2, f64, f64, f64) {
        let sweep = 4.0 * self.bulge.atan();
        let c = dist(self.a, self.b);
        let r = c / (2.0 * (sweep / 2.0).sin().abs());
        let m = [(self.a[0] + self.b[0]) / 2.0, (self.a[1] + self.b[1]) / 2.0];
        let h = c * (1.0 - self.bulge * self.bulge) / (4.0 * self.bulge);
        let (ux, uy) = ((self.b[0] - self.a[0]) / c, (self.b[1] - self.a[1]) / c);
        let o = [m[0] - uy * h, m[1] + ux * h];
        (o, r, (self.a[1] - o[1]).atan2(self.a[0] - o[0]), sweep)
    }
    pub fn from_arc(c: P2, r: f64, a0: f64, sweep: f64) -> Self {
        Seg {
            a: [c[0] + r * a0.cos(), c[1] + r * a0.sin()],
            b: [c[0] + r * (a0 + sweep).cos(), c[1] + r * (a0 + sweep).sin()],
            bulge: (sweep / 4.0).tan(),
        }
    }
    pub fn len(&self) -> f64 {
        if self.is_arc() {
            let (_, r, _, s) = self.arc();
            r * s.abs()
        } else {
            dist(self.a, self.b)
        }
    }
    pub fn at(&self, t: f64) -> P2 {
        if self.is_arc() {
            let (c, r, a0, s) = self.arc();
            [c[0] + r * (a0 + s * t).cos(), c[1] + r * (a0 + s * t).sin()]
        } else {
            [self.a[0] + (self.b[0] - self.a[0]) * t, self.a[1] + (self.b[1] - self.a[1]) * t]
        }
    }
    /// 진행 방향 단위 벡터
    pub fn tan(&self, t: f64) -> P2 {
        if self.is_arc() {
            let (_, _, a0, s) = self.arc();
            let a = a0 + s * t;
            let g = s.signum();
            [-a.sin() * g, a.cos() * g]
        } else {
            let l = dist(self.a, self.b).max(1e-12);
            [(self.b[0] - self.a[0]) / l, (self.b[1] - self.a[1]) / l]
        }
    }
    pub fn rev(&self) -> Self {
        Seg { a: self.b, b: self.a, bulge: -self.bulge }
    }
    /// t0..t1 만 잘라 냄
    pub fn sub(&self, t0: f64, t1: f64) -> Self {
        let a = if t0 <= 0.0 { self.a } else { self.at(t0) };
        let b = if t1 >= 1.0 { self.b } else { self.at(t1) };
        Seg { a, b, bulge: if self.is_arc() { (self.bulge.atan() * (t1 - t0)).tan() } else { 0.0 } }
    }
    pub fn dist_to(&self, p: P2) -> f64 {
        if self.is_arc() {
            let (c, r, a0, s) = self.arc();
            let a = (p[1] - c[1]).atan2(p[0] - c[0]);
            let mut d = if s > 0.0 { a - a0 } else { a0 - a };
            d = d.rem_euclid(2.0 * PI);
            if d <= s.abs() {
                (dist(p, c) - r).abs()
            } else {
                dist(p, self.a).min(dist(p, self.b))
            }
        } else {
            let (dx, dy) = (self.b[0] - self.a[0], self.b[1] - self.a[1]);
            let l2 = dx * dx + dy * dy;
            let t = if l2 < 1e-18 { 0.0 } else { (((p[0] - self.a[0]) * dx + (p[1] - self.a[1]) * dy) / l2).clamp(0.0, 1.0) };
            dist(p, [self.a[0] + dx * t, self.a[1] + dy * t])
        }
    }
    /// 활꼴 높이 tol 로 나눈 점 (시작점 빼고 끝점 넣고)
    pub fn flatten(&self, tol: f64, out: &mut Vec<P2>) {
        if self.is_arc() {
            let (_, r, _, s) = self.arc();
            let step = 2.0 * (1.0 - (tol / r).min(0.5)).acos();
            let n = ((s.abs() / step).ceil() as usize).clamp(1, 4000);
            for i in 1..n {
                out.push(self.at(i as f64 / n as f64));
            }
        }
        out.push(self.b);
    }
}

#[derive(Clone, Debug, Default)]
pub struct Path {
    pub segs: Vec<Seg>,
    pub closed: bool,
}

impl Path {
    pub fn from_pts(p: &[P2], closed: bool) -> Self {
        let mut segs: Vec<Seg> = p.windows(2).filter(|w| dist(w[0], w[1]) > 1e-9).map(|w| Seg::line(w[0], w[1])).collect();
        if closed && p.len() > 2 && dist(p[0], p[p.len() - 1]) > 1e-9 {
            segs.push(Seg::line(p[p.len() - 1], p[0]));
        }
        Path { segs, closed }
    }
    pub fn circle(c: P2, r: f64) -> Self {
        Path { segs: vec![Seg::from_arc(c, r, 0.0, PI), Seg::from_arc(c, r, PI, PI)], closed: true }
    }
    pub fn len(&self) -> f64 {
        self.segs.iter().map(|s| s.len()).sum()
    }
    pub fn start(&self) -> P2 {
        self.segs[0].a
    }
    pub fn end(&self) -> P2 {
        self.segs[self.segs.len() - 1].b
    }
    pub fn rev(&self) -> Self {
        Path { segs: self.segs.iter().rev().map(|s| s.rev()).collect(), closed: self.closed }
    }
    pub fn area(&self) -> f64 {
        let mut a = 0.0;
        for s in &self.segs {
            a += (s.a[0] * s.b[1] - s.b[0] * s.a[1]) / 2.0;
            if s.is_arc() {
                let (_, r, _, sw) = s.arc();
                a += r * r * (sw - sw.sin()) / 2.0;
            }
        }
        a
    }
    /// 왼쪽으로 도는 방향(반시계)으로 맞춤
    pub fn oriented(&self, ccw: bool) -> Self {
        if (self.area() > 0.0) == ccw {
            self.clone()
        } else {
            self.rev()
        }
    }
    pub fn flatten(&self, tol: f64) -> Vec<P2> {
        let mut v = vec![self.start()];
        for s in &self.segs {
            s.flatten(tol, &mut v);
        }
        v
    }
    pub fn bbox(&self) -> [f64; 4] {
        bbox_pts(&self.flatten(0.01))
    }
    pub fn dist_to(&self, p: P2) -> f64 {
        self.segs.iter().map(|s| s.dist_to(p)).fold(f64::MAX, f64::min)
    }
    /// 닫힌 길을 길이 s 자리에서 시작하도록 돌림
    pub fn start_at(&self, s: f64) -> Self {
        if !self.closed {
            return self.clone();
        }
        let l = self.len();
        let s = s.rem_euclid(l);
        let mut acc = 0.0;
        for (i, g) in self.segs.iter().enumerate() {
            let gl = g.len();
            if s <= acc + gl + 1e-12 {
                let t = ((s - acc) / gl).clamp(0.0, 1.0);
                let mut v = Vec::new();
                if t < 1.0 - 1e-9 {
                    v.push(g.sub(t, 1.0));
                }
                v.extend_from_slice(&self.segs[i + 1..]);
                v.extend_from_slice(&self.segs[..i]);
                if t > 1e-9 {
                    v.push(g.sub(0.0, t));
                }
                return Path { segs: v, closed: true };
            }
            acc += gl;
        }
        self.clone()
    }
    /// 점 p 에 가장 가까운 길이 자리
    pub fn nearest_s(&self, p: P2) -> f64 {
        let (mut best, mut bs, mut acc) = (f64::MAX, 0.0, 0.0);
        for g in &self.segs {
            let (mut lo, mut hi) = (0.0f64, 1.0f64);
            let n = 16;
            let k = (0..=n).min_by(|&a, &b| dist(g.at(a as f64 / n as f64), p).total_cmp(&dist(g.at(b as f64 / n as f64), p))).unwrap() as f64 / n as f64;
            lo = lo.max(k - 1.0 / n as f64);
            hi = hi.min(k + 1.0 / n as f64);
            for _ in 0..40 {
                let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                if dist(g.at(m1), p) < dist(g.at(m2), p) { hi = m2 } else { lo = m1 }
            }
            let t = (lo + hi) / 2.0;
            let d = dist(g.at(t), p);
            if d < best {
                best = d;
                bs = acc + t * g.len();
            }
            acc += g.len();
        }
        bs
    }
    /// 가장 긴 선분의 가운데 길이 자리 (모서리에서 들어가지 않으려고)
    pub fn mid_of_longest(&self) -> f64 {
        let (mut best, mut bs, mut acc) = (0.0, 0.0, 0.0);
        for g in &self.segs {
            let l = g.len();
            let w = if g.is_arc() { l * 0.9 } else { l };
            if w > best {
                best = w;
                bs = acc + l / 2.0;
            }
            acc += l;
        }
        bs
    }
}

pub fn bbox_pts(p: &[P2]) -> [f64; 4] {
    let mut b = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
    for q in p {
        b[0] = b[0].min(q[0]);
        b[1] = b[1].min(q[1]);
        b[2] = b[2].max(q[0]);
        b[3] = b[3].max(q[1]);
    }
    b
}

/// 점이 다각형들 안인지 (짝홀)
pub fn inside(polys: &[Vec<P2>], p: P2) -> bool {
    let mut c = false;
    for v in polys {
        for i in 0..v.len() {
            let (a, b) = (v[i], v[(i + 1) % v.len()]);
            if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0] {
                c = !c;
            }
        }
    }
    c
}

fn to_pl(p: &Path) -> Polyline<f64> {
    let mut v: Vec<PlineVertex<f64>> = Vec::new();
    for s in &p.segs {
        // 반원이 넘는 원호는 둘로 (bulge 는 1 까지)
        if s.bulge.abs() > 0.999 {
            let (x, y) = (s.sub(0.0, 0.5), s.sub(0.5, 1.0));
            v.push(PlineVertex::new(x.a[0], x.a[1], x.bulge));
            v.push(PlineVertex::new(y.a[0], y.a[1], y.bulge));
        } else {
            v.push(PlineVertex::new(s.a[0], s.a[1], s.bulge));
        }
    }
    let mut pl = Polyline::new();
    pl.set_is_closed(p.closed);
    if !p.closed {
        let e = p.end();
        v.push(PlineVertex::new(e[0], e[1], 0.0));
    }
    pl.extend_vertexes(v);
    pl.remove_repeat_pos(1e-6).unwrap_or(pl)
}

fn from_pl(p: &Polyline<f64>) -> Path {
    let v = &p.vertex_data;
    let n = v.len();
    let mut segs = Vec::new();
    let m = if p.is_closed { n } else { n.saturating_sub(1) };
    for i in 0..m {
        let (a, b) = (v[i], v[(i + 1) % n]);
        let s = Seg { a: [a.x, a.y], b: [b.x, b.y], bulge: a.bulge };
        if dist(s.a, s.b) > 1e-7 {
            segs.push(s);
        }
    }
    Path { segs, closed: p.is_closed }
}

/// 진행 방향 왼쪽으로 d 만큼 민 길들 (오른쪽은 음수)
pub fn offset(p: &Path, d: f64) -> Vec<Path> {
    if d.abs() < 1e-9 {
        return vec![p.clone()];
    }
    to_pl(p).parallel_offset(d).iter().map(from_pl).filter(|q| !q.segs.is_empty()).collect()
}

/// 바깥(반시계)·섬(시계) 묶음을 안으로 d 만큼 줄임
pub fn shrink(loops: &[Path], d: f64) -> Vec<Path> {
    if d.abs() < 1e-9 {
        return loops.to_vec();
    }
    let sh = Shape::from_plines(loops.iter().map(to_pl)).parallel_offset(d, ShapeOffsetOptions::new());
    sh.ccw_plines.iter().chain(sh.cw_plines.iter()).map(|q| from_pl(&q.polyline)).filter(|q| q.segs.len() > 1 && q.area().abs() > 1e-4).collect()
}

/// 고른 닫힌 길들을 영역으로 묶음: 바깥은 반시계, 그 안의 섬은 시계. 섬 안의 섬은 다시 새 영역
pub fn nest(loops: &[Path]) -> Vec<Vec<Path>> {
    let polys: Vec<Vec<P2>> = loops.iter().map(|l| l.flatten(0.01)).collect();
    let n = loops.len();
    let holds = |i: usize, j: usize| i != j && loops[i].area().abs() > loops[j].area().abs() && inside(&polys[i..i + 1], loops[j].segs[0].at(0.37));
    let depth: Vec<usize> = (0..n).map(|j| (0..n).filter(|&i| holds(i, j)).count()).collect();
    let mut out = Vec::new();
    for i in 0..n {
        if depth[i] % 2 == 0 {
            let mut g = vec![loops[i].oriented(true)];
            for j in 0..n {
                if depth[j] == depth[i] + 1 && holds(i, j) {
                    g.push(loops[j].oriented(false));
                }
            }
            out.push(g);
        }
    }
    out
}

fn circle3(a: P2, b: P2, c: P2) -> Option<(P2, f64)> {
    let (bx, by, cx, cy) = (b[0] - a[0], b[1] - a[1], c[0] - a[0], c[1] - a[1]);
    let d = 2.0 * (bx * cy - by * cx);
    if d.abs() < 1e-10 {
        return None;
    }
    let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
    let o = [(cy * b2 - by * c2) / d, (bx * c2 - cx * b2) / d];
    Some(([a[0] + o[0], a[1] + o[1]], o[0].hypot(o[1])))
}

/// 잘게 나뉜 점 줄을 tol 안에서 원호와 긴 선으로 되돌림. 도면용: 성기게 나눈 원도 원으로 본다
pub fn fit_arcs(p: &[P2], tol: f64) -> Vec<Seg> {
    fit(p, tol, |r| tol.max(0.02 * r).min(0.5))
}

/// 공구 경로용. 점 사이의 곧은 길에서도 bow 넘게 벗어나지 않는다. 벗어나면 긴 직선이 벽 쪽으로 부푼다
pub fn fit_path(p: &[P2], tol: f64, bow: f64) -> Vec<Seg> {
    fit(p, tol, |r| (0.02 * r).min(bow).max(tol))
}

/// bow = 반지름 r 인 원호가 두 점 사이 직선에서 벗어나도 되는 양
fn fit(p: &[P2], tol: f64, bow: impl Fn(f64) -> f64) -> Vec<Seg> {
    let mut out = Vec::new();
    let n = p.len();
    let mut i = 0;
    let line_ok = |i: usize, j: usize| (i + 1..j).all(|k| Seg::line(p[i], p[j]).dist_to(p[k]) <= tol);
    let arc_try = |i: usize, j: usize| -> Option<Seg> {
        let (c, r) = circle3(p[i], p[(i + j) / 2], p[j])?;
        if r > 5000.0 || r < 0.05 {
            return None;
        }
        let ang = |q: P2| (q[1] - c[1]).atan2(q[0] - c[0]);
        let mut sw = 0.0;
        for k in i..j {
            let mut d = ang(p[k + 1]) - ang(p[k]);
            if d > PI { d -= 2.0 * PI }
            if d < -PI { d += 2.0 * PI }
            if (k > i && d * sw < 0.0) || (dist(p[k + 1], c) - r).abs() > tol || r * (1.0 - (d / 2.0).cos()) > bow(r) {
                return None;
            }
            sw += d;
        }
        if sw.abs() > 1.6 * PI { return None }
        Some(Seg { a: p[i], b: p[j], bulge: (sw / 4.0).tan() })
    };
    while i + 1 < n {
        let mut j = i + 1;
        while j + 1 < n && line_ok(i, j + 1) { j += 1 }
        let mut best = Seg::line(p[i], p[j]);
        let mut bj = j;
        if i + 3 < n {
            let mut k = i + 3;
            while k < n {
                match arc_try(i, k) {
                    Some(s) => {
                        if k > bj { best = s; bj = k; }
                        k += 1;
                    }
                    None => break,
                }
            }
        }
        out.push(best);
        i = bj;
    }
    out
}

/// 점 줄을 tol 안에서 솎음 (3D, 공구 경로용)
pub fn simplify3(p: &[[f64; 3]], tol: f64) -> Vec<[f64; 3]> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let mut keep = vec![false; p.len()];
    keep[0] = true;
    keep[p.len() - 1] = true;
    let mut st = vec![(0, p.len() - 1)];
    while let Some((a, b)) = st.pop() {
        if b <= a + 1 { continue }
        let (u, v) = (p[a], p[b]);
        let d = [v[0] - u[0], v[1] - u[1], v[2] - u[2]];
        let l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        let (mut m, mut mi) = (0.0, a);
        for k in a + 1..b {
            let w = [p[k][0] - u[0], p[k][1] - u[1], p[k][2] - u[2]];
            let t = if l2 < 1e-18 { 0.0 } else { ((w[0] * d[0] + w[1] * d[1] + w[2] * d[2]) / l2).clamp(0.0, 1.0) };
            let e = ((w[0] - d[0] * t).powi(2) + (w[1] - d[1] * t).powi(2) + (w[2] - d[2] * t).powi(2)).sqrt();
            if e > m { m = e; mi = k; }
        }
        if m > tol {
            keep[mi] = true;
            st.push((a, mi));
            st.push((mi, b));
        }
    }
    p.iter().zip(keep).filter(|x| x.1).map(|x| *x.0).collect()
}
