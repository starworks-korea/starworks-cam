//! NC 글을 처음부터 다시 읽어 높이 지도로 깎아 본다. 경로 계산과 자료를 나눠 쓰지 않는다.
use crate::geom::*;
use crate::model::*;
use crate::ops2d::Allow;
use crate::surf::{edge_max, Mesh, P3};

#[derive(Clone, Debug)]
pub struct Step { pub a: P3, pub b: P3, pub rapid: bool, pub f: f64, pub line: u32, pub tool: u32, pub op: u32, pub t: f64,
    /// 주축 회전수(그 줄까지 읽은 S), 원호(G2·G3)를 잘게 나눈 조각인지
    pub s: f64, pub arc: bool }

pub struct Parsed { pub st: Vec<Step>, pub err: Vec<String>, pub time: f64, pub cut_len: f64, pub changes: u32, pub op_time: Vec<(u32, f64)> }

/// files: (공구 번호 0 이면 글 안의 T 로, 글). 좌표는 origin 을 더해 도면 좌표로 돌린다
pub fn parse(files: &[(u32, String)], p: &Project) -> Parsed {
    let mut r = Parsed { st: vec![], err: vec![], time: 0.0, cut_len: 0.0, changes: 0, op_time: vec![] };
    let home = 200.0;
    let mut base = 0u32;
    for (tn, txt) in files {
        let (mut pos, mut g, mut f, mut rpm) = ([0.0, 0.0, home], 0, 0.0, 0.0);
        let (mut tool, mut next, mut op, mut abs, mut spin) = (*tn, *tn, 0u32, true, false);
        let mut cyc: Option<(i32, f64, f64, f64, f64)> = None; // g, z, r, q, 처음 높이
        if *tn > 0 { r.changes += 1; r.time += p.machine.tool_change }
        let bad = |l: u32, s: String, e: &mut Vec<String>| if e.len() < 30 { e.push(format!("NC {l}줄: {s}")) };
        for (i, raw) in txt.lines().enumerate() {
            let ln = base + i as u32 + 1;
            if let Some(k) = raw.find("(").and_then(|k| raw[k..].find("OP").map(|e| k + e + 2)) {
                if raw[..k - 2].trim_start_matches(['(', ' ']).is_empty() { let d: String = raw[k..].chars().take_while(|c| c.is_ascii_digit()).collect(); if let Ok(n) = d.parse() { op = n } }
            }
            let mut s = String::new();
            let mut dep = 0;
            for c in raw.chars() { match c { '(' => dep += 1, ')' => dep -= 1, _ if dep == 0 && !c.is_whitespace() => s.push(c), _ => {} } }
            if s.is_empty() || s.starts_with('%') || s.starts_with('O') { continue }
            let mut w: Vec<(char, f64)> = vec![];
            let mut cur = String::new();
            let mut a = ' ';
            for c in s.chars().chain(std::iter::once('~')) {
                if c.is_ascii_alphabetic() || c == '~' {
                    if a != ' ' { match cur.parse::<f64>() { Ok(v) => w.push((a, v)), Err(_) => bad(ln, format!("읽을 수 없는 값 {a}{cur}"), &mut r.err) } }
                    a = c; cur.clear();
                } else { cur.push(c) }
            }
            let get = |c: char| w.iter().find(|x| x.0 == c).map(|x| x.1);
            let (mut ref_ret, mut change, mut g80) = (false, false, false);
            for &(c, v) in &w {
                match (c, v.round() as i32) {
                    ('G', k @ 0..=3) => { g = k; cyc = None }
                    ('G', 28) => ref_ret = true,
                    ('G', 90) => abs = true,
                    ('G', 91) => abs = false,
                    ('G', 80) => { cyc = None; g80 = true }
                    ('G', k @ (73 | 81 | 82 | 83 | 84)) => cyc = Some((k, pos[2], pos[2], 0.0, pos[2])),
                    ('T', k) => next = k as u32,
                    ('M', 6) => change = true,
                    ('M', 3) => spin = true,
                    ('M', 5 | 30) => spin = false,
                    ('F', _) => f = v,
                    ('S', _) => rpm = v,
                    _ => {}
                }
            }
            if change { tool = next; r.changes += 1; r.time += p.machine.tool_change; if pos[2] < home - 1.0 { bad(ln, "Z 원점 복귀 없이 공구를 바꿉니다.".into(), &mut r.err) } }
            if ref_ret { if get('Z').is_some() { pos[2] = home } continue }
            if g80 { continue }
            let has = get('X').is_some() || get('Y').is_some() || get('Z').is_some();
            let push = |a: P3, b: P3, rapid: bool, f: f64, arc: bool, r: &mut Parsed| {
                let l = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
                if l < 1e-9 { return }
                if !rapid && f <= 0.0 { bad(ln, "이송 F 가 없습니다.".into(), &mut r.err) }
                if !rapid && !spin { bad(ln, "주축이 돌지 않는데 깎습니다.".into(), &mut r.err) }
                let dt = l / if rapid { p.machine.rapid } else { f.max(1.0) } * 60.0;
                r.time += dt;
                if !rapid { r.cut_len += l }
                match r.op_time.iter_mut().find(|x| x.0 == op) { Some(x) => x.1 += dt, None => r.op_time.push((op, dt)) }
                let o = p.origin;
                r.st.push(Step { a: [a[0] + o[0], a[1] + o[1], a[2]], b: [b[0] + o[0], b[1] + o[1], b[2]], rapid, f, line: ln, tool, op, t: r.time, s: rpm, arc });
            };
            if let Some(c) = &mut cyc {
                if let Some(z) = get('Z') { c.1 = z }
                if let Some(v) = get('R') { c.2 = v }
                if let Some(q) = get('Q') { c.3 = q }
                let c = *c;
                let q = [get('X').unwrap_or(pos[0]), get('Y').unwrap_or(pos[1])];
                let at = |z: f64| [q[0], q[1], z];
                push(pos, at(c.4), true, f, false, &mut r);
                push(at(c.4), at(c.2), true, f, false, &mut r);
                let mut z = c.2;
                while z > c.1 + 1e-9 {
                    let n = if c.3 > 0.0 { (z - c.3).max(c.1) } else { c.1 };
                    push(at(z), at(n), false, f, false, &mut r);
                    if c.0 == 83 && n > c.1 { push(at(n), at(c.2), true, f, false, &mut r); push(at(c.2), at(n + 0.5), true, f, false, &mut r); push(at(n + 0.5), at(n), false, f, false, &mut r) }
                    z = n;
                }
                push(at(c.1), at(c.2), c.0 != 84, f, false, &mut r);
                push(at(c.2), at(c.4), true, f, false, &mut r);
                pos = at(c.4);
                continue;
            }
            if !has { continue }
            if !abs { bad(ln, "G91 상대 좌표 이동은 확인하지 못합니다.".into(), &mut r.err); continue }
            let q = [get('X').unwrap_or(pos[0]), get('Y').unwrap_or(pos[1]), get('Z').unwrap_or(pos[2])];
            if g < 2 { push(pos, q, g == 0, f, false, &mut r) }
            else {
                let (a, b) = ([pos[0], pos[1]], [q[0], q[1]]);
                let c = if let Some(rr) = get('R') {
                    let h = dist(a, b);
                    if h > 2.0 * rr.abs() + 0.002 || h < 1e-6 { bad(ln, format!("원호 R {rr} 로는 두 점을 이을 수 없습니다."), &mut r.err); pos = q; continue }
                    let k = (rr * rr - h * h / 4.0).max(0.0).sqrt() * if (g == 3) == (rr > 0.0) { 1.0 } else { -1.0 };
                    let u = [(b[0] - a[0]) / h, (b[1] - a[1]) / h];
                    [(a[0] + b[0]) / 2.0 - u[1] * k, (a[1] + b[1]) / 2.0 + u[0] * k]
                } else {
                    let c = [a[0] + get('I').unwrap_or(0.0), a[1] + get('J').unwrap_or(0.0)];
                    if (dist(a, c) - dist(b, c)).abs() > 0.01 { bad(ln, format!("원호 시작과 끝의 반지름이 {:.3} 다릅니다.", (dist(a, c) - dist(b, c)).abs()), &mut r.err) }
                    c
                };
                let (a0, a1) = ((a[1] - c[1]).atan2(a[0] - c[0]), (b[1] - c[1]).atan2(b[0] - c[0]));
                let tau = std::f64::consts::TAU;
                let mut sw = if g == 3 { (a1 - a0).rem_euclid(tau) } else { -(a0 - a1).rem_euclid(tau) };
                if sw.abs() < 1e-9 { sw = if g == 3 { tau } else { -tau } }
                let rr = dist(a, c);
                let n = (sw.abs() / (2.0 * (1.0 - (0.002 / rr).min(0.5)).acos())).ceil().max(1.0) as usize;
                let mut l = pos;
                for i in 1..=n {
                    let t = i as f64 / n as f64;
                    let e = if i == n { q } else { [c[0] + rr * (a0 + sw * t).cos(), c[1] + rr * (a0 + sw * t).sin(), pos[2] + (q[2] - pos[2]) * t] };
                    push(l, e, false, f, true, &mut r);
                    l = e;
                }
            }
            pos = q;
        }
        base += txt.lines().count() as u32;
    }
    r
}

#[derive(Default, Clone, Copy, Debug)]
pub struct Removed { pub vol: f64, pub n: usize, pub dsum: f64, pub dmax: f64 }

pub struct Map { pub x0: f64, pub y0: f64, pub c: f64, pub nx: usize, pub ny: usize, pub h: Vec<f32>, pub who: Vec<u8>, pub at: usize, pub crash: Vec<String>, pub crash_n: usize, last: u32 }

impl Map {
    pub fn new(s: [f64; 4], max_cells: usize, min_c: f64) -> Self {
        let (w, h) = ((s[2] - s[0]).max(0.1), (s[3] - s[1]).max(0.1));
        let c = (w * h / max_cells as f64).sqrt().max(min_c);
        let (nx, ny) = (((w / c).ceil() as usize).max(2), ((h / c).ceil() as usize).max(2));
        // 칸 중심이 도면의 딱 떨어지는 자리에 걸리지 않게 조금 비켜 둔다
        Map { x0: s[0] + c * 0.5, y0: s[1] + c * 0.5, c: ((w - c) / (nx - 1) as f64).max((h - c) / (ny - 1) as f64), nx, ny, h: vec![0.0; nx * ny], who: vec![0; nx * ny], at: 0, crash: vec![], crash_n: 0, last: 0 }
    }
    pub fn xy(&self, i: usize, j: usize) -> P2 { [self.x0 + i as f64 * self.c, self.y0 + j as f64 * self.c] }
    /// 한 이동이 깎아 낸 것: 부피(mm³), 깎인 칸 수, 깎인 깊이 합·최대(mm)
    pub fn cut(&mut self, s: &Step, p: Prof) -> Removed {
        let mut out = Removed::default();
        let lo = s.a[2].min(s.b[2]);
        if lo >= 0.0 { return out }
        let r = p.r();
        let (a, b) = (s.a, s.b);
        let fy = |y: f64| (y - self.y0) / self.c;
        let j0 = fy(a[1].min(b[1]) - r).ceil().max(0.0) as usize;
        let j1 = fy(a[1].max(b[1]) + r).floor().min(self.ny as f64 - 1.0);
        if j1 < 0.0 { return out }
        let mut hit = false;
        let area = self.c * self.c;
        for j in j0..=j1 as usize {
            let y = self.y0 + j as f64 * self.c;
            let dy = b[1] - a[1];
            let (t0, t1) = if dy.abs() < 1e-9 { (0.0, 1.0) } else { let (u, v) = ((y - r - a[1]) / dy, (y + r - a[1]) / dy); (u.min(v).clamp(0.0, 1.0), u.max(v).clamp(0.0, 1.0)) };
            let (xa, xb) = (a[0] + (b[0] - a[0]) * t0, a[0] + (b[0] - a[0]) * t1);
            let i0 = ((xa.min(xb) - r - self.x0) / self.c).ceil().max(0.0) as usize;
            let i1 = ((xa.max(xb) + r - self.x0) / self.c).floor().min(self.nx as f64 - 1.0);
            if i1 < 0.0 { continue }
            for i in i0..=i1 as usize {
                let k = j * self.nx + i;
                if self.h[k] as f64 <= lo { continue }
                let x = self.x0 + i as f64 * self.c;
                let z = -edge_max(p, [a[0] - x, a[1] - y, -a[2]], [b[0] - x, b[1] - y, -b[2]]);
                if z < self.h[k] as f64 - 1e-4 {
                    if s.rapid && z < self.h[k] as f64 - 0.02 { hit = true }
                    // 0.005 mm 보다 얕게 스친 자리는 높이만 고치고 작업 색은 칠하지 않는다
                    let d = self.h[k] as f64 - z;
                    if d > 0.005 { self.who[k] = s.op.min(255) as u8 }
                    out.vol += d * area; out.n += 1; out.dsum += d; out.dmax = out.dmax.max(d);
                    self.h[k] = z as f32;
                }
            }
        }
        if hit {
            self.crash_n += 1;
            if self.crash.len() < 10 { self.crash.push(format!("NC {}줄: 소재 안에서 급속으로 움직입니다 (Z{:.2}).", s.line, lo)) }
        }
        out
    }
    /// 더브테일: 위로 갈수록 가늘어져, 소재 윗면이 낮은 자리일수록 윗목이 넓게 보인다
    fn dove(&mut self, s: &Step, r: f64, k: f64) {
        let (a, b, z) = (s.a, s.b, s.a[2].min(s.b[2]));
        if z >= 0.0 { return }
        let id = |v: f64, o: f64, n: usize| ((v - o) / self.c).clamp(0.0, n as f64 - 1.0);
        let (i0, i1) = (id(a[0].min(b[0]) - r, self.x0, self.nx).ceil() as usize, id(a[0].max(b[0]) + r, self.x0, self.nx).floor() as usize);
        let (j0, j1) = (id(a[1].min(b[1]) - r, self.y0, self.ny).ceil() as usize, id(a[1].max(b[1]) + r, self.y0, self.ny).floor() as usize);
        let l2 = (b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2);
        for j in j0..=j1 { for i in i0..=i1 {
            let n = j * self.nx + i;
            let h = self.h[n] as f64;
            if h <= z { continue }
            let p = self.xy(i, j);
            let u = if l2 < 1e-12 { 0.0 } else { (((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / l2).clamp(0.0, 1.0) };
            if dist(p, [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u]) < r - (h - z) / k { self.h[n] = z as f32; self.who[n] = s.op.min(255) as u8 }
        } }
    }
    /// 소재가 공구의 굵기 r 짜리 몸통(아래 끝 높이 za → zb)에 걸리는 높이. 없으면 None
    fn touch(&self, s: &Step, r: f64, lift: f64) -> Option<f64> {
        let (a, b) = (s.a, s.b);
        if a[2].min(b[2]) + lift >= 0.0 { return None }
        let k = ((r / self.c / 12.0) as usize).max(1);
        let id = |v: f64, o: f64, n: usize| ((v - o) / self.c).clamp(0.0, n as f64 - 1.0);
        let (i0, i1) = (id(a[0].min(b[0]) - r, self.x0, self.nx).ceil() as usize, id(a[0].max(b[0]) + r, self.x0, self.nx).floor() as usize);
        let (j0, j1) = (id(a[1].min(b[1]) - r, self.y0, self.ny).ceil() as usize, id(a[1].max(b[1]) + r, self.y0, self.ny).floor() as usize);
        let l2 = (b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2);
        for j in (j0..=j1).step_by(k) { for i in (i0..=i1).step_by(k) {
            let p = self.xy(i, j);
            let u = if l2 < 1e-12 { 0.0 } else { (((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / l2).clamp(0.0, 1.0) };
            if dist(p, [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u]) > r - 0.05 { continue }
            let z = if l2 < 1e-12 { a[2].min(b[2]) } else { a[2] + (b[2] - a[2]) * u } + lift;
            if self.h[j * self.nx + i] as f64 > z + 0.05 { return Some(z) }
        } }
        None
    }
    fn hit(&mut self, s: &Step, what: &str) {
        // 원호는 잘게 나눠 보므로 같은 줄은 한 번만 센다
        if self.last == s.line { return }
        self.last = s.line;
        self.crash_n += 1;
        if self.crash.len() < 10 { self.crash.push(format!("NC {}줄: {what} (Z{:.2}).", s.line, s.a[2].min(s.b[2]))) }
    }
    /// 홀더, 공구 목, 바이스·클램프에 닿는지. 깎은 뒤의 소재로 본다
    fn bump(&mut self, s: &Step, t: &Tool, fix: &[Fix]) {
        let r = t.d / 2.0;
        if t.undercut() {
            if s.a[2] != s.b[2] && self.touch(s, r, 0.0).is_some() { return self.hit(s, "T홈·더브테일 커터가 소재 속으로 바로 내려갑니다") }
            if s.rapid && self.touch(s, r, 0.0).is_some() { return self.hit(s, "소재 안에서 급속으로 움직입니다") }
            if self.touch(s, t.neck / 2.0, t.fl).is_some() { return self.hit(s, "공구 목이 소재에 닿습니다. 목이 지나갈 곧은 홈을 먼저 파 주십시오") }
        }
        let held = t.stick > 0.0 && t.hold > 0.0;
        if held && self.touch(s, t.hold / 2.0, t.stick).is_some() { return self.hit(s, "홀더가 소재에 닿습니다. 공구를 더 길게 물려 주십시오") }
        for f in fix.iter().filter(|f| f.on) {
            for (r, lift, n) in [(r, 0.0, "공구가"), (t.hold / 2.0, t.stick, "홀더가")] {
                if lift > 0.0 && !held || r <= 0.0 { continue }
                // 윗면보다 낮은 부분만
                let (za, zb) = (s.a[2] + lift, s.b[2] + lift);
                if za.min(zb) >= f.z { continue }
                let (mut u0, mut u1) = (0.0, 1.0);
                if za > f.z { u0 = (f.z - za) / (zb - za) }
                if zb > f.z { u1 = (f.z - za) / (zb - za) }
                let at = |u: f64| [s.a[0] + (s.b[0] - s.a[0]) * u, s.a[1] + (s.b[1] - s.a[1]) * u];
                let (p, q) = (at(u0), at(u1));
                let b = f.b;
                let gap = |v: P2| (b[0] - v[0]).max(v[0] - b[2]).max(0.0).hypot((b[1] - v[1]).max(v[1] - b[3]).max(0.0));
                // 상자까지 거리는 볼록 함수라 좁혀 가면 가장 가까운 곳이 나온다
                let (mut lo, mut hi) = (0.0, 1.0);
                let m = |u: f64| gap([p[0] + (q[0] - p[0]) * u, p[1] + (q[1] - p[1]) * u]);
                for _ in 0..40 { let (a, c) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0); if m(a) <= m(c) { hi = c } else { lo = a } }
                if m(0.0).min(m(1.0)).min(m((lo + hi) / 2.0)) < r - 1e-6 { return self.hit(s, &format!("{n} 고정구 「{}」 에 닿습니다", f.name)) }
            }
        }
    }
    pub fn run(&mut self, st: &[Step], to: usize, tools: &[Tool], fix: &[Fix]) {
        let to = to.min(st.len());
        if to < self.at { self.h.fill(0.0); self.who.fill(0); self.at = 0; self.crash.clear(); self.crash_n = 0; self.last = 0 }
        let mut last = (u32::MAX, None);
        for k in self.at..to {
            if last.0 != st[k].tool { last = (st[k].tool, tools.iter().find(|t| t.no == st[k].tool)) }
            let Some(t) = last.1 else { continue };
            if !t.undercut() { self.cut(&st[k], t.prof()); }
            self.bump(&st[k], t, fix);
            if t.kind == "dove" {
                self.dove(&st[k], t.d / 2.0, t.angle.clamp(20.0, 89.0).to_radians().tan());
            }
        }
        self.at = to;
    }
}

#[derive(serde::Serialize, Default, Debug)]
pub struct Check {
    pub cell: f64,
    /// 가장 깊이 파고든 거리와 자리
    pub gouge: f64,
    pub gouge_at: [f64; 2],
    pub gouge_n: usize,
    /// 포켓·구배 안에서 바닥까지 못 깎은 넓이
    pub left_area: f64,
    /// 면 정삭한 곳의 남은 살 (면에 수직으로 잰 값): 95 %, 최대
    pub surf_p95: f64,
    pub surf_max: f64,
    pub surf_area: f64,
    /// 면에 0.1 mm 넘게 살이 남은 넓이 (오목 모서리가 공구 R 보다 작은 곳 포함)
    pub surf_left: f64,
}

fn poly_dist(v: &[P2], p: P2, closed: bool) -> f64 {
    let n = v.len();
    let mut d = if n > 0 { dist(v[0], p) } else { f64::MAX };
    for i in 0..if closed { n } else { n.saturating_sub(1) } { d = d.min(Seg::line(v[i], v[(i + 1) % n]).dist_to(p)) }
    d
}

/// 줄 y 에서 다각형들 안인 구간
pub fn spans(polys: &[Vec<P2>], y: f64) -> Vec<f64> {
    let mut x = vec![];
    for v in polys { for i in 0..v.len() { let (a, b) = (v[i], v[(i + 1) % v.len()]); if (a[1] > y) != (b[1] > y) { x.push(a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])) } } }
    x.sort_by(f64::total_cmp);
    x
}

/// 도면 선과 면에서 바로 구한 "깎아도 되는 깊이"와 깎은 결과를 비교
pub fn check(m: &Map, al: &[(Allow, f64)], mesh: &Mesh, fin: bool) -> Check {
    let (nx, ny) = (m.nx, m.ny);
    let mut lim = vec![0.0f32; nx * ny];
    let mut must = vec![0.0f32; nx * ny];
    let mut surf = vec![false; nx * ny];
    for (a, dep) in al {
        // 선에 가까운 것은 그 둘레 칸만 본다
        let bb = match a { Allow::Near { path, r, .. } => { let b = bbox_pts(path); [b[0] - r, b[1] - r, b[2] + r, b[3] + r] } _ => [f64::MIN, f64::MIN, f64::MAX, f64::MAX] };
        for j in 0..ny {
            let y = m.xy(0, j)[1];
            if y < bb[1] || y > bb[3] { continue }
            let sp = match a { Allow::Area { polys, .. } | Allow::Bevel { polys, .. } | Allow::Taper { polys, .. } => spans(polys, y), _ => vec![] };
            let mut k = 0;
            for i in 0..nx {
                let p = m.xy(i, j);
                if p[0] < bb[0] || p[0] > bb[2] { continue }
                while k < sp.len() && sp[k] < p[0] { k += 1 }
                let inp = k % 2 == 1;
                let c = j * nx + i;
                let z = match a {
                    Allow::All { z } => Some(*z),
                    Allow::Area { inside, z, .. } => (inp == *inside).then_some(*z),
                    Allow::Near { path, side, r, z } => {
                        let d = poly_dist(path, p, false);
                        let good = d <= *r && (*side == 0.0 || {
                            // 가장 가까운 선분의 어느 쪽인지
                            let s = path.windows(2).map(|w| Seg::line(w[0], w[1])).min_by(|a, b| a.dist_to(p).total_cmp(&b.dist_to(p))).unwrap();
                            ((s.b[0] - s.a[0]) * (p[1] - s.a[1]) - (s.b[1] - s.a[1]) * (p[0] - s.a[0])) * side >= 0.0
                        });
                        good.then_some(*z)
                    }
                    Allow::Bevel { polys, inside, top, w, tan, z } => {
                        if inp == *inside { Some(if *tan < 0.0 { let d = polys.iter().map(|v| poly_dist(v, p, true)).fold(f64::MAX, f64::min); (top + d / tan).max(*z) } else { *z }) }
                        else if *w > 0.0 { let d = polys.iter().map(|v| poly_dist(v, p, true)).fold(f64::MAX, f64::min); (d < *w).then(|| top - (w - d) / tan) } else { None }
                    }
                    Allow::Taper { polys, top, z, tan } => inp.then(|| if *tan < 1e-9 { *z } else { let d = polys.iter().map(|v| poly_dist(v, p, true)).fold(f64::MAX, f64::min); (top - d / tan).max(*z) }),
                    Allow::Surf => { let h = mesh.height(p[0], p[1]); if h > *dep - 0.01 { surf[c] = true } Some(h.max(*dep)) }
                };
                if let Some(z) = z {
                    lim[c] = lim[c].min(z as f32);
                    if matches!(a, Allow::Area { inside: true, .. } | Allow::Taper { .. }) { must[c] = must[c].min(z as f32) }
                }
            }
        }
    }
    let mut r = Check { cell: m.c, ..Default::default() };
    let mut rest = vec![];
    for j in 0..ny { for i in 0..nx {
        let c = j * nx + i;
        let (h, l) = (m.h[c] as f64, lim[c] as f64);
        let d = |a: usize, b: usize| (lim[a] - lim[b]) as f64 / m.c;
        // 면 기울기로 수직 거리로 바꿈
        let edge = i == 0 || j == 0 || i + 1 == nx || j + 1 == ny;
        let g = if edge { 0.0 } else { let s = |a: f64, b: f64| if a.abs() < b.abs() { b } else { a }; s(d(c + 1, c), d(c, c - 1)).hypot(s(d(c + nx, c), d(c, c - nx))) };
        if h < l - 0.01 {
            let p = m.xy(i, j);
            let mut e = (l - h) / (1.0 + g * g).sqrt();
            if surf[c] && e > 0.005 { e = e.min(mesh.dist([p[0], p[1], h], e + 0.5)) }
            for (a, _) in al {
                let q = match a {
                    Allow::Area { polys, z, .. } if *z <= h + 0.01 => polys.iter().map(|v| poly_dist(v, p, true)).fold(f64::MAX, f64::min),
                    Allow::Near { path, r, z, side } if *z <= h + 0.01 => { let d = poly_dist(path, p, false); if *side == 0.0 { (d - r).max(0.0) } else { d.min((d - r).max(0.0) + if d > *r { 0.0 } else { 1e9 }) } }
                    _ => continue,
                };
                e = e.min(q);
            }
            if e > 0.005 { r.gouge_n += 1 }
            if e > r.gouge { r.gouge = e; r.gouge_at = p }
        }
        if must[c] < 0.0 && h > must[c] as f64 + 0.05 && lim[c] == must[c] { r.left_area += m.c * m.c }
        if fin && surf[c] && l < 0.0 && h < 0.0 {
            let p = m.xy(i, j);
            let e = if h - l < 0.02 { h - l } else { mesh.dist([p[0], p[1], h], 3.0).min(h - l) };
            if e > 0.1 { r.surf_left += m.c * m.c }
            rest.push(e as f32)
        }
    } }
    if !rest.is_empty() {
        rest.sort_by(|a, b| a.total_cmp(b));
        r.surf_p95 = rest[(rest.len() - 1) * 95 / 100] as f64;
        r.surf_max = rest[rest.len() - 1] as f64;
        r.surf_area = rest.len() as f64 * m.c * m.c;
    }
    r
}
