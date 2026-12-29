//! 깊이별 가공: 윤곽, 모따기, 포켓, 면삭, 드릴, 선 위 가공
use crate::geom::*;
use crate::model::*;

/// 검사에서 "여기까지는 깎아도 된다"를 도면 선 그대로 적은 것. 경로 계산(오프셋)과는 따로 계산한다
#[derive(Clone, Debug)]
pub enum Allow {
    /// 닫힌 선들의 안(true)/밖(false), 깊이
    Area { polys: Vec<Vec<P2>>, inside: bool, z: f64 },
    /// 선의 한쪽 (side +1 왼쪽, -1 오른쪽, 0 양쪽), 거리 안, 깊이
    Near { path: Vec<P2>, side: f64, r: f64, z: f64 },
    /// 모따기: 닫힌 선 안쪽 폭 w 에서 비스듬히. outer = 밖을 깎는 모따기
    Bevel { polys: Vec<Vec<P2>>, inside: bool, top: f64, w: f64, tan: f64, z: f64 },
    All { z: f64 },
    Surf,
    /// 구배 벽 포켓
    Taper { polys: Vec<Vec<P2>>, top: f64, z: f64, tan: f64 },
}

impl Allow {
    pub fn turn(&self, c: [f64; 3]) -> Allow {
        let mut a = self.clone();
        let f = |v: &mut Vec<P2>| for p in v { *p = crate::nest::turn(*p, c) };
        match &mut a { Allow::Area { polys, .. } | Allow::Bevel { polys, .. } | Allow::Taper { polys, .. } => polys.iter_mut().for_each(f), Allow::Near { path, .. } => f(path), _ => {} }
        a
    }
}

pub fn levels(top: f64, bot: f64, step: f64) -> Vec<f64> {
    let d = top - bot;
    if d <= 1e-9 { return vec![bot] }
    let n = (d / step.max(0.01) - 1e-9).ceil().max(1.0) as usize;
    (1..=n).map(|i| top - d * i as f64 / n as f64).collect()
}

/// 길을 z0 에서 z1 로 내려가며 따라감. tabs 구간에서는 tz 아래로 내려가지 않음
pub fn follow(b: &mut Bld, p: &Path, z0: f64, z1: f64, tabs: &[(f64, f64)], tz: f64) {
    let l = p.len();
    let zs = |s: f64| z0 + (z1 - z0) * (s / l).min(1.0);
    let intab = |s: f64| tabs.iter().any(|t| s > t.0 && s < t.1);
    let f = b.f;
    let mut acc = 0.0;
    for g in &p.segs {
        let gl = g.len();
        let mut cut = vec![0.0, 1.0];
        if z0.min(z1) < tz {
            for t in tabs {
                for e in [t.0, t.1] { let u = (e - acc) / gl; if u > 1e-6 && u < 1.0 - 1e-6 { cut.push(u) } }
            }
        }
        cut.sort_by(f64::total_cmp);
        for w in cut.windows(2) {
            let (s0, s1) = (acc + w[0] * gl, acc + w[1] * gl);
            let lift = intab((s0 + s1) / 2.0);
            let (a, e) = if lift { (zs(s0).max(tz), zs(s1).max(tz)) } else { (zs(s0), zs(s1)) };
            let q = g.sub(w[0], w[1]);
            let fp = b.fp;
            if (b.p[2] - a).abs() > 1e-6 { b.line([q.a[0], q.a[1], a], if a > b.p[2] { f } else { fp }) }
            b.seg(&q, e, f);
        }
        acc += gl;
    }
}

fn check_offset(b: &mut Bld, src: &Path, off: &[Path], d: f64) -> Result<(), String> {
    let d = d.abs();
    for o in off {
        for s in &o.segs {
            for t in [0.0, 0.25, 0.5, 0.75] {
                let q = src.dist_to(s.at(t));
                if q < d - 0.01 { return Err(format!("경로가 도면 선에 {:.3} mm 까지 붙었습니다(기준 {:.3}). 선이 겹치거나 꼬였는지 확인해 주십시오.", q, d)) }
            }
        }
    }
    // 공구가 못 들어가 남는 곳
    let mut m: f64 = 0.0;
    for s in &src.segs {
        for t in [0.02, 0.2, 0.5, 0.8, 0.98] {
            let q = s.at(t);
            m = m.max(off.iter().map(|o| o.dist_to(q)).fold(f64::MAX, f64::min) - d);
        }
    }
    if m > 0.02 { b.note(format!("안쪽 모서리 R 이 공구보다 작아 최대 약 {:.2} mm 살이 남는 곳이 있습니다.", m)) }
    Ok(())
}

/// 앞뒤로 붙는 원호 진입. g = 공구가 있는 쪽 (+1 왼쪽)
fn lead(p: P2, t: P2, g: f64, r: f64, src: &Path, d: f64) -> Option<(Seg, f64)> {
    let mut r = r;
    for _ in 0..5 {
        let n = [-t[1] * g, t[0] * g];
        let q = [p[0] + n[0] * r - t[0] * r, p[1] + n[1] * r - t[1] * r];
        let s = Seg { a: q, b: p, bulge: g * (std::f64::consts::PI / 8.0).tan() };
        if (0..=8).all(|k| src.dist_to(s.at(k as f64 / 8.0)) >= d - 0.004) { return Some((s, r)) }
        r *= 0.5;
        if r < 0.1 { break }
    }
    None
}

struct Run<'a> { op: &'a Op, src: Path, d: f64, side: f64 }

/// 한 줄을 깊이마다 따라감
fn run_loop(b: &mut Bld, r: &Run, p: &Path, top: f64, bot: f64, step: f64, tabs: bool) {
    let op = r.op;
    let l = p.len();
    let (mut tb, tz) = (Vec::new(), bot + op.tab_h);
    if tabs && op.tabs > 0 && p.closed {
        let dt = op.tab_w + 2.0 * r.d.abs().max(0.0);
        for k in 0..op.tabs {
            let c = l * (k as f64 + 0.5) / op.tabs as f64;
            if dt < l / op.tabs as f64 * 0.8 { tb.push((c - dt / 2.0, c + dt / 2.0)) }
        }
        if tb.is_empty() { b.note("윤곽이 짧아 탭을 넣지 못했습니다.") }
    }
    let a = p.start();
    let tin = p.segs[0].tan(0.0);
    let tout = p.segs[p.segs.len() - 1].tan(1.0);
    let li = if r.side != 0.0 && op.lead > 0.0 { lead(a, tin, r.side, op.lead, &r.src, r.d.abs()) } else { None };
    let lo = if r.side != 0.0 && op.lead > 0.0 { lead(p.end(), [-tout[0], -tout[1]], -r.side, op.lead, &r.src, r.d.abs()).map(|x| x.0.rev()) } else { None };
    let from = li.map_or(a, |x| x.0.a);
    let (f, fp) = (b.f, b.fp);
    let up = op.top.max(top) + op.retract;
    let ramp = op.entry == "ramp" && p.closed && top - bot > 1e-6;
    if ramp {
        let drop = step.min(l * op.angle.clamp(0.2, 45.0).to_radians().tan()).max(0.02);
        b.over(from, up, top + 1.0);
        b.line([from[0], from[1], top], fp);
        if let Some((s, _)) = &li { b.seg(s, top, f) }
        let zs = levels(top, bot, drop);
        if zs.len() > 400 { b.note("윤곽이 아주 짧아 비스듬히 내려가는 바퀴 수가 많습니다. 진입 각을 키워 주십시오.") }
        let mut z0 = top;
        for z in zs { follow(b, p, z0, z, &tb, tz); z0 = z }
        follow(b, p, bot, bot, &tb, tz);
        if let Some(s) = &lo { b.seg(s, b.p[2], f) }
        let q = b.p;
        b.rapid([q[0], q[1], up]);
        return;
    }
    let mut z0 = top;
    for (k, z) in levels(top, bot, step).into_iter().enumerate() {
        let gap = (z0 + 1.0).min(up);
        // 닫힌 길이고 붙는 원호가 없으면 떼지 않고 바로 다음 깊이로
        if k > 0 && p.closed && li.is_none() && lo.is_none() && dist([b.p[0], b.p[1]], a) < 1e-6 { b.line([a[0], a[1], z], fp) }
        else { b.over(from, up, gap); b.line([from[0], from[1], z], fp) }
        if let Some((s, _)) = &li { b.seg(s, z, f) }
        follow(b, p, z, z, &tb, tz);
        if let Some(s) = &lo { b.seg(s, b.p[2], f) }
        z0 = z;
    }
    let q = b.p;
    b.rapid([q[0], q[1], up]);
}

fn side_of(op: &Op, p: &Path) -> Result<(Path, f64), String> {
    // 하향절삭이면 공구는 진행 방향의 왼쪽
    let g = if op.climb { 1.0 } else { -1.0 };
    Ok(match op.side.as_str() {
        "on" => (p.clone(), 0.0),
        "out" | "in" => {
            if !p.closed { return Err("바깥·안쪽은 닫힌 선에서만 됩니다. 열린 선은 왼쪽·오른쪽을 골라 주십시오.".into()) }
            (p.oriented((op.side == "in") == op.climb), g)
        }
        "left" => (if op.climb { p.clone() } else { p.rev() }, g),
        _ => (if op.climb { p.rev() } else { p.clone() }, g),
    })
}

pub fn contour(op: &Op, t: &Tool, paths: &[Path]) -> Result<(Bld, Vec<Allow>), String> {
    let mut b = Bld::new(op);
    let mut al = Vec::new();
    let cham = op.kind == "chamfer";
    let r = t.d / 2.0;
    if op.depth > op.top { return Err("깊이가 윗면보다 높습니다.".into()) }
    if !cham && !matches!(t.kind.as_str(), "flat" | "bull" | "ball" | "face") && op.side != "on" { return Err("윤곽 가공은 엔드밀을 골라 주십시오.".into()) }
    if !cham && op.top - op.depth > t.fl { b.note(format!("깊이 {:.1} 가 날 길이 {:.1} 보다 깊습니다.", op.top - op.depth, t.fl)) }
    // 닫힌 줄은 안쪽 것부터
    let mut ord: Vec<&Path> = paths.iter().collect();
    ord.sort_by(|a, b| a.area().abs().total_cmp(&b.area().abs()));
    for p in ord {
        let (q, g) = side_of(op, p)?;
        let fl = p.flatten(0.002);
        let orig = match op.side.as_str() { "left" => 1.0, "right" => -1.0, _ => 0.0 };
        let (offs, bot): (Vec<f64>, f64) = if cham {
            if t.kind != "chamfer" && t.kind != "spot" { return Err("모따기는 챔퍼밀을 골라 주십시오.".into()) }
            if g == 0.0 { return Err("모따기는 바깥·안쪽·왼쪽·오른쪽 가운데 하나를 골라 주십시오.".into()) }
            let tn = (t.angle.to_radians() / 2.0).tan();
            let h = op.width / tn;
            if (h + op.tip) * tn > r + 1e-9 { return Err(format!("챔퍼밀 지름이 작습니다. 폭 {:.2} 에 끝 내림 {:.2} 이면 지름 {:.1} 이상이어야 합니다.", op.width, op.tip, 2.0 * (h + op.tip) * tn)) }
            let z = op.top - h - op.tip;
            if p.closed && orig == 0.0 { al.push(Allow::Bevel { polys: vec![fl], inside: op.side == "in", top: op.top, w: op.width, tan: tn, z }) }
            else { al.push(Allow::Near { path: fl, side: 0.0, r: r + op.width, z }) }
            (vec![op.tip * tn], z)
        } else if g == 0.0 {
            al.push(Allow::Near { path: fl, side: 0.0, r: r + 0.001, z: op.depth });
            (vec![0.0], op.depth)
        } else {
            let base = r + op.leave;
            let n = op.passes.max(1);
            let mut v: Vec<f64> = (0..n).rev().map(|k| base + op.finish.max(0.0) + k as f64 * op.over).collect();
            if op.finish > 1e-6 { v.push(base) }
            if p.closed && orig == 0.0 { al.push(Allow::Area { polys: vec![fl], inside: op.side == "in", z: op.depth }) }
            else { al.push(Allow::Near { path: fl, side: orig, r: v[0] + r + op.lead * 2.0 + 0.01, z: op.depth }) }
            (v, op.depth)
        };
        let last = offs.len() - 1;
        for (k, d) in offs.iter().enumerate() {
            let rs = offset(&q, d * if g == 0.0 { 1.0 } else { g });
            if rs.is_empty() {
                if k == last { return Err(format!("공구 지름 {:.2} 이(가) 커서 들어가지 않습니다.", t.d)) }
                continue;
            }
            if g != 0.0 { check_offset(&mut b, &q, &rs, *d)? }
            for o in rs {
                let o = if o.closed { o.start_at(o.mid_of_longest()) } else { o };
                let run = Run { op, src: q.clone(), d: *d, side: g };
                let fin = op.finish > 1e-6 && k == last && !cham;
                let step = if fin || cham { f64::MAX } else { op.step };
                if fin || cham {
                    // 정삭은 바닥까지 한 번에. 이미 비어 있는 옆으로 내려간다
                    let o2 = Op { entry: "plunge".into(), ..op.clone() };
                    run_loop(&mut b, &Run { op: &o2, ..run }, &o, op.top, bot, step, !cham);
                } else {
                    run_loop(&mut b, &run, &o, op.top, bot, step, true);
                }
            }
        }
    }
    b.end();
    Ok((b, al))
}

/// 두 점을 잇는 직선이 영역 안인지
pub fn clear(region: &[Path], polys: &[Vec<P2>], a: P2, c: P2) -> bool {
    let l = dist(a, c);
    if l < 1e-6 { return true }
    let s = Seg::line(a, c);
    let n = ((l / 0.4).ceil() as usize).clamp(2, 4000);
    (0..=n).all(|i| { let q = s.at(i as f64 / n as f64); inside(polys, q) || region.iter().any(|r| r.dist_to(q) < 2e-3) })
}

/// 영역(공구 중심이 갈 수 있는 곳)을 가로줄로 훑음. 이어 붙일 수 있는 줄끼리 한 묶음
pub fn zigzag(region: &[Path], over: f64, dir: f64) -> Vec<Vec<P2>> {
    let (s, c) = (-dir.to_radians()).sin_cos();
    let rot = |p: P2| [p[0] * c - p[1] * s, p[0] * s + p[1] * c];
    let back = |p: P2| [p[0] * c + p[1] * s, -p[0] * s + p[1] * c];
    let raw: Vec<Vec<P2>> = region.iter().map(|p| p.flatten(0.003)).collect();
    let polys: Vec<Vec<P2>> = raw.iter().map(|v| v.iter().map(|&p| rot(p)).collect()).collect();
    let bb = bbox_pts(&polys.concat());
    let h = bb[3] - bb[1];
    if !(h > 0.0) { return vec![] }
    let n = (h / over).ceil().max(1.0) as usize;
    let mut open: Vec<(Vec<P2>, usize)> = Vec::new();
    let mut done = Vec::new();
    for i in 0..=n {
        let y = (bb[1] + h * i as f64 / n as f64).clamp(bb[1] + 1e-4, bb[3] - 1e-4);
        let mut xs = Vec::new();
        for v in &polys {
            for k in 0..v.len() {
                let (a, b) = (v[k], v[(k + 1) % v.len()]);
                if (a[1] > y) != (b[1] > y) { xs.push(a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])) }
            }
        }
        xs.sort_by(f64::total_cmp);
        let mut next = Vec::new();
        for w in xs.chunks_exact(2) {
            if w[1] - w[0] < 1e-6 { continue }
            let (l, r) = (back([w[0], y]), back([w[1], y]));
            let e = |o: &(Vec<P2>, usize)| *o.0.last().unwrap();
            let f = open.iter().position(|o| o.1 + 1 == i && { let q = e(o); let (a, _) = if dist(q, l) < dist(q, r) { (l, r) } else { (r, l) }; dist(q, a) < over * 4.0 && clear(region, &raw, q, a) });
            match f {
                Some(k) => {
                    let mut o = open.swap_remove(k);
                    let q = e(&o);
                    if dist(q, l) < dist(q, r) { o.0.extend([l, r]) } else { o.0.extend([r, l]) }
                    o.1 = i;
                    next.push(o);
                }
                None => next.push((vec![l, r], i)),
            }
        }
        done.extend(open.drain(..).map(|o| o.0));
        open = next;
    }
    done.extend(open.into_iter().map(|o| o.0));
    done
}

/// 영역 하나(공구 중심이 갈 수 있는 곳)를 z0 에서 z 로 한 단 비움
pub fn clear_room(b: &mut Bld, op: &Op, room: &[Path], over: f64, z0: f64, z: f64) -> Result<(), String> {
    let up = op.top + op.retract;
    let mut rings: Vec<Vec<Path>> = vec![room.to_vec()];
    if op.method != "zigzag" {
        loop {
            let l = rings.last().unwrap();
            let mut n = shrink(l, over);
            if n.is_empty() { n = shrink(l, over * 0.5); if !n.is_empty() { rings.push(n) } break }
            rings.push(n);
            if rings.len() > 2000 { return Err("옆 간격이 너무 작습니다.".into()) }
        }
    }
    let polys: Vec<Vec<P2>> = room.iter().map(|p| p.flatten(0.003)).collect();
    let zz = if op.method == "zigzag" { zigzag(room, over, op.dir) } else { vec![] };
    // 가운데 줄부터, 가까운 순서로
    let mut seq: Vec<Path> = Vec::new();
    for lv in rings.iter().rev() {
        let mut v = lv.clone();
        while !v.is_empty() {
            let e = seq.last().map(|p| p.start());
            let k = e.map_or(0, |e| (0..v.len()).min_by(|&i, &j| v[i].dist_to(e).total_cmp(&v[j].dist_to(e))).unwrap());
            let p = v.swap_remove(k);
            // 하향절삭: 벽이 오른쪽 → 바깥 줄은 반시계, 섬 둘레는 시계
            let p = if op.climb { p } else { p.rev() };
            let p = match e { Some(e) => p.start_at(p.nearest_s(e)), None => p.start_at(p.mid_of_longest()) };
            seq.push(p);
        }
    }
    let ang = op.angle.clamp(0.2, 45.0).to_radians().tan();
    {
        let mut cut = false;
        for line in &zz {
            let (a, e) = (line[0], line[1]);
            if !(cut && clear(room, &polys, [b.p[0], b.p[1]], a)) { b.over(a, up, (z0 + 1.0).min(up)); b.line([a[0], a[1], z0], b.fp) } else { b.line([a[0], a[1], z], b.f) }
            if b.p[2] > z + 1e-9 { ramp_line(b, a, e, z0, z, ang) }
            for q in &line[1..] { b.line([q[0], q[1], z], b.f) }
            cut = true;
        }
        for p in &seq {
            let a = p.start();
            if cut && clear(room, &polys, [b.p[0], b.p[1]], a) { b.line([a[0], a[1], z], b.f) }
            else {
                b.over(a, up, (z0 + 1.0).min(up));
                b.line([a[0], a[1], z0], b.fp);
                if op.entry == "ramp" {
                    let l = p.len();
                    let drop = (l * ang).max((z0 - z) / 40.0);
                    if l * ang < (z0 - z) / 40.0 { b.note("들어가는 자리가 좁아 진입 각이 커졌습니다.") }
                    let mut q = z0;
                    for w in levels(z0, z, drop) { follow(b, p, q, w, &[], 0.0); q = w }
                } else { b.line([a[0], a[1], z], b.fp) }
            }
            follow(b, p, z, z, &[], 0.0);
            cut = true;
        }
        let q = b.p;
        b.rapid([q[0], q[1], up]);
    }
    Ok(())
}

/// 밖의 엔진이 낸 움직임. [종류(0 급속, 1 절삭), x, y, z, 이송]
pub type Ext = [f64; 5];

/// 밖의 엔진에 넘길 방: 닫힌 선들과 가장 넓은 자리
pub fn rooms(paths: &[Path]) -> Result<Vec<(Vec<Vec<P2>>, P2)>, String> {
    if paths.iter().any(|p| !p.closed) { return Err("닫힌 선만 됩니다. 끝이 떨어진 곳이 있는지 확인해 주십시오.".into()) }
    let mut out = vec![];
    for g in nest(paths) {
        let mut polys: Vec<Vec<P2>> = g.iter().map(|p| p.flatten(0.002)).collect();
        for v in &mut polys { while v.len() > 3 && dist(v[0], v[v.len() - 1]) < 1e-6 { v.pop(); } }
        let b = g[0].bbox();
        let n = 80;
        let mut best = (f64::MIN, [0.0, 0.0]);
        for j in 1..n { for i in 1..n {
            let q = [b[0] + (b[2] - b[0]) * i as f64 / n as f64, b[1] + (b[3] - b[1]) * j as f64 / n as f64];
            if inside(&polys, q) { let d = g.iter().map(|p| p.dist_to(q)).fold(f64::MAX, f64::min); if d > best.0 + 1e-9 { best = (d, q) } }
        } }
        if best.0 <= 0.0 { return Err("선 안쪽이 너무 좁습니다.".into()) }
        out.push((polys, best.1));
    }
    Ok(out)
}

/// 공구 반지름에 가까운 좁은 모서리를 rho 로 둥글린 길. base = 공구 중심이 벽에서 떨어지는 거리.
/// 모서리만 남아야 하며, 좁은 길목까지 막혀 방이 갈라지거나 없어지면 그만둔다
pub fn round_corners(paths: &[Path], base: f64, rho: f64) -> Result<Vec<Path>, String> {
    let mut out = vec![];
    for g in nest(paths) {
        let (all, inner) = (shrink(&g, base), shrink(&g, rho));
        let far = all.iter().flat_map(|w| w.segs.iter()).flat_map(|s| [0.0, 0.25, 0.5, 0.75].map(|u| s.at(u)))
            .map(|q| inner.iter().map(|w| w.dist_to(q)).fold(f64::MAX, f64::min)).fold(0.0, f64::max);
        if nest(&inner).len() != nest(&all).len() || far > (rho - base) * 2.7 { return Err("공구가 지나기에 좁은 길목이 있습니다.".into()) }
        for r in nest(&inner) { out.extend(shrink(&r, -rho)) }
    }
    Ok(out)
}

/// 밖의 엔진이 낸 움직임을 옮긴다. 같은 높이로 이어진 점은 원호와 긴 선으로 되돌린다
fn put_ext(b: &mut Bld, ext: &[Ext], tol: f64, bow: f64, top: f64) {
    let mut i = 0;
    while i < ext.len() {
        let m = ext[i];
        let q = [m[1], m[2], m[3]];
        if m[0] == 0.0 {
            // 이미 비운 자리로 다시 내려갈 때도 윗면 아래는 절삭 이송으로. 원호로 바꾸며 bow 만큼 얇은 살이 남을 수 있다
            if q[2] < top - 1e-6 && q[2] < b.p[2] - 1e-6 {
                b.rapid([q[0], q[1], b.p[2].min(top + 0.5).max(q[2])]);
                b.line(q, b.fp);
            } else { b.rapid(q) }
            i += 1; continue
        }
        let mut j = i;
        while j < ext.len() && ext[j][0] == 1.0 && ext[j][4] == m[4] && (ext[j][3] - b.p[2]).abs() < 1e-7 { j += 1 }
        if j < i + 2 { b.line(q, m[4]); i += 1; continue }
        let mut p = vec![[b.p[0], b.p[1]]];
        p.extend(ext[i..j].iter().map(|m| [m[1], m[2]]));
        p.dedup_by(|a, c| dist(*a, *c) < 1e-7);
        let z = b.p[2];
        for s in fit_path(&p, tol, bow) { b.seg(&s, z, m[4]) }
        i = j;
    }
}

pub fn pocket(op: &Op, t: &Tool, paths: &[Path], ext: Option<&[Ext]>) -> Result<(Bld, Vec<Allow>), String> {
    let mut b = Bld::new(op);
    if paths.iter().any(|p| !p.closed) { return Err("포켓은 닫힌 선만 됩니다. 끝이 떨어진 곳이 있는지 확인해 주십시오.".into()) }
    if op.depth >= op.top { return Err("깊이가 윗면보다 높습니다.".into()) }
    if !matches!(t.kind.as_str(), "flat" | "bull" | "ball") { return Err("포켓은 엔드밀을 골라 주십시오.".into()) }
    if op.top - op.depth > t.fl { b.note(format!("깊이 {:.1} 가 날 길이 {:.1} 보다 깊습니다.", op.top - op.depth, t.fl)) }
    let r = t.d / 2.0;
    let over = op.over.clamp(0.05, t.d * if op.method == "zigzag" { 0.85 } else { 0.5 });
    if over < op.over - 1e-9 { b.note(format!("옆 간격을 {:.2} mm 로 줄였습니다(더 넓으면 살이 남습니다).", over)) }
    let mut al = Vec::new();
    if let Some(e) = ext {
        if e.is_empty() { return Err("동적 포켓 경로가 비어 있습니다.".into()) }
        if t.kind != "flat" { return Err("동적 포켓은 평 엔드밀을 골라 주십시오.".into()) }
        b.over([e[0][1], e[0][2]], op.top + op.retract, op.top + op.retract);
        // 벽에 남긴 살의 1/4 까지만 원호로 부풀게 둔다
        put_ext(&mut b, e, 0.004, ((op.leave + op.finish) * 0.25).clamp(0.02, 0.1), op.top);
        let q = b.p;
        b.rapid([q[0], q[1], op.top + op.retract]);
    }
    for g in nest(paths) {
        al.push(Allow::Area { polys: g.iter().map(|p| p.flatten(0.002)).collect(), inside: true, z: op.depth });
        let base = r + op.leave;
        let wall = shrink(&g, base);
        if wall.is_empty() { return Err(format!("공구 지름 {:.2} 이(가) 커서 포켓에 들어가지 않습니다.", t.d)) }
        for w in &wall {
            for s in &w.segs { for u in [0.0, 0.5] {
                let q = g.iter().map(|p| p.dist_to(s.at(u))).fold(f64::MAX, f64::min);
                if q < base - 0.01 { return Err(format!("경로가 벽에 {:.3} mm 까지 붙었습니다(기준 {:.3}). 선이 겹치거나 꼬였는지 확인해 주십시오.", q, base)) }
            } }
        }
        let mut miss: f64 = 0.0;
        for p in &g { for s in &p.segs { for u in [0.02, 0.5, 0.98] { let q = s.at(u); miss = miss.max(wall.iter().map(|w| w.dist_to(q)).fold(f64::MAX, f64::min) - base) } } }
        if miss > 0.02 { b.note(format!("모서리 R 이 공구보다 작아 최대 약 {:.2} mm 살이 남는 곳이 있습니다. 작은 공구로 한 번 더 도십시오.", miss)) }
        let fin = op.finish > 1e-6;
        let first = if fin { shrink(&g, base + op.finish) } else { wall.clone() };
        // 떨어진 방마다 따로
        for room in if ext.is_some() { vec![] } else { nest(&first) } {
            let mut z0 = op.top;
            for z in levels(op.top, op.depth + op.leave_z, op.step) {
                clear_room(&mut b, op, &room, over, z0, z)?;
                z0 = z;
            }
        }
        if fin {
            for w in &wall {
                let w = if op.climb { w.clone() } else { w.rev() };
                let w = w.start_at(w.mid_of_longest());
                let src = Path { segs: g.iter().flat_map(|p| p.segs.clone()).collect(), closed: true };
                let o2 = Op { entry: "plunge".into(), tabs: 0, ..op.clone() };
                run_loop(&mut b, &Run { op: &o2, src, d: base, side: if op.climb { 1.0 } else { -1.0 } }, &w, op.top, op.depth + op.leave_z, f64::MAX, false);
            }
        }
    }
    b.end();
    Ok((b, al))
}

/// V카브: 밖의 엔진이 낸 길을 옮기고, 벽이 공구 각대로 서는지 검사할 기준을 둔다
pub fn vcarve(op: &Op, t: &Tool, paths: &[Path], ext: &[Ext]) -> Result<(Bld, Vec<Allow>), String> {
    if ext.is_empty() { return Err("새길 길이 없습니다. 선 사이가 너무 좁습니다.".into()) }
    let mut b = Bld::new(op);
    let up = op.top + op.retract;
    b.over([ext[0][1], ext[0][2]], up, up);
    for m in simplify_ext(ext, 0.002) { if m[0] == 0.0 { b.rapid([m[1], m[2], m[3]]) } else { b.line([m[1], m[2], m[3]], m[4]) } }
    let q = b.p;
    b.rapid([q[0], q[1], up]);
    b.end();
    let tan = (t.angle.clamp(1.0, 179.0).to_radians() / 2.0).tan();
    let al = nest(paths).iter().map(|g| Allow::Taper { polys: g.iter().map(|p| p.flatten(0.002)).collect(), top: op.top, z: op.depth, tan }).collect();
    Ok((b, al))
}

/// 이어진 절삭 점에서 곧은 것을 줄인다
fn simplify_ext(ext: &[Ext], tol: f64) -> Vec<Ext> {
    let mut out: Vec<Ext> = vec![];
    let mut i = 0;
    while i < ext.len() {
        let mut j = i;
        while j < ext.len() && ext[j][0] == 1.0 && ext[j][4] == ext[i][4] { j += 1 }
        if i == 0 || j < i + 2 { out.push(ext[i]); i += 1; continue }
        let mut p = vec![[ext[i - 1][1], ext[i - 1][2], ext[i - 1][3]]];
        p.extend(ext[i..j].iter().map(|m| [m[1], m[2], m[3]]));
        out.extend(simplify3(&p, tol).into_iter().skip(1).map(|q| [1.0, q[0], q[1], q[2], ext[i][4]]));
        i = j;
    }
    out
}

/// 선 위를 왔다 갔다 하며 비스듬히 내려감 (끝나면 a 에 있음)
pub fn ramp_line(b: &mut Bld, a: P2, e: P2, z0: f64, z: f64, tan: f64) {
    let l = dist(a, e);
    let need = (z0 - z) / tan;
    let n = ((need / (2.0 * l)).ceil().max(1.0) as usize).min(60);
    let reach = (need / (2.0 * n as f64) / l).min(1.0);
    let m = Seg::line(a, e).at(reach);
    let dz = (z0 - z) / (2 * n) as f64;
    let mut c = z0;
    for _ in 0..n {
        c -= dz;
        b.line([m[0], m[1], c], b.f);
        c -= dz;
        b.line([a[0], a[1], c], b.f);
    }
}

pub fn face(op: &Op, t: &Tool, paths: &[Path], stock: [f64; 4]) -> Result<(Bld, Vec<Allow>), String> {
    let mut b = Bld::new(op);
    let bb = if paths.is_empty() { stock } else { bbox_pts(&paths.iter().flat_map(|p| p.flatten(0.01)).collect::<Vec<_>>()) };
    let over = op.over.clamp(0.1, t.d * 0.9);
    let vert = (op.dir - 90.0).abs() < 45.0;
    let r = t.d / 2.0;
    let (u0, u1, v0, v1) = if vert { (bb[1], bb[3], bb[0], bb[2]) } else { (bb[0], bb[2], bb[1], bb[3]) };
    let (a, e) = (u0 - r - op.margin.max(1.0), u1 + r + op.margin.max(1.0));
    // 첫 줄은 공구 일부만 걸치고 마지막 줄은 끝을 넘긴다
    let first = v0 + over - r;
    let n = (((v1 + 0.1 * t.d - r) - first).max(0.0) / over).ceil() as usize;
    let up = op.top + op.retract;
    for z in levels(op.top, op.depth, op.step) {
        for i in 0..=n {
            let v = first + over * i as f64;
            let (p, q) = if i % 2 == 0 { (a, e) } else { (e, a) };
            let (p, q) = if vert { ([v, p], [v, q]) } else { ([p, v], [q, v]) };
            if i == 0 { b.over(p, up, z + 2.0_f64.min(op.retract)); b.line([p[0], p[1], z], b.fp) } else { b.line([p[0], p[1], z], b.f) }
            b.line([q[0], q[1], z], b.f);
        }
        let q = b.p;
        b.rapid([q[0], q[1], up]);
    }
    b.end();
    Ok((b, vec![Allow::All { z: op.depth }]))
}

pub fn drill(op: &Op, t: &Tool) -> Result<(Bld, Vec<Allow>), String> {
    let mut b = Bld::new(op);
    if op.points.is_empty() { return Err("구멍 자리를 골라 주십시오.".into()) }
    if op.cycle == "tap" && t.kind != "tap" { return Err("탭 가공은 탭 공구를 골라 주십시오.".into()) }
    if op.cycle != "tap" && !matches!(t.kind.as_str(), "drill" | "spot" | "chamfer") { b.note("드릴이 아닌 공구입니다. 바로 내려가도 되는 공구인지 확인해 주십시오.") }
    let r = t.d / 2.0;
    let tip = if t.kind == "drill" { t.prof().h(r) } else { 0.0 };
    let z = op.depth - if op.through { tip + 1.0 } else { 0.0 };
    if op.top - z > t.fl { b.note(format!("깊이 {:.1} 가 날 길이 {:.1} 보다 깊습니다.", op.top - z, t.fl)) }
    let mut al = Vec::new();
    for p in order(&op.points) {
        b.mv.push(Mv::Hole { p, r: op.top + op.retract.min(5.0), z });
        al.push(Allow::Near { path: vec![p, p], side: 0.0, r: r + 0.001, z });
    }
    Ok((b, al))
}

/// 가까운 구멍부터 돌고, 같은 자리는 한 번만
pub fn order(pts: &[P2]) -> Vec<P2> {
    let mut v = pts.to_vec();
    if v.is_empty() { return v }
    let k = (0..v.len()).min_by(|&i, &j| (v[i][0] + v[i][1]).total_cmp(&(v[j][0] + v[j][1]))).unwrap();
    let mut cur = v.swap_remove(k);
    let mut ord = vec![cur];
    while !v.is_empty() {
        let k = (0..v.len()).min_by(|&i, &j| dist(v[i], cur).total_cmp(&dist(v[j], cur))).unwrap();
        cur = v.swap_remove(k);
        if dist(cur, *ord.last().unwrap()) > 1e-4 { ord.push(cur) }
    }
    ord
}

/// 구배 벽: 깊어질수록 안으로(포켓) 또는 밖으로(보스) 벌어지는 벽
pub fn taper(op: &Op, t: &Tool, paths: &[Path]) -> Result<(Bld, Vec<Allow>), String> {
    let mut b = Bld::new(op);
    if paths.iter().any(|p| !p.closed) { return Err("구배 벽은 닫힌 선만 됩니다.".into()) }
    if op.depth >= op.top { return Err("깊이가 윗면보다 높습니다.".into()) }
    let c = match t.kind.as_str() { "flat" => 0.0, "ball" => t.d / 2.0, "bull" => t.r, _ => return Err("구배 벽은 엔드밀을 골라 주십시오.".into()) };
    let r = t.d / 2.0;
    let a = op.taper.clamp(0.0, 80.0).to_radians();
    let off = |z: f64| (op.top - z - c).max(-c) * a.tan() + c / a.cos() + (r - c);
    let inside_ = op.side != "out";
    let up = op.top + op.retract;
    let groups = if inside_ { nest(paths) } else { paths.iter().map(|p| vec![p.oriented(true)]).collect() };
    let mut al = Vec::new();
    for g in groups {
        let polys: Vec<Vec<P2>> = g.iter().map(|p| p.flatten(0.002)).collect();
        if inside_ { al.push(Allow::Taper { polys, top: op.top, z: op.depth, tan: a.tan() }) } else { al.push(Allow::Bevel { polys, inside: false, top: op.top, w: 0.0, tan: -a.tan(), z: op.depth }) }
        let ring = |z: f64, e: f64| if inside_ { shrink(&g, off(z) + e) } else { offset(&g[0], -(off(z) + e)).into_iter().filter(|p| p.area() > 0.0).collect() };
        let mut z0 = op.top;
        for z in levels(op.top, op.depth, op.step) {
            let reg = ring(z, op.leave);
            if reg.is_empty() { return Err("구배 때문에 바닥에서 공구가 들어갈 자리가 없습니다.".into()) }
            if inside_ { for room in nest(&reg) { clear_room(&mut b, op, &room, op.over.min(t.d * 0.5), z0, z)? } }
            else { walls(&mut b, op, &reg, z0, z, up) }
            z0 = z;
        }
        if op.peck > 1e-6 {
            let mut z0 = op.top;
            for z in levels(op.top, op.depth, op.peck) { walls(&mut b, op, &ring(z, 0.0), z0, z, up); z0 = z }
        }
    }
    b.end();
    Ok((b, al))
}

fn walls(b: &mut Bld, op: &Op, reg: &[Path], z0: f64, z: f64, up: f64) {
    for w in reg {
        let cw = op.side == "out";
        let w = if op.climb == cw { w.rev() } else { w.clone() };
        let w = w.start_at(w.mid_of_longest());
        let a = w.start();
        if reg.len() == 1 && !b.p[0].is_nan() && dist([b.p[0], b.p[1]], a) < 1.5 && b.p[2] < up { b.line([a[0], a[1], z], b.f) }
        else { b.over(a, up, (z0 + 1.0).min(up)); b.line([a[0], a[1], z], b.fp) }
        follow(b, &w, z, z, &[], 0.0);
    }
}
