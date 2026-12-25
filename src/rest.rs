//! 포켓 잔삭: 앞의 큰 공구가 들어가지 못해 살이 남은 모서리와 좁은 곳만 작은 공구로 돈다.
//! 남은 곳을 앞 공구의 지름에서 구하는 생각은 PureCutCNC(Apache-2.0)의 restRegions.ts 를 참고했고, 계산은 새로 썼다
use crate::geom::*;
use crate::model::*;
use crate::ops2d::*;
use crate::sim::spans;

struct Grid { x0: f64, y0: f64, c: f64, nx: usize, ny: usize, d2: Vec<f32>, bbs: Vec<[f64; 4]> }

/// 칸마다 가장 가까운 0 칸까지 거리의 제곱 (칸 단위)
fn edt(f: &mut [f32], nx: usize, ny: usize) {
    let n = nx.max(ny);
    let (mut v, mut z, mut g) = (vec![0usize; n], vec![0f32; n + 1], vec![0f32; n]);
    let mut one = |f: &mut [f32], off: usize, st: usize, n: usize| {
        for (i, g) in g.iter_mut().enumerate().take(n) { *g = f[off + i * st] }
        let mut k = 0;
        v[0] = 0; z[0] = f32::MIN; z[1] = f32::MAX;
        for q in 1..n {
            let at = |v: usize| ((g[q] + (q * q) as f32) - (g[v] + (v * v) as f32)) / (2 * (q - v)) as f32;
            let mut s = at(v[k]);
            while s <= z[k] && k > 0 { k -= 1; s = at(v[k]) }
            k += 1;
            v[k] = q; z[k] = s; z[k + 1] = f32::MAX;
        }
        let mut k = 0;
        for q in 0..n { while z[k + 1] < q as f32 { k += 1 } let d = q as f32 - v[k] as f32; f[off + q * st] = d * d + g[v[k]] }
    };
    for i in 0..nx { one(f, i, nx, ny) }
    for j in 0..ny { one(f, j * nx, 1, nx) }
}

impl Grid {
    fn new(g: &[Path], big: &[Path], rr: f64) -> Grid {
        const FAR: f32 = 1e9;
        let b = g[0].bbox();
        let c = (((b[2] - b[0]) * (b[3] - b[1])) / 9e5).sqrt().max(0.06);
        let (x0, y0) = (b[0] - 1.5 * c, b[1] - 1.5 * c);
        let (nx, ny) = (((b[2] - x0) / c) as usize + 3, ((b[3] - y0) / c) as usize + 3);
        let fl = |v: &[Path]| v.iter().map(|p| p.flatten(0.002)).collect::<Vec<_>>();
        let (pg, pb) = (fl(g), fl(big));
        let row = |polys: &[Vec<P2>], y: f64, f: &mut dyn FnMut(usize)| for w in spans(polys, y).chunks_exact(2) {
            for i in ((w[0] - x0) / c).ceil().max(0.0) as usize..=((w[1] - x0) / c).floor().max(0.0) as usize { if i < nx { f(i) } }
        };
        let mut near = vec![FAR; nx * ny];
        for j in 0..ny { row(&pb, y0 + j as f64 * c, &mut |i| near[j * nx + i] = 0.0) }
        if !big.is_empty() { edt(&mut near, nx, ny) }
        // 앞 공구가 못 닿은 칸
        let mut left = vec![FAR; nx * ny];
        for j in 0..ny {
            let y = y0 + j as f64 * c;
            row(&pg, y, &mut |i| {
                let k = j * nx + i;
                let d = near[k].sqrt() as f64 * c;
                if d < rr - c { return }
                let x = x0 + i as f64 * c;
                if d > rr + 2.0 * c || big.iter().map(|p| p.dist_to([x, y])).fold(f64::MAX, f64::min) > rr + 0.02 { left[k] = 0.0 }
            });
        }
        // 붙어 있는 칸끼리 한 덩이. 몇 칸 안 되는 덩이는 버린다
        let mut bbs = vec![];
        let mut seen = vec![false; nx * ny];
        for s in 0..nx * ny {
            if seen[s] || left[s] != 0.0 { continue }
            let (mut q, mut k) = (vec![s], 0);
            seen[s] = true;
            while k < q.len() {
                let (i, j) = (q[k] % nx, q[k] / nx);
                for jj in j.saturating_sub(1)..=(j + 1).min(ny - 1) { for ii in i.saturating_sub(1)..=(i + 1).min(nx - 1) {
                    let e = jj * nx + ii;
                    if !seen[e] && left[e] == 0.0 { seen[e] = true; q.push(e) }
                } }
                k += 1;
            }
            if q.len() < 4 { for e in q { left[e] = FAR } continue }
            bbs.push(bbox_pts(&q.iter().map(|e| [x0 + (e % nx) as f64 * c, y0 + (e / nx) as f64 * c]).collect::<Vec<_>>()));
        }
        if !bbs.is_empty() { edt(&mut left, nx, ny) }
        Grid { x0, y0, c, nx, ny, d2: left, bbs }
    }
    /// 남은 살까지 거리
    fn dist(&self, p: P2) -> f64 {
        let i = (((p[0] - self.x0) / self.c).round().max(0.0) as usize).min(self.nx - 1);
        let j = (((p[1] - self.y0) / self.c).round().max(0.0) as usize).min(self.ny - 1);
        self.d2[j * self.nx + i].sqrt() as f64 * self.c
    }
    fn lump(&self, p: P2) -> usize {
        let f = |b: &[f64; 4]| (b[0] - p[0]).max(p[0] - b[2]).max(0.0).hypot((b[1] - p[1]).max(p[1] - b[3]).max(0.0));
        (0..self.bbs.len()).min_by(|&a, &b| f(&self.bbs[a]).total_cmp(&f(&self.bbs[b]))).unwrap_or(0)
    }
}

/// 닫힌 길에서 s0 부터 l 만큼
fn part(p: &Path, s0: f64, l: f64) -> Path {
    let q = p.start_at(s0.rem_euclid(p.len()));
    let mut out = vec![];
    let mut left = l;
    for s in &q.segs {
        let n = s.len();
        if left <= 1e-6 { break }
        out.push(if n <= left + 1e-9 { *s } else { s.sub(0.0, left / n) });
        left -= n;
    }
    Path { segs: out, closed: false }
}

pub fn pocket(op: &Op, t: &Tool, paths: &[Path]) -> Result<(Bld, Vec<Allow>), String> {
    let mut b = Bld::new(op);
    if paths.iter().any(|p| !p.closed) { return Err("포켓은 닫힌 선만 됩니다. 끝이 떨어진 곳이 있는지 확인해 주십시오.".into()) }
    if op.depth >= op.top { return Err("깊이가 윗면보다 높습니다.".into()) }
    if t.kind != "flat" { return Err("포켓 잔삭은 평 엔드밀을 골라 주십시오.".into()) }
    if op.rest <= t.d + 1e-6 { return Err(format!("앞 공구(Ø{:.2})보다 가는 공구를 골라 주십시오.", op.rest)) }
    if op.top - op.depth > t.fl { b.note(format!("깊이 {:.1} 가 날 길이 {:.1} 보다 깊습니다.", op.top - op.depth, t.fl)) }
    b.note(format!("앞에서 Ø{:.2} 공구로 같은 깊이까지 비운 것으로 보고 남은 곳만 깎습니다.", op.rest));
    let (r, rr) = (t.d / 2.0, op.rest / 2.0);
    let base = r + op.leave;
    let over = op.over.clamp(0.05, t.d * 0.5);
    let up = op.top + op.retract;
    let tan = op.angle.clamp(0.2, 45.0).to_radians().tan();
    let mut al = vec![];
    let mut any = false;
    for g in nest(paths) {
        al.push(Allow::Area { polys: g.iter().map(|p| p.flatten(0.002)).collect(), inside: true, z: op.depth });
        let wall = shrink(&g, base);
        if wall.is_empty() { return Err(format!("공구 지름 {:.2} 이(가) 커서 포켓에 들어가지 않습니다.", t.d)) }
        for w in &wall { for s in &w.segs { for u in [0.0, 0.5] {
            let q = g.iter().map(|p| p.dist_to(s.at(u))).fold(f64::MAX, f64::min);
            if q < base - 0.01 { return Err(format!("경로가 벽에 {:.3} mm 까지 붙었습니다(기준 {:.3}). 선이 겹치거나 꼬였는지 확인해 주십시오.", q, base)) }
        } } }
        let m = Grid::new(&g, &shrink(&g, rr + op.leave), rr);
        if m.bbs.is_empty() { continue }
        any = true;
        let reach = r + 0.75 * m.c;
        let polys: Vec<Vec<P2>> = wall.iter().map(|p| p.flatten(0.003)).collect();
        // 안쪽 줄부터 벽까지, 남은 살에 닿는 부분만
        let mut rings = vec![wall.clone()];
        while rings.len() < 2000 {
            let n = shrink(rings.last().unwrap(), over);
            if n.is_empty() { let h = shrink(rings.last().unwrap(), over * 0.5); if !h.is_empty() { rings.push(h) } break }
            rings.push(n);
        }
        let mut lumps: Vec<Vec<(usize, Path)>> = vec![vec![]; m.bbs.len()];
        for (lv, ring) in rings.iter().rev().enumerate() {
            for p in ring {
                let p = if op.climb { p.clone() } else { p.rev() };
                let l = p.len();
                let n = ((l / (r / 4.0).min(0.25)).ceil() as usize).clamp(8, 200_000);
                let pts = Path { segs: p.segs.clone(), closed: true };
                let mut hot = vec![false; n];
                // 길을 고르게 나눈 점
                let (mut k, mut acc) = (0, 0.0);
                for s in &pts.segs {
                    let sl = s.len();
                    while k < n && l * k as f64 / n as f64 <= acc + sl { hot[k] = m.dist(s.at(((l * k as f64 / n as f64 - acc) / sl).clamp(0.0, 1.0))) <= reach; k += 1 }
                    acc += sl;
                }
                if hot.iter().all(|h| *h) { let a = p.start(); lumps[m.lump(a)].push((lv, p)); continue }
                let Some(s) = (0..n).find(|&i| !hot[i] && hot[(i + 1) % n]) else { continue };
                let mut i = 1;
                while i <= n {
                    if !hot[(s + i) % n] { i += 1; continue }
                    let a = i;
                    // 조금 떨어진 토막은 잇는다
                    let gap = (1.0 / (l / n as f64)).ceil() as usize;
                    let mut e = i;
                    while i <= n && i - e <= gap { if hot[(s + i) % n] { e = i } i += 1 }
                    let step = l / n as f64;
                    let (s0, len) = ((s + a) as f64 * step - step - 0.3, (e - a) as f64 * step + 2.0 * step + 0.6);
                    let q = part(&p, s0, len.min(l));
                    if q.segs.is_empty() { continue }
                    let mid = p.start_at(((s + (a + e) / 2) as f64 * step).rem_euclid(l)).start();
                    lumps[m.lump(mid)].push((lv, q));
                }
            }
        }
        let mut todo: Vec<usize> = (0..lumps.len()).filter(|&k| !lumps[k].is_empty()).collect();
        while !todo.is_empty() {
            let at = [b.p[0], b.p[1]];
            let k = (0..todo.len()).min_by(|&i, &j| { let f = |k: usize| { let q = lumps[todo[k]][0].1.start(); if at[0].is_nan() { q[0] + q[1] } else { dist(q, at) } }; f(i).total_cmp(&f(j)) }).unwrap();
            let lump = &lumps[todo.swap_remove(k)];
            let mut z0 = op.top;
            for z in levels(op.top, op.depth, op.step) {
                let mut left: Vec<&(usize, Path)> = lump.iter().collect();
                let mut first = true;
                while !left.is_empty() {
                    let lv = left.iter().map(|x| x.0).min().unwrap();
                    let at = [b.p[0], b.p[1]];
                    let k = (0..left.len()).filter(|&i| left[i].0 == lv).min_by(|&i, &j| { let f = |i: usize| if first { 0.0 } else { left[i].1.dist_to(at) }; f(i).total_cmp(&f(j)) }).unwrap();
                    let p = &left.swap_remove(k).1;
                    let p = if p.closed && !first { p.start_at(p.nearest_s(at)) } else { p.clone() };
                    let a = p.start();
                    // 이미 비운 자리로만 떼지 않고 건너간다
                    let l = if first { 0.0 } else { dist(at, a) };
                    let free = |i: usize| { let u = i as f64 / 40.0; m.dist([at[0] + (a[0] - at[0]) * u, at[1] + (a[1] - at[1]) * u]) > reach };
                    if !first && clear(&wall, &polys, at, a) && ((p.closed && l < over * 1.6) || (l < 20.0 * t.d && (0..=40).all(free))) { b.line([a[0], a[1], z], b.f) }
                    else {
                        b.over(a, up, (z0 + 1.0).min(up));
                        b.line([a[0], a[1], z0], b.fp);
                        if p.closed {
                            let drop = (p.len() * tan).max((z0 - z) / 40.0);
                            let mut q = z0;
                            for w in levels(z0, z, drop) { follow(&mut b, &p, q, w, &[], 0.0); q = w }
                        } else { b.line([a[0], a[1], z], b.fp) }
                    }
                    follow(&mut b, &p, z, z, &[], 0.0);
                    first = false;
                }
                let q = b.p;
                b.rapid([q[0], q[1], up]);
                z0 = z;
            }
        }
    }
    if !any { return Err(format!("Ø{:.2} 공구가 이미 다 깎아 남은 곳이 없습니다.", op.rest)) }
    b.end();
    Ok((b, al))
}
