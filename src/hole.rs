//! 구멍을 나선으로 넓히기, 암나사 밀링
//!
//! 고리마다 반원으로 붙고 떨어지는 방식과 날끝 이송 보정은 oficina-cam 의
//! src/cam/2d/hole-milling.js (MIT, Copyright (c) 2026 Alex Campos)를 참고해 Rust 로 다시 썼다.
use crate::geom::*;
use crate::model::*;
use crate::ops2d::Allow;
use std::f64::consts::{PI, TAU};

/// 중심 c, 반지름 r 원을 a0 에서 sweep 만큼 돌며 z1 까지 간다
fn helix(b: &mut Bld, c: P2, r: f64, a0: f64, sweep: f64, z1: f64, f: f64) {
    let z0 = b.p[2];
    let n = (sweep.abs() / (PI / 2.0) - 1e-9).ceil().max(1.0) as usize;
    for i in 1..=n {
        let t = i as f64 / n as f64;
        let a = a0 + sweep * t;
        let q = [c[0] + r * a.cos(), c[1] + r * a.sin(), z0 + (z1 - z0) * t];
        b.mv.push(Mv::Arc(q, c, sweep > 0.0, f));
        b.p = q;
    }
}
/// 구멍 중심에서 반지름 r, 각 a 자리로 반원을 그리며 붙음
fn enter(b: &mut Bld, c: P2, r: f64, a: f64, dir: f64, z: f64, f: f64) {
    helix(b, [c[0] + r / 2.0 * a.cos(), c[1] + r / 2.0 * a.sin()], r / 2.0, a + PI, dir * PI, z, f)
}
/// 그 반대로 중심으로 돌아옴
fn leave(b: &mut Bld, c: P2, r: f64, a: f64, dir: f64, z: f64, f: f64) {
    helix(b, [c[0] + r / 2.0 * a.cos(), c[1] + r / 2.0 * a.sin()], r / 2.0, a, dir * PI, z, f);
    b.p = [c[0], c[1], z];
}
/// 이송은 날 끝 기준이다. 안쪽 원에서는 공구 중심이 그만큼 천천히 가야 한다
fn slow(f: f64, path: f64, tool: f64) -> f64 { (f * path / (path + tool)).max(1.0) }

fn circle(c: P2, r: f64) -> Vec<P2> { (0..=360).map(|i| { let a = TAU * i as f64 / 360.0; [c[0] + r * a.cos(), c[1] + r * a.sin()] }).collect() }

fn start(op: &Op, t: &Tool, z: f64) -> Result<Bld, String> {
    if op.points.is_empty() { return Err("구멍 자리를 골라 주십시오.".into()) }
    if !(op.bore > 0.0) { return Err("지름을 넣어 주십시오.".into()) }
    if op.top - z < 0.01 { return Err("바닥이 윗면보다 낮아야 합니다.".into()) }
    let mut b = Bld::new(op);
    if op.top - z > t.fl { b.note(format!("깊이 {:.1} 가 날 길이 {:.1} 보다 깊습니다.", op.top - z, t.fl)) }
    Ok(b)
}

/// 평 엔드밀로 구멍을 나선으로 내려가며 넓힘
pub fn bore(op: &Op, t: &Tool) -> Result<(Bld, Vec<Allow>), String> {
    if !matches!(t.kind.as_str(), "flat" | "bull") { return Err("구멍 넓히기는 평·코너R 엔드밀을 골라 주십시오.".into()) }
    let z = op.depth - if op.through { 0.5 } else { 0.0 };
    let mut b = start(op, t, z)?;
    let r = t.d / 2.0;
    let big = op.bore / 2.0 - op.leave;
    let wall = big - r;
    if wall < 0.05 { return Err(format!("공구 Ø{} 이(가) 구멍 Ø{} 에 비해 큽니다. 더 가는 공구를 골라 주십시오.", t.d, op.bore)) }
    if !(op.over > 0.0 && op.step > 0.0) { return Err("옆 간격과 한 번에 깊이를 넣어 주십시오.".into()) }
    // 첫 고리는 가운데에 심이 남지 않게 공구 평면 반지름 안에서 돈다
    let flat = if t.kind == "bull" { r - t.r.min(r) } else { r };
    let fin = if op.finish > 0.0 && wall - op.finish > 0.05 { op.finish } else { 0.0 };
    let end = wall - fin;
    let core = end.min(0.8 * flat);
    if core < 0.02 { return Err("공구 바닥의 평평한 부분이 너무 작아 가운데에 심이 남습니다. 평 엔드밀을 골라 주십시오.".into()) }
    let n = ((end - core) / op.over.min(1.8 * flat) - 1e-9).ceil().max(0.0) as usize;
    let mut rings: Vec<f64> = (0..=n).map(|i| if n == 0 { end } else { core + (end - core) * i as f64 / n as f64 }).collect();
    if fin > 0.0 { rings.push(wall) }
    let dir = if op.climb { 1.0 } else { -1.0 };
    let up = op.top + op.retract;
    let z0 = op.top + 0.2;
    let mut al = vec![];
    for p in crate::ops2d::order(&op.points) {
        b.over(p, up, up);
        for (i, &q) in rings.iter().enumerate() {
            let f = slow(op.f, q, r);
            if i > 0 { b.rapid([p[0], p[1], z0]) } else { b.line([p[0], p[1], z0], op.fp) }
            enter(&mut b, p, q, 0.0, dir, z0, f);
            let lead = if i == 0 { op.step.min(TAU * q * op.angle.clamp(0.5, 45.0).to_radians().tan()) } else { op.step };
            let turns = ((z0 - z) / lead - 1e-9).ceil().max(1.0);
            helix(&mut b, p, q, 0.0, dir * TAU * turns, z, f);
            // 바닥에서 한 바퀴 더 돌아 나선 자국을 없앤다
            helix(&mut b, p, q, 0.0, dir * TAU, z, f);
            leave(&mut b, p, q, 0.0, dir, z, f);
        }
        b.rapid([p[0], p[1], up]);
        al.push(Allow::Area { polys: vec![circle(p, big)], inside: true, z });
    }
    b.end();
    Ok((b, al))
}

/// 날 한 줄짜리 나사 밀로 암나사를 깎음. 밑구멍은 먼저 뚫려 있어야 한다
pub fn thread(op: &Op, t: &Tool) -> Result<(Bld, Vec<Allow>), String> {
    if t.kind != "thread" { return Err("나사 밀링은 나사 밀 공구를 골라 주십시오.".into()) }
    let pt = op.pitch;
    if !(pt > 0.05) { return Err("나사 피치를 넣어 주십시오.".into()) }
    let z = op.depth - if op.through { pt } else { 0.0 };
    let mut b = start(op, t, z)?;
    let r = t.d / 2.0;
    let big = op.bore / 2.0;
    let pilot = big - 0.54127 * pt; // 60도 미터나사 안지름
    let free = pilot - r;
    if free < 0.1 { return Err(format!("공구 Ø{} 이(가) 밑구멍 Ø{:.2} 에 들어가지 않습니다.", t.d, pilot * 2.0)) }
    let top = op.top + pt / 2.0;
    if op.top - z < pt { return Err("나사 깊이가 한 피치보다 얕습니다.".into()) }
    b.note(format!("밑구멍 Ø{:.2} 이(가) 먼저 뚫려 있어야 합니다. 날이 한 줄인 나사 밀 기준입니다.", pilot * 2.0));
    let dir = if op.climb { 1.0 } else { -1.0 };
    // 오른나사는 반시계로 돌 때 위로 간다
    let rise = if (op.side != "left") == op.climb { 1.0 } else { -1.0 };
    let (a, e) = if rise > 0.0 { (z, top) } else { (top, z) };
    let up = op.top + op.retract.max(pt);
    let n = op.passes.clamp(1, 20);
    let mut al = vec![];
    for p in crate::ops2d::order(&op.points) {
        b.over(p, up, up);
        for i in 1..=n {
            // 깎는 넓이가 비슷하도록 갈수록 얕게
            let q = free + (big - pilot) * (i as f64 / n as f64).sqrt();
            let f = slow(op.f, q, r);
            // 붙고 떨어지는 반원은 구멍에서 보면 1/4 바퀴라 피치의 1/4 씩 함께 움직인다
            let (s, g) = (a + rise * pt / 4.0, e - rise * pt / 4.0);
            b.rapid([p[0], p[1], a]);
            enter(&mut b, p, q, 0.0, dir, s, f);
            let sw = dir * TAU * (g - s).abs() / pt;
            helix(&mut b, p, q, 0.0, sw, g, f);
            leave(&mut b, p, q, sw, dir, e, f);
        }
        b.rapid([p[0], p[1], up]);
        al.push(Allow::Near { path: vec![p, p], side: 0.0, r: big + 0.001, z });
    }
    b.end();
    Ok((b, al))
}
