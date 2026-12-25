//! T홈·더브테일: 공구 머리가 소재 속에 묻혀 지나간다. 소재 밖에서 내려가 옆으로 들어가고 옆으로 나온다.
//! 들어가고 나오는 조건은 Oficina CAM(MIT)의 slot-tools.js, form-lateral.js 를 참고해 다시 썼다
use crate::geom::*;
use crate::model::*;
use crate::ops2d::Allow;

/// 끝에서 소재 밖까지 곧게 늘인 점. 끝이 소재 가장자리에 닿지 않으면 None
fn exit(p: P2, t: P2, s: [f64; 4], r: f64) -> Option<P2> {
    let out = |q: P2, e: f64| q[0] < s[0] - e || q[0] > s[2] + e || q[1] < s[1] - e || q[1] > s[3] + e;
    if !out([p[0] + t[0] * 0.1, p[1] + t[1] * 0.1], 0.0) { return None }
    (1..4000).map(|i| [p[0] + t[0] * i as f64 * 0.5, p[1] + t[1] * i as f64 * 0.5]).find(|q| out(*q, r + 1.0))
}

pub fn slot(op: &Op, t: &Tool, paths: &[Path], stock: [f64; 4]) -> Result<(Bld, Vec<Allow>), String> {
    if !t.undercut() { return Err("T홈 커터나 더브테일 커터를 골라 주십시오.".into()) }
    if !(t.neck > 0.0 && t.neck < t.d) { return Err("공구표에 목 지름을 넣어 주십시오. 커터 지름보다 작아야 합니다.".into()) }
    let dep = op.top - op.depth;
    if dep <= 0.0 { return Err("깊이가 윗면보다 높습니다.".into()) }
    let r = t.d / 2.0;
    let mut b = Bld::new(op);
    let half = (op.bore.max(t.d) - t.d) / 2.0;
    let mut ofs = vec![0.0];
    if half > 1e-6 { let n = (half / (r * 0.5)).ceil() as usize; for k in 1..=n { let e = half * k as f64 / n as f64; ofs.extend([e, -e]) } }
    let mut al = vec![];
    let top_half;
    if t.kind == "tslot" {
        if dep < t.fl - 1e-6 { return Err(format!("T홈 커터 머리 높이 {:.1} 보다 깊어야 합니다.", t.fl)) }
        top_half = 0.0;
        b.note(format!("바닥 너비 {:.2} mm. 목(Ø{:.1})이 지나갈 곧은 홈을 너비 {:.1} mm 넘게 먼저 파야 합니다.", t.d + 2.0 * half, t.neck, t.neck + 2.0 * half));
    } else {
        if dep > t.fl + 1e-6 { return Err(format!("더브테일은 날 높이 {:.1} 보다 얕아야 합니다.", t.fl)) }
        top_half = r - dep / t.angle.clamp(20.0, 89.0).to_radians().tan();
        if top_half < t.neck / 2.0 { return Err("이 깊이에서는 윗목이 공구 목보다 좁습니다. 끝각과 목 지름을 확인해 주십시오.".into()) }
        b.note(format!("바닥 너비 {:.2} mm, 윗목 너비 {:.2} mm. 가운데를 엔드밀로 먼저 비우면 공구가 오래 갑니다.", t.d + 2.0 * half, 2.0 * (top_half + half)));
    }
    let up = op.top + op.retract;
    for p in paths {
        if p.closed { return Err("T홈·더브테일은 소재를 가로지르는 열린 선만 됩니다.".into()) }
        let n = p.segs.len() - 1;
        let bad = "선의 양 끝이 소재 가장자리에 닿아야 합니다. 커터는 소재 속으로 내려갈 수 없습니다.";
        let (ta, te) = (p.segs[0].tan(0.0), p.segs[n].tan(1.0));
        let a = exit(p.start(), [-ta[0], -ta[1]], stock, r).ok_or(bad)?;
        let e = exit(p.end(), te, stock, r).ok_or(bad)?;
        let mut q = p.clone();
        q.segs.insert(0, Seg::line(a, p.start()));
        q.segs.push(Seg::line(p.end(), e));
        for d in &ofs {
            let v = if *d == 0.0 { vec![q.clone()] } else { offset(&q, *d) };
            if v.len() != 1 { return Err("홈이 너무 꺾여 옆으로 넓힐 수 없습니다.".into()) }
            let v = &v[0];
            let s = v.start();
            b.over(s, up, up);
            b.line([s[0], s[1], op.depth], op.fp.max(op.f));
            for g in &v.segs { b.seg(g, op.depth, op.f) }
            let z = b.p;
            b.rapid([z[0], z[1], up]);
        }
        if top_half > 0.0 { al.push(Allow::Near { path: q.flatten(0.002), side: 0.0, r: top_half + half + 0.001, z: op.depth }) }
    }
    b.end();
    Ok((b, al))
}
