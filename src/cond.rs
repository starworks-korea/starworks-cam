//! 절삭 조건 시작값 (추정). 머시닝센터는 스타웍스 S45C 실적 표에서 되짚은 값, 조각기는 조각기 CAM 1.6 의 식을 옮긴 것
use crate::model::*;
use serde::Serialize;
use std::f64::consts::PI;

#[derive(Serialize, Default, Debug)]
pub struct Cond { pub s: f64, pub f: f64, pub fp: f64, pub step: f64, pub over: f64, pub peck: f64, pub load: f64, pub note: String }

struct Mat { vc: f64, fz: f64, ap: f64, ae: f64, kc: f64, vd: f64, fd: f64, vt: f64, vface: f64, wood: bool }
fn mat(k: &str) -> Mat {
    let m = |vc, fz, ap, ae, kc, vd, fd, vt, vface| Mat { vc, fz, ap, ae, kc, vd, fd, vt, vface, wood: false };
    match k {
        "s45c" | "ss400" => m(110.0, 0.0065, 0.19, 0.375, 2800.0, 25.0, 0.018, 8.0, 200.0),
        "sts304" => m(60.0, 0.005, 0.15, 0.3, 3000.0, 12.0, 0.015, 5.0, 120.0),
        "al6061" => m(250.0, 0.008, 0.4, 0.4, 800.0, 60.0, 0.025, 12.0, 500.0),
        "gfrp" | "fr4" | "cfrp" => m(150.0, 0.004, 0.3, 0.4, if k == "cfrp" { 400.0 } else { 350.0 }, 40.0, 0.01, 6.0, 200.0),
        "acryl" | "pc" => m(200.0, 0.01, 0.5, 0.45, 155.0, 40.0, 0.02, 10.0, 300.0),
        "pp" => m(250.0, 0.012, 0.6, 0.45, 90.0, 50.0, 0.025, 12.0, 300.0),
        _ => Mat { wood: true, ..m(400.0, 0.012, 0.8, 0.45, 60.0, 60.0, 0.03, 12.0, 400.0) },
    }
}

pub fn suggest(p: &Project, t: &Tool, op: &Op) -> Cond {
    let m = mat(&p.material);
    let d = t.d.max(0.1);
    let r5 = |v: f64| if v > 100.0 { (v / 10.0).floor() * 10.0 } else { v.floor().max(5.0) };
    let rpm = |v: f64| (1000.0 * v / (PI * d)).min(p.machine.rpm_max);
    let r50 = |v: f64| if v >= 100.0 { (v / 50.0).floor() * 50.0 } else { v.floor() };
    let fin = matches!(op.kind.as_str(), "finish" | "waterline");
    if let Some(&[vc, fz, ap, ae]) = t.cut.get(&p.material).filter(|v| v[0] > 0.0 && v[1] > 0.0) {
        let s = r5(rpm(vc));
        let f = (s * t.z.max(1) as f64 * fz).round().max(1.0);
        let mut c = Cond { s, f, fp: r5(f * 0.3), step: ap, over: ae, note: "공구표에 저장한 조건입니다.".into(), ..Default::default() };
        c.load = c.step * c.over * c.f * m.kc / 6.0e7;
        return c;
    }
    let mut c = Cond { note: "추정 시작값입니다. 소리와 칩을 보고 조정해 주십시오.".into(), ..Default::default() };
    if p.machine.post == "richauto" && !matches!(t.kind.as_str(), "drill" | "spot" | "tap" | "thread" | "tslot" | "dove") {
        // 굽힘 한도의 절반을 목표로 하는 회전당 이송·절입 (조각기 CAM 1.6)
        let (rp, kc, fz, apd): (f64, f64, [f64; 2], f64) = match p.material.as_str() {
            "cfrp" => (18000.0, 400.0, [0.007, 0.017], 0.5),
            "gfrp" | "fr4" => (18000.0, 350.0, [0.007, 0.017], 0.5),
            "acryl" => (12000.0, 150.0, [0.015, 0.04], 0.7),
            "pc" => (12000.0, 160.0, [0.015, 0.04], 0.7),
            "pp" => (12000.0, 90.0, [0.02, 0.05], 0.8),
            "mdf" | "wood" => (18000.0, 50.0, [0.02, 0.05], 1.0),
            "al6061" => (9000.0, 800.0, [0.004, 0.012], 0.15),
            _ => { c.note = "이 소재는 조각기로 깎기 어렵습니다. 머시닝센터를 써 주십시오.".into(); (6000.0, 2800.0, [0.002, 0.005], 0.05) }
        };
        let n = rp.min(p.machine.rpm_max);
        let z = t.z.clamp(1, 2) as f64;
        let w = [z * fz[0] * d, z * fz[1] * d];
        let mut ap = (apd * d * 10.0).round().max(2.0) / 10.0;
        let fa = |ap: f64| 600.0 * PI * (0.7 * d).powi(3) / (32.0 * (t.fl.max(d) + 2.0 - ap / 2.0).max(d));
        let mut fr = (0.5 * fa(ap) / 1.3 * PI / (kc * ap)).min(w[1]);
        if fr < w[0] { fr = w[0]; ap = ap.min(((0.5 * fa(ap) / 1.3 * PI / (kc * fr)) * 10.0).floor().max(2.0) / 10.0) }
        c.s = n;
        c.f = r50((fr * n).min(5000.0)).max(50.0);
        c.fp = r50(c.f * 0.3).max(50.0);
        c.step = ap;
        c.over = if fin { (d * 0.06).max(0.1) } else { d * 0.4 };
        if op.kind == "dyn" { c.over = (d * 0.12 * 100.0).round() / 100.0 }
        c.load = 1.3 * kc * ap * fr / PI / fa(ap);
        return c;
    }
    match t.kind.as_str() {
        "drill" => { c.s = r5(rpm(m.vd)); c.f = (c.s * m.fd * d).max(10.0).floor(); c.peck = (d * if op.top - op.depth > 3.0 * d { 0.5 } else { 1.0 } * 10.0).round() / 10.0 }
        "spot" => { c.s = r5(rpm(m.vd * 1.2)); c.f = (c.s * 0.08).floor(); c.peck = 1.0 }
        "tap" => { c.s = (rpm(m.vt) / 10.0).floor() * 10.0; c.f = c.s * t.pitch; c.peck = 1.0 }
        "thread" | "tslot" | "dove" => { c.s = r5(rpm(m.vc * 0.6)); c.f = r5(c.s * t.z.max(1) as f64 * 0.02); c.step = 1.0; c.over = 1.0 }
        "face" => { c.s = r5(rpm(m.vface)); c.f = r5(c.s * t.z.max(1) as f64 * 0.15); c.step = if m.kc > 2000.0 { 2.5 } else { 3.0 }; c.over = d * 0.7 }
        "chamfer" => { c.s = r5(rpm(m.vc)); c.f = r5(c.s * t.z.max(1) as f64 * 0.03); c.step = 1.0; c.over = d * 0.4 }
        _ => {
            c.s = r5(rpm(m.vc * if fin { 1.4 } else { 1.0 }));
            c.f = r5((c.s * t.z.max(1) as f64 * (m.fz * d).clamp(0.004, 0.12)).min(6000.0));
            c.step = if fin { 0.3 } else { ((m.ap * d) * 10.0).round().max(1.0) / 10.0 };
            c.over = if fin { ((d * 0.045) * 100.0).round() / 100.0 } else { (m.ae * d * 10.0).round() / 10.0 };
        }
    }
    if op.kind == "dyn" {
        // 얇게 물고 깊게 깎는다
        c.over = (d * 0.12 * 100.0).round() / 100.0;
        c.step = ((d * 1.5).min(t.fl) * 10.0).floor() / 10.0;
        // 옆으로 얇게 물면 칩이 얇아진다. 칩 두께가 같도록 이송을 올린다 (칩 얇아짐 보정)
        let x = (c.over / d).clamp(0.02, 0.5);
        c.f = r5((c.f / (2.0 * (x * (1.0 - x)).sqrt())).min(6000.0));
    }
    c.fp = r5(c.f * 0.3);
    // 동력 kW
    c.load = c.step * c.over * c.f * m.kc / 6.0e7;
    // 시작값이 주축 한도의 90 % 를 넘으면 한 번에 깊이를 줄인다
    let cap = 0.9 * limit(p, c.s);
    if c.load > cap && c.step > 0.1 { let s = (c.step * cap / c.load * 10.0).floor().max(1.0) / 10.0; c.load *= s / c.step; c.step = s }
    let _ = m.wood;
    c
}

/// 지금 넣은 값의 부하: 조각기는 공구 굽힘 한도 대비(1.0 = 한도), 머시닝센터는 동력 kW. 볼 필요가 없는 작업은 None
pub fn load(p: &Project, t: &Tool, op: &Op) -> Option<f64> {
    if matches!(t.kind.as_str(), "drill" | "spot" | "tap" | "thread" | "tslot" | "dove") || matches!(op.kind.as_str(), "chamfer" | "drill" | "finish" | "waterline") { return None }
    let (d, kc) = (t.d.max(0.1), mat(&p.material).kc);
    let ap = op.step.min((op.top - op.depth).abs()).max(0.0);
    if p.machine.post == "richauto" {
        let kc = match p.material.as_str() { "acryl" => 150.0, "pc" => 160.0, "mdf" | "wood" => 50.0, _ => kc };
        let fr = op.f / op.s.min(p.machine.rpm_max).max(1.0);
        let fa = 600.0 * PI * (0.7 * d).powi(3) / (32.0 * (t.fl.max(d) + 2.0 - ap / 2.0).max(d));
        return Some(1.3 * kc * ap * fr / PI / fa);
    }
    // 폭을 정하지 않는 윤곽·새기기는 홈을 파는 것으로 본다
    let ae = if matches!(op.kind.as_str(), "pocket" | "dyn" | "rough" | "face") { op.over.min(d) } else { d };
    Some(ap * ae * op.f * kc / 6.0e7)
}

/// 이 회전수에서 쓸 수 있는 동력 kW
fn limit(p: &Project, s: f64) -> f64 { 0.8 * p.machine.power * (s.min(p.machine.rpm_max) / p.machine.rpm_base.max(1.0)).min(1.0) }

/// 넘으면 저장 전에 막는 기준: 공구 굽힘 한도 100 %, 연속 정격 출력의 80 %(낮은 회전수에서는 토크 한도)
pub fn over(p: &Project, t: &Tool, op: &Op) -> Option<String> {
    let v = load(p, t, op)?;
    if p.machine.post == "richauto" { (v > 1.0).then(|| format!("공구 부하가 한도의 {:.0} % 입니다. 공구가 부러질 수 있으니 이송이나 한 번에 깊이를 줄여 주십시오.", v * 100.0)) }
    else { let c = limit(p, op.s); (v > c).then(|| format!("예상 동력 {v:.1} kW 가 회전수 {:.0} 에서의 기준 {c:.1} kW 를 넘습니다. 이송이나 한 번에 깊이를 줄여 주십시오.", op.s)) }
}
