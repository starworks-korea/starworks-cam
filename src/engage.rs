//! 절삭 분석: NC 를 다시 읽은 이동을 높이 지도로 깎아 보며, NC 줄마다 실제로 깎인 양을 잰다.
//! 잰 것(깎인 부피·깊이) → 축 절입 ap·옆 절입 ae·물림각 → 평균 칩 두께 hm → 절삭 저항(Kienzle) → 힘·동력·토크.
//! 힘·동력은 소재 상수로 어림한 값이다(공구 날 각도·마모·떨림은 넣지 않음). 경로 계산과 자료를 나눠 쓰지 않는다.
use crate::model::*;
use crate::sim::{Map, Parsed, Step};
use serde::Serialize;
use std::f64::consts::PI;

/// 소재 절삭 저항 상수 kc1.1(N/mm², 칩 두께 1 mm 때)·mc. 일반 공구사 표의 대푯값(어림)
pub fn kienzle(mat: &str) -> (f64, f64, &'static str) {
    match mat {
        "s45c" => (1600.0, 0.25, "탄소강 C0.45 대푯값"),
        "ss400" => (1500.0, 0.25, "일반 구조용강 대푯값"),
        "sts304" => (2000.0, 0.21, "오스테나이트 스테인리스 대푯값"),
        "al6061" => (700.0, 0.25, "알루미늄 합금 대푯값"),
        "cfrp" => (400.0, 0.0, "복합재: 칩 두께와 무관한 고정값(어림)"),
        "gfrp" | "fr4" => (350.0, 0.0, "복합재: 고정값(어림)"),
        "acryl" => (155.0, 0.0, "수지: 고정값(어림)"),
        "pc" => (160.0, 0.0, "수지: 고정값(어림)"),
        "pp" => (90.0, 0.0, "수지: 고정값(어림)"),
        _ => (60.0, 0.0, "목재·MDF: 고정값(어림)"),
    }
}

#[derive(Serialize, Clone, Debug, Default)]
pub struct Row {
    /// NC 줄, 작업, 공구
    pub line: u32, pub op: u32, pub tool: u32,
    /// cut 옆으로 깎음, plunge 수직 진입, ramp 경사 진입, helix 나선 진입, skim 칸보다 얇게 스침, air 공중 이송
    pub kind: &'static str,
    /// 진입(entry)·이탈(exit)·가운데("")
    pub at: &'static str,
    pub x: f64, pub y: f64, pub z: f64,
    /// 이 줄이 움직인 길이(mm)·걸린 시간(초)
    pub len: f64, pub dt: f64,
    /// 깎인 부피(mm³)
    pub vol: f64,
    /// 축 절입(가장 깊게 깎인 두께)·옆 절입(깎인 단면 넓이 / 평균 깊이)
    pub ap: f64, pub ae: f64,
    /// 물림각(°)·날당 이송·평균 칩 두께·최대 칩 두께(mm)
    pub phi: f64, pub fz: f64, pub hm: f64, pub hex: f64,
    /// 절삭 저항(N/mm²)·평균 주분력(N)·동력(kW)·토크(N·m)·제거율(cm³/min)
    pub kc: f64, pub force: f64, pub power: f64, pub torque: f64, pub mrr: f64,
    pub f: f64, pub s: f64,
    /// 이 줄의 Z 변화·평면 길이, 원호 줄인지, 다음 움직임이 제자리에서 위로 빠지는지
    pub dz: f64, pub lxy: f64, pub arc: bool, pub next_up: bool,
    /// 이 줄 바로 앞·뒤 움직임이 급속(G0)인지
    #[serde(skip)] pub from_rapid: bool, #[serde(skip)] pub to_rapid: bool,
    /// 칸보다 짧은 줄(ae 를 앞 줄에서 이어 씀)
    pub short: bool,
}

#[derive(Serialize, Clone, Debug, Default)]
pub struct OpSum {
    pub op: u32, pub tool: u32, pub name: String, pub kind: String,
    /// 작업에 적은 값: 스텝다운(한 번 깊이)·스텝오버(옆 간격)
    pub plan_step: f64, pub plan_over: f64,
    /// 실제 잰 최대값
    pub ap_max: f64, pub ap_max_line: u32, pub ae_max: f64, pub ae_max_line: u32,
    pub force_max: f64, pub force_max_line: u32, pub power_max: f64, pub power_max_line: u32,
    pub mrr_max: f64, pub hm_min: f64, pub hm_max: f64,
    pub vol: f64, pub cut_time: f64, pub air_time: f64,
    /// 진입 횟수: 수직·경사·나선·옆 원호(리드 인 원호)·옆 직선
    pub entry_plunge: u32, pub entry_ramp: u32, pub entry_helix: u32, pub entry_arc: u32, pub entry_line: u32,
    /// 가장 깊은 수직 진입(mm)과 그 줄, 가장 가파른 경사 진입(°)
    pub plunge_max: f64, pub plunge_max_line: u32, pub ramp_max_deg: f64,
    /// 이탈 횟수: 깎던 깊이에서 바로 위로 / 옆으로 빠짐
    pub exit_up: u32, pub exit_side: u32,
    /// 스텝다운보다 두껍게 물린 줄 수(3D 면에 남은 살 때문)
    pub over_step_lines: u32, pub over_step_max: f64, pub over_step_line: u32,
    /// 지름만큼 물린 홈에서 축 절입이 지름보다 깊은 첫 줄 [ae, ap]
    pub slot_deep_line: u32, pub slot_deep: [f64; 2],
}

#[derive(Serialize, Clone, Debug, Default)]
pub struct Analysis {
    pub cell: f64,
    pub material: String, pub kc11: f64, pub mc: f64, pub kc_note: String,
    pub machine_kw: f64,
    pub ops: Vec<OpSum>,
    pub warn: Vec<String>,
    pub rows: Vec<Row>,
    pub note: String,
}

fn xy_len(s: &Step) -> f64 { (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1]) }

/// 줄 하나(원호는 여러 조각)의 깎인 양을 모은 것
#[derive(Default)]
struct Acc { vol: f64, n: usize, dsum: f64, dmax: f64, len: f64, lxy: f64, dz: f64, dt: f64, arc: bool }

pub fn analyze(ps: &Parsed, p: &Project, tools: &[Tool], cells: usize, min_c: f64) -> Analysis {
    let (k11, mc, note) = kienzle(&p.material);
    let mut m = Map::new(p.stock, cells, min_c);
    let mut an = Analysis { cell: m.c, material: p.material.clone(), kc11: k11, mc, kc_note: note.into(), machine_kw: p.machine.power, ..Default::default() };
    let st = &ps.st;
    let mut rows: Vec<Row> = vec![];
    let mut k = 0;
    let mut prev_t = 0.0;
    let mut last_ae: Option<f64> = None;
    while k < st.len() {
        // 같은 NC 줄의 조각을 한 줄로
        let line = st[k].line;
        let mut a = Acc::default();
        let first = k;
        while k < st.len() && st[k].line == line {
            let s = &st[k];
            let dt = s.t - prev_t;
            prev_t = s.t;
            a.dt += dt;
            // 길이·방향은 깎는 이송(G1·G2·G3)만. 고정 사이클 줄은 급속 자리 잡기와 이송이 한 줄에 섞인다
            if !s.rapid {
                a.len += ((s.b[0] - s.a[0]).powi(2) + (s.b[1] - s.a[1]).powi(2) + (s.b[2] - s.a[2]).powi(2)).sqrt();
                a.lxy += xy_len(s);
                a.dz += s.b[2] - s.a[2];
                a.arc |= s.arc;
            }
            if let Some(t) = tools.iter().find(|t| t.no == s.tool) {
                if !t.undercut() && !s.rapid {
                    let r = m.cut(s, t.prof());
                    a.vol += r.vol; a.n += r.n; a.dsum += r.dsum; a.dmax = a.dmax.max(r.dmax);
                } else if !t.undercut() { m.cut(s, t.prof()); }
            }
            k += 1;
        }
        let Some(s) = st[first..k].iter().find(|s| !s.rapid) else { continue };
        let last = &st[k - 1];
        let t = tools.iter().find(|t| t.no == s.tool);
        let d = t.map(|t| t.d).unwrap_or(1.0).max(0.01);
        let z = t.map(|t| t.z.max(1)).unwrap_or(2) as f64;
        let mut row = Row { line, op: s.op, tool: s.tool, x: last.b[0], y: last.b[1], z: last.b[2], len: a.len, dt: a.dt, vol: a.vol, f: s.f, s: s.s, dz: a.dz, lxy: a.lxy, arc: a.arc, ..Default::default() };
        let i0 = first + st[first..k].iter().position(|s| !s.rapid).unwrap_or(0);
        let i1 = first + st[first..k].iter().rposition(|s| !s.rapid).unwrap_or(k - 1 - first);
        row.next_up = st.get(i1 + 1).map(|n| xy_len(n) < 0.05 && n.b[2] > n.a[2]).unwrap_or(true);
        row.from_rapid = i0 == 0 || st[i0 - 1].rapid;
        row.to_rapid = st.get(i1 + 1).map(|n| n.rapid).unwrap_or(true);
        let cutting = a.vol > 1e-3 && a.dmax > 0.005;
        row.kind = if !cutting { "air" }
            else if a.dz < -0.01 && a.lxy < (0.1 * a.dz.abs()).max(0.05) { "plunge" }
            else if a.dz < -0.01 { if a.arc { "helix" } else { "ramp" } }
            else { "cut" };
        if cutting {
            let mean = a.dsum / a.n.max(1) as f64;
            row.ap = a.dmax;
            // 칸 두 개보다 짧게 움직인 줄은 넓이를 재기 어려워 앞 줄의 ae 를 이어 쓴다(통계·경고에서는 뺌)
            row.short = row.kind != "plunge" && a.lxy < 2.0 * m.c;
            row.ae = if row.kind == "plunge" { d } else if row.short { last_ae.unwrap_or(d) } else { (a.vol / a.lxy.max(1e-6) / mean.max(1e-6)).min(d) };
            last_ae = Some(row.ae);
            // 칸 반쪽보다 얇게 스친 줄은 사실상 공중(정삭 뒤 다시 지나감 등). 값은 남기되 모음·경고에서 뺌
            if !row.short && row.kind == "cut" && row.ae < 0.5 * m.c { row.kind = "skim" }
            row.phi = if row.ae >= d * 0.999 { PI } else { (1.0 - 2.0 * row.ae / d).clamp(-1.0, 1.0).acos() };
            row.fz = if s.s > 0.0 { s.f / (s.s * z) } else { 0.0 };
            row.hm = if row.kind == "plunge" { row.fz } else { row.fz * (1.0 - row.phi.cos()) / row.phi.max(1e-6) };
            row.hex = if row.phi < PI / 2.0 { row.fz * row.phi.sin() } else { row.fz };
            row.kc = if mc > 0.0 { k11 * row.hm.max(0.003).powf(-mc) } else { k11 };
            row.mrr = if a.dt > 0.0 { a.vol / a.dt * 60.0 / 1000.0 } else { 0.0 };
            // 동력 = 제거율 × 절삭 저항. 주분력 = 동력 / 절삭 속도
            row.power = row.mrr * 1000.0 / 60.0 * row.kc / 1.0e6;
            let vc = PI * d * s.s / 60000.0;
            row.force = if vc > 0.0 { row.power * 1000.0 / vc } else { 0.0 };
            row.torque = row.force * d / 2000.0;
        }
        rows.push(row);
    }
    // 진입·이탈 표시: 깎지 않던 줄 다음 첫 깎는 줄, 깎던 줄 다음 깎지 않는 줄
    let mut i = 0;
    while i < rows.len() {
        if !matches!(rows[i].kind, "air" | "skim") {
            let start = i == 0 || rows[i].from_rapid || matches!(rows[i - 1].kind, "air" | "skim") || rows[i - 1].op != rows[i].op;
            if start { rows[i].at = "entry" }
            let end = i + 1 == rows.len() || rows[i].to_rapid || matches!(rows[i + 1].kind, "air" | "skim") || rows[i + 1].op != rows[i].op;
            if end && rows[i].at.is_empty() { rows[i].at = "exit" }
        }
        i += 1;
    }
    // 작업별 모음
    let fin_kind = |k: &str| matches!(k, "finish" | "waterline");
    let mut prev_leave = 0.0f64;
    for o in p.ops.iter().filter(|o| o.on) {
        let t = p.tool(o.tool).ok();
        // 정삭은 스텝다운 대신 앞 공정이 남긴 살(leave)과 견준다
        let fin = fin_kind(&o.kind);
        let limit = if fin { (prev_leave * 2.0).max(prev_leave + 0.3) } else { o.step * 1.2 + 0.05 };
        if !fin { prev_leave = prev_leave.max(o.leave) }
        let mut sm = OpSum { op: o.id, tool: o.tool, name: o.name.clone(), kind: o.kind.clone(), plan_step: o.step, plan_over: o.over, hm_min: f64::MAX, ..Default::default() };
        let d = t.map(|t| t.d).unwrap_or(1.0);
        let endmill = t.map(|t| matches!(t.kind.as_str(), "flat" | "bull" | "ball")).unwrap_or(false);
        for (j, r) in rows.iter().enumerate().filter(|(_, r)| r.op == o.id) {
            if r.kind == "air" || r.kind == "skim" { sm.air_time += r.dt; continue }
            sm.cut_time += r.dt; sm.vol += r.vol;
            let mx = |v: f64, m: &mut f64, l: &mut u32| if v > *m { *m = v; *l = r.line };
            mx(r.ap, &mut sm.ap_max, &mut sm.ap_max_line);
            if r.kind != "plunge" && !r.short { mx(r.ae, &mut sm.ae_max, &mut sm.ae_max_line) }
            mx(r.force, &mut sm.force_max, &mut sm.force_max_line);
            mx(r.power, &mut sm.power_max, &mut sm.power_max_line);
            sm.mrr_max = sm.mrr_max.max(r.mrr);
            if r.kind == "cut" && r.fz > 0.0 && !r.short { sm.hm_min = sm.hm_min.min(r.hm); sm.hm_max = sm.hm_max.max(r.hm) }
            // 벽 정삭처럼 얇게(ae < D/4) 전체 높이를 스치는 줄은 빼고, 많이 물린 줄만 본다
            if !r.short && endmill && (fin || o.step > 0.0) && r.kind == "cut" && r.ae > d * 0.25 && r.ap > limit { sm.over_step_lines += 1; if r.ap > sm.over_step_max { sm.over_step_max = r.ap; sm.over_step_line = r.line } }
            if !r.short && r.kind == "cut" && r.ae >= d * 0.95 && r.ap > d && sm.slot_deep_line == 0 { sm.slot_deep_line = r.line; sm.slot_deep = [r.ae, r.ap] }
            if r.at == "entry" {
                match r.kind {
                    "plunge" => { sm.entry_plunge += 1; if r.ap > sm.plunge_max { sm.plunge_max = r.ap; sm.plunge_max_line = r.line } }
                    "ramp" => { sm.entry_ramp += 1; sm.ramp_max_deg = sm.ramp_max_deg.max((r.dz.abs() / r.lxy.max(1e-9)).atan().to_degrees()) }
                    "helix" => sm.entry_helix += 1,
                    _ => if r.arc { sm.entry_arc += 1 } else { sm.entry_line += 1 },
                }
            }
            if r.at == "exit" || (r.at == "entry" && (j + 1 == rows.len() || r.to_rapid || matches!(rows[j + 1].kind, "air" | "skim") || rows[j + 1].op != r.op)) {
                if r.next_up { sm.exit_up += 1 } else { sm.exit_side += 1 }
            }
        }
        if sm.hm_min == f64::MAX { sm.hm_min = 0.0 }
        let tag = format!("{}번 작업({})", o.id, if o.name.is_empty() { &o.kind } else { &o.name });
        if p.machine.power > 0.0 && sm.power_max > p.machine.power * 0.8 { an.warn.push(format!("{tag}: 동력 {:.2} kW 가 장비 {:.1} kW 의 80 % 를 넘습니다 (NC {}줄).", sm.power_max, p.machine.power, sm.power_max_line)) }
        if sm.over_step_lines > 0 && fin { an.warn.push(format!("{tag}: 정삭 공구가 앞 공정이 남긴 살 {:.2} mm 보다 두껍게 물린 줄이 {}개, 가장 두꺼운 곳 {:.2} mm (NC {}줄). 황삭 계단·오목 모서리에 남은 살입니다. 중삭이나 잔삭을 먼저 넣어 보십시오.", prev_leave, sm.over_step_lines, sm.over_step_max, sm.over_step_line)) }
        else if sm.over_step_lines > 0 { an.warn.push(format!("{tag}: 스텝다운 {:.2} mm 보다 1.2 배 넘게 두껍게 물린 줄이 {}개, 가장 두꺼운 곳 {:.2} mm (NC {}줄). 앞 공정이 남긴 살·3D 면 때문인지 보십시오.", o.step, sm.over_step_lines, sm.over_step_max, sm.over_step_line)) }
        let flat = t.map(|t| matches!(t.kind.as_str(), "flat" | "bull" | "ball")).unwrap_or(false);
        if flat && sm.plunge_max > (0.5 * d).max(1.0) { an.warn.push(format!("{tag}: 엔드밀이 소재로 {:.2} mm 수직으로 내려갑니다 (NC {}줄). 경사·나선 진입이나 먼저 뚫은 구멍을 권합니다.", sm.plunge_max, sm.plunge_max_line)) }
        if flat && sm.slot_deep_line > 0 { an.warn.push(format!("{tag}: 공구 지름만큼 물린 홈 가공(ae {:.2})에 축 절입이 {:.2} mm 로 지름보다 깊습니다 (NC {}줄).", sm.slot_deep[0], sm.slot_deep[1], sm.slot_deep_line)) }
        if sm.hm_min > 0.0 && sm.hm_min < 0.003 && !matches!(o.kind.as_str(), "finish" | "waterline") { an.warn.push(format!("{tag}: 평균 칩 두께가 {:.4} mm 까지 얇아집니다. 날이 미끄러지며 문지를 수 있으니 이송을 올려 보십시오.", sm.hm_min)) }
        an.ops.push(sm);
    }
    an.rows = rows;
    an.note = "힘·동력·토크는 깎인 부피와 소재 상수(Kienzle kc=kc1.1·hm^-mc)로 어림한 값입니다. 공구 날 각도·마모·떨림·공구 휨은 넣지 않았습니다. ae 는 깎인 단면 넓이를 평균 깊이로 나눈 값이라 볼 엔드밀·경사면에서는 대략입니다.".into();
    an
}
