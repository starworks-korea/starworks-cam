//! 화면과 주고받는 자료와 공구 모양
use crate::geom::P2;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Tool {
    pub no: u32,
    pub name: String,
    /// flat ball bull face chamfer spot drill tap thread
    pub kind: String,
    pub d: f64,
    /// 불노즈 모서리 R
    pub r: f64,
    /// 끝 각(도): 챔퍼 90, 스팟 90, 드릴 118
    pub angle: f64,
    pub z: u32,
    /// 날 길이
    pub fl: f64,
    /// 탭 피치
    pub pitch: f64,
    /// T홈·더브테일 커터의 목 지름
    pub neck: f64,
    /// 홀더 아래로 나온 길이와 홀더 지름. 0 이면 홀더를 검사하지 않는다
    pub stick: f64,
    pub hold: f64,
    /// 소재마다 써 본 조건 [절삭속도 m/분, 날당 이송 mm, 한 번에 깊이, 옆 간격]. 있으면 추정값 대신 쓴다
    #[serde(skip_serializing_if = "HashMap::is_empty")]
    pub cut: HashMap<String, [f64; 4]>,
}
impl Default for Tool {
    fn default() -> Self {
        Tool { no: 1, name: String::new(), kind: "flat".into(), d: 8.0, r: 0.0, angle: 90.0, z: 4, fl: 30.0, pitch: 1.0, neck: 0.0, stick: 0.0, hold: 0.0, cut: HashMap::new() }
    }
}

/// 공구 옆모습: 중심에서 d 만큼 떨어진 자리의 날 높이 (끝 = 0)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Prof {
    Flat { r: f64 },
    Ball { r: f64 },
    Bull { r: f64, c: f64 },
    Cone { r: f64, k: f64 },
}
impl Prof {
    pub fn r(&self) -> f64 {
        match *self { Prof::Flat { r } | Prof::Ball { r } | Prof::Bull { r, .. } | Prof::Cone { r, .. } => r }
    }
    pub fn h(&self, d: f64) -> f64 {
        match *self {
            Prof::Flat { .. } => 0.0,
            Prof::Ball { r } => r - (r * r - d * d).max(0.0).sqrt(),
            Prof::Bull { r, c } => {
                let e = d - (r - c);
                if e <= 0.0 { 0.0 } else { c - (c * c - e * e).max(0.0).sqrt() }
            }
            Prof::Cone { k, .. } => d * k,
        }
    }
    /// 기울기 g 인 면에 닿는 자리 (중심에서의 거리)
    pub fn touch(&self, g: f64) -> f64 {
        match *self {
            Prof::Flat { r } => r,
            Prof::Ball { r } => r * g / (1.0 + g * g).sqrt(),
            Prof::Bull { r, c } => (r - c) + c * g / (1.0 + g * g).sqrt(),
            Prof::Cone { r, k } => if g > k { r } else { 0.0 },
        }
    }
    /// 황삭 여유만큼 부풀린 모양 (옆 여유 e)
    pub fn grow(&self, e: f64) -> Prof {
        match *self {
            Prof::Flat { r } => if e > 1e-9 { Prof::Bull { r: r + e, c: e } } else { Prof::Flat { r } },
            Prof::Ball { r } => Prof::Ball { r: r + e },
            Prof::Bull { r, c } => Prof::Bull { r: r + e, c: c + e },
            Prof::Cone { r, k } => Prof::Cone { r: r + e, k },
        }
    }
}
impl Tool {
    pub fn prof(&self) -> Prof {
        let r = self.d / 2.0;
        let cone = |a: f64| Prof::Cone { r, k: 1.0 / (a.clamp(1.0, 179.0).to_radians() / 2.0).tan() };
        match self.kind.as_str() {
            "ball" => Prof::Ball { r },
            "bull" if self.r > 1e-6 => Prof::Bull { r, c: self.r.min(r) },
            "chamfer" | "spot" | "drill" => cone(self.angle),
            _ => Prof::Flat { r },
        }
    }
    pub fn undercut(&self) -> bool { matches!(self.kind.as_str(), "tslot" | "dove") }
    pub fn is_ball(&self) -> bool { self.kind == "ball" }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ChainRef {
    pub ids: Vec<String>,
    pub rev: bool,
    /// 선으로 입체 가공에서 이 선이 놓이는 높이
    pub z: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Op {
    pub id: u32,
    pub name: String,
    /// contour chamfer pocket face drill bore thread dyn engrave taper ruled revolve dome sweep rough finish waterline
    pub kind: String,
    pub on: bool,
    pub tool: u32,
    pub chains: Vec<ChainRef>,
    pub points: Vec<P2>,
    pub s: f64,
    pub f: f64,
    pub fp: f64,
    pub coolant: bool,
    // 높이
    pub safe: f64,
    pub retract: f64,
    pub top: f64,
    pub depth: f64,
    pub step: f64,
    // 옆
    pub side: String,
    pub climb: bool,
    pub leave: f64,
    pub leave_z: f64,
    pub finish: f64,
    pub passes: u32,
    /// 옆 간격 (mm)
    pub over: f64,
    pub entry: String,
    pub angle: f64,
    pub lead: f64,
    pub tabs: u32,
    pub tab_w: f64,
    pub tab_h: f64,
    pub method: String,
    // 모따기
    pub width: f64,
    pub tip: f64,
    // 드릴
    pub cycle: String,
    pub peck: f64,
    pub through: bool,
    pub dwell: f64,
    /// 넓힐 구멍 지름, 나사 바깥지름
    pub bore: f64,
    /// 나사 피치
    pub pitch: f64,
    // 입체·면
    pub taper: f64,
    pub dir: f64,
    pub cross: bool,
    pub convex: bool,
    pub margin: f64,
    pub rest: f64,
    pub tol: f64,
    pub center: Option<P2>,
}
impl Default for Op {
    fn default() -> Self {
        Op {
            id: 0, name: String::new(), kind: "contour".into(), on: true, tool: 1, chains: vec![], points: vec![], s: 4000.0, f: 800.0, fp: 240.0, coolant: true,
            safe: 50.0, retract: 5.0, top: 0.0, depth: -5.0, step: 2.0, side: "out".into(), climb: true, leave: 0.0, leave_z: 0.0, finish: 0.0, passes: 1, over: 3.0,
            entry: "ramp".into(), angle: 3.0, lead: 2.0, tabs: 0, tab_w: 5.0, tab_h: 1.0, method: "offset".into(), width: 0.5, tip: 0.5, cycle: "drill".into(), peck: 2.0,
            through: false, dwell: 0.0, bore: 0.0, pitch: 1.0, taper: 3.0, dir: 0.0, cross: false, convex: false, margin: 0.0, rest: 0.0, tol: 0.005, center: None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Machine {
    /// fanuc / richauto
    pub post: String,
    pub name: String,
    pub rpm_max: f64,
    pub travel: [f64; 3],
    pub rapid: f64,
    pub tool_change: f64,
    /// 연속 정격 출력 kW 와 그 출력이 나오기 시작하는 회전수 (아래에서는 회전수에 비례해 준다)
    pub power: f64,
    pub rpm_base: f64,
}
impl Default for Machine {
    fn default() -> Self {
        Machine { post: "fanuc".into(), name: String::new(), rpm_max: 8000.0, travel: [800.0, 450.0, 510.0], rapid: 30000.0, tool_change: 6.0, power: 11.0, rpm_base: 1500.0 }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Project {
    pub name: String,
    pub prog: u32,
    pub material: String,
    /// 소재 [x0,y0,x1,y1] (도면 좌표), 윗면은 Z0
    pub stock: [f64; 4],
    pub thick: f64,
    /// 가공 원점 (도면 좌표)
    pub origin: P2,
    pub machine: Machine,
    pub tools: Vec<Tool>,
    pub ops: Vec<Op>,
    /// 바이스·클램프: 도면 좌표의 상자와 윗면 높이
    pub fixtures: Vec<Fix>,
    /// 판재 배치 [dx, dy, 각도]. 비어 있으면 도면 자리 그대로 한 벌
    pub copies: Vec<[f64; 3]>,
    /// 배치한 부품의 바깥 선과 부품 사이 틈
    pub nest: Option<Nest>,
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Nest { pub chains: Vec<ChainRef>, pub gap: f64, pub sig: f64 }
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Fix { pub name: String, pub on: bool, pub b: [f64; 4], pub z: f64 }
impl Default for Project {
    fn default() -> Self {
        Project { name: "PART".into(), prog: 1, material: "al6061".into(), stock: [0.0, 0.0, 100.0, 100.0], thick: 20.0, origin: [0.0, 0.0], machine: Machine::default(), tools: vec![], ops: vec![], fixtures: vec![], copies: vec![], nest: None }
    }
}
impl Project {
    pub fn tool(&self, no: u32) -> Result<&Tool, String> {
        self.tools.iter().find(|t| t.no == no).ok_or(format!("T{no} 공구가 공구표에 없습니다."))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Mv {
    Rapid([f64; 3]),
    Line([f64; 3], f64),
    /// 끝점, 중심, 반시계, 이송
    Arc([f64; 3], P2, bool, f64),
    /// 구멍: 자리, R 높이, 바닥
    Hole { p: P2, r: f64, z: f64 },
}

impl Mv {
    pub fn turn(&self, c: [f64; 3]) -> Mv {
        let t = |p: P2| crate::nest::turn(p, c);
        let t3 = |p: [f64; 3]| { let q = t([p[0], p[1]]); [q[0], q[1], p[2]] };
        match *self { Mv::Rapid(p) => Mv::Rapid(t3(p)), Mv::Line(p, f) => Mv::Line(t3(p), f), Mv::Arc(p, m, w, f) => Mv::Arc(t3(p), t(m), w, f), Mv::Hole { p, r, z } => Mv::Hole { p: t(p), r, z } }
    }
}

/// 이동을 차례로 쌓는 도우미
pub struct Bld {
    pub mv: Vec<Mv>,
    pub p: [f64; 3],
    pub f: f64,
    pub fp: f64,
    pub safe: f64,
    pub warn: Vec<String>,
}
impl Bld {
    pub fn new(op: &Op) -> Self {
        Bld { mv: vec![], p: [f64::NAN, f64::NAN, op.safe], f: op.f, fp: op.fp, safe: op.safe, warn: vec![] }
    }
    pub fn note(&mut self, s: impl Into<String>) {
        let s = s.into();
        if !self.warn.contains(&s) { self.warn.push(s) }
    }
    fn same(&self, q: [f64; 3]) -> bool { (0..3).all(|k| (self.p[k] - q[k]).abs() < 1e-7) }
    pub fn rapid(&mut self, q: [f64; 3]) {
        if !self.same(q) { self.mv.push(Mv::Rapid(q)); self.p = q }
    }
    pub fn line(&mut self, q: [f64; 3], f: f64) {
        if !self.same(q) { self.mv.push(Mv::Line(q, f)); self.p = q }
    }
    /// 안전 높이로 올라가 q 위로 간 뒤 z 까지 급속으로 내려감
    pub fn over(&mut self, q: P2, up: f64, z: f64) {
        if self.p[0].is_nan() {
            self.rapid([q[0], q[1], self.safe]);
        } else {
            let up = up.max(self.p[2]);
            self.rapid([self.p[0], self.p[1], up]);
            self.rapid([q[0], q[1], up]);
        }
        self.rapid([q[0], q[1], z]);
    }
    pub fn seg(&mut self, s: &crate::geom::Seg, z: f64, f: f64) {
        if s.is_arc() && s.len() > 1e-4 {
            let (c, _, _, sw) = s.arc();
            self.mv.push(Mv::Arc([s.b[0], s.b[1], z], c, sw > 0.0, f));
            self.p = [s.b[0], s.b[1], z];
        } else {
            self.line([s.b[0], s.b[1], z], f);
        }
    }
    pub fn end(&mut self) {
        if !self.p[0].is_nan() { let p = self.p; self.rapid([p[0], p[1], self.safe]) }
    }
}
