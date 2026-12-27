//! 스타캐드 크래프트 CAM 계산부
pub mod chain;
pub mod cond;
pub mod dxf;
pub mod engage;
pub mod geom;
pub mod hole;
pub mod model;
pub mod nest;
pub mod ops2d;
pub mod post;
pub mod read;
pub mod rest;
pub mod sim;
pub mod slot;
pub mod surf;
pub mod view;

use dxf::{Drawing, Kind};
use geom::*;
use model::*;
use serde_json::{json, Value};
use std::collections::HashMap;
use surf::{Mesh, WireSurf, P3};
use wasm_bindgen::prelude::*;

pub struct Out { pub mv: Vec<Mv>, pub allow: Vec<ops2d::Allow>, pub warn: Vec<String> }

#[wasm_bindgen]
pub struct Cam {
    dr: Drawing,
    file_tri: Vec<[P3; 3]>,
    mesh: Mesh,
    outs: HashMap<u32, Out>,
    files: Vec<(String, u32, String)>,
    par: Option<sim::Parsed>,
    map: Option<sim::Map>,
    tools: Vec<Tool>,
}

fn chain_json(c: &chain::Chain) -> Value {
    let p = &c.path;
    let n = p.segs.len() - 1;
    json!({"ids": c.ids, "closed": p.closed, "branch": c.branch, "len": p.len(), "s": p.start(), "st": p.segs[0].tan(0.0), "e": p.end(), "et": p.segs[n].tan(1.0), "bbox": p.bbox()})
}
/// 판 전체를 한 번만 깎는 작업
fn whole(o: &Op) -> bool { o.kind == "face" && o.chains.is_empty() }
fn err(e: impl ToString) -> JsValue { JsValue::from_str(&e.to_string()) }

impl Cam {
    pub fn drawing(&self) -> &Drawing { &self.dr }
    pub fn mesh(&self) -> &Mesh { &self.mesh }
    pub fn files(&self) -> &[(String, u32, String)] { &self.files }

    pub fn open(&mut self, name: &str, bytes: &[u8]) -> Result<Value, String> {
        let ext = name.rsplit('.').next().unwrap_or("").to_lowercase();
        match ext.as_str() {
            "dxf" | "dwg" => {
                self.dr = if ext == "dxf" { dxf::parse(bytes)? } else { read::dwg(bytes)? };
                Ok(self.draw_json())
            }
            "stp" | "step" | "stl" | "igs" | "iges" | "obj" | "3mf" => {
                self.file_tri = read::solid(name, bytes)?;
                if self.file_tri.is_empty() { return Err("입체에 면이 없습니다.".into()) }
                self.place(0, 0)?;
                Ok(self.model_json())
            }
            _ => Err(format!("열 수 없는 파일입니다: .{ext} (도면 DXF·DWG, 입체 STEP·STL·IGES·OBJ·3MF)")),
        }
    }
    fn model_json(&self) -> Value { json!({"type": "model", "bbox": self.mesh.bb, "tris": self.mesh.tri.len()}) }

    /// 입체를 X·Y 로 90도씩 돌리고 왼쪽 앞 아래를 원점, 윗면을 Z0 으로 놓음
    pub fn place(&mut self, rx: i32, ry: i32) -> Result<(), String> {
        let f = |mut p: P3| {
            for _ in 0..rx.rem_euclid(4) { p = [p[0], -p[2], p[1]] }
            for _ in 0..ry.rem_euclid(4) { p = [p[2], p[1], -p[0]] }
            p
        };
        for t in &mut self.file_tri { for v in t { *v = f(*v) } }
        let mut b = [f64::MAX, f64::MAX, f64::MIN];
        for v in self.file_tri.iter().flatten() { b = [b[0].min(v[0]), b[1].min(v[1]), b[2].max(v[2])] }
        for v in self.file_tri.iter_mut().flatten() { *v = [v[0] - b[0], v[1] - b[1], v[2] - b[2]] }
        self.mesh = Mesh::new(self.file_tri.clone(), None);
        Ok(())
    }

    fn draw_json(&self) -> Value {
        let mut b = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
        let ents: Vec<Value> = self.dr.ents.iter().map(|e| {
            let k = match &e.kind { Kind::Line => "선", Kind::Arc => "원호", Kind::Circle { .. } => "원", Kind::Poly => "폴리선", Kind::Point(_) => "점", Kind::Text { .. } => "글자" };
            if !e.path.segs.is_empty() { let q = e.path.bbox(); b = [b[0].min(q[0]), b[1].min(q[1]), b[2].max(q[2]), b[3].max(q[3])] }
            let mut v = json!({"h": e.handle, "l": e.layer, "k": k, "c": e.color});
            if let Kind::Circle { c, r } = &e.kind { v["cx"] = json!(c); v["d"] = json!(((r * 2.0) * 1e4).round() / 1e4) }
            if let Kind::Text { p, h, ang, s } = &e.kind { v["t"] = json!([p[0], p[1], h, ang, s]) }
            if let Kind::Point(p) = &e.kind { v["cx"] = json!(p) }
            v
        }).collect();
        if b[0] > b[2] { b = [0.0; 4] }
        json!({"type": "drawing", "ents": ents, "bbox": b, "layers": self.dr.layers, "skipped": self.dr.skipped, "unit": self.dr.unit, "metre": self.dr.metre})
    }

    pub fn paths(&self, ch: &[ChainRef]) -> Result<Vec<Path>, String> {
        let mut v = vec![];
        for c in ch { for q in chain::from_ids(&self.dr, &c.ids)? { v.push(if c.rev { q.path.rev() } else { q.path }) } }
        Ok(v)
    }

    pub fn set_surfs(&mut self, s: &[WireSurf]) -> Result<Value, String> {
        let on: Vec<&WireSurf> = s.iter().filter(|x| x.on).collect();
        let mut tri = vec![];
        let mut cap = false;
        for w in &on {
            let mut ch = vec![];
            for c in &w.chains {
                let mut p = self.paths(std::slice::from_ref(c))?;
                if p.len() != 1 { return Err(format!("{}: 고른 선이 한 줄로 이어지지 않습니다.", w.name)) }
                ch.push(p.remove(0));
            }
            cap |= w.cap && !w.convex;
            tri.extend(surf::wire(w, &ch)?);
        }
        if on.is_empty() { tri = self.file_tri.clone() } else if !self.file_tri.is_empty() { tri.extend(self.file_tri.iter().copied()) }
        if tri.iter().flatten().any(|v| v[2] > 0.001) && !on.is_empty() { return Err("입체가 소재 윗면(Z0)보다 높이 올라옵니다. 높이를 내려 주십시오.".into()) }
        self.mesh = Mesh::new(tri, cap.then_some(0.0));
        Ok(self.model_json())
    }

    /// 밖의 엔진에 넘길 방과 조건
    /// round = [공구 중심이 벽에서 떨어지는 거리, 모서리를 둥글릴 반지름]
    pub fn rooms(&self, op: &Op, round: Option<[f64; 2]>) -> Result<Value, String> {
        if op.chains.is_empty() { return Err("가공할 선을 골라 주십시오.".into()) }
        let mut ps = self.paths(&op.chains)?;
        if let Some([base, rho]) = round { ps = ops2d::round_corners(&ps, base, rho)? }
        Ok(ops2d::rooms(&ps)?.into_iter().map(|(l, s)| json!({"loops": l, "seed": s})).collect())
    }

    pub fn compute(&mut self, p: &Project, op: &Op) -> Result<Value, String> { self.compute_with(p, op, None) }
    pub fn compute_with(&mut self, p: &Project, op: &Op, ext: Option<&[ops2d::Ext]>) -> Result<Value, String> {
        self.outs.remove(&op.id);
        let t = p.tool(op.tool)?;
        if !(t.d > 0.0) { return Err("공구 지름이 0 입니다.".into()) }
        if !(op.f > 0.0 && op.fp > 0.0 && op.s > 0.0) { return Err("회전수와 이송을 넣어 주십시오.".into()) }
        if op.retract < 0.1 || op.safe < op.top + op.retract { return Err("안전 높이가 윗면 + 후퇴 높이보다 낮습니다.".into()) }
        if matches!(op.kind.as_str(), "contour" | "chamfer" | "pocket" | "dyn" | "vcarve" | "engrave" | "taper" | "slot") && op.chains.is_empty() { return Err("가공할 선을 골라 주십시오.".into()) }
        let ps = self.paths(&op.chains)?;
        let sf = |b: Bld| (b, vec![ops2d::Allow::Surf]);
        let (b, al) = match op.kind.as_str() {
            "contour" | "chamfer" => ops2d::contour(op, t, &ps)?,
            "engrave" => ops2d::contour(&Op { side: "on".into(), tabs: 0, finish: 0.0, ..op.clone() }, t, &ps)?,
            "pocket" if op.rest > 1e-6 => rest::pocket(op, t, &ps)?,
            "slot" => slot::slot(op, t, &ps, p.stock)?,
            "vcarve" => ops2d::vcarve(op, t, &ps, ext.ok_or("V카브 엔진을 거치지 않았습니다.")?)?,
            "pocket" => ops2d::pocket(op, t, &ps, None)?,
            "dyn" => ops2d::pocket(op, t, &ps, Some(ext.ok_or("동적 포켓 엔진을 거치지 않았습니다.")?))?,
            "taper" => ops2d::taper(op, t, &ps)?,
            "face" => ops2d::face(op, t, &ps, p.stock)?,
            "drill" => ops2d::drill(op, t)?,
            "bore" => hole::bore(op, t)?,
            "thread" => hole::thread(op, t)?,
            "rough" | "finish" | "waterline" => {
                if !matches!(t.kind.as_str(), "flat" | "ball" | "bull") { return Err("면 가공은 볼·평·불노즈 엔드밀을 골라 주십시오.".into()) }
                let d = surf::domain(op, t, &self.mesh, &ps, p.stock)?;
                sf(match op.kind.as_str() { "rough" => surf::rough(op, t, &self.mesh, &d)?, "finish" => surf::finish(op, t, &self.mesh, &d)?, _ => surf::waterline(op, t, &self.mesh, &d)? })
            }
            k => return Err(format!("모르는 가공: {k}")),
        };
        let mut warn = b.warn;
        if op.s > p.machine.rpm_max { warn.push(format!("회전수를 장비 한도 {:.0} 로 낮춰 냅니다.", p.machine.rpm_max)) }
        let mut lo = 0.0f64;
        for m in &b.mv {
            let (q, z) = match m { Mv::Rapid(q) | Mv::Line(q, _) | Mv::Arc(q, ..) => ([q[0], q[1]], q[2]), Mv::Hole { p, z, .. } => (*p, *z) };
            if !(q[0].is_finite() && q[1].is_finite() && z.is_finite()) { return Err("경로 계산에 잘못된 값이 나왔습니다.".into()) }
            lo = lo.min(z);
        }
        if lo < -p.thick - 1e-6 { warn.push(format!("소재 아래로 {:.2} mm 내려갑니다. 받침판을 확인해 주십시오.", -lo - p.thick)) }
        if let Some(w) = cond::over(p, t, op) { warn.push(w) }
        // 선이 바뀌었는지 알아보는 값
        let mut h = 1469598103934665603u64;
        let mut mix = |v: f64| { h ^= (v * 1e4).round() as i64 as u64; h = h.wrapping_mul(1099511628211) };
        for q in &ps { for s in &q.segs { mix(s.a[0]); mix(s.a[1]); mix(s.b[0]); mix(s.b[1]); mix(s.bulge) } }
        let r = json!({"id": op.id, "n": b.mv.len(), "warn": warn, "hash": format!("{h:x}"), "low": lo, "load": cond::load(p, t, op)});
        self.outs.insert(op.id, Out { mv: b.mv, allow: al, warn });
        Ok(r)
    }

    pub fn post(&mut self, p: &Project) -> Result<Value, String> {
        // 판재 배치: 같은 공구로 모든 벌을 깎고 다음 작업으로 간다. 고른 선 없는 면삭은 판 전체라 한 번만
        let mut all = vec![];
        for o in p.ops.iter().filter(|o| o.on) {
            let out = self.outs.get(&o.id).ok_or(format!("작업 {} 이(가) 아직 계산되지 않았습니다.", o.id))?;
            if p.copies.is_empty() || whole(o) { all.push(out.mv.clone()); continue }
            if matches!(o.kind.as_str(), "rough" | "finish" | "waterline") { return Err("입체 면 가공은 판재 배치와 함께 쓸 수 없습니다. 배치를 지우거나 그 작업을 꺼 주십시오.".into()) }
            all.push(p.copies.iter().flat_map(|c| out.mv.iter().map(|m| m.turn(*c))).collect());
        }
        if let Some(n) = p.nest.as_ref().filter(|_| p.copies.len() > 1) {
            if nest::sig(&self.paths(&n.chains)?) != n.sig { return Err("배치한 뒤에 부품 외곽이 바뀌었습니다. 판재 배치를 다시 해 주십시오.".into()) }
            let need = self.reach(p, &n.chains)?;
            if need > n.gap + 0.01 { return Err(format!("공구가 부품 바깥으로 {need:.2} mm 나가는데 배치 틈이 {:.2} mm 라 옆 부품을 깎습니다. 판재 배치를 다시 해 주십시오.", n.gap)) }
        }
        let mut jobs = vec![];
        for (o, mv) in p.ops.iter().filter(|o| o.on).zip(&all) {
            jobs.push(post::Job { op: o, tool: p.tool(o.tool)?, mv });
        }
        if jobs.is_empty() { return Err("NC 로 낼 작업이 없습니다.".into()) }
        self.files = if p.machine.post == "richauto" { post::richauto(p, &jobs) } else {
            vec![(format!("O{:04}.nc", p.prog.clamp(1, 9999)), 0, post::fanuc(p, &jobs))]
        };
        let ps = sim::parse(&self.files.iter().map(|f| (f.1, f.2.clone())).collect::<Vec<_>>(), p);
        let mut warn = ps.err.clone();
        let mut b = [f64::MAX, f64::MAX, f64::MAX, f64::MIN, f64::MIN, f64::MIN];
        for s in &ps.st { if s.b[2] < 199.0 { for k in 0..3 { b[k] = b[k].min(s.b[k]); b[k + 3] = b[k + 3].max(s.b[k]) } } }
        for k in 0..2 { if b[k + 3] - b[k] > p.machine.travel[k] { warn.push(format!("{} 이동 폭 {:.0} 이(가) 장비 범위 {:.0} 을(를) 넘습니다.", ["X", "Y"][k], b[k + 3] - b[k], p.machine.travel[k])) } }
        for o in p.ops.iter().filter(|o| o.on) { if let Some(w) = cond::over(p, p.tool(o.tool)?, o) { warn.push(format!("{}번 작업: {w}", o.id)) } }
        let r = json!({"files": self.files.iter().map(|f| json!({"name": f.0, "tool": f.1, "text": f.2})).collect::<Vec<_>>(), "time": ps.time, "cut": ps.cut_len, "changes": ps.changes, "steps": ps.st.len(), "warn": warn, "ops": ps.op_time, "box": b});
        self.par = Some(ps);
        self.map = None;
        self.tools = p.tools.clone();
        Ok(r)
    }

    /// 켜 둔 작업의 공구가 부품 바깥으로 나가는 거리
    pub fn reach(&self, p: &Project, outer: &[ChainRef]) -> Result<f64, String> {
        let ps = self.paths(outer)?;
        let mut m = 0.0f64;
        for o in p.ops.iter().filter(|o| o.on && !whole(o)) { if let Some(x) = self.outs.get(&o.id) { m = m.max(nest::reach(&ps, &x.mv, p.tool(o.tool)?.d / 2.0)) } }
        Ok(m)
    }

    pub fn sim(&mut self, p: &Project, to: usize, cells: usize, min_c: f64) -> Result<(), String> {
        let ps = self.par.as_ref().ok_or("NC 를 먼저 만들어 주십시오.")?;
        let m = self.map.get_or_insert_with(|| sim::Map::new(p.stock, cells, min_c));
        let tools = &self.tools;
        m.run(&ps.st, to, tools, &p.fixtures);
        Ok(())
    }

    pub fn check(&mut self, p: &Project) -> Result<Value, String> {
        self.map = None;
        self.sim(p, usize::MAX, 900_000, 0.1)?;
        let mut al = vec![];
        let mut fin = false;
        for o in p.ops.iter().filter(|o| o.on) { if let Some(x) = self.outs.get(&o.id) { if p.copies.is_empty() || whole(o) { al.extend(x.allow.iter().map(|a| (a.clone(), o.depth))) } else { for c in &p.copies { al.extend(x.allow.iter().map(|a| (a.turn(*c), o.depth))) } } fin |= matches!(o.kind.as_str(), "finish" | "waterline") } }
        let m = self.map.as_ref().unwrap();
        let c = sim::check(m, &al, &self.mesh, fin);
        let r = json!({"check": c, "crash": m.crash, "crash_n": m.crash_n, "ok": c.gouge <= 0.03 && m.crash_n == 0});
        Ok(r)
    }
    /// 절삭 분석(NC 줄마다 ap·ae·칩 두께·힘·동력, 작업별 진입·이탈). NC 를 먼저 만든 뒤
    pub fn analyze(&self, p: &Project) -> Result<engage::Analysis, String> {
        let ps = self.par.as_ref().ok_or("NC 를 먼저 만들어 주십시오.")?;
        Ok(engage::analyze(ps, p, &self.tools, 900_000, 0.1))
    }
    pub fn map(&self) -> Option<&sim::Map> { self.map.as_ref() }
    pub fn parsed(&self) -> Option<&sim::Parsed> { self.par.as_ref() }
}

#[wasm_bindgen]
impl Cam {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Cam {
        Cam { dr: Drawing::default(), file_tri: vec![], mesh: Mesh::default(), outs: HashMap::new(), files: vec![], par: None, map: None, tools: vec![] }
    }
    #[wasm_bindgen(js_name = open)]
    pub fn js_open(&mut self, name: &str, bytes: &[u8]) -> Result<String, JsValue> { self.open(name, bytes).map(|v| v.to_string()).map_err(err) }
    #[wasm_bindgen(js_name = place)]
    pub fn js_place(&mut self, rx: i32, ry: i32) -> Result<String, JsValue> { self.place(rx, ry).map_err(err)?; Ok(self.model_json().to_string()) }
    #[wasm_bindgen(js_name = clearModel)]
    pub fn js_clear(&mut self) { self.file_tri.clear(); self.mesh = Mesh::default() }
    /// 화면 점에서 가장 가까운 선 번호 (없으면 -1)
    pub fn pick(&self, x: f64, y: f64, tol: f64) -> i32 { view::pick(&self.dr, [x, y], tol) }
    /// 선 하나에서 이어진 줄
    pub fn chain(&self, i: usize) -> Result<String, JsValue> {
        let c = chain::at(&self.dr, i).ok_or_else(|| err("이 선은 고를 수 없습니다."))?;
        Ok(chain_json(&c).to_string())
    }
    /// 여러 선을 줄로 묶음
    pub fn group(&self, ids: &str) -> Result<String, JsValue> {
        let ids: Vec<String> = serde_json::from_str(ids).map_err(err)?;
        let c = chain::from_ids(&self.dr, &ids).map_err(err)?;
        Ok(json!(c.iter().map(chain_json).collect::<Vec<_>>()).to_string())
    }
    /// 판재 배치: 고른 외곽을 판에 채운다
    #[wasm_bindgen(js_name = reach)]
    pub fn js_reach(&self, p: &str, ids: &str) -> Result<f64, JsValue> {
        let p: Project = serde_json::from_str(p).map_err(err)?;
        let ids: Vec<ChainRef> = serde_json::from_str(ids).map_err(err)?;
        self.reach(&p, &ids).map_err(err)
    }
    #[wasm_bindgen(js_name = nest)]
    pub fn js_nest(&self, ids: &str, q: &str) -> Result<String, JsValue> {
        let ids: Vec<ChainRef> = serde_json::from_str(ids).map_err(err)?;
        let q: nest::Req = serde_json::from_str(q).map_err(err)?;
        let r = nest::nest(&self.paths(&ids).map_err(err)?, &q).map_err(err)?;
        serde_json::to_string(&r).map_err(err)
    }
    #[wasm_bindgen(js_name = setLayer)]
    pub fn set_layer(&mut self, name: &str, on: bool) { for l in &mut self.dr.layers { if l.0 == name { l.2 = on } } }
    #[wasm_bindgen(js_name = setSurfs)]
    pub fn js_surfs(&mut self, s: &str) -> Result<String, JsValue> { let s: Vec<WireSurf> = serde_json::from_str(s).map_err(err)?; self.set_surfs(&s).map(|v| v.to_string()).map_err(err) }
    #[wasm_bindgen(js_name = compute)]
    pub fn js_compute(&mut self, p: &str, id: u32) -> Result<String, JsValue> {
        let p: Project = serde_json::from_str(p).map_err(err)?;
        let o = p.ops.iter().find(|o| o.id == id).ok_or_else(|| err("작업이 없습니다."))?.clone();
        self.compute(&p, &o).map(|v| v.to_string()).map_err(err)
    }
    #[wasm_bindgen(js_name = rooms)]
    pub fn js_rooms(&self, op: &str, base: Option<f64>, rho: Option<f64>) -> Result<String, JsValue> { let o: Op = serde_json::from_str(op).map_err(err)?; self.rooms(&o, base.zip(rho).map(|(a, b)| [a, b])).map(|v| v.to_string()).map_err(err) }
    /// 밖의 엔진이 낸 움직임으로 작업을 마무리
    #[wasm_bindgen(js_name = computeExt)]
    pub fn js_compute_ext(&mut self, p: &str, id: u32, mv: &[f64]) -> Result<String, JsValue> {
        let p: Project = serde_json::from_str(p).map_err(err)?;
        let o = p.ops.iter().find(|o| o.id == id).ok_or_else(|| err("작업이 없습니다."))?.clone();
        let e: Vec<ops2d::Ext> = mv.chunks_exact(5).map(|c| [c[0], c[1], c[2], c[3], c[4]]).collect();
        self.compute_with(&p, &o, Some(&e)).map(|v| v.to_string()).map_err(err)
    }
    #[wasm_bindgen(js_name = post)]
    pub fn js_post(&mut self, p: &str) -> Result<String, JsValue> { let p: Project = serde_json::from_str(p).map_err(err)?; self.post(&p).map(|v| v.to_string()).map_err(err) }
    #[wasm_bindgen(js_name = check)]
    pub fn js_check(&mut self, p: &str) -> Result<String, JsValue> { let p: Project = serde_json::from_str(p).map_err(err)?; self.check(&p).map(|v| v.to_string()).map_err(err) }
    /// 절삭 분석 JSON: {ops:[작업별 모음], warn, rows:[NC 줄마다], note}
    #[wasm_bindgen(js_name = analyze)]
    pub fn js_analyze(&self, p: &str) -> Result<String, JsValue> { let p: Project = serde_json::from_str(p).map_err(err)?; self.analyze(&p).and_then(|a| serde_json::to_string(&a).map_err(|e| e.to_string())).map_err(err) }
    #[wasm_bindgen(js_name = simTo)]
    pub fn js_sim(&mut self, p: &str, to: usize) -> Result<String, JsValue> {
        let p: Project = serde_json::from_str(p).map_err(err)?;
        self.sim(&p, to, 300_000, 0.1).map_err(err)?;
        let m = self.map.as_ref().unwrap();
        Ok(json!({"x0": m.x0, "y0": m.y0, "c": m.c, "nx": m.nx, "ny": m.ny}).to_string())
    }
    #[wasm_bindgen(js_name = simReset)]
    pub fn js_reset(&mut self) { self.map = None }
    #[wasm_bindgen(js_name = simHeights)]
    pub fn js_heights(&self) -> Vec<f32> { self.map.as_ref().map(|m| m.h.clone()).unwrap_or_default() }
    #[wasm_bindgen(js_name = simWho)]
    pub fn js_who(&self) -> Vec<u8> { self.map.as_ref().map(|m| m.who.clone()).unwrap_or_default() }
    pub fn suggest(&self, p: &str, op: &str) -> Result<String, JsValue> {
        let p: Project = serde_json::from_str(p).map_err(err)?;
        let o: Op = serde_json::from_str(op).map_err(err)?;
        let t = p.tool(o.tool).map_err(err)?;
        serde_json::to_string(&cond::suggest(&p, t, &o)).map_err(err)
    }
    /// 도면 선: [x0,y0,x1,y1,...] 과 선마다 시작 자리
    #[wasm_bindgen(js_name = drawLines)]
    pub fn draw_lines(&self) -> Vec<f32> { view::draw_lines(&self.dr).0 }
    #[wasm_bindgen(js_name = drawIndex)]
    pub fn draw_index(&self) -> Vec<u32> { view::draw_lines(&self.dr).1 }
    #[wasm_bindgen(js_name = modelTris)]
    pub fn model_tris(&self) -> Vec<f32> { self.mesh.tri.iter().flatten().flat_map(|v| v.iter().map(|x| *x as f32)).collect() }
    /// 공구 모양 삼각형 (끝이 원점)
    #[wasm_bindgen(js_name = toolTris)]
    pub fn tool_tris(&self, p: &str, no: u32) -> Vec<f32> { serde_json::from_str::<Project>(p).ok().and_then(|p| p.tool(no).ok().map(view::tool_tris)).unwrap_or_default() }
    /// NC 를 다시 읽은 경로: 이동마다 [x0,y0,z0,x1,y1,z1]
    #[wasm_bindgen(js_name = pathLines)]
    pub fn path_lines(&self) -> Vec<f32> { self.par.as_ref().map(|p| p.st.iter().flat_map(|s| s.a.into_iter().chain(s.b).map(|v| v as f32)).collect()).unwrap_or_default() }
    /// 이동마다 [급속 1/0, 작업, 공구, NC 줄, 시각(초), 이송]
    #[wasm_bindgen(js_name = pathInfo)]
    pub fn path_info(&self) -> Vec<f32> { self.par.as_ref().map(|p| p.st.iter().flat_map(|s| [s.rapid as u32 as f32, s.op as f32, s.tool as f32, s.line as f32, s.t as f32, s.f as f32]).collect()).unwrap_or_default() }
}
impl Default for Cam { fn default() -> Self { Self::new() } }
