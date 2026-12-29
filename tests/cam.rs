//! 도면 → 경로 → NC → 다시 읽어 깎기 → 도면과 비교까지 한 번에
use camcore::geom::*;
use camcore::model::*;
use camcore::surf::WireSurf;
use camcore::*;
use serde_json::Value;

fn e(o: &mut String, v: &[(i32, String)]) { for (c, s) in v { o.push_str(&format!("{c}\n{s}\n")) } }
struct D(String, u32);
impl D {
    fn new() -> Self { D("0\nSECTION\n2\nENTITIES\n".into(), 16) }
    fn head(&mut self, k: &str, l: &str) { self.1 += 1; let h = format!("{:X}", self.1); e(&mut self.0, &[(0, k.into()), (5, h), (8, l.into())]) }
    fn line(&mut self, a: P2, b: P2) { self.head("LINE", "OUT"); e(&mut self.0, &[(10, a[0].to_string()), (20, a[1].to_string()), (11, b[0].to_string()), (21, b[1].to_string())]) }
    fn circle(&mut self, c: P2, r: f64) { self.head("CIRCLE", "HOLE"); e(&mut self.0, &[(10, c[0].to_string()), (20, c[1].to_string()), (40, r.to_string())]) }
    fn arc(&mut self, c: P2, r: f64, a: f64, b: f64) { self.head("ARC", "OUT"); e(&mut self.0, &[(10, c[0].to_string()), (20, c[1].to_string()), (40, r.to_string()), (50, a.to_string()), (51, b.to_string())]) }
    fn poly(&mut self, v: &[(f64, f64, f64)], cl: bool) { self.head("LWPOLYLINE", "POCKET"); e(&mut self.0, &[(90, v.len().to_string()), (70, (cl as i32).to_string())]); for p in v { e(&mut self.0, &[(10, p.0.to_string()), (20, p.1.to_string()), (42, p.2.to_string())]) } }
    fn cam(&self) -> Cam { let mut c = Cam::new(); c.open("t.dxf", format!("{}0\nENDSEC\n0\nEOF\n", self.0).as_bytes()).unwrap(); c }
}
/// 둥근 네모 (모서리 r)
fn rrect(x0: f64, y0: f64, x1: f64, y1: f64, r: f64) -> Vec<(f64, f64, f64)> {
    let b = (std::f64::consts::PI / 8.0).tan();
    vec![(x0 + r, y0, 0.0), (x1 - r, y0, b), (x1, y0 + r, 0.0), (x1, y1 - r, b), (x1 - r, y1, 0.0), (x0 + r, y1, b), (x0, y1 - r, 0.0), (x0, y0 + r, b)]
}
fn tool(no: u32, kind: &str, d: f64) -> Tool { Tool { no, kind: kind.into(), d, r: if kind == "bull" { 1.0 } else { 0.0 }, angle: if kind == "drill" { 118.0 } else { 90.0 }, fl: 60.0, ..Default::default() } }
fn proj(stock: [f64; 4], thick: f64, post: &str) -> Project {
    Project { stock, thick, machine: Machine { post: post.into(), rpm_max: 18000.0, ..Default::default() },
        tools: vec![tool(1, "flat", 8.0), tool(2, "ball", 6.0), tool(3, "chamfer", 10.0), tool(4, "drill", 5.0), tool(5, "flat", 2.0), tool(6, "bull", 8.0), tool(7, "ball", 2.0), tool(8, "face", 50.0), tool(9, "tap", 6.0)], ..Default::default() }
}
fn ch(c: &Cam, i: usize) -> ChainRef { let v: Value = serde_json::from_str(&c.chain(i).unwrap()).unwrap(); ChainRef { ids: v["ids"].as_array().unwrap().iter().map(|x| x.as_str().unwrap().into()).collect(), rev: false, z: 0.0 } }
fn run(c: &mut Cam, p: &Project) -> Value {
    for o in &p.ops { let t = std::time::Instant::now(); let r = c.compute(p, o).unwrap_or_else(|e| panic!("OP{} {}: {e}", o.id, o.kind)); println!("OP{} {} 이동 {} 알림 {} ({:.1} s)", o.id, o.kind, r["n"], r["warn"], t.elapsed().as_secs_f64()); }
    let r = c.post(p).unwrap();
    println!("시간 {:.0} s, NC {} 줄, 알림 {}", r["time"].as_f64().unwrap(), r["files"][0]["text"].as_str().unwrap().lines().count(), r["warn"]);
    assert_eq!(r["warn"].as_array().unwrap().len(), 0, "{}", r["warn"]);
    let k = c.check(p).unwrap();
    println!("검사 {k}");
    k
}
fn good(k: &Value) { assert!(k["ok"].as_bool().unwrap(), "{k}"); }

fn dogbone() -> D {
    // ASTM D638 Type I: 165 x 19, 평행부 57 x 13, R76
    let (lo, wo, w, l, r) = (165.0f64, 19.0f64, 13.0f64, 57.0f64, 76.0f64);
    let mut d = D::new();
    let dy = (wo - w) / 2.0;
    let a = ((r - dy) / r).acos();
    let dx = r * a.sin();
    let (cx, cy) = (lo / 2.0, wo / 2.0);
    for s in [1.0, -1.0] {
        d.line([cx - l / 2.0, cy + s * w / 2.0], [cx + l / 2.0, cy + s * w / 2.0]);
        for t in [1.0, -1.0] {
            let c = [cx + t * l / 2.0, cy + s * (w / 2.0 + r)];
            let g = a.to_degrees();
            let base = if s > 0.0 { 270.0 } else { 90.0 };
            let (p, q) = if s * t > 0.0 { (base, base + g) } else { (base - g, base) };
            d.arc(c, r, p, q);
            d.line([cx + t * (l / 2.0 + dx), cy + s * wo / 2.0], [cx + t * lo / 2.0, cy + s * wo / 2.0]);
        }
    }
    for t in [1.0, -1.0] { d.line([cx + t * lo / 2.0, 0.0], [cx + t * lo / 2.0, wo]) }
    d
}

/// 조각기 시험은 프로그램이 제안하는 조건으로 한다 (공구 부하 경고가 나지 않아야 함)
fn tune(p: &mut Project) {
    let c: Vec<_> = p.ops.iter().map(|o| camcore::cond::suggest(p, p.tool(o.tool).unwrap(), o)).collect();
    for (o, c) in p.ops.iter_mut().zip(c) { (o.s, o.f, o.fp) = (c.s, c.f, c.fp); if o.kind != "drill" { o.step = o.step.min(c.step) } }
}

#[test]
fn d638_router() {
    let mut c = dogbone().cam();
    let k = ch(&c, 0);
    assert_eq!(k.ids.len(), 12);
    let mut p = proj([-10.0, -10.0, 175.0, 29.0], 4.0, "richauto");
    p.origin = [-10.0, -10.0];
    p.ops = vec![Op { id: 1, tool: 5, chains: vec![k], depth: -4.2, step: 1.0, finish: 0.2, tabs: 4, tab_w: 4.0, tab_h: 0.8, safe: 20.0, coolant: false, lead: 1.0, ..Default::default() }];
    p.material = "gfrp".into();
    p.tools[4].fl = 12.0;
    tune(&mut p);
    good(&run(&mut c, &p));
    assert_eq!(c.files().len(), 1);
    // 원호가 원호로 나가야 한다
    assert!(c.files()[0].2.lines().count() < 700 && c.files()[0].2.contains("G02") && c.files()[0].2.contains("G03"));
}

fn plate() -> D {
    let mut d = D::new();
    d.poly(&rrect(0.0, 0.0, 120.0, 80.0, 6.0), true); // 0 외곽
    d.poly(&rrect(15.0, 15.0, 70.0, 65.0, 6.0), true); // 1 포켓
    d.circle([42.0, 40.0], 8.0); // 2 섬
    d.poly(&[(85.0, 30.0, 0.0), (85.0, 50.0, -1.0), (97.0, 50.0, 0.0), (97.0, 30.0, -1.0)], true); // 3 장공 (시계 방향)
    for q in [[8.0, 8.0], [112.0, 8.0], [112.0, 72.0], [8.0, 72.0]] { d.circle(q, 2.5) }
    d
}

#[test]
fn plate_mct() {
    let mut c = plate().cam();
    let (o, pk, isl, sl) = (ch(&c, 0), ch(&c, 1), ch(&c, 2), ch(&c, 3));
    let mut p = proj([-5.0, -5.0, 125.0, 85.0], 20.0, "fanuc");
    p.name = "예제 PLATE-1".into();
    let holes = vec![[8.0, 8.0], [112.0, 8.0], [112.0, 72.0], [8.0, 72.0]];
    p.ops = vec![
        Op { id: 1, kind: "face".into(), tool: 8, depth: -0.5, step: 1.0, over: 35.0, ..Default::default() },
        Op { id: 2, kind: "pocket".into(), tool: 1, chains: vec![pk.clone(), isl.clone()], top: -0.5, depth: -8.0, step: 2.0, over: 3.2, finish: 0.2, ..Default::default() },
        Op { id: 3, kind: "pocket".into(), tool: 1, method: "zigzag".into(), chains: vec![sl], top: -0.5, depth: -12.0, step: 2.0, over: 3.2, ..Default::default() },
        Op { id: 4, kind: "contour".into(), tool: 1, chains: vec![o.clone()], top: -0.5, depth: -14.0, step: 3.0, finish: 0.2, ..Default::default() },
        Op { id: 5, kind: "chamfer".into(), tool: 3, side: "out".into(), chains: vec![o], top: -0.5, width: 0.5, tip: 1.0, ..Default::default() },
        Op { id: 6, kind: "chamfer".into(), tool: 3, side: "in".into(), chains: vec![pk], top: -0.5, width: 0.5, tip: 1.0, ..Default::default() },
        Op { id: 7, kind: "drill".into(), tool: 4, cycle: "peck".into(), points: holes.clone(), top: -0.5, depth: -20.0, through: true, peck: 3.0, f: 200.0, ..Default::default() },
    ];
    let k = run(&mut c, &p);
    good(&k);
    assert!(k["check"]["left_area"].as_f64().unwrap() < 0.5, "{k}");
    let nc = &c.files()[0].2;
    assert!(nc.contains("G98 G83") && nc.contains("O0001 (PLATE-1)") && nc.is_ascii());
    assert!(!nc.lines().any(|l| l.matches('(').count() > 1));
    // 같은 도면을 조각기용으로도
    p.machine.post = "richauto".into();
    tune(&mut p);
    good(&run(&mut c, &p));
    assert_eq!(c.files().len(), 4);
}

#[test]
fn conventional_and_open() {
    let mut d = D::new();
    d.line([0.0, 0.0], [50.0, 0.0]);
    d.arc([50.0, 20.0], 20.0, 270.0, 0.0);
    d.line([70.0, 20.0], [70.0, 50.0]);
    let mut c = d.cam();
    let k = ch(&c, 1);
    assert_eq!(k.ids.len(), 3);
    let mut p = proj([-20.0, -20.0, 90.0, 60.0], 10.0, "fanuc");
    let mut id = 0;
    for side in ["left", "right"] { for climb in [true, false] {
        id += 1;
        p.ops = vec![Op { id, side: side.into(), climb, chains: vec![k.clone()], depth: -4.0, passes: 2, finish: 0.2, ..Default::default() }];
        good(&run(&mut c, &p));
    } }
}

#[test]
fn taper_walls() {
    let mut c = plate().cam();
    let (o, pk, isl) = (ch(&c, 0), ch(&c, 1), ch(&c, 2));
    let mut p = proj([-15.0, -15.0, 135.0, 95.0], 20.0, "fanuc");
    let base = Op { kind: "taper".into(), depth: -6.0, step: 1.5, peck: 0.3, taper: 5.0, over: 3.0, leave: 0.2, ..Default::default() };
    p.ops = vec![Op { id: 1, tool: 6, side: "in".into(), chains: vec![pk, isl], ..base.clone() }, Op { id: 2, tool: 1, side: "out".into(), chains: vec![o], ..base }];
    good(&run(&mut c, &p));
}

/// 상자 위에 반구 하나 + 구멍 있는 시험 입체 (STL)
fn dome_stl() -> Vec<u8> {
    let mut t: Vec<[[f32; 3]; 3]> = vec![];
    let mut q = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| { t.push([a, b, c]); t.push([a, c, d]) };
    let (w, h, b) = (60.0, 50.0, 5.0);
    q([0., 0., 0.], [0., h, 0.], [w, h, 0.], [w, 0., 0.]);
    q([0., 0., b], [w, 0., b], [w, h, b], [0., h, b]);
    q([0., 0., 0.], [w, 0., 0.], [w, 0., b], [0., 0., b]);
    q([w, 0., 0.], [w, h, 0.], [w, h, b], [w, 0., b]);
    q([w, h, 0.], [0., h, 0.], [0., h, b], [w, h, b]);
    q([0., h, 0.], [0., 0., 0.], [0., 0., b], [0., h, b]);
    let n = 120;
    let m = 40;
    let pt = |i: usize, j: usize| { let (a, e) = (i as f32 / n as f32 * std::f32::consts::TAU, j as f32 / m as f32 * std::f32::consts::FRAC_PI_2); [30.0 + 15.0 * e.cos() * a.cos(), 25.0 + 15.0 * e.cos() * a.sin(), b + 15.0 * e.sin()] };
    for i in 0..n { for j in 0..m { q(pt(i, j), pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1)) } }
    let mut o = vec![0u8; 80];
    o.extend((t.len() as u32).to_le_bytes());
    for f in t { o.extend([0u8; 12]); for v in f { for x in v { o.extend(x.to_le_bytes()) } } o.extend([0u8; 2]) }
    o
}

#[test]
fn stl_rough_finish() {
    let mut c = Cam::new();
    let r = c.open("a.stl", &dome_stl()).unwrap();
    assert!((r["bbox"][2].as_f64().unwrap() + 20.0).abs() < 1e-3);
    let mut p = proj([-4.0, -4.0, 64.0, 54.0], 25.0, "fanuc");
    p.ops = vec![
        Op { id: 1, kind: "rough".into(), tool: 1, depth: -15.0, step: 2.0, over: 3.2, leave: 0.3, ..Default::default() },
        Op { id: 2, kind: "waterline".into(), tool: 2, depth: -15.0, step: 0.4, ..Default::default() },
        Op { id: 3, kind: "finish".into(), tool: 2, depth: -15.0, over: 0.3, ..Default::default() },
        Op { id: 4, kind: "finish".into(), tool: 7, depth: -15.0, over: 0.15, rest: 6.0, f: 600.0, ..Default::default() },
    ];
    let k = run(&mut c, &p);
    good(&k);
    // 반구 발치의 오목한 모서리(공구 R 때문에 남는 곳)를 빼면 거의 다 깎여야 한다
    assert!(k["check"]["surf_p95"].as_f64().unwrap() < 0.02 && k["check"]["surf_left"].as_f64().unwrap() < 60.0, "{k}");
}

#[test]
fn wire_surfaces() {
    let mut d = D::new();
    d.line([0.0, 20.0], [60.0, 20.0]); // 0 회전축
    d.poly(&[(10.0, 25.0, 0.0), (30.0, 32.0, 0.0), (50.0, 25.0, 0.0)], false); // 1 단면 (반지름 5→12→5)
    d.poly(&[(100.0, 0.0, 0.0), (100.0, -3.0, 0.41421356), (103.0, -6.0, 0.0), (109.0, -6.0, 0.41421356), (112.0, -3.0, 0.0), (112.0, 0.0, 0.0)], false); // 2 홈 단면
    d.poly(&[(10.0, 60.0, 0.0), (40.0, 60.0, 0.41421356), (55.0, 75.0, 0.0), (55.0, 95.0, 0.0)], false); // 3 길
    d.poly(&rrect(70.0, 10.0, 110.0, 50.0, 8.0), true); // 4
    d.circle([90.0, 30.0], 9.0); // 5
    let mut c = d.cam();
    let r = |c: &Cam, i, z| ChainRef { z, ..ch(c, i) };
    for (k, s, bb) in [
        ("회전", WireSurf { kind: "revolve".into(), chains: vec![r(&c, 1, 0.0), r(&c, 0, 0.0)], ..Default::default() }, [10.0, 8.0, -12.0]),
        ("스윕", WireSurf { kind: "sweep".into(), chains: vec![r(&c, 2, 0.0), r(&c, 3, 0.0)], ..Default::default() }, [10.0, 54.0, -6.0]),
        ("로프트", WireSurf { kind: "loft".into(), chains: vec![r(&c, 4, 0.0), r(&c, 5, -10.0)], ..Default::default() }, [70.0, 10.0, -10.0]),
    ] {
        let v = c.set_surfs(&[s]).unwrap();
        println!("== {k} {v}");
        for i in 0..3 { assert!((v["bbox"][i].as_f64().unwrap() - bb[i]).abs() < 0.02, "{k} {v}") }
        let mut p = proj([-5.0, -10.0, 120.0, 110.0], 20.0, "fanuc");
        let z = bb[2];
        p.ops = vec![
            Op { id: 1, kind: "rough".into(), tool: 2, depth: z, step: 1.5, over: 2.0, leave: 0.2, ..Default::default() },
            Op { id: 2, kind: "finish".into(), tool: 2, depth: z, over: 0.3, cross: true, ..Default::default() },
        ];
        good(&run(&mut c, &p));
    }
}

#[test]
fn dxf_details() {
    // 뒤집힌 원호(코드 230 = -1), 블록, 스플라인, 인치
    let t = "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n0\nSECTION\n2\nBLOCKS\n0\nBLOCK\n2\nB\n10\n0\n20\n0\n0\nCIRCLE\n5\nA1\n8\n0\n10\n1\n20\n0\n40\n0.5\n0\nENDBLK\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nARC\n5\nB1\n8\nL\n10\n-1\n20\n0\n40\n1\n50\n0\n51\n90\n230\n-1\n0\nINSERT\n5\nC1\n8\nL\n2\nB\n10\n10\n20\n0\n41\n-1\n42\n1\n50\n90\n0\nENDSEC\n0\nEOF\n";
    let mut c = Cam::new();
    c.open("a.dxf", t.as_bytes()).unwrap();
    let e = &c.drawing().ents;
    // 뒤집으면 중심 (1,0) 에서 180→90도
    let a = &e[0].path;
    assert!(dist(a.start(), [0.0, 0.0]) < 1e-6 && dist(a.end(), [25.4, 25.4]) < 1e-6, "{a:?}");
    assert!(a.segs[0].bulge < 0.0);
    match &e[1].kind { dxf::Kind::Circle { c, r } => assert!(dist(*c, [254.0, -25.4]) < 1e-6 && (r - 12.7).abs() < 1e-9, "{c:?}"), k => panic!("{k:?}") }
    assert_eq!(e[1].layer, "L");
    assert_eq!(e[1].handle, "C1/A1");
}

/// 화면의 예제 도면을 만든다: SAMPLES=1 cargo test samples
#[test]
fn samples() {
    if std::env::var("SAMPLES").is_err() { return }
    let w = |n: &str, d: D| std::fs::write(format!("samples/{n}.dxf"), format!("{}0\nENDSEC\n0\nEOF\n", d.0)).unwrap();
    w("plate", plate());
    w("dogbone", dogbone());
    let mut d = D::new();
    d.line([5.0, 20.0], [65.0, 20.0]);
    d.poly(&[(12.0, 24.0, 0.0), (35.0, 31.0, 0.0), (58.0, 24.0, 0.0)], false);
    d.poly(&[(90.0, 40.0, 0.0), (90.0, 38.0, 0.41421356), (93.0, 35.0, 0.0), (95.0, 35.0, 0.41421356), (98.0, 38.0, 0.0), (98.0, 40.0, 0.0)], false);
    d.poly(&[(8.0, 45.0, 0.0), (50.0, 45.0, 0.41421356), (62.0, 57.0, 0.0), (62.0, 72.0, 0.0)], false);
    w("groove", d);
}

#[test]
fn overload_warns() {
    let mut c = dogbone().cam();
    let k = ch(&c, 0);
    let mut p = proj([-10.0, -10.0, 175.0, 29.0], 4.0, "richauto");
    p.material = "gfrp".into();
    p.tools[4].fl = 12.0;
    let mut o = Op { id: 1, tool: 5, chains: vec![k], depth: -4.0, safe: 20.0, coolant: false, ..Default::default() };
    let s = camcore::cond::suggest(&p, p.tool(5).unwrap(), &o);
    (o.s, o.f, o.fp, o.step) = (s.s, s.f, s.fp, s.step);
    p.ops = vec![o.clone()];
    assert!(camcore::cond::load(&p, p.tool(5).unwrap(), &o).unwrap() <= 0.75);
    c.compute(&p, &o).unwrap();
    assert!(c.post(&p).unwrap()["warn"].as_array().unwrap().is_empty());
    (o.f, o.step) = (o.f * 3.0, 4.0);
    p.ops = vec![o.clone()];
    c.compute(&p, &o).unwrap();
    assert!(c.post(&p).unwrap()["warn"].to_string().contains("공구 부하"));
}

#[test]
fn mill_power_follows_spindle_speed() {
    // DNM 4500: 연속 11 kW, 낮은 회전수에서는 토크 한도로 줄어든다
    let mut p = proj([0.0, 0.0, 100.0, 60.0], 20.0, "fanuc");
    assert_eq!(p.machine.travel, [800.0, 450.0, 510.0]);
    p.material = "s45c".into();
    let no = p.tools.iter().find(|t| t.kind == "face").unwrap().no;
    let mut o = Op { id: 1, tool: no, kind: "face".into(), depth: -3.0, ..Default::default() };
    let s = camcore::cond::suggest(&p, p.tool(no).unwrap(), &o);
    (o.s, o.f, o.step, o.over) = (s.s, s.f, s.step, s.over);
    assert!(camcore::cond::over(&p, p.tool(no).unwrap(), &o).is_none(), "{s:?}");
    o.f *= 4.0;
    assert!(camcore::cond::over(&p, p.tool(no).unwrap(), &o).unwrap().contains("동력"));
}

#[test]
fn round_corners_keeps_narrow_ways() {
    use camcore::{geom::{Path, Seg}, ops2d::round_corners};
    let poly = |v: &[[f64; 2]]| Path { segs: (0..v.len()).map(|i| Seg::line(v[i], v[(i + 1) % v.len()])).collect(), closed: true };
    let sq = poly(&[[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]]);
    let r = round_corners(&[sq], 4.2, 5.0).unwrap();
    assert!((r[0].area() - (1200.0 - 25.0 * (4.0 - std::f64::consts::PI))).abs() < 0.01, "{}", r[0].area());
    // 두 방 사이 폭 9 짧은 길목: 4.2 로는 지나가고 5.0 으로는 막힌다
    let two = poly(&[[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [22.0, 10.0], [22.0, 0.0], [42.0, 0.0], [42.0, 30.0], [22.0, 30.0], [22.0, 19.0], [20.0, 19.0], [20.0, 30.0], [0.0, 30.0]]);
    assert!(round_corners(&[two], 4.2, 5.0).is_err());
}

#[test]
fn metre_drawing_keeps_numbers() {
    let dxf = |u: i32| format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n{u}\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nLINE\n5\nA1\n8\n0\n10\n0\n20\n0\n11\n40\n21\n0\n0\nENDSEC\n0\nEOF\n");
    for (u, len, metre) in [(4, 40.0, false), (6, 40.0, true), (1, 1016.0, false)] {
        let mut c = Cam::new();
        let v = c.open("a.dxf", dxf(u).as_bytes()).unwrap();
        assert!((v["bbox"][2].as_f64().unwrap() - len).abs() < 1e-9, "{u}: {v}");
        assert_eq!(v["metre"], metre);
    }
}

fn holes(ds: &[(P2, f64)]) -> D { let mut d = D::new(); for (c, r) in ds { d.circle(*c, *r) } d }

#[test]
fn bore_mill() {
    for post in ["fanuc", "richauto"] {
        for (dia, tool, finish, through) in [(9.0, 1, 0.0, true), (12.0, 1, 0.2, true), (30.0, 1, 0.2, false), (20.0, 6, 0.0, false)] {
            let mut c = holes(&[([20.0, 20.0], dia / 2.0), ([60.0, 20.0], dia / 2.0)]).cam();
            let mut p = proj([0.0, 0.0, 80.0, 40.0], 12.0, post);
            p.ops = vec![Op { id: 1, kind: "bore".into(), tool, points: vec![[60.0, 20.0], [20.0, 20.0]], bore: dia, depth: if through { -12.0 } else { -7.0 }, through, step: 1.5, over: 3.0, finish, f: 400.0, ..Default::default() }];
            let k = run(&mut c, &p);
            good(&k);
            // 구멍 선에 걸친 격자 칸 몇 개는 남은 것으로 셀 수 있다. 코너R 1 공구는 바닥 둘레 1 mm 고리에 살이 남는다
            let ok = if tool == 6 { 2.0 * std::f64::consts::PI * (10.0 * 10.0 - 9.0 * 9.0) } else { 0.4 };
            assert!(k["check"]["left_area"].as_f64().unwrap() < ok, "{post} Ø{dia}: {k}");
        }
    }
    let mut c = holes(&[([20.0, 20.0], 4.0)]).cam();
    let p = proj([0.0, 0.0, 40.0, 40.0], 12.0, "fanuc");
    let o = Op { id: 1, kind: "bore".into(), points: vec![[20.0, 20.0]], bore: 8.0, ..Default::default() };
    assert!(c.compute(&p, &o).unwrap_err().contains("더 가는 공구"));
}

/// M12x1.75: NC 를 다시 읽어 회전각과 높이가 피치대로 맞물리는지, 밑구멍이 없으면 충돌로 잡는지
#[test]
fn thread_mill() {
    for post in ["fanuc", "richauto"] {
        for (side, climb) in [("right", true), ("right", false), ("left", true)] {
            let mut c = holes(&[([20.0, 20.0], 5.0)]).cam();
            let mut p = proj([0.0, 0.0, 40.0, 40.0], 20.0, post);
            p.tools.push(tool(10, "thread", 8.0));
            let pre = Op { id: 1, kind: "bore".into(), tool: 5, points: vec![[20.0, 20.0]], bore: 10.2, depth: -20.0, through: true, step: if post == "richauto" { 0.25 } else { 1.0 }, over: 1.0, f: if post == "richauto" { 100.0 } else { 200.0 }, ..Default::default() };
            let th = Op { id: 2, kind: "thread".into(), tool: 10, points: vec![[20.0, 20.0]], bore: 12.0, pitch: 1.75, depth: -15.0, passes: 3, side: side.into(), climb, f: 200.0, ..Default::default() };
            p.ops = vec![pre, th.clone()];
            good(&run(&mut c, &p));
            let mut sum = (0.0f64, 0.0f64);
            for s in &c.parsed().unwrap().st {
                let (a, b) = ([s.a[0] - 20.0, s.a[1] - 20.0], [s.b[0] - 20.0, s.b[1] - 20.0]);
                let on = |v: [f64; 2]| (v[0].hypot(v[1]) - 2.0).abs() < 0.004;
                if s.op == 2 && on(a) && on(b) && (s.a[2] - s.b[2]).abs() > 1e-4 {
                    sum.0 += (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]);
                    sum.1 += s.b[2] - s.a[2];
                }
            }
            let got = sum.1 / sum.0 * std::f64::consts::TAU;
            assert!(sum.0.abs() > 30.0 && (got - if side == "left" { -1.75 } else { 1.75 }).abs() < 0.005, "{post} {side} {climb}: 피치 {got}, 각 {}", sum.0);
            assert_eq!(sum.0 > 0.0, climb);
            p.ops = vec![th];
            c.compute(&p, &p.ops[0]).unwrap();
            c.post(&p).unwrap();
            // 아래에서 올라오며 깎을 때만 급속 하강이 걸린다. 내려가며 깎는 방향은 알림으로만 알린다
            if (side == "right") == climb { assert!(c.check(&p).unwrap()["crash_n"].as_u64().unwrap() > 0) }
        }
    }
}

/// 절삭 분석: 곧은 홈(지름만큼 물림)에서 잰 값이 손계산(Sandvik 식 + Kienzle)과 같은지
#[test]
fn engage_slot_hand_calc() {
    let mut d = D::new();
    d.line([10.0, 20.0], [90.0, 20.0]);
    let mut c = d.cam();
    let mut p = proj([0.0, 0.0, 100.0, 40.0], 10.0, "fanuc");
    p.ops = vec![Op { id: 1, kind: "engrave".into(), tool: 1, chains: vec![ch(&c, 0)], depth: -2.0, step: 2.0, s: 4000.0, f: 800.0, ..Default::default() }];
    run(&mut c, &p);
    let a = c.analyze(&p).unwrap();
    let mid: Vec<_> = a.rows.iter().filter(|r| r.kind == "cut" && r.len > 20.0).collect();
    assert!(!mid.is_empty(), "{:?}", a.rows);
    let r = mid[0];
    let (fz, hm) = (800.0 / (4000.0 * 4.0), 2.0 * 0.05 / std::f64::consts::PI);
    let kc = 700.0 * hm.powf(-0.25);
    let mrr = 2.0 * 8.0 * 800.0 / 1000.0;
    let pw = mrr * kc / 60000.0;
    println!("{r:?}\n손계산 hm {hm:.4} kc {kc:.1} mrr {mrr:.2} P {pw:.3}");
    let near = |v: f64, w: f64, tol: f64| (v - w).abs() <= tol * w.abs().max(1e-9);
    assert!(near(r.ap, 2.0, 0.03) && near(r.ae, 8.0, 0.03), "ap {} ae {}", r.ap, r.ae);
    assert!(near(r.fz, fz, 1e-6) && near(r.hm, hm, 0.03) && near(r.kc, kc, 0.02));
    assert!(near(r.mrr, mrr, 0.04) && near(r.power, pw, 0.05), "mrr {} P {}", r.mrr, r.power);
    assert_eq!(a.ops[0].entry_plunge + a.ops[0].entry_ramp + a.ops[0].entry_helix + a.ops[0].entry_arc + a.ops[0].entry_line, 1);
}

/// 3D 면: 황삭이 남긴 계단 때문에 정삭 공구가 실제로 물리는 두께가 남긴 살(leave)보다 두껍게 잡히는지
#[test]
fn engage_3d_after_rough() {
    let mut c = Cam::new();
    c.open("a.stl", &dome_stl()).unwrap();
    let mut p = proj([-4.0, -4.0, 64.0, 54.0], 25.0, "fanuc");
    p.ops = vec![
        Op { id: 1, kind: "rough".into(), tool: 1, depth: -15.0, step: 2.0, over: 3.2, leave: 0.3, ..Default::default() },
        Op { id: 2, kind: "finish".into(), tool: 2, depth: -15.0, over: 0.3, ..Default::default() },
    ];
    run(&mut c, &p);
    let a = c.analyze(&p).unwrap();
    for o in &a.ops { println!("{o:?}") }
    let (r, f) = (&a.ops[0], &a.ops[1]);
    assert!((r.ap_max - 2.0).abs() < 0.3 || r.ap_max <= 2.3, "황삭 ap {}", r.ap_max);
    // 남긴 살은 0.3 이지만 황삭 계단(2 mm)·반구 발치 오목 모서리에서는 정삭 공구가 훨씬 두껍게 문다
    assert!(f.ap_max > 0.6 && f.ap_max < 4.0 && f.over_step_lines > 0, "정삭 ap {}", f.ap_max);
    assert!(a.warn.iter().any(|w| w.contains("정삭 공구가")), "{:?}", a.warn);
    assert!(f.vol > 0.0 && f.force_max > 0.0);
}

/// 밖의 엔진이 낸 긴 직선이 원호로 바뀌면서 벽 쪽으로 부풀지 않는지 (R19.67 로 0.36 mm 부풀던 것)
#[test]
fn long_straight_is_not_bowed() {
    let p = [[43.734, 16.121], [45.661, 20.771], [45.79, 28.26], [45.384, 30.318], [44.046, 33.546]];
    let far = camcore::geom::fit_path(&p, 0.003, 0.02).iter().flat_map(|s| (0..=20).map(|k| s.at(k as f64 / 20.0)).collect::<Vec<_>>()).map(|q| q[0]).fold(0.0, f64::max);
    assert!(far < 45.79 + 0.021, "{far}");
    let c: Vec<_> = (0..=90).map(|k| { let a = (k as f64 * 2.0).to_radians(); [10.0 * a.cos(), 10.0 * a.sin()] }).collect();
    assert_eq!(camcore::geom::fit_path(&c, 0.003, 0.02).len(), 1);
}
