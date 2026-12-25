//! DXF 읽기 — CAM 용. 원호는 원호로, 핸들(코드 5)과 레이어를 그대로 가져온다. 단위는 mm 로 맞춘다.
use crate::geom::*;
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    Line,
    Arc,
    Circle { c: P2, r: f64 },
    Poly,
    Point(P2),
    Text { p: P2, h: f64, ang: f64, s: String },
}

#[derive(Clone, Debug)]
pub struct Ent {
    pub handle: String,
    pub layer: String,
    pub color: i32,
    pub kind: Kind,
    pub path: Path,
}

#[derive(Default, Debug)]
pub struct Drawing {
    pub ents: Vec<Ent>,
    pub layers: Vec<(String, i32, bool)>,
    pub skipped: HashMap<String, usize>,
    pub unit: f64,
    pub metre: bool,
}

type Tag = (i32, String);

/// 이동·회전·축척 (블록 놓기)
#[derive(Clone, Copy)]
struct Xf([f64; 6]);
impl Xf {
    fn ap(&self, p: P2) -> P2 {
        let m = &self.0;
        [m[0] * p[0] + m[1] * p[1] + m[2], m[3] * p[0] + m[4] * p[1] + m[5]]
    }
    fn mul(&self, o: &Xf) -> Xf {
        let (a, b) = (&self.0, &o.0);
        Xf([a[0] * b[0] + a[1] * b[3], a[0] * b[1] + a[1] * b[4], a[0] * b[2] + a[1] * b[5] + a[2],
            a[3] * b[0] + a[4] * b[3], a[3] * b[1] + a[4] * b[4], a[3] * b[2] + a[4] * b[5] + a[5]])
    }
    fn det(&self) -> f64 { self.0[0] * self.0[4] - self.0[1] * self.0[3] }
    fn scale(&self) -> f64 { self.det().abs().sqrt() }
    /// 모양이 찌그러지지 않는지 (원이 원으로 남는지)
    fn uniform(&self) -> bool {
        let m = &self.0;
        let (a, b) = (m[0].hypot(m[3]), m[1].hypot(m[4]));
        (a - b).abs() < 1e-6 * a.max(b) && (m[0] * m[1] + m[3] * m[4]).abs() < 1e-6 * a * b
    }
    fn path(&self, p: &Path) -> Path {
        if self.uniform() {
            let g = self.det().signum();
            Path { segs: p.segs.iter().map(|s| Seg { a: self.ap(s.a), b: self.ap(s.b), bulge: s.bulge * g }).collect(), closed: p.closed }
        } else {
            let v: Vec<P2> = p.flatten(0.002).into_iter().map(|q| self.ap(q)).collect();
            Path { segs: fit_arcs(&v, 0.003), closed: p.closed }
        }
    }
}

fn decode(b: &[u8]) -> String {
    match std::str::from_utf8(b) {
        Ok(s) => s.trim_start_matches('\u{feff}').to_string(),
        // 옛 한글 DXF 는 cp949
        Err(_) => encoding_rs::EUC_KR.decode(b).0.into_owned(),
    }
}

pub fn parse(bytes: &[u8]) -> Result<Drawing, String> {
    if bytes.starts_with(b"AutoCAD Binary DXF") {
        return Err("이진 DXF 는 읽지 못합니다. ASCII DXF 로 저장해 주십시오.".into());
    }
    let s = decode(bytes);
    let mut it = s.lines();
    let mut t: Vec<Tag> = Vec::new();
    while let (Some(c), Some(v)) = (it.next(), it.next()) {
        match c.trim().parse::<i32>() {
            Ok(c) => t.push((c, v.trim_end_matches('\r').trim().to_string())),
            Err(_) => return Err("DXF 짝(코드·값)이 어긋났습니다.".into()),
        }
    }
    let mut d = Drawing { unit: 1.0, ..Default::default() };
    // 단위
    for w in t.windows(2) {
        if w[0].1 == "$INSUNITS" {
            d.unit = match w[1].1.parse::<i32>().unwrap_or(4) { 1 => 25.4, 2 => 304.8, 5 => 10.0, _ => 1.0 };
            // 단위만 m 로 저장되고 숫자는 mm 인 도면이 많다. 1000배로 키우지 않고 숫자 그대로 읽은 뒤 알린다
            d.metre = w[1].1.trim() == "6";
        }
    }
    let mut sec = String::new();
    let mut blocks: HashMap<String, (P2, Vec<Vec<Tag>>)> = HashMap::new();
    let mut cur_block: Option<String> = None;
    let mut ents: Vec<Vec<Tag>> = Vec::new();
    let mut i = 0;
    while i < t.len() {
        if t[i].0 != 0 { i += 1; continue }
        let mut j = i + 1;
        while j < t.len() && t[j].0 != 0 { j += 1 }
        let g = &t[i..j];
        match (g[0].1.as_str(), sec.as_str()) {
            ("SECTION", _) => sec = g.iter().find(|x| x.0 == 2).map(|x| x.1.clone()).unwrap_or_default(),
            ("ENDSEC", _) => sec.clear(),
            ("LAYER", "TABLES") => {
                let n = gs(g, 2);
                let c = gi(g, 62, 7);
                let fl = gi(g, 70, 0);
                d.layers.push((n, c.abs(), c >= 0 && fl & 1 == 0));
            }
            ("BLOCK", "BLOCKS") => {
                let n = gs(g, 2);
                blocks.insert(n.clone(), ([gf(g, 10), gf(g, 20)], vec![]));
                cur_block = Some(n);
            }
            ("ENDBLK", _) => cur_block = None,
            (_, "BLOCKS") => if let Some(b) = cur_block.as_ref().and_then(|n| blocks.get_mut(n)) { b.1.push(g.to_vec()) },
            (_, "ENTITIES") => ents.push(g.to_vec()),
            _ => {}
        }
        i = j;
    }
    let u = Xf([d.unit, 0.0, 0.0, 0.0, d.unit, 0.0]);
    emit(&ents, &u, &blocks, &mut d, None, "", 0);
    for e in &d.ents {
        if !d.layers.iter().any(|l| l.0 == e.layer) {
            d.layers.push((e.layer.clone(), 7, true));
        }
    }
    // 핸들이 없는 도면(R12)은 차례 번호를 쓴다
    let mut seen = HashMap::new();
    for (i, e) in d.ents.iter_mut().enumerate() {
        if e.handle.is_empty() { e.handle = format!("#{}", i + 1) }
        let n = seen.entry(e.handle.clone()).or_insert(0);
        *n += 1;
        if *n > 1 { e.handle = format!("{}~{}", e.handle, n) }
    }
    Ok(d)
}

fn gs(g: &[Tag], c: i32) -> String { g.iter().find(|x| x.0 == c).map(|x| x.1.clone()).unwrap_or_default() }
fn gf(g: &[Tag], c: i32) -> f64 { gfo(g, c, 0.0) }
fn gfo(g: &[Tag], c: i32, d: f64) -> f64 { g.iter().find(|x| x.0 == c).and_then(|x| x.1.parse().ok()).unwrap_or(d) }
fn gi(g: &[Tag], c: i32, d: i32) -> i32 { g.iter().find(|x| x.0 == c).and_then(|x| x.1.parse().ok()).unwrap_or(d) }
fn ga(g: &[Tag], c: i32) -> Vec<f64> { g.iter().filter(|x| x.0 == c).filter_map(|x| x.1.parse().ok()).collect() }

fn emit(list: &[Vec<Tag>], xf: &Xf, blocks: &HashMap<String, (P2, Vec<Vec<Tag>>)>, d: &mut Drawing, parent: Option<(&str, i32)>, hpre: &str, depth: usize) {
    let mut k = 0;
    while k < list.len() {
        let g = &list[k];
        k += 1;
        let ty = g[0].1.as_str();
        if gi(g, 67, 0) == 1 || gi(g, 60, 0) == 1 { continue }
        let mut layer = gs(g, 8);
        let mut color = gi(g, 62, 256);
        if let Some((pl, pc)) = parent {
            if layer == "0" { layer = pl.to_string() }
            if color == 0 { color = pc }
        }
        if layer.is_empty() { layer = "0".into() }
        let h = format!("{hpre}{}", gs(g, 5));
        // 아래를 보는 도면(코드 230 = -1)은 X 가 뒤집혀 있다
        let flip = gfo(g, 230, 1.0) < 0.0 && !matches!(ty, "LINE" | "POINT" | "ELLIPSE" | "SPLINE");
        let x = if flip { xf.mul(&Xf([-1.0, 0.0, 0.0, 0.0, 1.0, 0.0])) } else { *xf };
        let mut push = |kind: Kind, path: Path| d.ents.push(Ent { handle: h.clone(), layer: layer.clone(), color, kind, path });
        match ty {
            "LINE" => {
                let s = Seg::line(x.ap([gf(g, 10), gf(g, 20)]), x.ap([gf(g, 11), gf(g, 21)]));
                if dist(s.a, s.b) > 1e-7 { push(Kind::Line, Path { segs: vec![s], closed: false }) }
            }
            "CIRCLE" => {
                let (c, r) = ([gf(g, 10), gf(g, 20)], gf(g, 40));
                if r > 1e-7 {
                    let p = x.path(&Path::circle(c, r));
                    if x.uniform() { push(Kind::Circle { c: x.ap(c), r: r * x.scale() }, p) } else { push(Kind::Poly, p) }
                }
            }
            "ARC" => {
                let (a0, a1) = (gf(g, 50).to_radians(), gf(g, 51).to_radians());
                let mut sw = (a1 - a0).rem_euclid(2.0 * PI);
                if sw < 1e-9 { sw = 2.0 * PI }
                let r = gf(g, 40);
                if r > 1e-7 {
                    let s = Seg::from_arc([gf(g, 10), gf(g, 20)], r, a0, sw);
                    // 반원보다 크면 둘로 둔다
                    let half = |k: f64| Seg::from_arc([gf(g, 10), gf(g, 20)], r, a0 + sw / 2.0 * k, sw / 2.0);
                    let segs = if sw > PI * 0.99 { vec![half(0.0), half(1.0)] } else { vec![s] };
                    push(Kind::Arc, x.path(&Path { segs, closed: sw > 2.0 * PI - 1e-9 }));
                }
            }
            "POINT" => push(Kind::Point(x.ap([gf(g, 10), gf(g, 20)])), Path::default()),
            "LWPOLYLINE" => {
                let mut v: Vec<(P2, f64)> = Vec::new();
                for (c, s) in g {
                    let f = s.parse().unwrap_or(0.0);
                    match c {
                        10 => v.push(([f, 0.0], 0.0)),
                        20 => if let Some(l) = v.last_mut() { l.0[1] = f },
                        42 => if let Some(l) = v.last_mut() { l.1 = f },
                        _ => {}
                    }
                }
                let p = bulge_path(&v, gi(g, 70, 0) & 1 == 1);
                if !p.segs.is_empty() { push(Kind::Poly, x.path(&p)) }
            }
            "POLYLINE" => {
                let mut v = Vec::new();
                while k < list.len() && list[k][0].1 == "VERTEX" {
                    let q = &list[k];
                    if gi(q, 70, 0) & 16 == 0 { v.push(([gf(q, 10), gf(q, 20)], gf(q, 42))) }
                    k += 1;
                }
                if gi(g, 70, 0) & 0x50 != 0 { *d.skipped.entry("POLYLINE 메쉬".into()).or_default() += 1; continue }
                let p = bulge_path(&v, gi(g, 70, 0) & 1 == 1);
                if !p.segs.is_empty() { push(Kind::Poly, x.path(&p)) }
            }
            "SEQEND" | "VERTEX" | "ATTRIB" | "ATTDEF" | "VIEWPORT" => {}
            "ELLIPSE" => {
                let (c, m) = ([gf(g, 10), gf(g, 20)], [gf(g, 11), gf(g, 21)]);
                let q = gfo(g, 40, 1.0) * if gfo(g, 230, 1.0) < 0.0 { -1.0 } else { 1.0 };
                let (t0, mut t1) = (gf(g, 41), gfo(g, 42, 2.0 * PI));
                if t1 <= t0 { t1 += 2.0 * PI }
                let a = m[0].hypot(m[1]);
                let closed = t1 - t0 > 2.0 * PI - 1e-6;
                let n = (((t1 - t0) / (2.0 * (1.0 - (0.001 / (a * x.scale()).max(0.01)).min(0.3)).acos())).ceil() as usize).clamp(24, 3000);
                let v: Vec<P2> = (0..=n).map(|i| {
                    let t = t0 + (t1 - t0) * i as f64 / n as f64;
                    let (cs, sn) = (t.cos(), t.sin());
                    x.ap([c[0] + m[0] * cs - m[1] * q * sn, c[1] + m[1] * cs + m[0] * q * sn])
                }).collect();
                push(Kind::Poly, Path { segs: fit_arcs(&v, 0.003), closed });
            }
            "SPLINE" => {
                let deg = gi(g, 71, 3) as usize;
                let kn = ga(g, 40);
                let (cx, cy, w) = (ga(g, 10), ga(g, 20), ga(g, 41));
                let v = if kn.len() == cx.len() + deg + 1 && cx.len() > deg {
                    spline(deg, &kn, &cx, &cy, &w)
                } else {
                    ga(g, 11).into_iter().zip(ga(g, 21)).map(|(a, b)| [a, b]).collect()
                };
                let v: Vec<P2> = v.into_iter().map(|p| x.ap(p)).collect();
                if v.len() > 1 {
                    let closed = dist(v[0], v[v.len() - 1]) < 1e-6 && v.len() > 3;
                    push(Kind::Poly, Path { segs: fit_arcs(&v, 0.003), closed });
                }
            }
            "TEXT" | "MTEXT" => {
                let s = gs(g, 1);
                let ang = gf(g, 50).to_radians();
                push(Kind::Text { p: x.ap([gf(g, 10), gf(g, 20)]), h: gfo(g, 40, 3.0) * x.scale(), ang, s }, Path::default());
            }
            "INSERT" if depth < 12 => {
                let Some((base, body)) = blocks.get(&gs(g, 2)) else { continue };
                let (sx, sy, a) = (gfo(g, 41, 1.0), gfo(g, 42, 1.0), gf(g, 50).to_radians());
                let (nc, nr) = (gi(g, 70, 1).max(1), gi(g, 71, 1).max(1));
                let (dc, dr) = (gf(g, 44), gf(g, 45));
                for r in 0..nr.min(500) {
                    for c in 0..nc.min(500) {
                        let (ox, oy) = (c as f64 * dc, r as f64 * dr);
                        let m = Xf([a.cos() * sx, -a.sin() * sy, gf(g, 10) + a.cos() * ox - a.sin() * oy, a.sin() * sx, a.cos() * sy, gf(g, 20) + a.sin() * ox + a.cos() * oy]);
                        let m = x.mul(&m).mul(&Xf([1.0, 0.0, -base[0], 0.0, 1.0, -base[1]]));
                        let pre = if nc * nr > 1 { format!("{h}[{r},{c}]/") } else { format!("{h}/") };
                        emit(body, &m, blocks, d, Some((&layer, color)), &pre, depth + 1);
                    }
                }
            }
            _ => *d.skipped.entry(ty.to_string()).or_default() += 1,
        }
    }
}

fn bulge_path(v: &[(P2, f64)], closed: bool) -> Path {
    let mut segs = Vec::new();
    let n = v.len();
    if n < 2 { return Path::default() }
    for i in 0..if closed { n } else { n - 1 } {
        let (a, b) = (v[i], v[(i + 1) % n]);
        if dist(a.0, b.0) > 1e-7 { segs.push(Seg { a: a.0, b: b.0, bulge: if a.1.abs() < 1e-9 { 0.0 } else { a.1 } }) }
    }
    // 닫힘 표시는 없지만 끝이 붙은 것도 닫힌 것으로
    let cl = closed || (segs.len() > 1 && dist(v[0].0, v[n - 1].0) < 1e-6);
    Path { segs, closed: cl }
}

fn spline(p: usize, kn: &[f64], cx: &[f64], cy: &[f64], w: &[f64]) -> Vec<P2> {
    let ev = |u: f64, k: usize| -> P2 {
        let mut d: Vec<[f64; 3]> = (0..=p).map(|j| {
            let i = j + k - p;
            let ww = w.get(i).copied().unwrap_or(1.0);
            [cx[i] * ww, cy[i] * ww, ww]
        }).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let (lo, hi) = (kn[j + k - p], kn[j + 1 + k - r]);
                let a = if hi - lo < 1e-15 { 0.0 } else { (u - lo) / (hi - lo) };
                for q in 0..3 { d[j][q] = (1.0 - a) * d[j - 1][q] + a * d[j][q] }
            }
        }
        [d[p][0] / d[p][2], d[p][1] / d[p][2]]
    };
    let mut out: Vec<P2> = Vec::new();
    for k in p..cx.len() {
        let (a, b) = (kn[k], kn[k + 1]);
        if b - a < 1e-12 { continue }
        if out.is_empty() { out.push(ev(a, k)) }
        // 마디 하나를 활꼴 높이 0.001 까지 나눔
        fn rec(ev: &dyn Fn(f64) -> P2, a: f64, pa: P2, b: f64, pb: P2, dep: usize, out: &mut Vec<P2>) {
            let m = (a + b) / 2.0;
            let pm = ev(m);
            let q = ev(a + (b - a) * 0.27);
            let s = Seg::line(pa, pb);
            if dep >= 3 && (dep > 12 || (s.dist_to(pm) < 0.001 && s.dist_to(q) < 0.001)) { out.push(pb); return }
            rec(ev, a, pa, m, pm, dep + 1, out);
            rec(ev, m, pm, b, pb, dep + 1, out);
        }
        let f = |u: f64| ev(u, k);
        rec(&f, a, f(a), b, f(b), 0, &mut out);
    }
    out
}
