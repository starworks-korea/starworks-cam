//! NC 글 만들기: FANUC(머시닝센터), RichAuto(조각기)
use crate::geom::*;
use crate::model::*;

pub struct Job<'a> { pub op: &'a Op, pub tool: &'a Tool, pub mv: &'a [Mv] }

/// 대문자 ASCII 만, 괄호 없이
fn asc(s: &str) -> String {
    let t: String = s.to_uppercase().chars().filter_map(|c| match c {
        'A'..='Z' | '0'..='9' | ' ' | '.' | '-' | '+' | '=' | '/' | '_' => Some(c),
        ',' | '~' | ':' | '(' | ')' | '[' | ']' => Some('-'),
        _ => None,
    }).collect();
    t.split_whitespace().collect::<Vec<_>>().join(" ")
}
fn num(v: f64) -> String {
    let s = format!("{:.3}", if v.abs() < 5e-4 { 0.0 } else { v });
    let s = s.trim_end_matches('0');
    s.to_string()
}
fn r3(v: f64) -> f64 { (v * 1000.0).round() / 1000.0 }
pub fn kind_en(k: &str) -> &str {
    match k { "contour" => "CONTOUR", "chamfer" => "CHAMFER", "pocket" => "POCKET", "face" => "FACING", "drill" => "DRILL", "bore" => "BORE MILL", "thread" => "THREAD MILL", "vcarve" => "V CARVE", "dyn" => "DYNAMIC POCKET", "slot" => "UNDERCUT SLOT", "engrave" => "ENGRAVE", "taper" => "TAPER WALL", "rough" => "SURF ROUGH", "finish" => "SURF FINISH", "waterline" => "WATERLINE", _ => "OP" }
}
fn tool_en(t: &Tool) -> String {
    let k = match t.kind.as_str() { "ball" => "BALL EM", "bull" => "BULL EM", "face" => "FACE MILL", "chamfer" => "CHAMFER", "spot" => "SPOT DRILL", "drill" => "DRILL", "tap" => "TAP", "thread" => "THREAD MILL", "tslot" => "T-SLOT CUTTER", "dove" => "DOVETAIL CUTTER", _ => "FLAT EM" };
    let mut s = format!("{k} D{}", num(t.d).trim_end_matches('.'));
    if t.kind == "bull" { s += &format!(" R{}", num(t.r)) }
    if t.kind == "tap" { s += &format!(" P{}", num(t.pitch)) }
    s
}

struct W { o: String, p: [f64; 3], g: i32, f: f64, ox: P2, router: bool }
impl W {
    fn ln(&mut self, s: &str) { self.o += s; self.o.push('\n') }
    fn v(&self, a: char, v: f64) -> String { if self.router { format!("{a}{:.3}", if v.abs() < 5e-4 { 0.0 } else { v }) } else { format!("{a}{}", num(v)) } }
    fn code(&mut self, g: i32) -> String { if self.router { format!("G{g:02}") } else if self.g == g { String::new() } else { self.g = g; format!("G{g} ") } }
    fn go(&mut self, g: i32, q: [f64; 3], f: f64) {
        let q = [r3(q[0] - self.ox[0]), r3(q[1] - self.ox[1]), r3(q[2])];
        let mut s = String::new();
        for (k, a) in ['X', 'Y', 'Z'].iter().enumerate() {
            if self.p[k].is_nan() || (q[k] - self.p[k]).abs() > 1e-6 { if !s.is_empty() && !self.router { s.push(' ') } s += &self.v(*a, q[k]) }
        }
        if s.is_empty() { return }
        let mut l = self.code(g) + &s;
        if g != 0 { l += &self.feed(f) }
        self.ln(&l);
        self.p = q;
    }
    fn feed(&mut self, f: f64) -> String {
        let f = f.round();
        if f == self.f { return String::new() }
        self.f = f;
        if self.router { format!("F{f:.1}") } else { format!(" F{f:.0}.") }
    }
    fn arc(&mut self, e: [f64; 3], c: P2, ccw: bool, f: f64) {
        // 지금 자리(반올림한 것)에서 다시 잰다
        let a = [self.p[0] + self.ox[0], self.p[1] + self.ox[1]];
        let z0 = self.p[2];
        let r = dist([e[0], e[1]], c);
        let (a0, a1) = ((a[1] - c[1]).atan2(a[0] - c[0]), (e[1] - c[1]).atan2(e[0] - c[0]));
        let tau = std::f64::consts::TAU;
        let mut sw = if ccw { (a1 - a0).rem_euclid(tau) } else { -(a0 - a1).rem_euclid(tau) };
        if sw.abs() < 1e-3 || sw.abs() > tau - 1e-6 { if dist(a, [e[0], e[1]]) * 3.0 > r * 1e-3 && sw.abs() < 1e-3 { return self.go(1, e, f) } if sw.abs() < 1e-3 && r < 0.01 { return self.go(1, e, f) } }
        if (sw.abs() * r) < 0.01 { return self.go(1, e, f) }
        if sw.abs() > tau - 1e-6 { sw = tau * sw.signum() }
        let helix = (e[2] - z0).abs() > 5e-4;
        // R 을 쓰는 글은 120도 아래로 끊어 반올림 오차가 커지지 않게 한다
        let n = if self.router && helix { (sw.abs() / (2.0 * (1.0 - (0.005 / r).min(0.5)).acos())).ceil() } else { (sw.abs() / 2.0944 - 1e-9).ceil() }.max(1.0) as usize;
        for i in 1..=n {
            let t = i as f64 / n as f64;
            let q = if i == n { e } else { [c[0] + r * (a0 + sw * t).cos(), c[1] + r * (a0 + sw * t).sin(), z0 + (e[2] - z0) * t] };
            if self.router && helix { self.go(1, q, f); continue }
            let q = [r3(q[0] - self.ox[0]), r3(q[1] - self.ox[1]), r3(q[2])];
            if (q[0] - self.p[0]).hypot(q[1] - self.p[1]) < 0.0015 { continue }
            let g = if ccw { 3 } else { 2 };
            let mut l = self.code(g);
            if self.router {
                l += &format!("{}{}I{:.3}J{:.3}", self.v('X', q[0]), self.v('Y', q[1]), c[0] - self.ox[0] - self.p[0], c[1] - self.ox[1] - self.p[1]);
            } else {
                l += &format!("X{} Y{}", num(q[0]), num(q[1]));
                if (q[2] - self.p[2]).abs() > 1e-6 { l += &format!(" Z{}", num(q[2])) }
                l += &format!(" R{}", num(r));
            }
            l += &self.feed(f);
            self.ln(&l);
            self.p = q;
        }
    }
    fn mv(&mut self, m: &Mv) {
        match *m {
            Mv::Rapid(q) => self.go(0, q, 0.0),
            Mv::Line(q, f) => self.go(1, q, f),
            Mv::Arc(e, c, ccw, f) => self.arc(e, c, ccw, f),
            Mv::Hole { .. } => {}
        }
    }
}

fn head(p: &Project) -> Vec<String> {
    let s = p.stock;
    vec![
        format!("STOCK X{} Y{} Z{}", num(s[2] - s[0]), num(s[3] - s[1]), num(p.thick)),
        format!("STOCK FROM X{} Y{} TO X{} Y{}", num(s[0] - p.origin[0]), num(s[1] - p.origin[1]), num(s[2] - p.origin[0]), num(s[3] - p.origin[1])),
        "Z0 = STOCK TOP".into(),
        format!("MATERIAL {}", asc(&p.material)),
    ]
}

pub fn fanuc(p: &Project, jobs: &[Job]) -> String {
    let mut w = W { o: String::new(), p: [f64::NAN; 3], g: -1, f: -1.0, ox: p.origin, router: false };
    w.ln("%");
    w.ln(&format!("O{:04} ({})", p.prog.clamp(1, 9999), asc(&p.name)));
    for l in head(p) { w.ln(&format!("({l})")) }
    let mut seen = vec![];
    for j in jobs { if !seen.contains(&j.tool.no) { seen.push(j.tool.no); w.ln(&format!("(T{:02} = {})", j.tool.no, tool_en(j.tool))) } }
    w.ln("(FIRST RUN - SINGLE BLOCK AND RAPID 25)");
    w.ln("G0 G17 G21 G40 G49 G80 G90");
    let mut n = 10;
    for (i, j) in jobs.iter().enumerate() {
        let t = j.tool;
        let change = i == 0 || jobs[i - 1].tool.no != t.no;
        if change {
            w.ln("");
            w.ln("G91 G28 Z0.");
            w.ln(&format!("N{n} T{} M6", t.no));
            n += 10;
            w.ln(&format!("(==== T{:02} {} ====)", t.no, tool_en(t)));
            w.g = -1;
            w.p = [f64::NAN; 3];
        }
        w.f = -1.0;
        w.ln(&format!("(OP{} {} {})", j.op.id, kind_en(&j.op.kind), asc(&j.op.name)).replace(" )", ")"));
        let first = j.mv.iter().find_map(|m| match m { Mv::Rapid(q) => Some([q[0], q[1]]), Mv::Hole { p, .. } => Some(*p), _ => None }).unwrap_or([0.0, 0.0]);
        let s = j.op.s.min(p.machine.rpm_max).round();
        if change {
            let q = [r3(first[0] - p.origin[0]), r3(first[1] - p.origin[1])];
            w.ln(&format!("G0 G90 G54 X{} Y{} S{s:.0} M3", num(q[0]), num(q[1])));
            w.ln(&format!("G43 H{} Z{}{}", t.no, num(j.op.safe), if j.op.coolant { " M8" } else { "" }));
            w.g = 0;
            w.p = [q[0], q[1], r3(j.op.safe)];
            if let Some(k) = jobs[i..].iter().find(|k| k.tool.no != t.no) { w.ln(&format!("T{}", k.tool.no)) }
        } else {
            w.ln(&format!("S{s:.0} M3"));
            w.ln(if j.op.coolant { "M8" } else { "M9" });
            let z = w.p[2].max(j.op.safe);
            w.g = -1;
            let q = w.p;
            w.go(0, [q[0] + p.origin[0], q[1] + p.origin[1], z], 0.0);
            w.go(0, [first[0], first[1], z], 0.0);
        }
        let holes: Vec<_> = j.mv.iter().filter_map(|m| if let Mv::Hole { p, r, z } = m { Some((*p, *r, *z)) } else { None }).collect();
        if !holes.is_empty() {
            let (_, r, z) = holes[0];
            let o = j.op;
            let fd = if o.cycle == "tap" { s * t.pitch } else { o.f };
            if o.cycle == "tap" { w.ln(&format!("M29 S{s:.0}")) }
            let g = match o.cycle.as_str() { "peck" => 83, "chip" => 73, "tap" => 84, _ if o.dwell > 0.0 => 82, _ => 81 };
            let mut l = format!("G98 G{g} Z{} R{}", num(z), num(r));
            if g == 83 || g == 73 { l += &format!(" Q{}", num(o.peck.max(0.1))) }
            if g == 82 { l += &format!(" P{:.0}", o.dwell * 1000.0) }
            l += &format!(" F{fd:.0}.");
            w.ln(&l);
            for (q, _, _) in &holes[1..] {
                let q = [r3(q[0] - p.origin[0]), r3(q[1] - p.origin[1])];
                let mut l = String::new();
                if q[0] != w.p[0] { l += &format!("X{} ", num(q[0])) }
                if q[1] != w.p[1] { l += &format!("Y{}", num(q[1])) }
                w.ln(l.trim());
                w.p[0] = q[0];
                w.p[1] = q[1];
            }
            w.ln("G80");
            w.g = -1;
        } else {
            for m in j.mv { w.mv(m) }
        }
        if i + 1 == jobs.len() || jobs[i + 1].tool.no != t.no {
            let z = w.p[2].max(j.op.safe);
            let q = w.p;
            w.go(0, [q[0] + p.origin[0], q[1] + p.origin[1], z], 0.0);
            w.ln("M9");
            w.ln("M5");
        }
    }
    w.ln("");
    w.ln("G91 G28 Z0.");
    w.ln("G28 Y0.");
    w.ln("G90");
    w.ln("M30");
    w.ln("%");
    w.o
}

/// 조각기는 자동 공구 교환이 없으므로 공구가 바뀔 때마다 파일을 나눈다. (이름, 공구번호, 글)
pub fn richauto(p: &Project, jobs: &[Job]) -> Vec<(String, u32, String)> {
    let mut out: Vec<(String, u32, String)> = vec![];
    let mut i = 0;
    while i < jobs.len() {
        let t = jobs[i].tool;
        let mut e = i;
        while e < jobs.len() && jobs[e].tool.no == t.no { e += 1 }
        let mut w = W { o: String::new(), p: [f64::NAN; 3], g: -1, f: -1.0, ox: p.origin, router: true };
        let nm = { let a = asc(&p.name).replace([' ', '.', '/'], "_"); if a.is_empty() { "PART".into() } else { a } };
        w.ln("%");
        w.ln(&format!("( {nm} FILE {} )", out.len() + 1));
        for l in head(p) { w.ln(&format!("( {l} )")) }
        w.ln(&format!("( T{:02} = {} )", t.no, tool_en(t)));
        w.ln(&format!("( SET SPINDLE {:.0} RPM ON INVERTER )", jobs[i].op.s));
        w.ln("G90 G94");
        w.ln("G17");
        w.ln("G21");
        w.ln(&format!("S{:.0}M03", jobs[i].op.s));
        let safe = jobs[i..e].iter().map(|j| j.op.safe).fold(5.0, f64::max);
        w.ln(&format!("G00Z{safe:.3}"));
        w.ln("G00X0.000Y0.000");
        w.p = [0.0, 0.0, safe];
        for j in &jobs[i..e] {
            w.ln(&format!("( OP{} {} {} )", j.op.id, kind_en(&j.op.kind), asc(&j.op.name)).replace("  )", " )"));
            let q = w.p;
            w.go(0, [q[0] + p.origin[0], q[1] + p.origin[1], safe], 0.0);
            for m in j.mv {
                if let Mv::Hole { p: c, r, z } = *m {
                    // 고정 사이클을 풀어서 쓴다
                    w.go(0, [c[0], c[1], w.p[2]], 0.0);
                    w.go(0, [c[0], c[1], r], 0.0);
                    let pk = if matches!(j.op.cycle.as_str(), "peck" | "chip") { j.op.peck.max(0.1) } else { 1e9 };
                    let mut d = j.op.top;
                    while d > z + 1e-9 {
                        if d < j.op.top - 1e-9 { w.go(0, [c[0], c[1], d + 0.5], 0.0) }
                        d = (d - pk).max(z);
                        w.go(1, [c[0], c[1], d], j.op.f);
                        w.go(0, [c[0], c[1], r], 0.0);
                    }
                } else { w.mv(m) }
            }
        }
        let q = w.p;
        w.go(0, [q[0] + p.origin[0], q[1] + p.origin[1], safe], 0.0);
        w.ln("G00 X0.000 Y0.000");
        w.ln("M05");
        w.ln("M30");
        w.ln("%");
        out.push((format!("{nm}_{}_T{:02}.nc", out.len() + 1, t.no), t.no, w.o));
        i = e;
    }
    out
}
