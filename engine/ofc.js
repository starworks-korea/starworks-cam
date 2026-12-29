// Oficina CAM 엔진(upstream/oficina-cam, 고치지 않은 원본)을 우리 작업에 잇는 자리.
// 원본이 바뀌어도 여기만 맞추면 된다. 돌려주는 값: [종류(0 급속, 1 절삭), x, y, z, 이송] 을 이어 붙인 숫자들
import { generate } from '../upstream/oficina-cam/src/cam/engine.js';
import { motionPlan } from '../upstream/oficina-cam/src/simulation/simulation.js';

/** 원본 오류 글은 포르투갈어라 뜻이 통하는 것만 옮긴다 */
const KO = [
  [/não deixam profundidade/, '깊이가 너무 얕습니다.'],
  [/entrada em hélice|entrada helicoidal/, '공구가 나선으로 내려갈 자리가 없습니다. 더 가는 공구를 고르거나 정삭 여유를 줄여 주십시오.'],
  [/(excede|atingiu) o limite de cálculo|excede.*limite geométrico|muito complex/, '포켓이 공구에 비해 너무 커서 계산 한도를 넘었습니다. 더 굵은 공구를 고르거나 옆 간격을 넓혀 주십시오.'],
  [/carga radial entre/, '옆 간격은 공구 지름의 1.1 %에서 50 % 사이로 넣어 주십시오.'],
  [/não limpou|não conseguiu cobrir|incompleto|não encontrou um percurso/, '이 모양에서는 부하를 지키는 길을 찾지 못했습니다. 더 가는 공구나 일반 포켓을 써 주십시오.'],
  [/se cruzam, se tocam/, '선이 서로 겹치거나 닿아 있습니다. 도면을 확인해 주십시오.'],
  [/ponta da fresa|largura da ponta|não cabe/, '공구 끝 폭이 선 사이보다 넓어 들어가지 않습니다. 끝이 더 뾰족한 공구를 고르십시오.'],
  [/comprimento|alcance|Corte útil/, '깊이가 공구 날 길이를 넘습니다. 날 길이를 확인하거나 한 번에 깊이를 줄여 주십시오.'],
];
const ko = (e, what = '동적 포켓') => { const s = String(e?.message || e), k = KO.find(([r]) => r.test(s)); return new Error(k ? k[1] : what + ' 엔진이 이 모양을 계산하지 못했습니다. (' + s + ')'); };

/** 움직임을 [종류, x, y, z, f] 로. d = 옮겨 놓은 만큼 되돌림 */
function flat(result, d, out) {
  let at = null;
  for (const m of motionPlan(result).segments) {
    if (m.kind === 'dwell') continue;
    const put = (k, p, f) => out.push(k, p[0] + d[0], p[1] + d[1], p[2] + d[2], f);
    if (!at || Math.hypot(...m.a.map((v, i) => v - at[i])) > 1e-6) put(0, m.a, 0);
    put(m.kind === 'rapid' ? 0 : 1, m.b, m.kind === 'rapid' ? 0 : m.feed);
    at = m.b;
  }
}

/** 동적 포켓: 공구에 물리는 폭을 정한 값 아래로 지키며 비운다. rooms = [{ loops: [바깥, 섬...], seed }] */
export function dynamic(rooms, q) {
  const out = [];
  for (const { loops, seed } of rooms) {
    const xs = loops[0].map((p) => p[0]), ys = loops[0].map((p) => p[1]), x0 = Math.min(...xs), y0 = Math.min(...ys);
    const L = loops.map((l) => l.map(([x, y]) => [x - x0, y - y0])), size = [Math.max(...xs) - x0, Math.max(...ys) - y0, q.depth + q.leave];
    // 바닥에도 여유를 남기는 엔진이라 바닥을 여유만큼 낮춰 넘긴다. 삼각형은 자리만 채우는 것
    const model = { size, triangles: [[0, 0, -size[2], .04, 0, -size[2], 0, .04, -size[2]]] };
    const p = {
      operation: 'adaptive2d', adaptive2dStrategy: q.method, tool: 'flat', diameter: q.d, flute: Math.max(q.fl, q.step + .001), reach: Math.max(q.fl, q.depth) + 1, step: q.over, depth: q.step,
      feed: q.f, plunge: q.fp, rpm: q.s, safe: q.up, allowance: q.leave, adaptive2dRampAngle: q.angle, resolution: .15, meshMode: 'adaptive', meshTolerance: .05,
      marginX: 0, marginY: 0, top: 0, bottomMargin: 0, direction: 'x', originRef: 'stock', originPoint: 0, originZ: 'stock-top', limitTopRef: 'stock-top', limitBottomRef: 'model-bottom',
      areaMode: 'cavity', areaCavities: [{ loops: L, planeZ: 0, seed: [seed[0] - x0, seed[1] - y0], bounds: { min: [0, 0], max: size.slice(0, 2) } }],
    };
    let r; try { r = generate(model, p); } catch (e) { throw ko(e); }
    flat(r, [x0, y0, q.top], out);
  }
  return Float64Array.from(out);
}

/** V카브: 챔퍼밀(V 커터)이 선 사이 폭에 맞춰 깊이를 바꾸며 글자를 새긴다. 깊으면 step 씩 나눠 내려간다 */
export function vcarve(rooms, q) {
  const out = [], n = Math.max(1, Math.ceil(q.depth / q.step - 1e-9));
  for (let k = 1; k <= n; k++) for (const { loops } of rooms) {
    const all = loops.flat(), x0 = Math.min(...all.map((p) => p[0])) - 1, y0 = Math.min(...all.map((p) => p[1])) - 1;
    const size = [Math.max(...all.map((p) => p[0])) - x0 + 1, Math.max(...all.map((p) => p[1])) - y0 + 1, q.depth + 1];
    const segments = [], vectorPaths = [];
    for (const l of loops) {
      const v = l.map(([x, y]) => [x - x0, y - y0]);
      vectorPaths.push({ first: segments.length, count: v.length, closed: true, group: 0, rule: 'evenodd', approximated: false });
      v.forEach((a, i) => segments.push({ a, b: v[(i + 1) % v.length] }));
    }
    const p = {
      operation: 'vcarve', areaMode: 'dxf-profile', dxfProfileIds: [0], tool: 'vbit', diameter: q.d, tipDiameter: q.tip, vAngle: q.angle, flute: q.fl, reach: Math.max(q.fl, q.depth) + 1, shankDiameter: q.d,
      depth: q.depth * k / n, step: .1, feed: q.f, plunge: q.fp, rpm: q.s, safe: q.up, allowance: 0, resolution: .15, meshMode: 'adaptive', meshTolerance: .05,
      marginX: 0, marginY: 0, top: 0, bottomMargin: 0, direction: 'x', originRef: 'stock', originPoint: 0, originZ: 'stock-top', limitTopRef: 'stock-top', limitBottomRef: 'stock-bottom',
    };
    let r; try { r = generate({ size, triangles: [[0, 0, -size[2], .04, 0, -size[2], 0, .04, -size[2]]], dxf: { segments, vectorPaths, bounds: { min: [0, 0], max: size.slice(0, 2) } } }, p); } catch (e) { throw ko(e, 'V카브'); }
    flat(r, [x0, y0, q.top], out);
  }
  return Float64Array.from(out);
}
