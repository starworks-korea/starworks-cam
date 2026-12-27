// 터미널판 시험: node cli/test.mjs <build.mjs --cli 로 만든 폴더>. 본보기 작업마다 NC 를 내고 다시 깎아 과삭·충돌·잔삭을 본다
import { spawn } from 'node:child_process';
import { mkdtempSync, readdirSync, readFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
const cam = join(process.argv[2], 'starcam.mjs'), dir = join(import.meta.dirname, 'jobs'), out = mkdtempSync(join(tmpdir(), 'starcam-'));
const run = (...a) => new Promise((ok) => { let s = ''; const p = spawn(process.execPath, [cam, ...a]); p.stdout.on('data', (d) => { s += d; }); p.on('close', (code) => ok({ code, s })); });
let bad = 0; const say = (ok, t) => { if (!ok) bad++; console.log(ok ? '합격' : '불합격', t); };
await Promise.all(readdirSync(dir).map(async (f) => {
  const { code, s } = await run('run', join(dir, f), '-o', join(out, f)), r = JSON.parse(s);
  const want = JSON.parse(readFileSync(join(dir, f), 'utf8')).expect || {}; // { left: 허용 잔삭 mm², crash: 걸려야 하는 글 }
  if (want.crash) return say(code === 2 && r.crashes.some((c) => c.includes(want.crash)), `${f} 걸러냄: ${r.crashes?.[0]}`);
  say(code === 0 && r.ok && r.gouge_mm <= 0.03 && r.left_mm2 < (want.left || 0.4), `${f} 과삭 ${r.gouge_mm} 잔삭 ${r.left_mm2}mm² ${r.minutes}분 ${[...(r.errors || []), ...(r.crashes || [])].join(' ')}`);
  if (r.job) { const again = await run('check', r.job); say(again.code === 0 && JSON.parse(again.s).minutes === r.minutes, f + ' → swcam 다시 읽기'); }
}));
// 절삭 분석: 구멍 4개는 수직 진입 4번, 가장 센 줄의 동력 = 제거율 × 절삭 저항, 줄 목록·CSV
{
  const plate = join(dir, 'plate.json'), c = JSON.parse((await run('cut', plate)).s), d = c.ops?.find((o) => o.kind === 'drill');
  say(c.ok && c.ops.length === 4 && d?.entry_plunge === 4 && d.exit_up === 4, `cut 작업 4개, 드릴 수직 진입 ${d?.entry_plunge} 위로 이탈 ${d?.exit_up}`);
  const g = JSON.parse((await run('get', plate, 'max', 'power')).s).at, pw = g.mrr * g.kc / 60000;
  say(Math.abs(g.power - pw) <= 0.002 && Math.abs(g.kc - c.kc11 * g.hm ** -c.mc) / g.kc < 0.02, `get max power ${g.power} kW = ${g.mrr} cm³/min × ${g.kc} N/mm²`);
  const csv = join(out, 'plate_cut.csv'), p = JSON.parse((await run('path', plate, 'op:3', 'at:entry', 'csv:' + csv)).s);
  say(p.total === 4 && p.rows.every((r) => r.kind === 'plunge') && readFileSync(csv, 'utf8').trim().split('\n').length === 5, `path op:3 at:entry → ${p.total}줄, CSV 저장`);
}
const none = await run('run', join(dir, 'none.json')); say(none.code === 1, '없는 파일은 종료 코드 1');
process.exitCode = bad ? 1 : 0;
