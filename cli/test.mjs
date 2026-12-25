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
const none = await run('run', join(dir, 'none.json')); say(none.code === 1, '없는 파일은 종료 코드 1');
process.exitCode = bad ? 1 : 0;
