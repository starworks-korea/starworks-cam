// 원본 Oficina CAM 에서 우리가 쓰는 파일만 고치지 않고 가져온다: node engine/sync.mjs <새로 받은 oficina-cam 폴더>
import { execFileSync, execSync } from 'node:child_process';
import { cpSync, mkdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
const src = resolve(process.argv[2] || ''), here = resolve(import.meta.dirname, '..'), dst = join(here, 'upstream/oficina-cam');
const pkg = JSON.parse(readFileSync(join(src, 'package.json')));
if (pkg.name !== 'oficina-cam') throw new Error('oficina-cam 폴더가 아닙니다.');
if (!/^MIT License/.test(readFileSync(join(src, 'LICENSE'), 'utf8'))) throw new Error('사용 허가가 MIT 가 아닙니다. 가져오기를 멈춥니다.');
// 우리가 부르는 함수에서 이어지는 파일을 찾는다
const todo = ['src/cam/engine.js', 'src/simulation/simulation.js', 'src/importers/dxf.js'], seen = new Set();
while (todo.length) {
  const f = todo.pop(); if (seen.has(f)) continue; seen.add(f);
  for (const [, a] of readFileSync(join(src, f), 'utf8').matchAll(/^\s*(?:import|export)[^'"\n;]*?from\s*['"](\.[^'"]+)['"]|^\s*import\s*['"](\.[^'"]+)['"]/gm)) if (a) todo.push(join(dirname(f), a).replaceAll('\\', '/'));
}
rmSync(dst, { recursive: true, force: true });
for (const f of [...seen, 'LICENSE']) { mkdirSync(dirname(join(dst, f)), { recursive: true }); cpSync(join(src, f), join(dst, f)); }
const commit = execFileSync('git', ['-C', src, 'rev-parse', 'HEAD']).toString().trim();
writeFileSync(join(dst, 'COMMIT'), `https://github.com/gitalexcampos/oficina-cam ${pkg.version} ${commit}\n`);
console.log(`Oficina CAM ${pkg.version} ${commit.slice(0, 7)}: ${seen.size} 파일`);
