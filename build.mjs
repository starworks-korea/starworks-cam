// 화면 + 계산부를 HTML 한 파일로 묶는다: node build.mjs [나올 폴더]
// 터미널판은 node build.mjs --cli <나올 폴더>
// 홈페이지용은 파일을 나눠 낸다: node build.mjs --web <홈페이지>/tools/cam
import { execSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync, mkdirSync, copyFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
process.chdir(import.meta.dirname);
const web = process.argv[2] === '--web', out = process.argv[process.argv[2]?.startsWith('--') ? 3 : 2] || 'dist', tgt = process.env.CARGO_TARGET_DIR || join(tmpdir(), 'swcam_target'), pkg = join(tgt, 'pkg');
const sh = (c) => execSync(c, { stdio: 'inherit', env: { ...process.env, CARGO_TARGET_DIR: tgt } });
sh('cargo build --release --target wasm32-unknown-unknown');
sh(`wasm-bindgen --target no-modules --no-typescript --out-dir "${pkg}" "${join(tgt, 'wasm32-unknown-unknown/release/camcore.wasm')}"`);
// 가져온 엔진은 고치지 않고 한 파일로 묶기만 한다
const ofc = join(pkg, 'ofc.js');
sh(`npx --yes esbuild@0.28.2 engine/ofc.js --bundle --format=iife --global-name=OFC --minify --legal-comments=none --outfile="${ofc}" --log-level=warning`);
const r = (f) => readFileSync(f, 'utf8'), js = (s) => JSON.stringify(s).replace(/<\//g, '<\\/');
// 화면의 예제 단추에 쓰는 것만. 나머지는 터미널 시험용 도면
const samples = Object.fromEntries(['plate', 'dogbone', 'groove'].map((n) => [n, r(`samples/${n}.dxf`)]));
mkdirSync(out, { recursive: true });
const NOTICE = r('NOTICE.txt').replace('<!--OFICINA-->', () => r('upstream/oficina-cam/LICENSE').trim()).replace('<!--COMMIT-->', () => r('upstream/oficina-cam/COMMIT').trim());
writeFileSync(join(out, 'NOTICE.txt'), NOTICE);
if (process.argv[2] === '--cli') {
  for (const f of ['cli/starcam.mjs', 'core/job.js', 'core/calc.js', join(pkg, 'camcore.js'), join(pkg, 'camcore_bg.wasm'), ofc]) copyFileSync(f, join(out, f.split(/[\\/]/).pop()));
  console.log(out); process.exit(0);
}
if (web) {
  const src = ['cli/starcam.mjs', 'core/job.js', 'core/calc.js', ofc, 'web/view.js', 'web/link.js', 'web/app.js', 'web/mcp.js', 'web/worker.js', join(pkg, 'camcore.js'), join(pkg, 'camcore_bg.wasm')], name = (f) => f.split(/[\\/]/).pop();
  // 고친 판이 옛 파일과 섞이지 않게 내용으로 만든 번호를 주소 뒤에 붙인다
  const h = createHash('sha256'); src.forEach((f) => h.update(readFileSync(f))); const v = h.digest('hex').slice(0, 10);
  src.forEach((f) => copyFileSync(f, join(out, name(f))));
  writeFileSync(join(out, 'worker.js'), `importScripts('camcore.js?v=${v}', 'calc.js?v=${v}');\nself.CAM_WASM = 'camcore_bg.wasm?v=${v}'; self.CAM_OFC = 'ofc.js?v=${v}';\n${r('web/worker.js')}`);
  writeFileSync(join(out, 'index.html'), r('web/index.html')
    .replace('<!--BUILD-->', () => `<script>window.CAM_SAMPLES=${js(samples)};window.CAM_NOTICE=${js(NOTICE)};window.CAM_WORKER=()=>'worker.js?v=${v}';</script>`)
    .replace(/<script src="(\w+\.js)">/g, `<script src="$1?v=${v}">`));
  console.log(`${out} ${v}`);
  process.exit(0);
}
const head = `<script>
window.CAM_SAMPLES=${js(samples)};window.CAM_NOTICE=${js(NOTICE)};
window.CAM_WORKER=()=>{const b=Uint8Array.from(atob(document.getElementById('wasm').textContent),c=>c.charCodeAt(0));
return URL.createObjectURL(new Blob([${js(r(join(pkg, 'camcore.js')))},'\\nself.CAM_WASM=Uint8Array.from(atob("',document.getElementById('wasm').textContent,'"),c=>c.charCodeAt(0));\\nself.CAM_OFC=URL.createObjectURL(new Blob([',JSON.stringify(document.getElementById('ofc').textContent.replace(/<\\\\\\/script/g,'</script')),'],{type:"text/javascript"}));\\n',${js(r('core/calc.js'))},${js(r('web/worker.js'))}],{type:'text/javascript'}));};
</script>`.replace(/const b=.*\n/, '\n');
const html = r('web/index.html')
  .replace('<!--BUILD-->', () => `<script type="text/plain" id="wasm">${readFileSync(join(pkg, 'camcore_bg.wasm')).toString('base64')}</script>\n<script type="text/plain" id="ofc">${r(ofc).replace(/<\/script/g, '<\\/script')}</script>\n${head}`)
  .replace(/<script src="(\w+\.js)"><\/script>/g, (_, f) => `<script>\n${r((f === 'job.js' ? 'core/' : 'web/') + f).replace(/<\/script/g, '<\\/script')}</script>`);
writeFileSync(join(out, 'index.html'), html);
console.log(`${join(out, 'index.html')} ${(html.length / 1e6).toFixed(1)} MB`);
