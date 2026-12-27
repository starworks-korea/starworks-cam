# 스타캐드 크래프트 2D CAD CAM (Star CAD Craft CAM)

2D 도면(DXF)과 입체(STL)로 가공 경로와 NC(FANUC, RichAuto)를 만드는 웹 CAM 입니다. 브라우저 안에서만 계산하며, 같은 계산부를 터미널에서도 씁니다.

A web CAM that makes toolpaths and NC code (FANUC, RichAuto) from 2D drawings (DXF) and STL solids. Everything runs in the browser, and the same core runs from a terminal. The interface is in Korean.

- 써 보기 / Try it: https://starworks-korea.github.io/tools/cam/
- **시험판입니다. 실제 장비에서는 아직 돌려 보지 않았습니다. / Test version, not yet run on a real machine.** 첫 가공은 싱글블록으로 확인해 주십시오. 보증은 없습니다.
- 공개판은 DWG 와 STEP 읽기가 빠져 있습니다(`src/read.rs`). 홈페이지 판에는 들어 있습니다.

## 라이선스 / License
이 저장소의 코드는 MIT 입니다. `upstream/oficina-cam` 은 [Oficina CAM](https://github.com/gitalexcampos/oficina-cam)(MIT, Copyright (c) 2026 Alex Campos)의 원본이며 고치지 않습니다. 함께 쓰는 공개 소스는 `NOTICE.txt` 에 있습니다.

## 만들기 / Build
Rust(wasm32-unknown-unknown), wasm-bindgen-cli 0.2.130, Node 20.11 이상이 필요합니다.
```
node build.mjs --web dist    # 화면 + 터미널판
node build.mjs --cli dist    # 터미널판만
cargo test --release && node cli/test.mjs dist
```

| 폴더 | 하는 일 |
|---|---|
| `src/` | 계산부(Rust, camcore): 도면 읽기, 경로, NC, 검사. 화면 코드 없음 |
| `core/` | 작업 초깃값·소재 맞춤(`job.js`), 밖에서 가져온 엔진 잇기(`calc.js`). 화면과 터미널이 같이 씀 |
| `cli/` | 터미널판 `starcam.mjs`, 본보기 작업 `jobs/`, 시험 `test.mjs` |
| `web/` | 화면만 |
| `engine/` | Oficina CAM 을 부르는 자리 `ofc.js`, 원본 새로 받기 `sync.mjs` |
| `upstream/` | Oficina CAM 원본(MIT). **고치지 않는다** |

## 만들기
`CARGO_TARGET_DIR=<폴더> node build.mjs --web <홈페이지>/tools/cam` (화면 + 터미널판), `--cli <폴더>` (터미널판만)

## 터미널에서 쓰기 (Node 20.11 이상)
```
node starcam.mjs info 도면.dxf            # 선 묶음 c1, c2 … 와 원 목록
node starcam.mjs run 작업.json -o 폴더    # NC, 그림(SVG), 화면에서 여는 작업(.swcam)
node starcam.mjs check 작업.swcam         # 검사만
node starcam.mjs kinds                    # 가공 종류, 장비, 소재, 공구표
node starcam.mjs cut 작업.json [op:2] [top:10] [sort:force] [csv:줄별.csv]   # 절삭 분석
node starcam.mjs path 작업.json [op:2] [line:100-140] [kind:plunge|ramp] [at:entry|exit]
node starcam.mjs get 작업.json max force [op:2]   # 한 값과 그 NC 줄
```
- 절삭 분석(`src/engage.rs`, 기획 docs/plans/166): NC 를 다시 읽어 깎아 보며 NC 줄마다 실제로 물린 ap·ae·물림각·칩 두께·절삭 저항·힘·동력·토크·제거율, 작업별 진입(수직·경사·나선·원호·직선)·이탈, 경고(동력, 스텝보다 두껍게 물림, 정삭이 남긴 살보다 두껍게 물림, 깊은 수직 진입, 깊은 홈). 힘·동력은 소재 상수(Kienzle)로 어림한 값.
- 결과는 JSON. 종료 코드 0 합격, 2 과삭·충돌·계산 실패, 1 잘못 부름.
- 작업.json 의 `ops` 한 줄: `kind`(kinds 참고), `chains`(["c2","c3"], 거꾸로는 "-c2"), `dia`·`points`(구멍), `thread`([지름,피치]), 나머지(`depth`·`tool`·`step`·`over`·`s`·`f` …)는 적은 것만 바뀌고 나머지는 화면과 같은 초깃값.
- 포켓 잔삭은 `"kind":"pocket","rest":true`. 고정구는 `"fixtures":"vise"` 또는 `[{"name":"클램프","b":[x0,y0,x1,y1],"z":윗면}]`. 홀더 검사는 공구에 `stick`·`hold`.
- 판재 배치: `"nest":{"chains":["c1"],"sheet":[600,400],"qty":10,"gap":0,"edge":5,"rot":true}`. gap 0 은 자동.
- 시험용 본보기의 `expect`: `left`(허용 잔삭 mm²), `crash`(걸러야 하는 글).

## 새 기능을 넣는 순서
1. 계산부와 `core/` 에 넣고 `cli/jobs/` 에 본보기를 더해 `node cli/test.mjs <폴더>` 를 통과시킨다.
2. 화면에 붙이고, 같은 작업의 화면 NC 와 터미널 NC 가 같은지 본다. 예제 3개의 NC 가 그대로인지 앞 판과 견준다.
