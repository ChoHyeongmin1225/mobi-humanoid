// 조립·설계도 페이지를 헤드리스 크롬으로 열어 본다 — 탭마다 가로 넘침·오류, 따라 하기 표시·닻·단계 링크 동작, 화면 그림.
// 크롬 개발자 도구 통신(CDP)을 node에 든 WebSocket으로 직접 쓴다(playwright 없이 돈다. node 22 이상).
//
//   python -m cad.blueprint                                           # out/blueprint 을 먼저 만든다
//   node software/web/blueprint/check.mjs out/blueprint <그림 폴더> [이름,이름]   # 이름을 주면 그것만(model, buy, m_buy, checks …)
//
// 크롬은 CHROME 환경 변수나 ~/.cache/ms-playwright/chromium-*/chrome-linux64/chrome 을 쓴다. 크롬의 프로필·캐시는 BP_CHECK_TMP(없으면
// 임시 폴더를 만들고 끝나면 지운다)에만 쓴다 — 홈 폴더를 건드리지 않는다. 넘침·오류·동작이 하나라도 어긋나면 종료 코드 1.
import { spawn } from 'node:child_process';
import http from 'node:http';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';

const [rootArg, outArg, only] = process.argv.slice(2);
if (!rootArg || !outArg) { console.error('쓰는 법: node software/web/blueprint/check.mjs <페이지 폴더> <그림 폴더> [이름,이름]'); process.exit(2); }
const root = path.resolve(rootArg), out = path.resolve(outArg);
fs.mkdirSync(out, { recursive: true });
const own = !process.env.BP_CHECK_TMP;
const W = own ? fs.mkdtempSync(path.join(os.tmpdir(), 'bp-check-')) : path.resolve(process.env.BP_CHECK_TMP);
for (const d of ['home', 'chrome', 'tmp']) fs.mkdirSync(path.join(W, d), { recursive: true });

function chromePath() {
  if (process.env.CHROME) return process.env.CHROME;
  const base = path.join(os.homedir(), '.cache', 'ms-playwright');
  const dirs = fs.existsSync(base) ? fs.readdirSync(base).filter(d => /^chromium-\d+$/.test(d)).sort((a, b) => +b.split('-')[1] - +a.split('-')[1]) : [];
  for (const d of dirs) { const p = path.join(base, d, 'chrome-linux64', 'chrome'); if (fs.existsSync(p)) return p; }
  throw new Error('크롬을 찾지 못했다 — CHROME 환경 변수에 실행 파일 경로를 준다');
}

const MIME = { '.html': 'text/html; charset=utf-8', '.json': 'application/json', '.webp': 'image/webp', '.png': 'image/png' };
const srv = http.createServer((req, res) => {
  const u = decodeURIComponent(new URL(req.url, 'http://x').pathname);
  if (u === '/favicon.ico') { res.writeHead(204).end(); return; }
  const f = path.join(root, u === '/' ? 'preview.html' : u);
  if (!f.startsWith(root)) { res.writeHead(403).end(); return; }
  fs.readFile(f, (e, d) => { if (e) { res.writeHead(404).end(); return; } res.writeHead(200, { 'Content-Type': MIME[path.extname(f)] || 'application/octet-stream', 'Cache-Control': 'no-store' }); res.end(d); });
});
await new Promise(r => srv.listen(0, '127.0.0.1', r));
const base = `http://127.0.0.1:${srv.address().port}/preview.html`;

const chrome = spawn(chromePath(), ['--headless=new', '--no-sandbox', '--remote-debugging-port=0', `--user-data-dir=${W}/chrome`, '--use-angle=swiftshader', '--enable-unsafe-swiftshader',
  '--ignore-gpu-blocklist', '--hide-scrollbars', '--no-first-run', '--disable-breakpad', '--disable-crash-reporter', `--disk-cache-dir=${W}/tmp/cc`, 'about:blank'],
  { stdio: ['ignore', 'ignore', 'pipe'], env: { ...process.env, HOME: W + '/home', TMPDIR: W + '/tmp', XDG_CONFIG_HOME: W + '/home/.config', XDG_CACHE_HOME: W + '/home/.cache' } });
const wsUrl = await new Promise((res, rej) => {
  let buf = '';
  chrome.stderr.on('data', d => { buf += d; const m = buf.match(/DevTools listening on (ws:\/\/\S+)/); if (m) res(m[1]); });
  chrome.on('exit', c => rej(new Error('크롬이 끝났다(' + c + ')\n' + buf.slice(-2000))));
  setTimeout(() => rej(new Error('크롬 시작 시간 넘김\n' + buf.slice(-2000))), 30000);
});

const ws = new WebSocket(wsUrl); await new Promise(r => { ws.onopen = r; });
let seq = 0; const cbs = new Map(); const handlers = new Set();
ws.onmessage = (m) => { const d = JSON.parse(m.data); if (d.id) { const c = cbs.get(d.id); cbs.delete(d.id); if (d.error) c.rej(new Error(d.error.message)); else c.res(d.result); } else for (const f of handlers) f(d); };
const send = (method, params = {}, sessionId) => { const id = ++seq; ws.send(JSON.stringify({ id, method, params, sessionId })); return new Promise((res, rej) => cbs.set(id, { res, rej })); };
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
const log = (s) => console.log(s);

async function page(hash, w, h, scheme) {
  const { targetId } = await send('Target.createTarget', { url: 'about:blank' });
  const { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true });
  const S = (m, p) => send(m, p, sessionId);
  const errs = [];
  const on = (d) => { if (d.sessionId !== sessionId) return;
    if (d.method === 'Runtime.exceptionThrown') errs.push('pageerror: ' + (d.params.exceptionDetails.exception?.description || d.params.exceptionDetails.text));
    if (d.method === 'Runtime.consoleAPICalled' && (d.params.type === 'error' || d.params.type === 'warning')) errs.push(`console.${d.params.type}: ` + d.params.args.map(a => a.value ?? a.description ?? '').join(' ').slice(0, 300));
    if (d.method === 'Log.entryAdded' && d.params.entry.level === 'error') errs.push('log: ' + d.params.entry.text.slice(0, 300) + ' ' + (d.params.entry.url || ''));
    if (d.method === 'Network.loadingFailed' && !d.params.canceled) errs.push('requestfailed: ' + d.params.errorText); };
  handlers.add(on);
  await S('Runtime.enable'); await S('Log.enable'); await S('Page.enable'); await S('Network.enable');
  await S('Emulation.setDeviceMetricsOverride', { width: w, height: h, deviceScaleFactor: 1, mobile: w < 600 });
  await S('Emulation.setEmulatedMedia', { features: [{ name: 'prefers-color-scheme', value: scheme }] });
  const ev = async (expr) => { const r = await S('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true }); if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text); return r.result.value; };
  const go = async (hs) => { await S('Page.navigate', { url: base + hs }); for (let i = 0; i < 240; i++) { await sleep(250); try { if (await ev('!!(window.__bp && window.__bp.D.robot)')) return true; } catch (e) { /* 아직 읽는 중 */ } } errs.push('로드 실패'); return false; };
  const shot = async (file, full = false, maxH = 5200) => {
    let clip; if (full) { const m = await S('Page.getLayoutMetrics'); clip = { x: 0, y: 0, width: w, height: Math.min(maxH, Math.ceil(m.cssContentSize.height)), scale: 1 }; }
    const r = await S('Page.captureScreenshot', { format: 'jpeg', quality: 72, captureBeyondViewport: !!full, ...(clip ? { clip } : {}) });
    fs.writeFileSync(path.join(out, file + '.jpg'), Buffer.from(r.data, 'base64')); };
  const info = () => ev(`(() => ({ sw: document.documentElement.scrollWidth, iw: innerWidth, h: document.documentElement.scrollHeight, err: document.getElementById('boot-err').hidden ? '' : document.getElementById('boot-err').textContent,
      view: [...document.querySelectorAll('section.view')].filter(s => !s.hidden).map(s => s.id).join(','), boxes: document.querySelectorAll('section.view:not([hidden]) input[data-ck]').length }))()`);
  const close = async () => { handlers.delete(on); await send('Target.closeTarget', { targetId }); };
  await go(hash);
  return { ev, go, shot, info, errs, close };
}

const want = (n) => !only || only.split(',').includes(n);
const result = { shots: {}, checks: {} };
const bad = [];

// 1) 탭마다: 화면 그림 + 가로 넘침 · 오류.  [이름, 닻, 폭, 높이, 밝기, 페이지 전체를 찍을지, 찍는 높이 상한]
const SHOTS = [
  ['model', '#model', 1400, 950, 'light', true, 2400], ['datum', '#datum', 1400, 950, 'light', false, 0], ['parts', '#p-l-foot', 1400, 950, 'light', false, 0],
  ['buy', '#buy', 1400, 950, 'light', true, 3000], ['prints', '#prints', 1400, 950, 'light', false, 0], ['prep', '#prep', 1400, 950, 'light', true, 3200],
  ['asm0', '#assembly', 1400, 950, 'light', true, 2200], ['asmT2', '#s-T2', 1400, 950, 'light', true, 2200],
  ['wiring', '#wiring', 1400, 950, 'light', true, 4200], ['firmware', '#firmware', 1400, 950, 'dark', true, 4200], ['check', '#check', 1400, 950, 'light', true, 3000],
  ['m_model', '#model', 400, 860, 'dark', true, 3600], ['m_buy', '#buy', 400, 860, 'light', true, 2000], ['m_prints', '#prints', 400, 860, 'dark', false, 0],
  ['m_prep', '#prep', 400, 860, 'dark', true, 3200], ['m_servo', '#c2', 400, 860, 'light', false, 0], ['m_asmR9', '#s-R9', 400, 860, 'light', true, 3000],
  ['m_wiring', '#c4-2', 400, 860, 'light', false, 0], ['m_firmware', '#c7-4', 400, 860, 'light', false, 0], ['m_check', '#check', 400, 860, 'dark', true, 2600],
];
for (const [name, hash, w, h, scheme, full, maxH] of SHOTS) {
  if (!want(name)) continue;
  const t0 = Date.now(), p = await page(hash, w, h, scheme);
  await sleep(name.includes('asm') || name.includes('model') || name === 'parts' ? 3500 : 1500);
  const i = await p.info();
  await p.shot(name, full, maxH);
  const over = i.sw > i.iw + 1;
  result.shots[name] = { ...i, errs: p.errs, over };
  if (over) bad.push(`${name}: 가로 넘침 ${i.sw} > ${i.iw}`);
  if (i.err) bad.push(`${name}: ${i.err}`);
  for (const e of p.errs) bad.push(`${name}: ${e}`);
  log(`[${name}] ${((Date.now() - t0) / 1000).toFixed(1)}s ${JSON.stringify(i)}${over ? '  ← 가로 넘침' : ''}${p.errs.length ? '  오류: ' + p.errs.join(' | ') : ''}`);
  await p.close();
}

// 2) 동작: 표시가 남는지, 길잡이 수, 닻, 단계 링크, 모두 지우기, 글에 남은 꾸밈 글자
if (want('checks')) {
  const p = await page('#model', 1400, 950, 'light');
  const C = result.checks, need = (ok, what) => { if (!ok) bad.push('checks: ' + what); };
  await sleep(800);
  await p.ev(`localStorage.removeItem('bp-checks')`); await p.go('#model'); await sleep(600);
  C.totals = await p.ev(`Object.fromEntries([...document.querySelectorAll('.rp')].map(e => [e.dataset.ns, e.querySelector('.rc').textContent]))`);
  need(Object.values(C.totals).length === 7 && Object.values(C.totals).every(s => /^0 \/ [1-9]\d*$/.test(s)), '길잡이 일곱 칸의 수 ' + JSON.stringify(C.totals));
  C.steps = await p.ev(`(async () => { location.hash = '#assembly'; await new Promise(r => setTimeout(r, 1500)); const B = window.__bp, n = B.D.robot.steps.length; let bad = [], ids = 0;
    for (let k = 0; k < n; k++) { try { B.AS.go(k); await new Promise(r => setTimeout(r, 30)); const t = document.getElementById('asm-text'); if (!t.querySelector('.stepdone input')) bad.push(B.D.robot.steps[k].id + ':칸 없음');
      if (/ID \\d+ · X/.test(t.textContent)) ids++; } catch (e) { bad.push(B.D.robot.steps[k].id + ':' + e.message); } }
    return { n, bad, stepsWithServoId: ids }; })()`);
  need(C.steps.bad.length === 0 && C.steps.stepsWithServoId > 0, '조립 단계 그리기 ' + JSON.stringify(C.steps));
  C.mark = await p.ev(`(async () => { const B = window.__bp; B.AS.go(0); await new Promise(r => setTimeout(r, 200)); const b = document.querySelector('#asm-text .stepdone input'); b.click(); await new Promise(r => setTimeout(r, 100));
    return { strip: document.querySelectorAll('#asm-strip button.done').length, stored: localStorage.getItem('bp-checks'), road: [...document.querySelectorAll('.rp')].find(e => e.dataset.ns === 'step').querySelector('.rc').textContent }; })()`);
  need(C.mark.strip === 1 && C.mark.road.startsWith('1 /'), '단계 끝냄 표시 ' + JSON.stringify(C.mark));
  await p.go('#buy'); await sleep(900);
  C.buy = await p.ev(`(() => { const bs = [...document.querySelectorAll('#view-buy input[data-ck]')]; bs[0].click(); bs[bs.length - 1].click(); const keys = bs.map(b => b.dataset.ck);
    return { boxes: bs.length, uniq: new Set(keys).size, done: document.querySelectorAll('#view-buy tr.done').length, tables: document.querySelectorAll('#view-buy table').length, links: document.querySelectorAll('#view-buy a[target=_blank]').length }; })()`);
  need(C.buy.boxes === C.buy.uniq && C.buy.done === 2 && C.buy.links > 0, '구매 · 출력 표시 ' + JSON.stringify(C.buy));
  await p.go('#model'); await sleep(900);
  C.afterReload = await p.ev(`Object.fromEntries([...document.querySelectorAll('.rp')].map(e => [e.dataset.ns, e.querySelector('.rc').textContent]))`);
  need(C.afterReload.buy.startsWith('1 /') && C.afterReload.print.startsWith('1 /') && C.afterReload.step.startsWith('1 /'), '다시 읽은 뒤의 표시 ' + JSON.stringify(C.afterReload));
  await p.go('#c4-2'); await sleep(900);
  C.anchor = await p.ev(`(() => { const e = document.getElementById('c4-2'), r = e.getBoundingClientRect(), bar = document.querySelector('.bar').getBoundingClientRect();
    return { view: [...document.querySelectorAll('section.view')].filter(s => !s.hidden).map(s => s.id).join(','), top: Math.round(r.top), barBottom: Math.round(bar.bottom), text: e.textContent.slice(0, 30) }; })()`);
  need(C.anchor.view === 'view-wiring' && C.anchor.top >= C.anchor.barBottom && C.anchor.top < C.anchor.barBottom + 80, '닻 #c4-2 ' + JSON.stringify(C.anchor));
  await p.go('#lists'); await sleep(600);
  C.alias = await p.ev(`[...document.querySelectorAll('section.view')].filter(s => !s.hidden).map(s => s.id).join(',')`);
  need(C.alias === 'view-buy', '옛 주소 #lists → ' + C.alias);
  await p.go('#prep'); await sleep(800);
  C.steplink = await p.ev(`(async () => { const a = document.querySelector('#view-prep a.steplink'); if (!a) return null; const id = a.textContent; a.click(); await new Promise(r => setTimeout(r, 1500)); return { id, hash: location.hash, badge: document.querySelector('#asm-text .badge')?.textContent }; })()`);
  need(C.steplink && C.steplink.hash === '#s-' + C.steplink.id && C.steplink.badge === C.steplink.id, '글 속 단계 링크 ' + JSON.stringify(C.steplink));
  await p.go('#model'); await sleep(800);
  C.reset = await p.ev(`(async () => { const b = [...document.querySelectorAll('#road-box .btn')].find(x => x.textContent.includes('지우기')); b.click(); const mid = localStorage.getItem('bp-checks'); b.click(); await new Promise(r => setTimeout(r, 100)); return { mid, after: localStorage.getItem('bp-checks') }; })()`);
  need(C.reset.mid !== '{}' && C.reset.after === '{}', '표시 모두 지우기 ' + JSON.stringify(C.reset));
  C.leftover = {};
  for (const hsh of ['#buy', '#prep', '#wiring', '#firmware', '#check']) { await p.go(hsh); await sleep(700);
    C.leftover[hsh] = await p.ev(`(() => { const v = document.querySelector('section.view:not([hidden])'); const c = v.cloneNode(true); c.querySelectorAll('pre, code').forEach(e => e.remove()); const s = c.textContent;
      return { stars: (s.match(/\\*\\*/g) || []).length, ticks: (s.match(/\`/g) || []).length, len: s.length, imgs: v.querySelectorAll('img').length, h3: v.querySelectorAll('h3').length }; })()`);
    need(C.leftover[hsh].stars === 0 && C.leftover[hsh].ticks === 0 && C.leftover[hsh].len > 1000, `${hsh}에 남은 꾸밈 글자 ` + JSON.stringify(C.leftover[hsh])); }
  for (const e of p.errs) bad.push('checks: ' + e);
  log('[checks] ' + JSON.stringify(C));
  await p.close();
}

fs.writeFileSync(path.join(out, 'result.json'), JSON.stringify({ ...result, bad }, null, 1));
chrome.kill(); srv.close(); ws.close();
await sleep(300);
if (own) fs.rmSync(W, { recursive: true, force: true });       // 이 스크립트가 만든 임시 폴더만 지운다
log(bad.length ? `어긋난 것 ${bad.length}건:\n  ` + bad.join('\n  ') : '어긋난 것 없음');
process.exit(bad.length ? 1 : 0);
