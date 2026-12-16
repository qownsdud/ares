// 관제 웹을 화면 없는 크롬으로 열어 [출동] 을 누르고 (그다음은 자동 지원) 화면을 계속 찍는다. 화면이 잠겨 있어도 된다.
//   node web_driver.mjs <저장폴더> [웹주소] [최대초] [출동 누를지 1/0]
import { spawn } from 'node:child_process'; import { mkdirSync, writeFileSync, appendFileSync } from 'node:fs'
const [dir, url = 'http://localhost:5175', maxS = '800', go = '1'] = process.argv.slice(2); const fr = dir + '/webframes'; mkdirSync(fr, { recursive: true })
const ch = spawn('google-chrome', ['--headless=new', '--remote-debugging-port=9334', `--user-data-dir=${process.env.HOME}/.cache/ares_int4_chrome`, '--no-first-run', '--window-size=1600,900', '--lang=ko', url], { stdio: 'ignore' })
const zz = (ms) => new Promise((r) => setTimeout(r, ms)); let t
for (let i = 0; i < 40 && !t; i++) { await zz(500); try { t = (await (await fetch('http://localhost:9334/json')).json()).find((x) => x.type === 'page') } catch {} }
const ws = new WebSocket(t.webSocketDebuggerUrl); await new Promise((r) => (ws.onopen = r)); let id = 0; const wait = new Map()
ws.onmessage = (e) => { const m = JSON.parse(e.data); if (m.id && wait.has(m.id)) { wait.get(m.id)(m.result); wait.delete(m.id) } }
const cdp = (method, params = {}) => new Promise((r) => { wait.set(++id, r); ws.send(JSON.stringify({ id, method, params })) })
const ev = async (x) => (await cdp('Runtime.evaluate', { expression: x, returnByValue: true }))?.result?.value
const t0 = Date.now(); const log = (s) => { const l = `${((Date.now() - t0) / 1000).toFixed(1)}s ${s}`; console.log(l); appendFileSync(dir + '/web.log', l + '\n') }
const shot = async (f, o = { format: 'jpeg', quality: 85 }) => { const r = await cdp('Page.captureScreenshot', o); if (r?.data) writeFileSync(f, Buffer.from(r.data, 'base64')) }
await cdp('Emulation.setDeviceMetricsOverride', { width: 1600, height: 900, deviceScaleFactor: 1, mobile: false }); let stop = false
const quit = async () => { stop = true; await film; log('끝'); ws.close(); ch.kill(); process.exit(0) }
const film = (async () => { while (!stop && !process.env.NOFILM) { const a = Date.now(); await shot(`${fr}/${a}.jpg`); await zz(Math.max(0, 250 - (Date.now() - a))) } })(); process.on('SIGINT', quit); process.on('SIGTERM', quit)
const click = (txt) => ev(`(()=>{const b=[...document.querySelectorAll('button')].find(b=>b.textContent.trim().startsWith('${txt}')&&!b.disabled); if(b){b.click();return true} return false})()`)
let last = '', seen = 0, done = 0
const started = async () => !/대기 중|준비 안/.test((await ev(`document.body.innerText`) ?? '').slice(0, 400))
if (go === '1') { let ok = false; for (let i = 0; i < 90 && !ok; i++) { await zz(1000); ok = await click('출동') } log('출동 누름 ' + ok); writeFileSync(dir + '/go', String(Date.now() / 1000)) }
while ((Date.now() - t0) / 1000 < +maxS) {
  await zz(500); const s = await ev(`document.body.innerText`) ?? ''; const al = await ev(`(()=>{const a=document.querySelector('.cand-alert'); return a?a.innerText:''})()`) ?? ''; const key = al.split('\n').slice(0, 2).join(' ')
  if (al && key !== last) { last = key; seen++; await zz(800); await shot(`${dir}/web_cand${seen}.png`, { format: 'png' }); log('후보 창: ' + al.replace(/\n/g, ' | ').slice(0, 160)) }
  if (go === '1' && /임무 완료/.test(s.slice(0, 1500)) && Date.now() - t0 > 60000) { if (++done > 8) break } else done = 0
}
await shot(dir + '/web_end.png', { format: 'png' }); writeFileSync(dir + '/web.txt', await ev('document.body.innerText') ?? ''); await quit()
