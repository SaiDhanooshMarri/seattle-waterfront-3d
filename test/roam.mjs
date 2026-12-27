// Does the memory stay level while the camera moves through the city?  node test/roam.mjs [level&options] [rounds = 3]
// One round passes 240 places all over the area, low and high, turning on the way, and 120 s of city time; between rounds season, light, street life and weather change. MB, whole browser.
import { open } from './browser.mjs'; import { memory } from './memory.mjs'; import { execSync } from 'child_process';
const [, , level = 'high&area=large&life=busy', rounds = 3] = process.argv, gpu = () => { try { return +execSync('nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits').toString(); } catch { return 0; } };
const g0 = gpu(), b = await open(); try {
  const p = await b.page(`index.html?test&q=${level}`); if (!await p.until('window.ready||window.failed', 90)) throw new Error('not ready'); const t0 = Date.now(); let top = 0;
  const show = async name => { const m = memory(b.pid), h = await p.js('Math.round(performance.memory.usedJSHeapSize/1e6)'); top = Math.max(top, m.workingSet); console.log(`${((Date.now() - t0) / 1000).toFixed(0)} s ${name}: working set ${m.workingSet} private ${m.priv} graphics card ${gpu() - g0} script heap ${h}`); };
  await p.js('city.update(0);city.draw()'); await show('loaded');
  const change = ["city.setSeason('winter')", "city.setSeason('summer');city.setLife('normal')", "city.setSeason('autumn');city.setLife('busy')"], large = /area=/.test(level), X = large ? 280 : 150, Y = large ? 850 : 260;
  for (let r = 0; r < rounds; r++) {
    for (let i = 0; i < 24; i++) await p.js(`(async()=>{for(let k=${i * 10};k<${i * 10 + 10};k++){const a=k*.61,f=k/240,y=-${Y}+${2 * Y}*f,x=${large ? 150 : 0}+${X}*Math.sin(k*.13+${r}),z=city.S.anyGround(x,y)+(k%3?25+k%40:2);city.look([x,y,z],[x+50*Math.cos(a),y+50*Math.sin(a),z-8],60);city.update(${r}*120+k*.5);city.draw();await new Promise(requestAnimationFrame)}})()`);
    await show(`round ${r + 1}`); if (change[r]) { await p.js(`(async()=>{await (async()=>{${change[r]}})()})()`); await new Promise(f => setTimeout(f, 1000)); }
  }
  await p.cmd('HeapProfiler.collectGarbage'); await show('end, unused script memory given back'); console.log(`highest working set ${top} MB, reserve to 2000: ${2000 - top}`); if (p.errs.length) console.log(p.errs.slice(0, 3).join('\n').slice(0, 400));
} finally { await b.close(); }
