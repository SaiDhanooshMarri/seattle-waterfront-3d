// Page: loads the city, handles the panel, the free camera, tracking shots and path replay. ?q=low|medium|high|film, ?test for scripted use
import { City, U } from './world.js';
import { guess } from './quality.js';
const $ = id => document.getElementById(id), q = new URLSearchParams(location.search), canvas = $('view');
const probe = document.createElement('canvas').getContext('webgl2'); const level = q.get('q') || (probe ? guess(probe) : 'low'); probe?.getExtension('WEBGL_lose_context')?.loseContext();
// loading bar: bytes that have arrived, then the steps of building
const TOTAL = 29.4e6, STEPS = ['Building the ground', 'Building the houses', 'Planting trees', 'Parking the cars', 'Waking the people']; let step = 0; const bar = () => { const n = performance.getEntriesByType('resource').reduce((a, r) => a + (r.decodedBodySize || 0), 0); $('size').textContent = `${(Math.min(n, TOTAL) / 1e6).toFixed(1)} of ${(TOTAL / 1e6).toFixed(0)} MB`; $('bar').value = Math.max($('bar').value, Math.min(1, .7 * n / TOTAL + .3 * step / (STEPS.length + 1))); }, ticker = setInterval(bar, 150); performance.setResourceTimingBufferSize?.(1000);
const note = t => { const i = STEPS.indexOf(t); if (i >= 0) step = i + 1; $('step').textContent = t; bar(); };
try {
  if (!probe) throw new Error('this browser does not offer WebGL 2');
  const city = await City.create(canvas, level, { note, extras: !q.has('plain'), keep: q.has('keep') }); window.city = city; window.U = U; const fit = () => city.size(+q.get('w') || innerWidth, +q.get('h') || innerHeight); fit(); const { setLook } = await import('./looks.js'); city.setLook = (a, b, m) => setLook(city, a, b, m); if (q.get('time')) city.setTime(+q.get('time')); else city.setLook(q.get('light') || 'golden', q.get('weather') || 'fair'); if (q.get('season')) city.setSeason?.(q.get('season')); if (q.get('wind')) city.setWind?.(q.get('wind')); clearInterval(ticker); $('load').hidden = true;
  if (q.has('test')) { $('osm').hidden = true; window.ready = true; } else { const { play } = await import('./play.js'); play(city, { $, q, level, fit }); if (level === 'low' && !q.get('q')) { $('note').textContent = 'Started with quality "low" for this device. Press L or use the panel for a better picture.'; $('note').hidden = false; setTimeout(() => $('note').hidden = true, 9000); } window.ready = true; }
} catch (e) { clearInterval(ticker); $('step').textContent = 'Could not start: ' + e.message; console.error(e); window.failed = String(e.stack || e); }
