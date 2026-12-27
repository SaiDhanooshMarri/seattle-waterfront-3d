// Things that can start before the city is built: all downloads side by side, and the shaders in the background threads of the graphics driver.
const box = new Map();
/** the file as { json, buffer, blob }; asked for twice, it is fetched once */
export function get(url) { if (!box.has(url)) box.set(url, fetch(url).then(r => { if (!r.ok) throw new Error('missing ' + url); return r.blob(); })); const p = box.get(url); return { blob: () => p, json: async () => JSON.parse(await (await p).text()), buffer: async () => (await p).arrayBuffer() }; }
export const forget = url => url ? box.delete(url) : box.clear();
export function prefetch(level, life = 'normal') {
  get('assets/shaders.bin'); get('assets/materials.json'); const map = get('data/seattle_waterfront.scene.json').blob(), n = { ground: 6, wall: 10 }, L = []; for (const k in n) for (let i = 0; i < n[k]; i++) for (const s of k === 'ground' ? 'cnh' : 'cn') L.push(`assets/${k}_${i}_${s}.jpg`);
  for (const m of ['covered_car', 'outdoor_table_chair_set_01', 'planter_box_02', 'exterior_aircon_unit']) L.push(`assets/${m}.bin`, `assets/${m}_c.jpg`); L.push('assets/bark_c.jpg', 'assets/bark_n.jpg', 'data/horizon.json', `data/street_${life}.json`, 'data/demo_paths.json', 'data/park_v1.json', 'data/park_bikes.json'); map.then(() => { for (const u of L) get(u).blob().catch(() => { }); }, () => { });   // the map first, building starts with it
}
// The finished texts of all shaders (made by tools/shaders.mjs) are compiled and linked right away. The driver keeps the results, so the same
// programs are ready at once when the city asks for them. If a text has changed since, nothing breaks, that one is only compiled later.
export async function warm(gl, level) {
  try {
    const d = JSON.parse(await new Response((await get('assets/shaders.bin').blob()).stream().pipeThrough(new DecompressionStream('deflate'))).text()), ext = gl.getExtension('KHR_parallel_shader_compile'); if (!ext) return; const sh = new Map(), one = (type, i) => { const k = type + ':' + i; if (!sh.has(k)) { const s = gl.createShader(type); gl.shaderSource(s, d.text[i]); gl.compileShader(s); sh.set(k, s); } return sh.get(k); };
    const P = d.programs.filter(p => p[2].includes(level)).map(([v, f]) => { const p = gl.createProgram(); gl.attachShader(p, one(gl.VERTEX_SHADER, v)); gl.attachShader(p, one(gl.FRAGMENT_SHADER, f)); gl.linkProgram(p); return p; }); const t0 = performance.now();
    while (P.some(p => !gl.getProgramParameter(p, ext.COMPLETION_STATUS_KHR)) && performance.now() - t0 < 60000) await new Promise(r => setTimeout(r, 30)); return () => { for (const p of P) gl.deleteProgram(p); for (const s of sh.values()) gl.deleteShader(s); };
  } catch (e) { console.info('shaders are not prepared:', e.message); }
}
