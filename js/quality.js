// Picture levels. "film" is for the recorder and need not run in real time.
export const LEVELS = {
  low: { name: 'low', scale: .85, tex: 512, msaa: 0, cascades: 2, taps: 4, ao: 0, shafts: 0, bloom: false, mirror: .25, puddleMirror: false, relief: 0, particles: .25, trees: .55, treeFar: 30, people: .4, probes: 128 },
  medium: { name: 'medium', scale: 1, tex: 1024, msaa: 2, cascades: 3, taps: 8, ao: 5, shafts: 0, bloom: true, mirror: .4, puddleMirror: false, relief: 0, particles: .6, trees: 1, treeFar: 50, people: .7, probes: 256 },
  high: { name: 'high', scale: 1, tex: 1024, msaa: 4, cascades: 4, taps: 8, ao: 8, shafts: 10, bloom: true, mirror: .5, puddleMirror: true, relief: 1, particles: 1, trees: 1, treeFar: 90, people: 1, probes: 512 },
  film: { name: 'film', scale: 1, tex: 1024, msaa: 4, cascades: 4, taps: 16, ao: 12, shafts: 20, bloom: true, mirror: 1, puddleMirror: true, relief: 1, particles: 1.6, trees: 1, treeFar: 160, people: 1, probes: 512 } };
/** Phones and tablets of every make, also when the browser asks for the desktop page or an iPad calls itself a Mac */
export const isTouch = () => /Android|iPhone|iPad|Mobile/i.test(navigator.userAgent) || matchMedia('(pointer:coarse)').matches || (/Mac/.test(navigator.userAgent) && navigator.maxTouchPoints > 1);
export function guess(gl) { const d = gl.getExtension('WEBGL_debug_renderer_info'), n = String(d ? gl.getParameter(d.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER)); if (/swiftshader|software|llvmpipe|basic render/i.test(n) || isTouch()) return 'low'; return /rtx|radeon rx [67-9]|apple m[1-9]|arc\b/i.test(n) ? 'high' : 'medium'; }
