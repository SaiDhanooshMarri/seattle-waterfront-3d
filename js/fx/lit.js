// Material system: every object of the city is drawn by one small physically based shader. A material only writes a
// "surface" snippet that fills in colour, normal, roughness and so on; light, shadow, sky, haze come from here.
// World axes are the scene file's axes: metres, z up. Works without three.js lights.
// Concepts used: GGX microfacet model with Smith visibility, Schlick fresnel, spherical harmonics for ambient light.
import * as THREE from 'three';
const v3 = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z);
export const U = {                                        // shared uniforms: the same objects are used by all materials
  uTime: { value: 0 }, uSun: { value: v3(0, -.99, .15) }, uSunCol: { value: v3(9, 6, 3.5) }, uSH: { value: Array.from({ length: 9 }, () => v3()) },
  uLut: { value: null }, uEnv: { value: null }, uEnvLod: { value: 8 }, uNoise: { value: null }, uVis: { value: null }, uVisLo: { value: v3() }, uVisSize: { value: v3(1, 1, 1) },
  uShadow: { value: null }, uShadowM: { value: Array.from({ length: 4 }, () => new THREE.Matrix4()) }, uShadowR: { value: new THREE.Vector4(1, 1, 1, 1) }, uShadowTaps: { value: 8 }, uShadowOn: { value: 1 }, uJit: { value: 0 },
  uHaze: { value: 1 / 5200 }, uNight: { value: .5 }, uGlow: { value: null }, uGlowHalf: { value: new THREE.Vector2(300, 300) }, uClip: { value: new THREE.Vector4(0, 0, 0, 1) }, uWet: { value: .35 },
  uProbes: { value: null }, uProbeP: { value: Array.from({ length: 16 }, () => v3(0, 0, -999)) }, uWind: { value: new THREE.Vector4(.891, .454, .35, 0) }, uSeason: { value: new THREE.Vector4(1, 1, 0, 0) }, uGrey: { value: 0 }, uDetail: { value: 1 }, uOrg: { value: new THREE.Vector2() },
};
/** While a tile of the larger area is built, its own light maps take the place of the shared ones: tile.u; tile.id keeps the materials of the tiles apart */
export const tile = { u: null, id: '' };
/** wind: xy direction, z strength 0 to 1; gust() gives the local strength, with gusts that travel along the street. uSeason: x autumn colours, y share of leaves on the trees */
export const WIND = `
uniform vec4 uWind, uSeason;
float gust(vec2 p, float t){ float a = textureLod(uNoise, p * .0042 - uWind.xy * t * .0042 * (2.5 + 7. * uWind.z), 0.).r, b = textureLod(uNoise, p * .017 - uWind.xy * t * .017 * (2. + 5. * uWind.z), 0.).g; return uWind.z * (.25 + 1.35 * smoothstep(.36, .68, a) + .5 * (b - .5)); }`;
export const NOISE = `
float h11(float p){ p = fract(p * .1031); p *= p + 33.33; p *= p + p; return fract(p); }
float h21(vec2 p){ vec3 q = fract(vec3(p.xyx) * .1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
vec2 h22(vec2 p){ vec3 q = fract(vec3(p.xyx) * vec3(.1031, .1030, .0973)); q += dot(q, q.yzx + 33.33); return fract((q.xx + q.yz) * q.zy); }
vec4 n2(vec2 p){ return texture(uNoise, p); }
float ign(vec2 p){ return fract(52.9829189 * fract(dot(p, vec2(.06711056, .00583715)))); }`;
export const SKYREAD = `
vec2 lutUV(vec3 d){ float e = asin(clamp(d.z, -1., 1.)) / 1.5707963; return vec2(atan(d.y, d.x) / 6.2831853 + .5, .5 + .5 * sign(e) * sqrt(abs(e))); }
vec3 airLight(vec3 d){ return texture(uLut, lutUV(d)).rgb; }`;
export const SHARED = `
uniform float uTime, uHaze, uNight, uWet, uEnvLod, uJit, uGrey, uDetail; uniform int uShadowTaps, uShadowOn; uniform vec3 uSun, uSunCol, uSH[9], uVisLo, uVisSize, uProbeP[16]; uniform vec2 uGlowHalf, uOrg; uniform vec4 uShadowR, uClip; uniform mat4 uShadowM[4];
uniform sampler2D uLut, uEnv, uNoise, uShadow, uGlow; uniform highp sampler3D uVis; uniform highp sampler2DArray uProbes;` + WIND + NOISE + SKYREAD + `
struct Surf { vec3 alb; vec3 n; float rough; float metal; vec3 emi; float ao; float sunv; float spec; float thin; vec3 mirror; float mirrorK;
#ifdef COAT
 float coat; vec3 coatN, coatC;
#endif
};
bool bad(vec3 v){ uvec3 e = floatBitsToUint(v) & 0x7f800000u; return e.x >= 0x4b000000u || e.y >= 0x4b000000u || e.z >= 0x4b000000u; }   // not a number, infinite or above 8 million
vec3 envDir(vec3 d, float lod){ return textureLod(uEnv, vec2(atan(d.y, d.x) / 6.2831853 + .5, asin(clamp(d.z, -1., 1.)) / 3.14159265 + .5), lod).rgb; }
vec3 shLight(vec3 n){ return max(vec3(0.), uSH[0] + uSH[1] * n.y + uSH[2] * n.z + uSH[3] * n.x + uSH[4] * n.x * n.y + uSH[5] * n.y * n.z + uSH[6] * (3. * n.z * n.z - 1.) + uSH[7] * n.x * n.z + uSH[8] * (n.x * n.x - n.y * n.y)); }
vec2 octa(vec3 d){ d /= abs(d.x) + abs(d.y) + abs(d.z); vec2 p = d.z >= 0. ? d.xy : (1. - abs(d.yx)) * vec2(d.x >= 0. ? 1. : -1., d.y >= 0. ? 1. : -1.); return p * .5 + .5; }
vec4 probe(int i, vec3 d, float lod){ return textureLod(uProbes, vec3(octa(d) * (254. / 256.) + 1. / 256., float(i)), lod); }
// towards the place that the mirrored ray hits; far from the probe this would only enlarge a small spot of its picture, there the plain mirror direction serves better
vec3 probeTo(int i, vec3 hit, vec3 W, vec3 R){ vec3 p = uProbeP[i]; return normalize(mix(normalize(hit - p), R, smoothstep(14., 40., distance(W.xy, p.xy)))); }
float shadowAt(vec3 w, vec3 n, float dist, vec2 frag){
  if (uShadowOn == 0) return 1.;
  float nl = clamp(dot(n, uSun), 0., 1.), rot = (ign(frag) + uJit) * 6.2831853; int c = 0; vec3 p; float edge = 0.;
  for (c = 0; c < 4; c++) { float r = uShadowR[c]; p = (uShadowM[c] * vec4(w + n * (.02 + r * .0011 * (1.6 - nl)), 1.)).xyz; edge = max(abs(p.x - .5), abs(p.y - .5)); if (edge < .488 - .02 * h21(frag + uJit) && p.z < 1.) break; }
  if (c == 4) return 1.;
  float R = uShadowR[c], tx = 1. / 4096.; vec2 off = vec2(float(c & 1), float(c >> 1)) * .5; vec2 q = off + p.xy * .5; float depthM = 1400.;
  float zb = 0., nb = 0.; vec2 lo = off + tx * 1.5, hi = off + .5 - tx * 1.5; float search = clamp(.55 / (2. * R) * .5, tx, tx * 26.);
  int nS = uShadowTaps / 2;
  for (int i = 0; i < nS; i++) { float a = rot + float(i) * 2.399963, r = sqrt((float(i) + .5) / float(nS)); float z = textureLod(uShadow, clamp(q + vec2(cos(a), sin(a)) * r * search, lo, hi), 0.).r; if (z < p.z - .00004) { zb += z; nb += 1.; } }
  if (nb < .5) return 1.;
  float pen = clamp((p.z - zb / nb) * depthM * .0105, .012, 1.1), rad = clamp(pen / (2. * R) * .5, tx * .9, search * 1.3), s = 0.;
  for (int i = 0; i < uShadowTaps; i++) { float a = rot + 1.3 + float(i) * 2.399963, r = sqrt((float(i) + .5) / float(uShadowTaps)); float z = textureLod(uShadow, clamp(q + vec2(cos(a), sin(a)) * r * rad, lo, hi), 0.).r; s += smoothstep(-.00002, .00006, p.z - z); }
  return 1. - s / float(uShadowTaps);
}
vec4 visAt(vec3 w){ vec3 q = (w - uVisLo) / uVisSize; vec4 v = texture(uVis, clamp(q, .001, .999)); float out_ = smoothstep(.0, .04, max(max(-q.x, q.x - 1.), max(-q.y, q.y - 1.))); return mix(v, vec4(.75, .7, .5, .5), out_); }
float openness(vec4 v, vec3 n){ vec2 g = (v.ba * 255. - 128.) / 127.; float side = clamp(v.g + dot(n.xy, g), .02, 1.); return n.z >= 0. ? mix(side, v.r, n.z * n.z) : side * (1. + .6 * n.z); }
vec3 haze(vec3 c, vec3 w){ vec3 d = w - cameraPosition; float L = length(d); d /= max(L, 1e-3); d.z = max(d.z, .012); d = normalize(d); float thick = uHaze * mix(1., .6, clamp((w.z + cameraPosition.z) / 300., 0., 1.)); return mix(airLight(d), c, exp(-L * thick)); }
vec3 lampLight(vec3 w, vec3 n){ if (uNight < .01) return vec3(0.); vec2 q = (w.xy - uOrg) / (2. * uGlowHalf) + .5; if (any(lessThan(q, vec2(0.))) || any(greaterThan(q, vec2(1.)))) return vec3(0.); vec4 g = texture(uGlow, q); float h = w.z - (g.a * 60. - 5.); return (g.r * vec3(1., .62, .30) + g.g * vec3(1., .72, .42)) * uNight * 2.6 * (h > 4.6 ? exp(-(h - 4.6) * .9) : 1.) * (.45 + .55 * clamp(n.z, 0., 1.)); }
vec3 shade(Surf s, vec3 w, vec3 ng, vec2 frag){
  vec3 V = normalize(cameraPosition - w); float dist = length(cameraPosition - w); vec3 N = s.n; float nv = max(dot(N, V), .02), a = max(s.rough * s.rough, .002);
  vec3 f0 = mix(vec3(.04 * s.spec), s.alb, s.metal), dif = s.alb * (1. - s.metal), L = uSun, H = normalize(L + V); float nl = dot(N, L), nh = max(dot(N, H), 0.), vh = max(dot(V, H), 0.);
  float sh = 0.; if ((nl > 0. || s.thin > 0.) && s.sunv > .003) sh = shadowAt(w, ng, dist, frag) * s.sunv;
  vec4 vi = visAt(w + ng * 2.6); float op = openness(vi, N); vec3 col = s.emi;
  float nlc = max(nl, 0.); if (sh > 0.) { float d = nh * nh * (a * a - 1.) + 1., D = a * a / (3.14159 * d * d), k = a * .5, G = .25 / ((nlc * (1. - k) + k) * (nv * (1. - k) + k)); vec3 F = f0 + (1. - f0) * pow(1. - vh, 5.); col += uSunCol * sh * (nlc * (dif * (1. - F) * .31831 + min(D * G, 60.) * F * (s.thin > .3 ? .12 : 1.)) + dif * .31831 * s.thin * max(-nl * .75 + .25, 0.) * (1. + .8 * pow(max(dot(-V, L), 0.), 6.))); }
  vec3 up = shLight(vec3(0., 0., 1.)); vec3 bounce = vec3(.19, .185, .18) * (up * .60 + mix(vec3(dot(uSunCol, vec3(.33))) * vec3(.94, 1., 1.08), uSunCol, .22) * (.012 + .030 * vi.g)); float cover = 1. - op;
  vec3 amb = shLight(N) * op + bounce * cover + bounce * max(-N.z * .5 + .15, 0.) * op; amb += lampLight(w, N); col += dif * amb * s.ao;
  vec3 R = reflect(-V, N); float ro = openness(vi, normalize(R + ng * .1)), up1 = clamp(R.z * 3. + .5, 0., 1.); float fr = pow(1. - nv, 5.); vec3 Fe = f0 + (max(vec3(1. - s.rough), f0) - f0) * fr; Fe *= mix(1., .45, s.rough * s.rough) * (s.thin > .3 ? .12 : 1.);
  vec3 env = envDir(R, s.rough * (uEnvLod - 1.)); env = mix(bounce, env, clamp(mix(ro * 1.15, 1., up1 * (1. - s.rough) * .5), 0., 1.)); if (s.mirrorK > 0.) env = mix(env, s.mirror, s.mirrorK);
  col += env * Fe * s.ao;
#ifdef COAT
  if (s.coat > 0.) { float nc = max(dot(s.coatN, V), .02), Fc = (.045 + .955 * pow(1. - nc, 5.)) * s.coat; col = s.emi + (col - s.emi) * (1. - Fc); float lc = max(dot(s.coatN, L), 0.), hc = max(dot(s.coatN, H), 0.), a2 = 4e-6, d = hc * hc * (a2 - 1.) + 1.; if (sh > 0.) col += uSunCol * sh * lc * min(a2 / (3.14159 * d * d) * .25 / (lc * nc + .02), 500.) * (.045 + .955 * pow(1. - vh, 5.)) * s.coat; col += s.coatC * Fc * mix(1., s.ao, .5); }
#endif
  return col;
}
`;
const VERT = (o, depth) => `
${depth ? '' : 'out vec3 vW; out vec3 vN;'} uniform float uTime; uniform sampler2D uNoise; uniform vec3 uProbeP[16]; ${WIND} ${o.vpars || ''}
void main(){ vec3 P = position, Nn = normal; mat4 M = modelMatrix;
#ifdef USE_INSTANCING
  mat4 I_ = instanceMatrix; I_[0][3] = I_[1][3] = I_[2][3] = 0.; M = M * I_;   // trees keep extra numbers in that row
#endif
  ${o.vertex || ''}
  vec4 W = M * vec4(P, 1.); ${o.world || ''}
  ${depth ? '' : 'vW = W.xyz; mat3 m3 = mat3(M); vN = m3 * (Nn / vec3(dot(m3[0], m3[0]), dot(m3[1], m3[1]), dot(m3[2], m3[2])));'}
  gl_Position = projectionMatrix * viewMatrix * W; }`;
const FRAG = o => `
precision highp float; precision highp int; ${SHARED}
in vec3 vW; in vec3 vN; layout(location = 0) out vec4 outColor; ${o.pars || ''}
void main(){ if (dot(uClip, vec4(vW, 1.)) < 0.) discard; vec3 ng = normalize(vN); if (!gl_FrontFacing) ng = -ng; Surf s = Surf(vec3(.5), ng, .8, 0., vec3(0.), 1., 1., 1., 0., vec3(0.), 0.
#ifdef COAT
 , 0., ng, vec3(0.)
#endif
 ); float alpha = 1.;
  { ${o.surface || ''} }
  if (uGrey > .5) { s.alb = vec3(.32); s.rough = .9; s.metal = 0.; s.n = ng; s.emi *= 0.; s.mirrorK = 0.; s.sunv = 1.; }
  // an undefined number in one term must not turn the whole surface white (seen on a phone): each input is checked by its bits, which no compiler removes
  if (bad(s.alb)) s.alb = vec3(.3); if (bad(s.n)) s.n = ng; if (bad(vec3(s.rough, s.ao, s.sunv))) { s.rough = .8; s.ao = 1.; s.sunv = 1.; } if (bad(vec3(s.spec, s.metal, s.thin))) { s.spec = 1.; s.metal = 0.; s.thin = 0.; } if (bad(s.emi)) s.emi = vec3(0.); if (bad(s.mirror) || bad(vec3(s.mirrorK))) { s.mirror = vec3(0.); s.mirrorK = 0.; }
  vec3 c = shade(s, vW, ng, gl_FragCoord.xy); if (bad(c)) c = s.alb * shLight(ng);
  outColor = vec4(min(haze(c, vW), vec3(200.)), alpha); }`;
export const depthMaterials = [];
/** o: vpars, vertex (local space, may change P and Nn), world (may change W), pars, surface, alpha (test for the shadow pass), uniforms, params (three.js material settings) */
export function lit(o) {
  const uniforms = { ...U, ...(tile.u || {}), ...(o.uniforms || {}) }, m = new THREE.ShaderMaterial({ glslVersion: THREE.GLSL3, uniforms, vertexShader: VERT(o), fragmentShader: FRAG(o), defines: o.defines || {}, ...(o.params || {}) }); m.name = o.name || 'lit';
  m.userData.depth = () => { if (m.userData.d) return m.userData.d; const d = new THREE.ShaderMaterial({ glslVersion: THREE.GLSL3, uniforms, defines: o.defines || {}, vertexShader: VERT(o, true), side: o.shadowSide ?? THREE.DoubleSide, colorWrite: false, fragmentShader: `precision highp float; uniform sampler2D uNoise; layout(location = 0) out vec4 unused_; ${o.alphaPars || ''}\nvoid main(){ ${o.alpha || ''} unused_ = vec4(0.); }` }); m.userData.d = d; return d; };
  return m;
}
