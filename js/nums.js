// A growing list of numbers in one typed array. Plain lists of this length leave hundreds of megabytes behind while they grow.
/** gives the memory of a used-up array back at once; otherwise it stays until the browser tidies up, which can take minutes. The array is empty afterwards. */
export const drop = a => { if (a && a.byteLength === a.buffer.byteLength && a.buffer.transfer) a.buffer.transfer(0); };
/** numbers of a growing or a plain list as a typed array */
export const flat = (l, T = Float32Array) => l.take ? l.take() : new T(l);
export class Nums {
  constructor(T = Float32Array, size = 3072) { this.a = new T(size); this.length = 0; }
  push(...v) { const n = this.length + v.length; if (n > this.a.length) { const b = new this.a.constructor(Math.max(n, this.a.length * 2)); b.set(this.a); drop(this.a); this.a = b; } for (let i = 0; i < v.length; i++) this.a[this.length + i] = v[i]; return this.length = n; }
  free() { drop(this.a); this.length = 0; }
  /** the numbers without the spare room, as a copy of its own */
  take() { return this.a.slice(0, this.length); }
}
