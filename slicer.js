/*
 * slicer.js: in-browser VAM slicer for the vam-controller print page.
 * Classic script; defines window.VamSlicer.
 *
 *   STL  -> place(): orient, centre on the rotation axis, scale to fit the vial cylinder
 *        -> voxelize(): binary target on the projector's own pixel grid
 *        -> makeSinogram(): parallel-beam projections on the GPU (WebGL2), optional ramp
 *           filter with negatives clipped (filtered back-projection style), 8-bit frames
 *        -> exportNpz() / importNpz(): same layout as vamtoolbox / vamcal, (nR, nTheta, nZ)
 *
 * Geometry (DLP4500 diamond array in pattern mode, 912 columns x 1140 rows):
 *   one column step = dx mm at the vial (from the geometry calibration: vial width in columns),
 *   one row step    = dz = dx / 2 (diamond rows are packed at half the column pitch),
 *   odd rows are offset by half a column (handled by sampling u + halfShift on odd rows).
 * The rotation axis is vertical in the projected image (columns = across the vial, rows = height).
 */
(function () {
  'use strict';
  const S = {};

  // ---------------------------------------------------------------- STL
  S.parseSTL = function (buf) {
    const dv = new DataView(buf);
    if (buf.byteLength >= 84) {
      const n = dv.getUint32(80, true);
      if (84 + 50 * n === buf.byteLength) {
        const t = new Float32Array(n * 9);
        for (let i = 0; i < n; i++) {
          const o = 84 + 50 * i + 12;
          for (let k = 0; k < 9; k++) t[i * 9 + k] = dv.getFloat32(o + 4 * k, true);
        }
        return { tris: t, n, format: 'binary' };
      }
    }
    const txt = new TextDecoder().decode(buf);
    const re = /vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)/g;
    const v = [];
    let m;
    while ((m = re.exec(txt))) v.push(+m[1], +m[2], +m[3]);
    if (!v.length || v.length % 9) throw new Error('not a valid STL (no triangles found)');
    return { tris: new Float32Array(v), n: v.length / 9, format: 'ascii' };
  };

  // ---------------------------------------------------------------- placement
  // o: { up: 'z'|'y'|'x'|'-z'|'-y'|'-x', rotDeg, mode: 'auto'|'fit'|'scale', scale, fill,
  //      vialDiameterMm, marginMm, maxHeightMm }
  S.place = function (tris, o) {
    const n = tris.length / 3;
    const out = new Float32Array(tris.length);
    const up = o.up || 'z';
    const neg = up[0] === '-';
    const ax = up.replace('-', '');
    const th = (o.rotDeg || 0) * Math.PI / 180, c = Math.cos(th), s = Math.sin(th);
    for (let i = 0; i < n; i++) {
      let x = tris[3 * i], y = tris[3 * i + 1], z = tris[3 * i + 2];
      let X, Y, Z;
      if (ax === 'z') { X = x; Y = y; Z = z; }
      else if (ax === 'y') { X = x; Y = -z; Z = y; }
      else { X = y; Y = z; Z = x; }
      if (neg) { Z = -Z; Y = -Y; }
      out[3 * i] = c * X - s * Y; out[3 * i + 1] = s * X + c * Y; out[3 * i + 2] = Z;
    }
    let mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < n; i++) for (let k = 0; k < 3; k++) {
      const v = out[3 * i + k]; if (v < mn[k]) mn[k] = v; if (v > mx[k]) mx[k] = v;
    }
    const cx = (mn[0] + mx[0]) / 2, cy = (mn[1] + mx[1]) / 2;
    let r2 = 0;
    for (let i = 0; i < n; i++) {
      out[3 * i] -= cx; out[3 * i + 1] -= cy; out[3 * i + 2] -= mn[2];
      const q = out[3 * i] ** 2 + out[3 * i + 1] ** 2; if (q > r2) r2 = q;
    }
    const rmax = Math.sqrt(r2), height = mx[2] - mn[2];
    const rAllowed = o.vialDiameterMm / 2 - (o.marginMm || 0);
    let scale;
    const unitW = mx[0] - mn[0], unitD = mx[1] - mn[1];
    const fitScale = Math.min(rAllowed * (o.fill || 1) / rmax, o.maxHeightMm > 0 ? o.maxHeightMm / height : Infinity);
    if (o.mode === 'scale') scale = o.scale;                       // user scale (mm per STL unit)
    else if (o.mode === 'height') scale = o.sizeMm / height;        // final height in mm
    else if (o.mode === 'width') scale = o.sizeMm / Math.max(unitW, unitD);   // final largest width in mm
    else if (o.mode === 'auto') scale = Math.min(o.scale || 1, fitScale);   // real size unless it doesn't fit
    else scale = fitScale;                                         // 'fit': fill the vial
    for (let i = 0; i < out.length; i++) out[i] *= scale;
    const warnings = [];
    if (rmax * scale > rAllowed + 1e-6) warnings.push(`object radius ${(rmax * scale).toFixed(2)} mm exceeds the allowed ${rAllowed.toFixed(2)} mm (vial ${o.vialDiameterMm} mm minus margin)`);
    if (o.maxHeightMm > 0 && height * scale > o.maxHeightMm + 1e-6) warnings.push(`object height ${(height * scale).toFixed(2)} mm exceeds the projected height ${o.maxHeightMm.toFixed(2)} mm`);
    return {
      tris: out, scale, radiusMm: rmax * scale, heightMm: height * scale,
      widthMm: unitW * scale, depthMm: unitD * scale, warnings,
    };
  };

  // ---------------------------------------------------------------- voxelization
  // Rays along z through every (x, y) column centre; triangle crossings are paired (parity).
  // g: { dx, dz, nxy, nz, heightMm } -> Uint8Array nz*nxy*nxy, index = (row*nxy + y)*nxy + x,
  // row 0 = top of the object (projector rows run downward).
  S.voxelize = function (tris, g) {
    const { dx, dz, nxy, nz } = g;
    const H = g.heightMm;
    const half = (nxy - 1) / 2;
    const hits = new Array(nxy * nxy);
    const jx = 1.37e-4, jy = 0.71e-4;          // tiny offsets: avoid rays through vertices/edges
    const nT = tris.length / 9;
    for (let t = 0; t < nT; t++) {
      const o = 9 * t;
      const x0 = tris[o] / dx + half, y0 = tris[o + 1] / dx + half, z0 = tris[o + 2];
      const x1 = tris[o + 3] / dx + half, y1 = tris[o + 4] / dx + half, z1 = tris[o + 5];
      const x2 = tris[o + 6] / dx + half, y2 = tris[o + 7] / dx + half, z2 = tris[o + 8];
      const det = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
      if (Math.abs(det) < 1e-12) continue;     // vertical or degenerate: never crossed by a z ray
      const i0 = Math.max(0, Math.ceil(Math.min(x0, x1, x2) - jx)), i1 = Math.min(nxy - 1, Math.floor(Math.max(x0, x1, x2) - jx));
      const j0 = Math.max(0, Math.ceil(Math.min(y0, y1, y2) - jy)), j1 = Math.min(nxy - 1, Math.floor(Math.max(y0, y1, y2) - jy));
      for (let j = j0; j <= j1; j++) {
        const py = j + jy;
        for (let i = i0; i <= i1; i++) {
          const px = i + jx;
          const a = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / det;
          const b = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / det;
          const c = 1 - a - b;
          if (a < 0 || b < 0 || c < 0) continue;
          const z = a * z0 + b * z1 + c * z2;
          const k = j * nxy + i;
          (hits[k] || (hits[k] = [])).push(z);
        }
      }
    }
    const vol = new Uint8Array(nxy * nxy * nz);
    let filled = 0;
    for (let k = 0; k < hits.length; k++) {
      const h = hits[k];
      if (!h || h.length < 2) continue;
      h.sort((p, q) => p - q);
      for (let m = 0; m + 1 < h.length; m += 2) {
        // rows whose centre z = H - (r + 0.5) dz lies inside [h[m], h[m+1]]
        const rTop = Math.max(0, Math.ceil((H - h[m + 1]) / dz - 0.5));
        const rBot = Math.min(nz - 1, Math.floor((H - h[m]) / dz - 0.5));
        for (let r = rTop; r <= rBot; r++) { vol[r * nxy * nxy + k] = 255; filled++; }
      }
    }
    return { vol, filled };
  };

  // Is every slice a solid disk centred on the rotation axis? (binary mask is only valid then)
  // For each row: rmax = farthest filled voxel from the axis; inside 0.5*rmax nothing may be empty,
  // and inside (rmax - 2 px) at most 2 % may be empty. Rows narrower than 3 px are skipped.
  S.solidRound = function (vol, nxy, nz) {
    const half = (nxy - 1) / 2, n2 = nxy * nxy;
    const d2 = new Float32Array(n2);
    for (let j = 0; j < nxy; j++) for (let i = 0; i < nxy; i++) d2[j * nxy + i] = (i - half) ** 2 + (j - half) ** 2;
    let worst = null, rows = 0;
    for (let r = 0; r < nz; r++) {
      const b = r * n2;
      let rm2 = -1;
      for (let k = 0; k < n2; k++) if (vol[b + k] && d2[k] > rm2) rm2 = d2[k];
      if (rm2 < 0) continue;
      const rm = Math.sqrt(rm2);
      if (rm < 3) continue;
      rows++;
      const rIn = rm - 2, rCore = 0.5 * rm;
      let inside = 0, empty = 0, coreEmpty = 0;
      for (let k = 0; k < n2; k++) {
        if (d2[k] > rIn * rIn) continue;
        inside++;
        if (!vol[b + k]) { empty++; if (d2[k] <= rCore * rCore) coreEmpty++; }
      }
      const frac = inside ? empty / inside : 0;
      const bad = coreEmpty > 0 || frac > 0.02;
      if (bad && (!worst || frac > worst.emptyFrac)) worst = { row: r, emptyFrac: frac, coreEmpty, rPx: rm };
    }
    return { ok: !worst && rows > 0, rows, worst };
  };

  // Max-intensity views for the preview: side (x vs row) and top (x vs y).
  S.views = function (vol, nxy, nz) {
    const side = new Uint8Array(nxy * nz), top = new Uint8Array(nxy * nxy);
    for (let r = 0; r < nz; r++) {
      const base = r * nxy * nxy;
      for (let k = 0; k < nxy * nxy; k++) {
        if (vol[base + k]) { top[k] = 255; side[r * nxy + (k % nxy)] = 255; }
      }
    }
    return { side, top };
  };

  // ---------------------------------------------------------------- sinogram (WebGL2)
  const VS = `#version 300 es
  void main(){ vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2); gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0); }`;
  const FS_PROJ = `#version 300 es
  precision highp float; precision highp sampler3D;
  uniform sampler3D vol; uniform float c, s, halfShift; uniform int n, nz, par;
  out vec4 o;
  void main(){
    float R = (float(n) - 1.0) * 0.5;
    int row = int(gl_FragCoord.y);
    float u = gl_FragCoord.x - 0.5 - R + (((row + par) & 1) == 1 ? halfShift : 0.0);
    float zc = (float(row) + 0.5) / float(nz);
    float acc = 0.0;
    for (int k = 0; k < 4096; k++) {
      if (k >= n) break;
      float t = float(k) - R;
      vec2 p = u * vec2(-s, c) + t * vec2(c, s);
      vec2 tc = (p + R + 0.5) / float(n);
      if (tc.x < 0.0 || tc.y < 0.0 || tc.x > 1.0 || tc.y > 1.0) continue;
      acc += texture(vol, vec3(tc, zc)).r;
    }
    o = vec4(acc, 0.0, 0.0, 1.0);
  }`;
  // Box smoothing along u (width = 2*h+1 columns), applied to the plain projection before the ramp:
  // the ramp turns the voxel staircase into pixel ripple, which would otherwise set the brightness scale.
  const FS_SMOOTH = `#version 300 es
  precision highp float;
  uniform sampler2D p; uniform int n, h;
  out vec4 o;
  void main(){
    ivec2 ij = ivec2(gl_FragCoord.xy);
    float acc = 0.0;
    for (int k = -8; k <= 8; k++) {
      if (k < -h || k > h) continue;
      int x = ij.x + k;
      if (x >= 0 && x < n) acc += texelFetch(p, ivec2(x, ij.y), 0).r;
    }
    o = vec4(acc / float(2 * h + 1), 0.0, 0.0, 1.0);
  }`;
  // Ram-Lak ramp filter along u (spatial kernel: 1/4 at 0, -1/(pi^2 k^2) at odd k).
  const FS_RAMP = `#version 300 es
  precision highp float;
  uniform sampler2D p; uniform int n;
  out vec4 o;
  void main(){
    ivec2 ij = ivec2(gl_FragCoord.xy);
    float acc = 0.25 * texelFetch(p, ij, 0).r;
    for (int k = 1; k < 4096; k += 2) {
      if (k >= n) break;
      float w = -1.0 / (9.8696044 * float(k * k));
      if (ij.x - k >= 0) acc += w * texelFetch(p, ivec2(ij.x - k, ij.y), 0).r;
      if (ij.x + k < n) acc += w * texelFetch(p, ivec2(ij.x + k, ij.y), 0).r;
    }
    o = vec4(acc, 0.0, 0.0, 1.0);
  }`;

  function compile(gl, vs, fs) {
    const mk = (type, src) => {
      const sh = gl.createShader(type); gl.shaderSource(sh, src); gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) throw new Error('shader: ' + gl.getShaderInfoLog(sh));
      return sh;
    };
    const pr = gl.createProgram();
    gl.attachShader(pr, mk(gl.VERTEX_SHADER, vs)); gl.attachShader(pr, mk(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(pr);
    if (!gl.getProgramParameter(pr, gl.LINK_STATUS)) throw new Error('link: ' + gl.getProgramInfoLog(pr));
    return pr;
  }
  function floatTarget(gl, w, h) {
    const tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.R32F, w, h, 0, gl.RED, gl.FLOAT, null);
    for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.NEAREST], [gl.TEXTURE_MAG_FILTER, gl.NEAREST],
      [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    const fb = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, tex, 0);
    if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE) throw new Error('float framebuffer not supported');
    return { tex, fb };
  }

  // opts: { nAngles, filter: 'ramp'|'none'|'binary', halfShift (columns, applied on odd projector rows),
  //        topRow (projector row of the object's first row: sets the odd/even parity), gain (0..1],
  //        smooth (box width in columns before the ramp: 1 = off, 3, 5),
  //        norm: { mode: 'fraction', value: f }  -> 255 x gain at f x the brightest value (clips above)
  //            | { mode: 'percentile', value: p } -> 255 x gain at the p-th percentile of the positive values
  //        (legacy: percentile: p), onProgress }
  //   'binary': 255 x gain wherever the ray crosses at least half a voxel of the part, else 0 (no filter).
  // returns { frames: Uint8Array(nA*nz*nu), nA, nu, nz, angles, pmax, pref, norm, clippedFrac, predict, ms }
  S.makeSinogram = async function (vol, nxy, nz, opts) {
    const t0 = performance.now();
    const nA = opts.nAngles || 360, nu = nxy;
    const cv = document.createElement('canvas'); cv.width = nu; cv.height = nz;
    const gl = cv.getContext('webgl2', { antialias: false, preserveDrawingBuffer: false });
    if (!gl) throw new Error('WebGL2 is not available in this browser');
    if (!gl.getExtension('EXT_color_buffer_float')) throw new Error('this GPU cannot render float textures (EXT_color_buffer_float)');
    const max3d = gl.getParameter(gl.MAX_3D_TEXTURE_SIZE);
    if (nxy > max3d || nz > max3d) throw new Error(`volume ${nxy}x${nxy}x${nz} exceeds the GPU 3D texture limit ${max3d}`);

    const vtex = gl.createTexture();
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_3D, vtex);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage3D(gl.TEXTURE_3D, 0, gl.R8, nxy, nxy, nz, 0, gl.RED, gl.UNSIGNED_BYTE, vol);
    for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR],
      [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_R, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_3D, k, v);

    const pProj = compile(gl, VS, FS_PROJ), pRamp = compile(gl, VS, FS_RAMP), pSmooth = compile(gl, VS, FS_SMOOTH);
    const A = floatTarget(gl, nu, nz), B = floatTarget(gl, nu, nz), C = floatTarget(gl, nu, nz);
    gl.viewport(0, 0, nu, nz);
    gl.bindVertexArray(gl.createVertexArray());
    const buf = new Float32Array(nu * nz * 4);
    const ramp = opts.filter === 'ramp', binary = opts.filter === 'binary';
    const sh = ramp ? Math.max(0, Math.min(8, Math.floor(((opts.smooth || 1) - 1) / 2))) : 0;
    const angles = new Float32Array(nA);
    for (let k = 0; k < nA; k++) angles[k] = k * 360 / nA;

    const render = (k) => {
      const th = angles[k] * Math.PI / 180;
      gl.useProgram(pProj);
      gl.bindFramebuffer(gl.FRAMEBUFFER, A.fb);
      gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_3D, vtex);
      gl.uniform1i(gl.getUniformLocation(pProj, 'vol'), 0);
      gl.uniform1f(gl.getUniformLocation(pProj, 'c'), Math.cos(th));
      gl.uniform1f(gl.getUniformLocation(pProj, 's'), Math.sin(th));
      gl.uniform1f(gl.getUniformLocation(pProj, 'halfShift'), opts.halfShift || 0);
      gl.uniform1i(gl.getUniformLocation(pProj, 'n'), nxy);
      gl.uniform1i(gl.getUniformLocation(pProj, 'nz'), nz);
      gl.uniform1i(gl.getUniformLocation(pProj, 'par'), (opts.topRow || 0) & 1);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
      let src = A;
      if (sh > 0) {
        gl.useProgram(pSmooth);
        gl.bindFramebuffer(gl.FRAMEBUFFER, C.fb);
        gl.activeTexture(gl.TEXTURE1); gl.bindTexture(gl.TEXTURE_2D, A.tex);
        gl.uniform1i(gl.getUniformLocation(pSmooth, 'p'), 1);
        gl.uniform1i(gl.getUniformLocation(pSmooth, 'n'), nu);
        gl.uniform1i(gl.getUniformLocation(pSmooth, 'h'), sh);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
        src = C;
      }
      if (ramp) {
        gl.useProgram(pRamp);
        gl.bindFramebuffer(gl.FRAMEBUFFER, B.fb);
        gl.activeTexture(gl.TEXTURE1); gl.bindTexture(gl.TEXTURE_2D, src.tex);
        gl.uniform1i(gl.getUniformLocation(pRamp, 'p'), 1);
        gl.uniform1i(gl.getUniformLocation(pRamp, 'n'), nu);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
      }
      gl.readPixels(0, 0, nu, nz, gl.RGBA, gl.FLOAT, buf);   // reads the bound framebuffer (A, or B after the ramp)
    };
    const yieldUI = () => new Promise(r => setTimeout(r, 0));

    // pass 1: global maximum and a sample of the positive values (for percentile scaling)
    let pmax = 0;
    const norm = opts.norm || { mode: 'percentile', value: opts.percentile || 100 };
    const sample = [];
    let nPos = 0;
    for (let k = 0; k < nA; k++) {
      render(k);
      for (let i = 0; i < nu * nz; i++) {
        const v = buf[4 * i];
        if (v > 0) { if (v > pmax) pmax = v; if ((nPos++ % 7) === 0) sample.push(v); }
      }
      if (k % 8 === 0) { opts.onProgress && opts.onProgress(0.5 * k / nA, `projecting ${k}/${nA} (pass 1: scale)`); await yieldUI(); }
    }
    if (!(pmax > 0)) throw new Error('empty sinogram: the object did not land inside the voxel grid');
    const gain = opts.gain || 1;
    const sv = Float32Array.from(sample).sort();
    const pctVal = (p) => p >= 100 || sv.length < 100 ? pmax : sv[Math.min(sv.length - 1, Math.floor(p / 100 * sv.length))];
    const refOf = (nm) => nm.mode === 'fraction' ? Math.max(1e-9, Math.min(1, nm.value || 1)) * pmax : pctVal(nm.value || 100);
    // what each brightness setting would give (from the sample): mean lit gray (0..1) and clipped fraction of lit pixels
    const predictFor = (ref) => {
      if (binary) return { meanLit: gain, clipped: 0 };
      const g = gain * 255 / ref; let lit = 0, sum = 0, clip = 0;
      for (let i = 0; i < sv.length; i++) {
        const q = Math.round(sv[i] * g); if (q < 1) continue;
        lit++; if (q > 255) { clip++; sum += 255; } else sum += q;
      }
      return { meanLit: lit ? sum / lit / 255 : 0, clipped: lit ? clip / lit : 0 };
    };
    const predict = [];
    for (const f of [1, 0.6, 0.4, 0.25]) predict.push(Object.assign({ label: f === 1 ? 'brightest' : `${f} × brightest`, mode: 'fraction', value: f }, predictFor(f * pmax)));
    for (const p of [99.9, 99.5]) predict.push(Object.assign({ label: `${p}th pct`, mode: 'percentile', value: p }, predictFor(pctVal(p))));
    const pref = binary ? 1 : refOf(norm);
    // pass 2: quantize. Frame layout [k][row][u]; GL row y = projector row (we wrote row = gl_FragCoord.y).
    const frames = new Uint8Array(nA * nz * nu);
    const g = gain * 255 / pref, gBin = Math.round(gain * 255);
    let clipped = 0, nLit = 0;
    for (let k = 0; k < nA; k++) {
      render(k);
      const off = k * nz * nu;
      for (let i = 0; i < nu * nz; i++) {
        const v = buf[4 * i];
        if (binary) { frames[off + i] = v >= 0.5 ? gBin : 0; continue; }
        if (v <= 0) { frames[off + i] = 0; continue; }
        const q = Math.round(v * g);
        if (q >= 1) nLit++;
        if (q > 255) { frames[off + i] = 255; clipped++; } else frames[off + i] = q;
      }
      if (k % 8 === 0) { opts.onProgress && opts.onProgress(0.5 + 0.5 * k / nA, `projecting ${k}/${nA} (pass 2: frames)`); await yieldUI(); }
    }
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    opts.onProgress && opts.onProgress(1, 'done');
    return { frames, nA, nu, nz, angles, pmax, pref, norm: binary ? { mode: 'binary', value: 1 } : norm,
      percentile: norm.mode === 'percentile' ? norm.value : null, clippedFrac: nLit ? clipped / nLit : 0,
      smooth: sh * 2 + 1, filter: opts.filter, predict, ms: performance.now() - t0 };
  };

  // ---------------------------------------------------------------- dose check
  // Back-project the frames of a few rows (straight rays, no absorption) and compare the light the part gets with
  // the light just outside it and inside enclosed holes. All values are relative to the part's median dose in that row.
  //   weakest: 2nd percentile of the part (its least-lit surfaces, e.g. a bore wall)
  //   outside: median of the 1–3 px ring just outside the part (where overgrowth starts)
  //   holes:   mean of empty pixels enclosed by the part in that slice (null if none)
  // A clean print needs weakest > outside (and holes well below both).
  S.doseCheck = function (sino, vol, nxy, opts) {
    const { frames, nA, nu, nz, angles } = sino;
    const half = (nxy - 1) / 2, R = (nu - 1) / 2, n2 = nxy * nxy;
    const rows = (opts && opts.rows) || [0.25, 0.5, 0.75].map(f => Math.min(nz - 1, Math.floor(f * nz)));
    const par = ((opts && opts.topRow) || 0) & 1, hs = (opts && opts.halfShift) || 0;
    const res = [];
    const cs = Array.from(angles, a => [Math.cos(a * Math.PI / 180), Math.sin(a * Math.PI / 180)]);
    for (const row of rows) {
      const T = vol.subarray(row * n2, (row + 1) * n2);
      let any = false; for (let i = 0; i < n2; i++) if (T[i]) { any = true; break; }
      if (!any) continue;
      const shift = ((row + par) & 1) ? hs : 0;
      const D = new Float32Array(n2);
      for (let k = 0; k < nA; k++) {
        const c = cs[k][0], s = cs[k][1], base = k * nz * nu + row * nu;
        for (let y = 0; y < nxy; y++) {
          const Y = y - half;
          let i = -(0 - half) * s + Y * c + R - shift;     // u + R - shift at x = 0
          for (let x = 0; x < nxy; x++, i -= s) {
            const i0 = Math.floor(i), w = i - i0;
            let v = 0;
            if (i0 >= 0 && i0 < nu) v += (1 - w) * frames[base + i0];
            if (i0 + 1 >= 0 && i0 + 1 < nu) v += w * frames[base + i0 + 1];
            D[y * nxy + x] += v;
          }
        }
      }
      for (let i = 0; i < n2; i++) D[i] /= nA * 255;
      // ring 1–3 px outside the part (8-neighbour dilation), and enclosed empty pixels (not reachable from the border)
      let m = Uint8Array.from(T, v => v ? 1 : 0);
      const ring = [];
      for (let it = 0; it < 3; it++) {
        const m2 = m.slice();
        for (let y = 1; y < nxy - 1; y++) for (let x = 1; x < nxy - 1; x++) {
          const i = y * nxy + x; if (m[i]) continue;
          if (m[i - 1] || m[i + 1] || m[i - nxy] || m[i + nxy] || m[i - nxy - 1] || m[i - nxy + 1] || m[i + nxy - 1] || m[i + nxy + 1]) { m2[i] = 2; ring.push(D[i]); }
        }
        m = m2;
      }
      const seen = new Uint8Array(n2), stack = [];
      for (let x = 0; x < nxy; x++) { stack.push(x, (nxy - 1) * nxy + x); }
      for (let y = 0; y < nxy; y++) { stack.push(y * nxy, y * nxy + nxy - 1); }
      while (stack.length) {
        const i = stack.pop(); if (seen[i] || T[i]) continue; seen[i] = 1;
        const x = i % nxy, y = (i - x) / nxy;
        if (x > 0) stack.push(i - 1); if (x < nxy - 1) stack.push(i + 1); if (y > 0) stack.push(i - nxy); if (y < nxy - 1) stack.push(i + nxy);
      }
      const part = [], holes = [];
      for (let i = 0; i < n2; i++) { if (T[i]) part.push(D[i]); else if (!seen[i]) holes.push(D[i]); }
      const srt = a => Float32Array.from(a).sort();
      const p = srt(part), med = p[Math.floor(p.length / 2)];
      const rg = srt(ring);
      res.push({ row, median: med, weakest: p[Math.floor(0.02 * (p.length - 1))] / med,
        outside: rg.length ? rg[Math.floor(rg.length / 2)] / med : 0,
        holes: holes.length > 3 ? holes.reduce((a, b) => a + b, 0) / holes.length / med : null });
    }
    if (!res.length) return null;
    const hs2 = res.filter(r => r.holes != null);
    return { rows: res, weakest: Math.min(...res.map(r => r.weakest)), outside: Math.max(...res.map(r => r.outside)),
      holes: hs2.length ? Math.max(...hs2.map(r => r.holes)) : null, median: res[Math.floor(res.length / 2)].median };
  };

  // ---------------------------------------------------------------- npz export / import
  const CRC = (() => { const t = new Uint32Array(256); for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; } return t; })();
  function crc32(crc, u8) { crc = ~crc >>> 0; for (let i = 0; i < u8.length; i++) crc = CRC[(crc ^ u8[i]) & 255] ^ (crc >>> 8); return ~crc >>> 0; }
  function npyHeader(descr, shape) {
    let h = `{'descr': '${descr}', 'fortran_order': False, 'shape': (${shape.join(', ')}${shape.length === 1 ? ',' : ''}), }`;
    const total = 10 + h.length + 1;
    h += ' '.repeat((64 - (total % 64)) % 64) + '\n';
    const out = new Uint8Array(10 + h.length);
    out.set([0x93, 0x4E, 0x55, 0x4D, 0x50, 0x59, 1, 0, h.length & 255, h.length >> 8]);
    out.set(new TextEncoder().encode(h), 10);
    return out;
  }
  async function deflateChunks(chunks) {      // -> {data: Uint8Array, crc, size}
    const cs = new CompressionStream('deflate-raw');
    const w = cs.writable.getWriter();
    let crc = 0, size = 0;
    const done = new Response(cs.readable).arrayBuffer();
    for (const c of chunks()) { crc = crc32(crc, c); size += c.length; await w.write(c); }
    await w.close();
    return { data: new Uint8Array(await done), crc, size };
  }
  // entries: [{name, chunks: () => iterator of Uint8Array}]
  async function zip(entries) {
    const parts = [], central = [];
    let off = 0;
    for (const e of entries) {
      const name = new TextEncoder().encode(e.name);
      const z = await deflateChunks(e.chunks);
      const lh = new DataView(new ArrayBuffer(30));
      lh.setUint32(0, 0x04034b50, true); lh.setUint16(4, 20, true); lh.setUint16(6, 0, true); lh.setUint16(8, 8, true);
      lh.setUint32(14, z.crc, true); lh.setUint32(18, z.data.length, true); lh.setUint32(22, z.size, true);
      lh.setUint16(26, name.length, true);
      parts.push(new Uint8Array(lh.buffer), name, z.data);
      const ch = new DataView(new ArrayBuffer(46));
      ch.setUint32(0, 0x02014b50, true); ch.setUint16(4, 20, true); ch.setUint16(6, 20, true); ch.setUint16(10, 8, true);
      ch.setUint32(16, z.crc, true); ch.setUint32(20, z.data.length, true); ch.setUint32(24, z.size, true);
      ch.setUint16(28, name.length, true); ch.setUint32(42, off, true);
      central.push(new Uint8Array(ch.buffer), name);
      off += 30 + name.length + z.data.length;
    }
    const cdSize = central.reduce((a, b) => a + b.length, 0);
    const end = new DataView(new ArrayBuffer(22));
    end.setUint32(0, 0x06054b50, true); end.setUint16(8, entries.length, true); end.setUint16(10, entries.length, true);
    end.setUint32(12, cdSize, true); end.setUint32(16, off, true);
    return new Blob([...parts, ...central, new Uint8Array(end.buffer)], { type: 'application/zip' });
  }

  // Sinogram -> .npz with array float32 (nR, nTheta, nZ) in 0..1 (vamtoolbox/vamcal layout),
  // angles (deg), meta strings. Streams the transpose so the full float array never sits in memory.
  S.exportNpz = function (sino, meta) {
    const { frames, nA, nu, nz, angles } = sino;
    const arrChunks = function* () {
      yield npyHeader('<f4', [nu, nA, nz]);
      const row = new Float32Array(nA * nz);
      for (let u = 0; u < nu; u++) {
        for (let k = 0; k < nA; k++) {
          const base = k * nz * nu + u;
          for (let r = 0; r < nz; r++) row[k * nz + r] = frames[base + r * nu] / 255;
        }
        yield new Uint8Array(row.buffer.slice(0));
      }
    };
    const ang = new Float64Array(Array.from(angles));
    const metaStrs = Object.entries(meta).map(([k, v]) => `${k}=${JSON.stringify(v)}`);
    const L = Math.max(1, ...metaStrs.map(s => s.length));
    const metaBytes = new Uint8Array(metaStrs.length * L * 4);       // numpy '<U{L}' = UTF-32LE, fixed width
    metaStrs.forEach((s, i) => { for (let j = 0; j < s.length; j++) new DataView(metaBytes.buffer).setUint32((i * L + j) * 4, s.codePointAt(j), true); });
    return zip([
      { name: 'array.npy', chunks: arrChunks },
      { name: 'angles.npy', chunks: function* () { yield npyHeader('<f8', [nA]); yield new Uint8Array(ang.buffer); } },
      { name: 'meta.npy', chunks: function* () { yield npyHeader(`<U${L}`, [metaStrs.length]); yield metaBytes; } },
    ]);
  };

  async function inflate(u8) {
    const ds = new DecompressionStream('deflate-raw');
    return new Uint8Array(await new Response(new Blob([u8]).stream().pipeThrough(ds)).arrayBuffer());
  }
  async function unzip(buf) {
    const dv = new DataView(buf), u8 = new Uint8Array(buf);
    let e = buf.byteLength - 22;
    while (e >= 0 && dv.getUint32(e, true) !== 0x06054b50) e--;
    if (e < 0) throw new Error('not a zip/npz file');
    const n = dv.getUint16(e + 10, true);
    let p = dv.getUint32(e + 16, true);
    const out = {};
    for (let i = 0; i < n; i++) {
      const method = dv.getUint16(p + 10, true), csize = dv.getUint32(p + 20, true);
      const nl = dv.getUint16(p + 28, true), xl = dv.getUint16(p + 30, true), cl = dv.getUint16(p + 32, true);
      const lho = dv.getUint32(p + 42, true);
      const name = new TextDecoder().decode(u8.subarray(p + 46, p + 46 + nl));
      const start = lho + 30 + dv.getUint16(lho + 26, true) + dv.getUint16(lho + 28, true);
      const raw = u8.subarray(start, start + csize);
      out[name] = method === 0 ? raw.slice() : method === 8 ? await inflate(raw) : null;
      p += 46 + nl + xl + cl;
    }
    return out;
  }
  function parseNpy(u8) {
    const hl = u8[8] | (u8[9] << 8);
    const head = new TextDecoder().decode(u8.subarray(10, 10 + hl));
    const descr = /'descr':\s*'([^']+)'/.exec(head)[1];
    const fortran = /'fortran_order':\s*True/.test(head);
    const shape = /'shape':\s*\(([^)]*)\)/.exec(head)[1].split(',').map(s => s.trim()).filter(Boolean).map(Number);
    const body = u8.slice(10 + hl).buffer;
    let data;
    if (descr === '<f4') data = new Float32Array(body);
    else if (descr === '<f8') data = new Float64Array(body);
    else if (descr === '|u1' || descr === '<u1') data = new Uint8Array(body);
    else throw new Error('unsupported npy dtype ' + descr);
    return { data, shape, fortran, descr };
  }
  // .npz (ours, or vamcal's save_npz of an old-site .sino) -> sinogram object.
  S.importNpz = async function (buf) {
    const files = await unzip(buf);
    if (!files['array.npy']) throw new Error('npz has no "array" entry');
    const a = parseNpy(files['array.npy']);
    if (a.shape.length !== 3) throw new Error('array must be 3-D (nR, nTheta, nZ)');
    if (a.fortran) throw new Error('Fortran-ordered arrays are not supported');
    const [nR, nT, nZ] = a.shape;
    let mx = 0; for (let i = 0; i < a.data.length; i++) if (a.data[i] > mx) mx = a.data[i];
    const sc = mx > 0 ? 255 / mx : 0;
    const frames = new Uint8Array(nT * nZ * nR);
    for (let u = 0; u < nR; u++) for (let k = 0; k < nT; k++) for (let r = 0; r < nZ; r++) {
      const v = a.data[(u * nT + k) * nZ + r];
      frames[k * nZ * nR + r * nR + u] = v <= 0 ? 0 : Math.round(v * sc);
    }
    let angles = new Float32Array(nT).map((_, k) => k * 360 / nT);
    if (files['angles.npy']) { const an = parseNpy(files['angles.npy']); if (an.data.length === nT) angles = Float32Array.from(an.data); }
    const meta = {};
    if (files['meta.npy']) {
      const m = files['meta.npy'], hl = m[8] | (m[9] << 8), head = new TextDecoder().decode(m.subarray(10, 10 + hl));
      const L = +(/<U(\d+)/.exec(head) || [0, 0])[1];
      if (L) {
        const dv = new DataView(m.buffer, m.byteOffset + 10 + hl);
        const cnt = (m.length - 10 - hl) / (4 * L);
        for (let i = 0; i < cnt; i++) {
          let s = ''; for (let j = 0; j < L; j++) { const c = dv.getUint32((i * L + j) * 4, true); if (!c) break; s += String.fromCodePoint(c); }
          const eq = s.indexOf('='); if (eq > 0) meta[s.slice(0, eq)] = s.slice(eq + 1);
        }
      }
    }
    return { frames, nA: nT, nu: nR, nz: nZ, angles, meta, source: 'npz' };
  };

  // Nearest-neighbour resample of every frame to (nu2, nz2), for imported low-resolution sinograms.
  S.resample = function (sino, nu2, nz2) {
    const { frames, nA, nu, nz } = sino;
    const out = new Uint8Array(nA * nz2 * nu2);
    const ui = new Int32Array(nu2).map((_, i) => Math.min(nu - 1, Math.floor((i + 0.5) * nu / nu2)));
    for (let k = 0; k < nA; k++) for (let r = 0; r < nz2; r++) {
      const sr = Math.min(nz - 1, Math.floor((r + 0.5) * nz / nz2));
      const src = k * nz * nu + sr * nu, dst = k * nz2 * nu2 + r * nu2;
      for (let i = 0; i < nu2; i++) out[dst + i] = frames[src + ui[i]];
    }
    return Object.assign({}, sino, { frames: out, nu: nu2, nz: nz2 });
  };

  window.VamSlicer = S;
})();
