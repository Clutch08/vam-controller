/* pm100.js — Thorlabs PM100D2 / PM100D / PM100A / PM100USB power meter over WebUSB (USBTMC + SCPI),
   plus a small live chart. Chrome/Edge only (WebUSB). One tab at a time can hold the meter.

   const pm = new VamPM100();
   await pm.connect();                 // device chooser (needs a click)   | await pm.autoConnect()
   await pm.setup({ wl: 405, avg: 100, lowBandwidth: true });
   pm.start();                         // continuous readings → 'reading' events {t, wall, W}
   await pm.zero();                    // sensor covered
   pm.stop(); await pm.disconnect();
   events: 'reading' (detail {t, wall, W}), 'status' (detail {connected, busy, msg}), 'error' (detail message)
*/
(function () {
  'use strict';
  const THORLABS_VID = 0x1313;
  const S130C_AREA_CM2 = Math.PI * 0.475 * 0.475;   // 9.5 mm aperture

  const sleep = (ms) => new Promise(r => setTimeout(r, ms));
  const withTimeout = (p, ms, what) => Promise.race([p, new Promise((_, rej) => setTimeout(() => rej(new Error(`${what}: no reply in ${ms} ms`)), ms))]);

  class VamPM100 extends EventTarget {
    constructor() {
      super();
      this.dev = null; this.intf = null; this.epOut = null; this.epIn = null; this.inSize = 64;
      this.tag = 0; this.chain = Promise.resolve();
      this.idn = ''; this.sensor = ''; this.settings = {};
      this.running = false; this.t0 = performance.now();
      this.lastError = '';
      if ('usb' in navigator) navigator.usb.addEventListener('disconnect', (e) => {
        if (this.dev && e.device === this.dev) { this.running = false; this.dev = null; this._status('meter unplugged'); }
      });
    }
    static get supported() { return 'usb' in navigator; }
    static get S130C_AREA_CM2() { return S130C_AREA_CM2; }
    get connected() { return !!(this.dev && this.dev.opened); }
    _status(msg) { this.dispatchEvent(new CustomEvent('status', { detail: { connected: this.connected, running: this.running, msg } })); }

    async connect() {
      if (!VamPM100.supported) throw new Error('WebUSB unavailable: use Chrome or Edge');
      const dev = await navigator.usb.requestDevice({ filters: [{ vendorId: THORLABS_VID }] });
      await this._open(dev);
    }
    async autoConnect() {
      if (!VamPM100.supported) return false;
      const devs = (await navigator.usb.getDevices()).filter(d => d.vendorId === THORLABS_VID);
      for (const d of devs) { try { await this._open(d); return true; } catch (e) { this.lastError = e.message; } }
      return false;
    }
    async _open(dev) {
      await dev.open();
      if (!dev.configuration) await dev.selectConfiguration(1);
      let found = null;
      for (const itf of dev.configuration.interfaces) {
        for (const alt of itf.alternates) if (alt.interfaceClass === 0xFE && alt.interfaceSubclass === 0x03) { found = { itf, alt }; break; }
        if (found) break;
      }
      if (!found) { await dev.close(); throw new Error('no USBTMC interface on this Thorlabs device (firmware-update mode?)'); }
      try { await dev.claimInterface(found.itf.interfaceNumber); }
      catch (e) { await dev.close().catch(() => {}); throw new Error('could not claim the meter: another tab or program (Thorlabs app, pm100_logger.py) is using it'); }
      if (found.alt.alternateSetting) await dev.selectAlternateInterface(found.itf.interfaceNumber, found.alt.alternateSetting);
      const out = found.alt.endpoints.find(e => e.direction === 'out' && e.type === 'bulk');
      const inn = found.alt.endpoints.find(e => e.direction === 'in' && e.type === 'bulk');
      this.dev = dev; this.intf = found.itf.interfaceNumber; this.epOut = out.endpointNumber; this.epIn = inn.endpointNumber; this.inSize = inn.packetSize || 64;
      this.tag = 0;
      try { await withTimeout(this._clearBuffers(), 1500, 'clear'); } catch (_) {}
      await this._remoteEnable();
      this.idn = await this.query('*IDN?');
      try { this.sensor = await this.query('SYST:SENS:IDN?'); } catch (_) { this.sensor = '?'; }
      this._status('connected');
    }
    async _clearBuffers() {
      // USBTMC INITIATE_CLEAR (class request 5) then poll CHECK_CLEAR_STATUS (6)
      try {
        await this.dev.controlTransferIn({ requestType: 'class', recipient: 'interface', request: 5, value: 0, index: this.intf }, 1);
        for (let i = 0; i < 20; i++) {
          const r = await this.dev.controlTransferIn({ requestType: 'class', recipient: 'interface', request: 6, value: 0, index: this.intf }, 2);
          if (!r.data || r.data.getUint8(0) !== 2) break;   // 2 = STATUS_PENDING
          if (r.data.byteLength > 1 && (r.data.getUint8(1) & 1)) {   // bmClear.D0: stale reply waiting in Bulk-IN, drain it
            await withTimeout(this.dev.transferIn(this.epIn, 4096 + this.inSize), 200, 'drain').catch(() => {});
          }
          await sleep(50);
        }
      } catch (_) {}
      // reset both bulk pipes (also aborts a transferIn left pending by a timeout): after a timed-out
      // read the IN data toggle is out of step and the PM100D2's later replies are silently dropped
      await this.dev.clearHalt('out', this.epOut).catch(() => {});
      await this.dev.clearHalt('in', this.epIn).catch(() => {});
    }
    async _remoteEnable(on = true) {
      // USB488 REN_CONTROL (class request 160). The PM100D2 (fw 1.0.8.8) takes commands but never
      // answers a query until the host asserts REN (tested 2026-12-09 on the lab's meter).
      try {
        const cap = await this.dev.controlTransferIn({ requestType: 'class', recipient: 'interface', request: 7, value: 0, index: this.intf }, 0x18);
        if (!cap.data || cap.data.byteLength < 15 || !(cap.data.getUint8(14) & 0x02)) return;   // REN/GTL/LLO not supported
        await this.dev.controlTransferIn({ requestType: 'class', recipient: 'interface', request: 160, value: on ? 1 : 0, index: this.intf }, 1);
      } catch (_) {}
    }
    async disconnect() {
      this.running = false;
      await this.chain.catch(() => {});
      if (this.dev) {
        await this._remoteEnable(false);   // console front panel back to local
        try { await this.dev.releaseInterface(this.intf); } catch (_) {} try { await this.dev.close(); } catch (_) {} }
      this.dev = null; this._status('disconnected');
    }

    // ---- USBTMC framing (serialized: one command/reply at a time)
    _lock(fn) { const p = this.chain.then(fn, fn); this.chain = p.catch(() => {}); return p; }
    _nextTag() { this.tag = this.tag % 255 + 1; return this.tag; }
    async _write(cmd) {
      const data = new TextEncoder().encode(cmd.trim() + '\n');
      const t = this._nextTag(), pad = (4 - data.length % 4) % 4;
      const buf = new Uint8Array(12 + data.length + pad);
      const dv = new DataView(buf.buffer);
      buf[0] = 1; buf[1] = t; buf[2] = (~t) & 0xFF; dv.setUint32(4, data.length, true); buf[8] = 1;   // DEV_DEP_MSG_OUT, EOM
      buf.set(data, 12);
      const r = await this.dev.transferOut(this.epOut, buf);
      if (r.status !== 'ok') throw new Error('USB write ' + r.status);
    }
    async _read(timeoutMs) {
      let out = '';
      for (let guard = 0; guard < 64; guard++) {
        const t = this._nextTag(), req = new Uint8Array(12), dv = new DataView(req.buffer);
        req[0] = 2; req[1] = t; req[2] = (~t) & 0xFF; dv.setUint32(4, 4096, true);        // REQUEST_DEV_DEP_MSG_IN
        await this.dev.transferOut(this.epOut, req);
        const r = await withTimeout(this.dev.transferIn(this.epIn, 4096 + this.inSize), timeoutMs, 'meter');
        if (r.status !== 'ok') throw new Error('USB read ' + r.status);
        let bytes = new Uint8Array(r.data.buffer, r.data.byteOffset, r.data.byteLength);
        if (bytes.length < 12 || bytes[0] !== 2) throw new Error('bad USBTMC reply');
        const size = new DataView(bytes.buffer, bytes.byteOffset).getUint32(4, true), eom = bytes[8] & 1;
        let chunk = bytes.slice(12);
        while (chunk.length < size) {
          const more = await withTimeout(this.dev.transferIn(this.epIn, 4096 + this.inSize), timeoutMs, 'meter');
          const mb = new Uint8Array(more.data.buffer, more.data.byteOffset, more.data.byteLength);
          const c2 = new Uint8Array(chunk.length + mb.length); c2.set(chunk); c2.set(mb, chunk.length); chunk = c2;
        }
        out += new TextDecoder().decode(chunk.slice(0, size));
        if (eom) return out.trim();
      }
      throw new Error('reply too long');
    }
    write(cmd) { return this._lock(() => this._write(cmd)); }
    query(cmd, timeoutMs = 4000) {
      return this._lock(async () => {
        try { await this._write(cmd); return await this._read(timeoutMs); }
        catch (e) {
          if (!this.dev || !/no reply/.test(e.message)) throw e;
          await withTimeout(this._clearBuffers(), 1500, 'clear').catch(() => {});   // one retry after flushing
          await this._write(cmd); return this._read(timeoutMs);
        }
      });
    }

    // ---- PM100 SCPI
    async setup({ wl = 405, avg = 100, lowBandwidth = true } = {}) {
      await this.write(`SENS:CORR:WAV ${wl}`);
      await this.write(`SENS:AVER:COUN ${Math.max(1, Math.round(avg))}`);
      await this.write('SENS:POW:UNIT W');
      await this.write('SENS:POW:RANG:AUTO ON');
      await this.write(`INP:PDI:FILT:LPAS:STAT ${lowBandwidth ? 1 : 0}`);
      await this.write('CONF:POW');
      return this.readSettings();
    }
    async readSettings() {
      const q = async (c) => { try { return await this.query(c); } catch (_) { return '?'; } };
      this.settings = {
        wavelength_nm: parseFloat(await q('SENS:CORR:WAV?')), avg_count: parseInt(await q('SENS:AVER:COUN?')),
        bandwidth_low: (await q('INP:PDI:FILT:LPAS:STAT?')).trim() === '1', range_W: parseFloat(await q('SENS:POW:RANG:UPP?')),
        zero_W: parseFloat(await q('SENS:CORR:COLL:ZERO:MAGN?')), wl_min: parseFloat(await q('SENS:CORR:WAV? MIN')), wl_max: parseFloat(await q('SENS:CORR:WAV? MAX')),
      };
      const err = await q('SYST:ERR?');
      this.settings.error = /^\+?0[,\s]/.test(err) ? '' : err;
      return this.settings;
    }
    async readPower() { return parseFloat(await this.query('READ?', 8000)); }
    async zero(timeoutS = 30) {
      const was = this.running; this.running = false;
      await this.chain.catch(() => {});
      await this.write('SENS:CORR:COLL:ZERO:INIT');
      const t0 = performance.now();
      while (performance.now() - t0 < timeoutS * 1000) {
        await sleep(300);
        try { const s = await this.query('SENS:CORR:COLL:ZERO:STAT?'); if (/^\+?0$/.test(s.trim())) break; } catch (_) {}
      }
      await this.write('CONF:POW');
      const z = parseFloat(await this.query('SENS:CORR:COLL:ZERO:MAGN?'));
      this.settings.zero_W = z;
      if (was) this.start();
      return z;
    }

    // ---- continuous reading
    start() {
      if (this.running || !this.connected) return;
      this.running = true; this._status('reading');
      const gen = this.gen = (this.gen || 0) + 1;
      (async () => {
        let fails = 0;
        while (this.running && this.gen === gen && this.connected) {
          try {
            const W = await this.readPower();
            fails = 0;
            this.dispatchEvent(new CustomEvent('reading', { detail: { t: (performance.now() - this.t0) / 1000, wall: Date.now(), W } }));
          } catch (e) {
            fails++;
            this.dispatchEvent(new CustomEvent('error', { detail: e.message }));
            if (fails >= 3) {          // recover: reopen the device
              try { const d = this.dev; await this.disconnect(); await sleep(300); await this._open(d); await this.setup(this.lastSetup || {}); fails = 0; this.running = true; this.gen = gen; }
              catch (e2) { this.running = false; this._status('read failed: ' + e2.message); return; }
            }
            await sleep(300);
          }
        }
        if (this.gen === gen) this._status('stopped');
      })();
    }
    stop() { this.running = false; }
  }
  // remember the last setup so a recovery can restore it
  const origSetup = VamPM100.prototype.setup;
  VamPM100.prototype.setup = function (o) { this.lastSetup = o; return origSetup.call(this, o); };

  /* ---------------- small live chart ----------------
     const ch = new VamChart(canvas, { yLabel: 'mW', window: 120 });  ch.push(t, y, label); ch.draw();
     Marks label changes with a vertical tick. Uses device pixels for crisp lines. */
  class VamChart {
    constructor(canvas, opts = {}) {
      this.cv = canvas; this.opts = Object.assign({ yLabel: '', window: 120, color: '#5aa9e6', y2: null }, opts);
      this.t = []; this.y = []; this.marks = [];
      this.max = 200000;
    }
    clear() { this.t = []; this.y = []; this.marks = []; this.draw(); }
    push(t, y, label) {
      if (this.t.length >= this.max) { this.t.splice(0, 10000); this.y.splice(0, 10000); }
      const lastLab = this.marks.length ? this.marks[this.marks.length - 1].label : undefined;
      if (label !== undefined && label !== lastLab) this.marks.push({ t, label });
      this.t.push(t); this.y.push(y);
    }
    draw() {
      const cv = this.cv, dpr = window.devicePixelRatio || 1, W = Math.round(cv.clientWidth * dpr), H = Math.round(cv.clientHeight * dpr);
      if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
      const ctx = cv.getContext('2d');
      ctx.clearRect(0, 0, W, H);
      const css = getComputedStyle(document.documentElement);
      const fg = css.getPropertyValue('--mut').trim() || '#8b929c', line = css.getPropertyValue('--line').trim() || '#2e333b';
      const L = 62 * dpr, R = (this.opts.y2 ? 70 : 12) * dpr, T = 10 * dpr, B = 26 * dpr;
      const win = this.opts.window;
      const tEnd = this.t.length ? this.t[this.t.length - 1] : 0, tStart = win > 0 ? Math.max(0, tEnd - win) : (this.t[0] || 0);
      let i0 = 0; if (win > 0) { while (i0 < this.t.length && this.t[i0] < tStart) i0++; }
      let lo = Infinity, hi = -Infinity;
      for (let i = i0; i < this.y.length; i++) { const v = this.y[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
      if (!isFinite(lo)) { lo = 0; hi = 1; }
      const pad = Math.max((hi - lo) * 0.1, Math.abs(hi) * 0.01, 1e-9); lo -= pad; hi += pad;
      const span = Math.max(win > 0 ? win : tEnd - tStart, 1e-6);
      const X = (t) => L + (t - tStart) / span * (W - L - R), Y = (v) => T + (hi - v) / (hi - lo) * (H - T - B);
      ctx.font = `${11 * dpr}px ui-monospace, Menlo, monospace`; ctx.fillStyle = fg; ctx.strokeStyle = line; ctx.lineWidth = 1;
      // grid + y ticks
      const nice = (x) => { const e = Math.pow(10, Math.floor(Math.log10(x))), m = x / e; return (m < 1.5 ? 1 : m < 3.5 ? 2 : m < 7.5 ? 5 : 10) * e; };
      const step = nice((hi - lo) / 5), dig = Math.max(0, -Math.floor(Math.log10(step)));
      ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
      for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) {
        const y = Y(v); ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(W - R, y); ctx.stroke(); ctx.fillText(v.toFixed(dig), L - 6 * dpr, y);
        if (this.opts.y2) { ctx.textAlign = 'left'; ctx.fillText(this.opts.y2.f(v).toFixed(this.opts.y2.dig ?? dig), W - R + 6 * dpr, y); ctx.textAlign = 'right'; }
      }
      // x ticks
      const xs = nice(span / 6); ctx.textAlign = 'center'; ctx.textBaseline = 'top';
      for (let t = Math.ceil(tStart / xs) * xs; t <= tStart + span; t += xs) ctx.fillText(`${+t.toFixed(1)} s`, X(t), H - B + 6 * dpr);
      ctx.save(); ctx.translate(12 * dpr, (T + H - B) / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = 'center'; ctx.fillText(this.opts.yLabel, 0, 0); ctx.restore();
      if (this.opts.y2) { ctx.save(); ctx.translate(W - 10 * dpr, (T + H - B) / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = 'center'; ctx.fillText(this.opts.y2.label, 0, 0); ctx.restore(); }
      // label marks
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      for (const m of this.marks) {
        if (m.t < tStart) continue;
        const x = X(m.t); ctx.strokeStyle = '#e6b85a66'; ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, H - B); ctx.stroke();
        if (m.label && this.opts.markLabels !== false) { ctx.fillStyle = '#e6b85a'; ctx.fillText(m.label, x + 3 * dpr, T + 2 * dpr); }
      }
      // data
      ctx.strokeStyle = this.opts.color; ctx.lineWidth = 1.5 * dpr; ctx.beginPath();
      let first = true;
      for (let i = i0; i < this.t.length; i++) { const x = X(this.t[i]), y = Y(this.y[i]); if (first) { ctx.moveTo(x, y); first = false; } else ctx.lineTo(x, y); }
      ctx.stroke();
    }
  }

  // stats helper: mean / sd / n over values
  function stats(v) {
    const n = v.length; if (!n) return null;
    let s = 0; for (const x of v) s += x; const m = s / n;
    let q = 0; for (const x of v) q += (x - m) * (x - m);
    return { n, mean: m, sd: n > 1 ? Math.sqrt(q / (n - 1)) : 0, min: Math.min(...v), max: Math.max(...v) };
  }
  function fmtPower(W) {
    const a = Math.abs(W);
    if (!isFinite(W)) return '—';
    if (a >= 1) return (W).toFixed(4) + ' W';
    if (a >= 1e-3) return (W * 1e3).toFixed(4) + ' mW';
    if (a >= 1e-6) return (W * 1e6).toFixed(4) + ' µW';
    return (W * 1e9).toFixed(3) + ' nW';
  }

  window.VamPM100 = VamPM100;
  window.VamChart = VamChart;
  window.VamPMUtil = { stats, fmtPower, S130C_AREA_CM2 };
})();
