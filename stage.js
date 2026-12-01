/*
 * stage.js: Web Serial driver for the VAM rotation stage (ESP32 firmware VAMCTL-2.x).
 * Classic script (works from file:// and GitHub Pages); defines window.VamStage.
 *
 *   const st = new VamStage();
 *   await st.connect();            // Chrome port chooser (needs a click)
 *   await st.autoConnect();        // reuse a port permitted before, no chooser
 *   st.run(30); st.stop(); st.move(360, 30); st.zero();
 *   st.angleNow()                  // extrapolated vial angle in degrees (unwrapped)
 *   st.addEventListener('pos' | 'info' | 'done' | 'status' | 'line', e => e.detail)
 *
 * Position lines from the firmware ("P <steps> <esp_us>") arrive ~100x per second.
 * angleNow() extrapolates from the last one using the speed measured on the ESP32's
 * own clock, so frame selection doesn't depend on USB/serial latency jitter.
 */
(function () {
  'use strict';
  const CP210X_VID = 0x10c4;

  class VamStage extends EventTarget {
    constructor() {
      super();
      this.port = null;
      this.writer = null;
      this.reader = null;
      this.info = null;          // parsed INFO line
      this.degPerStep = null;
      this.pos = null;           // last reported step count
      this.espUs = null;         // ESP32 time of that report (us)
      this.recvMs = null;        // performance.now() when it arrived
      this.speedDps = 0;         // measured from consecutive P lines (deg/s, ESP clock)
      this.cmdDps = 0;           // last commanded speed (0 = stopped)
      this.running = false;
      this.connected = false;
      this._hist = [];
      this._ping = null;
      this._waiters = [];
      this._closing = false;
      if ('serial' in navigator) {
        navigator.serial.addEventListener('disconnect', (e) => {
          if (this.port && (e.target === this.port || e.port === this.port)) this._lost();
        });
      }
    }

    static supported() { return 'serial' in navigator; }

    async connect() {
      if (!VamStage.supported()) throw new Error('Web Serial not available: use Chrome or Edge');
      const port = await navigator.serial.requestPort({ filters: [{ usbVendorId: CP210X_VID }] });
      await this._open(port);
    }

    async autoConnect() {
      if (!VamStage.supported()) return false;
      const ports = await navigator.serial.getPorts();
      const p = ports.find(x => (x.getInfo().usbVendorId === CP210X_VID)) || ports[0];
      if (!p) return false;
      await this._open(p);
      return true;
    }

    async _open(port) {
      if (this.connected) await this.disconnect();
      this.port = port;
      await port.open({ baudRate: 115200 });
      this._closing = false;
      this.connected = true;
      this.writer = port.writable.getWriter();
      this._readLoop();
      this._status('connected, waiting for firmware…');
      // Opening the port may reset the ESP32; ask for INFO until it answers.
      let ok = false;
      for (let i = 0; i < 8 && !ok; i++) {
        await this.send('INFO');
        ok = !!(await this._waitFor(l => l.startsWith('INFO '), 600));
      }
      if (!ok) { this._status('no answer from firmware (is it VAMCTL-2.x?)'); return; }
      await this.send('WATCHDOG 3');
      await this.send('STREAM 100');
      clearInterval(this._ping);
      this._ping = setInterval(() => { this.send('PING').catch(() => {}); }, 1000);
      this._status('ready');
    }

    async disconnect() {
      clearInterval(this._ping);
      this._closing = true;
      try { await this.send('STOP'); } catch (_) {}
      try { await this.send('STREAM 0'); } catch (_) {}
      try { await this.reader?.cancel(); } catch (_) {}
      try { this.writer?.releaseLock(); } catch (_) {}
      try { await this.port?.close(); } catch (_) {}
      this.connected = false;
      this.running = false;
      this._status('disconnected');
    }

    _lost() {
      clearInterval(this._ping);
      this.connected = false;
      this.running = false;
      this._status('USB disconnected');
    }

    async send(line) {
      if (!this.writer) throw new Error('stage not connected');
      await this.writer.write(new TextEncoder().encode(line + '\n'));
    }

    async _readLoop() {
      const dec = new TextDecoder();
      let buf = '';
      while (this.port && this.port.readable && !this._closing) {
        this.reader = this.port.readable.getReader();
        try {
          for (;;) {
            const { value, done } = await this.reader.read();
            if (done) break;
            buf += dec.decode(value, { stream: true });
            let i;
            while ((i = buf.indexOf('\n')) >= 0) {
              const line = buf.slice(0, i).replace(/\r$/, '').trim();
              buf = buf.slice(i + 1);
              if (line) this._onLine(line);
            }
          }
        } catch (e) {
          if (!this._closing) this._emit('line', '# read error: ' + e.message);
        } finally {
          try { this.reader.releaseLock(); } catch (_) {}
        }
        if (this._closing) break;
        await new Promise(r => setTimeout(r, 50));
      }
      if (!this._closing) this._lost();
    }

    _onLine(line) {
      const now = performance.now();
      // ESP32 boot ROM noise (74880 baud garbage) is ignored by requiring known prefixes.
      if (line.startsWith('P ')) {
        const [, p, t] = line.split(/\s+/);
        const pos = parseInt(p, 10), esp = Number(t);
        if (Number.isFinite(pos) && Number.isFinite(esp)) {
          // Speed = slope over the last ~200 ms of ESP32 time (single 10-ms samples are
          // only 1-2 steps, too coarse). History resets on any start/stop.
          const h = this._hist || (this._hist = []);
          if (h.length && esp <= h[h.length - 1].esp) h.length = 0;      // ESP rebooted
          h.push({ pos, esp });
          while (h.length > 2 && esp - h[0].esp > 200000) h.shift();
          if (h.length >= 2 && this.degPerStep) {
            const a = h[0], z = h[h.length - 1];
            this.speedDps = (z.pos - a.pos) * this.degPerStep / ((z.esp - a.esp) / 1e6);
          }
          this.pos = pos; this.espUs = esp; this.recvMs = now;
          this._emit('pos', { pos, esp, angle: this.angleNow() });
        }
      } else if (line.startsWith('INFO ')) {
        const kv = {};
        for (const m of line.slice(5).matchAll(/(\w+)=(\S+)/g)) kv[m[1]] = m[2];
        this.info = kv;
        this.degPerStep = Number(kv.deg_per_step) || null;
        if (kv.pos != null) this.pos = Number(kv.pos);
        this.running = kv.running === '1';
        this._emit('info', kv);
      } else if (line.startsWith('DONE')) {
        this.running = false; this.cmdDps = 0;
        this._emit('done', { pos: Number(line.split(/\s+/)[1]) });
      } else if (line.startsWith('OK STOP') || line.startsWith('ERR watchdog')) {
        this.running = false; this.cmdDps = 0; this.speedDps = 0;
      }
      if (!line.startsWith('P ') && line !== 'PONG') this._emit('line', line);
      this._waiters = this._waiters.filter(w => { if (w.test(line)) { w.res(line); return false; } return true; });
    }

    _waitFor(test, ms) {
      return new Promise((res) => {
        const w = { test, res };
        this._waiters.push(w);
        setTimeout(() => { const i = this._waiters.indexOf(w); if (i >= 0) { this._waiters.splice(i, 1); res(null); } }, ms);
      });
    }

    async _cmd(line, okPrefix) {
      const p = this._waitFor(l => l.startsWith(okPrefix) || l.startsWith('ERR'), 1500);
      await this.send(line);
      const r = await p;
      if (!r) throw new Error(`no reply to "${line}"`);
      if (r.startsWith('ERR')) throw new Error(r.slice(4));
      return r;
    }

    async run(dps) { const r = await this._cmd(`RUN ${dps}`, 'OK RUN'); this.running = true; this.cmdDps = dps; this._hist = []; return r; }
    async move(deg, dps) { const r = await this._cmd(`MOVE ${deg} ${dps}`, 'OK MOVE'); this.running = true; this.cmdDps = Math.sign(deg) * Math.abs(dps); this._hist = []; return r; }
    async stop() { const r = await this._cmd('STOP', 'OK STOP'); this.running = false; this.cmdDps = 0; this.speedDps = 0; this._hist = []; return r; }
    async zero() { const r = await this._cmd('ZERO', 'OK ZERO'); this.pos = 0; this._hist = []; return r; }
    async refreshInfo() { return this._cmd('INFO', 'INFO'); }

    // Vial angle now (degrees, unwrapped), extrapolated from the last position report.
    angleNow(nowMs = performance.now()) {
      if (this.pos == null || !this.degPerStep) return null;
      const base = this.pos * this.degPerStep;
      if (!this.running || this.recvMs == null) return base;
      const dt = Math.min((nowMs - this.recvMs) / 1000, 0.1);   // never extrapolate >100 ms
      return base + this.speedDps * dt;
    }

    _status(s) { this._emit('status', s); }
    _emit(type, detail) { this.dispatchEvent(new CustomEvent(type, { detail })); }
  }

  window.VamStage = VamStage;
})();
