/*
 * dlpc350.js: WebHID control of the Wintech PRO4500 (TI DLPC350) for the VAM pages.
 * Classic script; defines window.VamProjector.
 *
 * Same 64-byte command packets as the lab's dlp.py / dlp_hid.py:
 *   [0x40 write | 0xC0 read, seq, len_lo, len_hi, CMD3, CMD2, data...] zero-padded to 64,
 * sent as HID report 0 to the vendor collection (usage page 0xFF00).
 * Command codes from TI DLPU010 (DLPC350 Programmer's Guide). The pattern-mode sequence
 * below was verified on the rig on 2026-12-01 (validate OK, sequencer running).
 *
 * LED currents use dlp.py's convention: dlp.py sets PWM polarity inverted (0x1A05 = 1),
 * and the register then reads back 255 - value. getLed() reports values in dlp.py terms.
 */
(function () {
  'use strict';
  const VID = 0x0451, PID = 0x6401;
  const le32 = v => [v & 255, (v >> 8) & 255, (v >> 16) & 255, (v >>> 24) & 255];
  const sleep = ms => new Promise(r => setTimeout(r, ms));

  class VamProjector extends EventTarget {
    constructor() {
      super();
      this.dev = null;
      this._q = Promise.resolve();
      this._waiters = [];
      this.led = null;        // {seq, uv, g, b, cur:[r,g,b] (dlp.py terms), raw, inv}
      this.mode = null;       // 'video' | 'pattern'
      if ('hid' in navigator) {
        navigator.hid.addEventListener('disconnect', (e) => {
          if (e.device === this.dev) { this.dev = null; this.led = null; this._emit('status', 'USB disconnected'); }
        });
      }
    }
    static supported() { return 'hid' in navigator; }
    get connected() { return !!this.dev; }

    async connect() {
      const ds = await navigator.hid.requestDevice({ filters: [{ vendorId: VID, productId: PID, usagePage: 0xFF00 }] });
      if (ds.length) await this._adopt(ds[0]);
      return this.connected;
    }
    async autoConnect() {
      if (!VamProjector.supported()) return false;
      const d = (await navigator.hid.getDevices()).find(x => x.vendorId === VID && x.productId === PID);
      if (d) await this._adopt(d);
      return this.connected;
    }
    async _adopt(d) {
      if (!d.opened) await d.open();
      if (this.dev !== d) {
        d.addEventListener('inputreport', (e) => {
          const b = new Uint8Array(e.data.buffer, e.data.byteOffset, e.data.byteLength);
          const w = this._waiters.shift();
          if (w) w(b);
        });
      }
      this.dev = d;
      await this.readMode().catch(() => {});
      await this.readLed().catch(() => {});
      this._emit('status', 'connected');
    }

    // One command at a time; returns the raw reply (Uint8Array) or null.
    cmd(mode, c2, c3, data = [], timeout = 400) {
      const run = async () => {
        if (!this.dev) throw new Error('projector USB not connected');
        const len = data.length + 2;
        const buf = new Uint8Array(64);
        buf.set([mode === 'r' ? 0xC0 : 0x40, 0x00, len & 255, (len >> 8) & 255, c3, c2, ...data]);
        const rp = new Promise((res) => {
          const f = (b) => { clearTimeout(t); res(b); };
          const t = setTimeout(() => { const i = this._waiters.indexOf(f); if (i >= 0) this._waiters.splice(i, 1); res(null); }, timeout);
          this._waiters.push(f);
        });
        await this.dev.sendReport(0, buf);
        const rep = await rp;
        await sleep(15);
        if (mode === 'r' && !rep) throw new Error(`no reply to read ${hex(c2)}${hex(c3)}`);
        if (rep && (rep[0] & 0x20)) throw new Error(`projector reported an error for ${hex(c2)}${hex(c3)}`);
        return rep;
      };
      const p = this._q.then(run, run);
      this._q = p.catch(() => {});
      return p;
    }
    async read8(c2, c3) { return (await this.cmd('r', c2, c3))[4]; }

    // ---------------- LED ----------------
    async ledOff() { await this.cmd('w', 0x1A, 0x07, [0x00]); return this.readLed(); }
    async ledUv(cur) {
      cur = Math.max(0, Math.min(255, Math.round(cur)));
      await this.cmd('w', 0x1A, 0x05, [1]);              // PWM polarity, as dlp.py
      await this.cmd('w', 0x0B, 0x01, [cur, 0, 0]);       // [red(UV), green, blue]
      await this.cmd('w', 0x1A, 0x07, [0b001]);           // manual control, red/UV on
      return this.readLed();
    }
    async readLed() {
      const en = await this.read8(0x1A, 0x07);
      const c = await this.cmd('r', 0x0B, 0x01);
      let inv = null;
      try { inv = !!((await this.read8(0x1A, 0x05)) & 1); } catch (_) {}
      const raw = [c[4], c[5], c[6]];
      const cur = inv ? raw.map(v => 255 - v) : raw;
      this.led = { en, seq: !!(en & 8), uv: !!(en & 8) || !!(en & 1), g: !!(en & 2), b: !!(en & 4), cur, raw, inv };
      this._emit('led', this.led);
      return this.led;
    }
    ledDesc() {
      const s = this.led;
      if (!s) return '';
      if (s.seq) return `sequencer(0x${s.en.toString(16)}) reg ${s.raw.join('/')}`;
      const on = [s.uv && 'UV', s.g && 'G', s.b && 'B'].filter(Boolean).join('+') || 'all off';
      return `manual ${on} cur ${s.cur.join('/')}`;
    }

    // ---------------- status ----------------
    async readMode() { this.mode = (await this.read8(0x1A, 0x1B)) & 1 ? 'pattern' : 'video'; this._emit('mode', this.mode); return this.mode; }
    async status() {
      const hw = await this.read8(0x1A, 0x0A), main = await this.read8(0x1A, 0x0C);
      return {
        hw, main,
        initOk: !!(hw & 1), seqAbort: !!(hw & 0x40), seqError: !!(hw & 0x80),
        parked: !!(main & 1), seqRunning: !!(main & 2), gammaOn: !!(main & 8),
      };
    }
    // Input Video Signal Detection Status (CMD2 0x07, CMD3 0x1C)
    async inputSignal() {
      const r = await this.cmd('r', 0x07, 0x1C, [], 800);
      const x = r.slice(4), u16 = i => x[i] | (x[i + 1] << 8);
      return {
        status: ['stopped', 'processing', 'detected', 'lock failed'][x[0]] || `0x${x[0].toString(16)}`,
        width: u16(20), height: u16(22), vfreqHz: u16(14) / 100,
      };
    }

    // ---------------- display modes ----------------
    async setVideoMode() {
      await this.cmd('w', 0x1A, 0x24, [0x00]);   // stop pattern sequence
      await this.cmd('w', 0x1A, 0x1B, [0x00]);   // video mode
      await sleep(300);
      return this.readMode();
    }

    /*
     * Video-port pattern mode: one 8-bit pattern per incoming frame (pattern 0 = G7..G0),
     * triggered by VSYNC, LED red/UV in the LUT. The page draws rgb(v,v,v), so G = gray.
     * Requires a 912x1140 input signal (macOS: Displays > LCr 4500 > 912 x 1140).
     * periodUs: exposure = frame period (VSYNC mode); default from the measured input rate.
     */
    async setPatternMode(opts = {}) {
      const sig = await this.inputSignal();
      if (sig.status !== 'detected' || sig.width !== 912 || sig.height !== 1140) {
        throw new Error(`pattern mode needs a 912x1140 input; projector sees ${sig.width}x${sig.height} (${sig.status}). ` +
          'Set the LCr 4500 display to 912 x 1140 in System Settings > Displays.');
      }
      // Exposure must equal the frame period in VSYNC mode; stay just under the real period.
      const realUs = sig.vfreqHz > 0 ? 1e6 / sig.vfreqHz : 16683;
      const periodUs = Math.round(opts.periodUs || Math.min(16666, realUs - 10));
      const log = [];
      const w = async (name, c2, c3, d) => { await this.cmd('w', c2, c3, d); log.push(name); };
      await w('stop', 0x1A, 0x24, [0x00]);
      await w('pattern mode', 0x1A, 0x1B, [0x01]);
      await w('source video port', 0x1A, 0x22, [0x00]);
      await w('LUT control', 0x1A, 0x31, [0x00, 0x01, 0x00, 0x00]);   // 1 entry, repeat, 1 pattern
      await w('trigger VSYNC', 0x1A, 0x23, [0x00]);
      await w('exposure/period', 0x1A, 0x29, [...le32(periodUs), ...le32(periodUs)]);
      await w('mailbox open', 0x1A, 0x33, [0x02]);
      await w('mailbox offset', 0x1A, 0x32, [0x00]);
      // byte0: pattern 0, trigger external positive (VSYNC); byte1: LED red (bit4) | 8-bit; byte2: buffer swap
      await w('LUT entry', 0x1A, 0x34, [0x01, 0x18, 0x04]);
      await w('mailbox close', 0x1A, 0x33, [0x00]);
      await w('validate', 0x1A, 0x1A, [0x00]);
      let v = 0x80;
      for (let i = 0; i < 25 && (v & 0x80); i++) { await sleep(120); v = await this.read8(0x1A, 0x1A); }
      if (v & 0x80) throw new Error('projector still validating after 3 s');
      if (v & 0x03) throw new Error(`pattern setup rejected (validate 0b${v.toString(2).padStart(8, '0')}): ` +
        `${v & 1 ? 'exposure/period invalid ' : ''}${v & 2 ? 'pattern numbers invalid' : ''}`);
      await this.status().catch(() => {});        // read once to clear flags latched by the mode change
      await w('start', 0x1A, 0x24, [0x02]);
      await sleep(400);
      const st = await this.status();
      await this.readMode();
      if (!st.seqRunning || st.seqAbort || st.seqError) throw new Error('pattern sequence not running: ' + JSON.stringify(st));
      return { periodUs, validate: v, input: sig, status: st, log };
    }

    _emit(type, detail) { this.dispatchEvent(new CustomEvent(type, { detail })); }
  }
  const hex = v => v.toString(16).padStart(2, '0');
  window.VamProjector = VamProjector;
})();
