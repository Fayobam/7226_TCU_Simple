"""Generate a standalone file:// offline preview (preview.html) with simulated 722.6 telemetry."""
from pathlib import Path
from package_web import bundle

ROOT = Path(__file__).resolve().parents[1]

PREVIEW_MOCK_JS = r"""
(() => {
  const TPS_AXIS = [0, 15, 30, 45, 60, 75, 90, 100];
  const makeDefaults = () => ({
    trans_variant: 0, launch_first_en: 1, out_speed_en: 0, out_ppr: 24, eng_ppr: 2,
    tps_closed_v: 0.25, tps_wot_v: 2.25,
    mpc_pn_pct: 35, spc_pn_pct: 67, launch_pulse_ms: 350,
    firmness_trim: 0, bleed_spc_pct: 20, fill_spc_pct: 45,
    overlap_ramp_span: 16, overlap_ramp_ms: 340, shift_timeout_ms: 750,
    sol_kick_pct: 100, sol_kick_ms: 150, sol_hold_pct: 65,
    lock_hold_ms: 200, open_loop_overlap_ms: 600,
    downshift_max_rpm: 5800, redline_rpm: 6200, redline_hold_ms: 400,
    tcc_enable: 1, tcc_min_gear: 3, tcc_min_out_rpm: 1200,
    tcc_min_tps: 5, tcc_max_tps: 75, tcc_min_temp_c: 35, tcc_max_pct: 85, tcc_ramp_pct_s: 60,
    drive_mode: 3, auto_learn_en: 1, auto_sport_pct: 25, auto_override_ms: 10000, auto_learned_cnt: 7,
    adapt_enable: 1, adapt_count: 4,
    tcc_learn_en: 1, tcc_adapt_count: 6,
    tcc_slip_target: [40, 20, 28, 42, 65, 95, 140, 200],
    tcc_map: [
      [24, 38, 44, 50, 52, 44, 24, 0],
      [28, 46, 54, 60, 62, 52, 28, 0],
      [32, 54, 62, 68, 70, 60, 32, 0],
      [34, 58, 68, 74, 76, 65, 35, 0]
    ],
    tcc_adapt: [
      [0, 0, 1, 2, 0, 0, 0, 0],
      [0, 1, 2, 3, 1, 0, 0, 0],
      [0, 0, 2, 2, 1, 0, 0, 0],
      [0, 0, 1, 2, 0, 0, 0, 0]
    ],
    fill_ms: [140, 150, 190, 130, 120, 140, 160, 120],
    fill_adapt_ms: [0, 0, 5, 0, 0, 0, -5, 0],
    spc_adapt: [
      [0, 0, 1, 0, 0, 0, 0, 0],
      [0, 1, 1, 0, 0, 0, 0, 0],
      [0, 0, 2, 3, 2, 0, 0, 0],
      [0, 0, 0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0, 0, 0],
      [0, -1, 0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0, 0, 0]
    ],
    auto_up_rpm: [
      [480, 520, 630, 780, 960, 1140, 1310, 1450],
      [850, 920, 1100, 1320, 1600, 1880, 2140, 2360],
      [1380, 1480, 1750, 2080, 2520, 2980, 3420, 3820],
      [1950, 2100, 2480, 2950, 3550, 4200, 4900, 5600]
    ],
    auto_dn_rpm: [
      [280, 310, 390, 500, 640, 800, 950, 1080],
      [600, 650, 780, 950, 1160, 1380, 1600, 1800],
      [980, 1050, 1250, 1500, 1840, 2200, 2560, 2920],
      [1420, 1520, 1800, 2150, 2620, 3120, 3680, 4250]
    ],
    mpc_map: [
      [70, 70, 73, 82,  95, 100, 100, 100],
      [72, 72, 75, 84,  96, 100, 100, 100],
      [74, 74, 77, 86,  98, 100, 100, 100],
      [76, 76, 79, 88, 100, 100, 100, 100],
      [78, 78, 81, 90, 100, 100, 100, 100]
    ],
    spc_map: [
      [42, 46, 52, 60, 68, 76, 84, 90],
      [52, 56, 62, 70, 78, 86, 92, 96],
      [56, 60, 66, 74, 82, 89, 94, 98],
      [44, 48, 54, 62, 70, 78, 86, 92],
      [40, 44, 48, 54, 60, 68, 75, 82],
      [48, 52, 58, 64, 72, 78, 85, 90],
      [50, 54, 60, 66, 74, 80, 86, 92],
      [42, 46, 50, 56, 64, 72, 78, 84]
    ]
  });
  const RATIOS = [
    [3.932, 2.408, 1.486, 1.000, 0.830],
    [3.595, 2.186, 1.405, 1.000, 0.831]
  ];
  const K_BLEND = [1.6410, 1.6304];

  function nearestBin(tps) {
    let best = 0, bd = 999;
    TPS_AXIS.forEach((v, i) => { const d = Math.abs(tps - v); if (d < bd) { bd = d; best = i; } });
    return best;
  }

  let settings = makeDefaults();
  let bench = { active: false, mpc: 100, spc: 100, tcc: 0, sol: 0 };
  let tick = 0;
  let simGear = 2;
  let simTarget = 2;
  let simShiftTicks = 0;
  let manualHoldTicks = 0;
  let lastRow = 2; // Start preview with a realistic 3->4 shift already rated
  let lastBin = 3;
  let traceSeq = 0;
  let latestTrace = null;

  function buildSyntheticTrace(seq, fromG, toG, tpsVal, outRpmBase) {
    const v = settings.trans_variant === 1 ? 1 : 0;
    const K = K_BLEND[v];
    const rFrom = RATIOS[v][fromG - 1];
    const rTo = RATIOS[v][toG - 1];
    const row = shiftRowOf(fromG, toG);
    const bin = nearestBin(tpsVal);
    const fillMs = settings.fill_ms[row] || 150;
    const ovMs = 240;
    const bleedEnd = 50, fillEnd = bleedEnd + fillMs, ovEnd = fillEnd + ovMs, finEnd = ovEnd + 80, totalEnd = finEnd + 150;
    const targetSpc = Math.max(15, Math.min(100, settings.spc_map[row][bin] + (settings.firmness_trim || 0)));
    const span = settings.overlap_ramp_span || 10;
    const mpc = settings.mpc_map[fromG - 1][bin];
    const t = [], eng = [], turb = [], n2 = [], n3 = [], out = [], tps = [], spc = [], mpcA = [], st = [];
    let peakFlare = 0;

    for (let ms = 0; ms <= totalEnd; ms += 5) {
      let stage = 0, sPct = 100, ratio = rTo, flare = 0, n3Frac = (toG === 1 || toG === 5) ? 0 : 1;
      if (ms < bleedEnd) {
        stage = 1; sPct = settings.bleed_spc_pct; ratio = rFrom; n3Frac = (fromG === 1 || fromG === 5) ? 0 : 1;
      } else if (ms < fillEnd) {
        stage = 2; sPct = settings.fill_spc_pct; ratio = rFrom; n3Frac = (fromG === 1 || fromG === 5) ? 0 : 1;
      } else if (ms < ovEnd) {
        stage = 3;
        const p = (ms - fillEnd) / ovMs;
        sPct = Math.round(Math.max(15, Math.min(100, (targetSpc - span) + p * (span * 1.5))));
        const sCurve = p * p * (3 - 2 * p);
        ratio = rFrom + (rTo - rFrom) * sCurve;
        const f0 = (fromG === 1 || fromG === 5) ? 0 : 1;
        const f1 = (toG === 1 || toG === 5) ? 0 : 1;
        n3Frac = f0 + (f1 - f0) * sCurve;
        const flareAmp = (row === 2 ? 75 : 32);
        flare = Math.round(flareAmp * Math.sin(Math.min(1, p * 2.2) * Math.PI));
        if (flare > peakFlare) peakFlare = flare;
      } else if (ms < finEnd) {
        stage = 4; sPct = 100; ratio = rTo;
      } else {
        stage = 0; sPct = 100; ratio = rTo;
      }
      const oR = Math.round(outRpmBase + ms * 0.12);
      const tR = Math.round(oR * ratio + flare);
      const n3R = Math.round(tR * n3Frac);
      const n2R = Math.round((tR + n3R * (K - 1)) / K);
      const eR = Math.round(tR + 145);
      t.push(ms); eng.push(eR); turb.push(tR); n2.push(n2R); n3.push(n3R); out.push(oR);
      tps.push(Math.round(tpsVal)); spc.push(sPct); mpcA.push(mpc); st.push(stage);
    }
    return {
      seq, row, bin, from: fromG, to: toG, ms: finEnd, xfer: 205, grade: peakFlare >= 75 ? 2 : 1,
      flare: peakFlare, atf: 78.2, toFlag: 0, n: t.length, t, eng, turb, n2, n3, out, tps, spc, mpc: mpcA, st
    };
  }

  // Intercept GET /api/traces and GET /api/trace in offline preview
  const simRing = [];
  const origFetch = window.fetch;
  window.fetch = (url, opts) => {
    const u = String(url);
    if (u.includes('/api/traces')) {
      const m = u.match(/after=(\d+)/);
      const after = m ? Number(m[1]) : 0;
      const seqs = simRing.filter((x) => x.seq > after).map((x) => x.seq);
      return Promise.resolve({ ok: true, json: () => Promise.resolve({ latest: traceSeq, cap: 8, seqs }) });
    }
    if (u.includes('/api/trace')) {
      const m = u.match(/seq=(\d+)/);
      const sq = m ? Number(m[1]) : 0;
      const found = sq ? simRing.find((x) => x.seq === sq) : latestTrace;
      if (found) return Promise.resolve({ ok: true, json: () => Promise.resolve(found) });
    }
    return origFetch ? origFetch(url, opts) : Promise.reject(new Error('offline'));
  };

  function shiftRowOf(a, b) {
    if (a === 1 && b === 2) return 0;
    if (a === 2 && b === 3) return 1;
    if (a === 3 && b === 4) return 2;
    if (a === 4 && b === 5) return 3;
    if (a === 2 && b === 1) return 4;
    if (a === 3 && b === 2) return 5;
    if (a === 4 && b === 3) return 6;
    if (a === 5 && b === 4) return 7;
    return 0;
  }

  class MockWebSocket {
    constructor() {
      this.readyState = MockWebSocket.CONNECTING;
      setTimeout(() => {
        this.readyState = MockWebSocket.OPEN;
        if (this.onopen) this.onopen({});
        const wsText = document.getElementById('wsText');
        if (wsText) wsText.textContent = 'Offline Preview · Simulated 722.6 Drive';
        this._emit(Object.assign({ type: 'settings', ok: true, msg: 'loaded' }, settings));
        this._timer = setInterval(() => this._step(), 50); // 20 Hz matching ESP32 WebUI
      }, 50);
    }
    _emit(obj) {
      if (this.onmessage) this.onmessage({ data: JSON.stringify(obj) });
    }
    send(raw) {
      try {
        const msg = JSON.parse(raw);
        if (msg.cmd === 'get_settings') {
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'loaded' }, settings));
        } else if (msg.cmd === 'save_settings') {
          Object.keys(settings).forEach((k) => {
            if (msg[k] !== undefined) settings[k] = msg[k];
          });
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview maps updated (browser only)' }, settings));
        } else if (msg.cmd === 'reset_settings') {
          settings = makeDefaults();
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview defaults restored' }, settings));
        } else if (msg.cmd === 'set_auto_quick') {
          if (msg.drive_mode !== undefined) settings.drive_mode = Math.max(0, Math.min(3, Number(msg.drive_mode) || 0));
          if (msg.auto_learn_en !== undefined) settings.auto_learn_en = msg.auto_learn_en ? 1 : 0;
          if (msg.auto_sport_pct !== undefined) settings.auto_sport_pct = Number(msg.auto_sport_pct);
          if (msg.adapt_enable !== undefined) settings.adapt_enable = msg.adapt_enable ? 1 : 0;
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview mode updated' }, settings));
        } else if (msg.cmd === 'bake_adaptives') {
          for (let r = 0; r < 8; r++) {
            settings.fill_ms[r] = Math.max(40, Math.min(500, settings.fill_ms[r] + (settings.fill_adapt_ms[r] || 0)));
            settings.fill_adapt_ms[r] = 0;
            for (let c = 0; c < 8; c++) {
              settings.spc_map[r][c] = Math.max(15, Math.min(100, settings.spc_map[r][c] + (settings.spc_adapt[r][c] || 0)));
              settings.spc_adapt[r][c] = 0;
            }
          }
          settings.adapt_count = 0;
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview adaptives baked into Base Map!' }, settings));
        } else if (msg.cmd === 'reset_adaptives') {
          settings.fill_adapt_ms = [0, 0, 0, 0, 0, 0, 0, 0];
          settings.spc_adapt = Array.from({ length: 8 }, () => [0, 0, 0, 0, 0, 0, 0, 0]);
          settings.adapt_count = 0;
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview adaptives cleared' }, settings));
        } else if (msg.cmd === 'bake_tcc_adapt') {
          for (let g = 0; g < 4; g++) {
            for (let c = 0; c < 8; c++) {
              settings.tcc_map[g][c] = Math.max(0, Math.min(100, settings.tcc_map[g][c] + (settings.tcc_adapt[g][c] || 0)));
              settings.tcc_adapt[g][c] = 0;
            }
          }
          settings.tcc_adapt_count = 0;
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview TCC trims baked!' }, settings));
        } else if (msg.cmd === 'reset_tcc_adapt') {
          settings.tcc_adapt = Array.from({ length: 4 }, () => [0, 0, 0, 0, 0, 0, 0, 0]);
          settings.tcc_adapt_count = 0;
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview TCC trims cleared' }, settings));
        } else if (msg.cmd === 'reset_auto_curves') {
          const def = makeDefaults();
          settings.auto_up_rpm = def.auto_up_rpm;
          settings.auto_dn_rpm = def.auto_dn_rpm;
          settings.auto_learned_cnt = 0;
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview Auto curves reset' }, settings));
        } else if (msg.cmd === 'nudge_last' || msg.cmd === 'nudge_cell') {
          const d = Number(msg.delta || 0);
          const r = msg.row !== undefined ? Number(msg.row) : lastRow;
          const b = msg.bin !== undefined ? Number(msg.bin) : lastBin;
          settings.spc_map[r][b] = Math.max(15, Math.min(100, settings.spc_map[r][b] + d));
          this._emit(Object.assign({ type: 'settings', ok: true, msg: `Nudged cell ${d > 0 ? '+' : ''}${d}% -> ${settings.spc_map[r][b]}%` }, settings));
        } else if (msg.cmd === 'cal_tps') {
          if (msg.point === 'closed') settings.tps_closed_v = 0.52;
          if (msg.point === 'wot') settings.tps_wot_v = 2.86;
          this._emit(Object.assign({ type: 'settings', ok: true, msg: 'Preview TPS captured' }, settings));
        } else if (msg.cmd === 'shift') {
          if (simShiftTicks === 0) {
            if (msg.dir === 'up' && simGear < 5) {
              simTarget = simGear + 1; simShiftTicks = 12; manualHoldTicks = 160;
            } else if (msg.dir === 'down' && simGear > 1) {
              simTarget = simGear - 1; simShiftTicks = 12; manualHoldTicks = 160;
            }
          }
        } else if (msg.cmd === 'bench') {
          bench = {
            active: !!msg.active,
            mpc: Number(msg.mpc ?? 100),
            spc: Number(msg.spc ?? 100),
            tcc: Number(msg.tcc ?? 0),
            sol: Number(msg.sol ?? 0)
          };
        }
      } catch (_) {}
    }
    _step() {
      tick++;
      const v = settings.trans_variant === 1 ? 1 : 0;
      const ratios = RATIOS[v];
      const K = K_BLEND[v];

      if (bench.active) {
        this._emit({
          type: 'telem', up: tick * 120, loopUs: 86,
          range: 0, gear: 0, targetGear: 0, confirmed: 0, stage: 0, prog: 0,
          tpsBin: 0, shiftRow: 255, lastRow, lastBin,
          n2: 0, n3: 0, turb: 0, out: 0, eng: 0, ratio: 0,
          tpsV: settings.tps_closed_v, tps: 0, tpsOk: 1,
          atfV: 3.24, atfC: 74.2, atfPn: 1, atfOk: 0, pUp: 0, pDn: 0,
          mpc: bench.mpc, spc: bench.spc, tcc: bench.tcc, sol: bench.sol, bench: 1,
          expTurb: 0, slipRpm: 0, ratioErr: 0, slipWarn: 0,
          lastMs: 315, lastFlare: 28, lastTo: 0, overrevBlk: 0, redlineUp: 0
        });
        return;
      }

      // Auto-demo cycles 1->5 unless the user clicks UP/DOWN in the UI
      if (manualHoldTicks > 0) {
        manualHoldTicks--;
      } else if (simShiftTicks === 0 && (tick % 60 === 48)) {
        if (simGear < 5) { simTarget = simGear + 1; simShiftTicks = 12; }
        else { simGear = 1; simTarget = 1; }
      }

      const shifting = (simShiftTicks > 0);
      let stage = 0, prog = 0, pUp = 0, pDn = 0;
      if (shifting) {
        const elapsed = 12 - simShiftTicks; // 0..11
        if (elapsed === 0) { pUp = simTarget > simGear ? 1 : 0; pDn = simTarget < simGear ? 1 : 0; }
        stage = elapsed <= 1 ? 1 : (elapsed <= 4 ? 2 : (elapsed <= 9 ? 3 : 4));
        prog = stage === 3 ? Math.round(((elapsed - 4) / 5) * 100) : (stage === 4 ? 100 : 0);
        simShiftTicks--;
        if (simShiftTicks === 0) {
          const completedFrom = simGear, completedTo = simTarget;
          lastRow = shiftRowOf(completedFrom, completedTo);
          simGear = completedTo;
          const curTps = Math.max(0, Math.min(100, 35 + 32 * Math.sin(tick * 0.022)));
          lastBin = nearestBin(curTps);
          const oBase = Math.round(900 + (completedFrom - 1) * 420);
          latestTrace = buildSyntheticTrace(++traceSeq, completedFrom, completedTo, curTps, oBase);
          simRing.push(latestTrace);
          if (simRing.length > 8) simRing.shift();
        }
      }

      const gear = simGear;
      const targetGear = shifting ? simTarget : simGear;
      const shiftRow = shifting ? shiftRowOf(gear, targetGear) : 255;

      const tps = Number((35 + 32 * Math.sin(tick * 0.022) + (shifting ? 6 : 0)).toFixed(1));
      const tpsClamped = Math.max(0, Math.min(100, tps));
      const tpsBin = nearestBin(tpsClamped);
      if (shifting && simShiftTicks === 0) lastBin = tpsBin;

      const outRpm = Math.round(900 + (gear - 1) * 420 + 260 * Math.sin(tick * 0.015));
      const rCur = ratios[gear - 1];
      const rTarg = ratios[targetGear - 1];
      const frac = stage === 3 ? (prog / 100) : (stage === 4 ? 1 : 0);
      const ratio = rCur + (rTarg - rCur) * frac;
      const turb = Math.round(outRpm * ratio);
      const tcc = (!shifting && settings.tcc_enable && gear >= 2 && outRpm >= settings.tcc_min_out_rpm &&
                   tpsClamped >= settings.tcc_min_tps && tpsClamped <= settings.tcc_max_tps)
        ? Math.min(settings.tcc_max_pct, settings.tcc_map[Math.max(0, gear - 2)][tpsBin] + 4) : 0;
      const targSlip = settings.tcc_slip_target[tpsBin] || 28;
      const eng = Math.round(turb + (tcc > 0 ? targSlip : 165));
      const n3 = (gear === 1 || gear === 5) ? 0 : turb;
      const n2 = (gear === 1 || gear === 5) ? Math.round(turb / K) : turb;

      const mpc = settings.mpc_map[gear - 1][tpsBin];
      const rowSpcIdx = shiftRow < 8 ? shiftRow : lastRow;
      const targetSpc = Math.max(15, Math.min(100, settings.spc_map[rowSpcIdx][tpsBin] + (settings.firmness_trim || 0)));
      const spc = stage === 0 || stage === 4 ? 100 : (stage === 1 ? settings.bleed_spc_pct : stage === 2 ? settings.fill_spc_pct : targetSpc);
      const loG = Math.min(gear, targetGear);
      const sol = (stage === 2 || stage === 3) ? (loG === 1 || loG === 4 ? 1 : loG === 2 ? 2 : 3) : 0;
      const expTurb = Math.round(outRpm * rCur);
      const slipRpm = stage === 0 ? Math.round(12 * Math.sin(tick * 0.1)) : 0;

      this._emit({
        type: 'telem', up: tick * 50, loopUs: 94,
        range: 1, gear, targetGear, confirmed: 1, stage, prog,
        tpsBin, shiftRow, lastRow, lastBin,
        n2, n3, turb, out: outRpm, eng, ratio: Number(ratio.toFixed(3)),
        tpsV: Number((settings.tps_closed_v + (tpsClamped / 100) * (settings.tps_wot_v - settings.tps_closed_v)).toFixed(3)),
        tps: tpsClamped, tpsOk: 1,
        atfV: 1.54, atfC: 78.2, atfPn: 0, atfOk: 1,
        pUp, pDn,
        mpc, spc, tcc, sol, bench: 0,
        expTurb, slipRpm, ratioErr: Number((slipRpm / Math.max(1, outRpm)).toFixed(3)), slipWarn: 0,
        lastMs: latestTrace ? latestTrace.ms : 340,
        lastFlare: latestTrace ? latestTrace.flare : 38,
        lastTo: 0, overrevBlk: 0, redlineUp: 0, traceSeq,
        mode: settings.drive_mode, learnEn: settings.auto_learn_en,
        aFlags: settings.out_speed_en ? 0 : 1,
        sport: settings.drive_mode === 1 ? 0 : (settings.drive_mode === 3 ? Math.max(68, settings.auto_sport_pct) : settings.auto_sport_pct),
        effOut: outRpm, effTps: tpsClamped,
        ovRem: manualHoldTicks > 0 && settings.drive_mode > 0 ? manualHoldTicks * 50 : 0,
        learnedCnt: settings.auto_learned_cnt,
        adaptEn: settings.adapt_enable,
        grade: latestTrace ? latestTrace.grade : 1,
        adaptApp: settings.adapt_enable,
        adaptSpcD: latestTrace && latestTrace.grade === 2 ? 1 : 0,
        adaptFillD: 0,
        xferMs: latestTrace ? latestTrace.xfer : 205,
        adaptCnt: settings.adapt_count,
        tccState: tcc > 0 ? 2 : 0,
        tccLearnEn: settings.tcc_learn_en,
        convSlip: eng - turb,
        tccTargSlip: targSlip,
        tccPi: tcc > 0 ? 2 : 0,
        tccAdaptCnt: settings.tcc_adapt_count
      });
    }
  }
  MockWebSocket.CONNECTING = 0;
  MockWebSocket.OPEN = 1;
  MockWebSocket.CLOSING = 2;
  MockWebSocket.CLOSED = 3;
  window.WebSocket = MockWebSocket;
})();
"""

PREVIEW_BANNER = (
    '<div style="position:relative;z-index:40;background:rgba(34,26,14,0.86);color:#f5c15d;'
    'border-bottom:1px solid rgba(229,160,44,0.35);padding:7px 16px;font-size:12px;text-align:center;'
    'backdrop-filter:blur(12px);">'
    '<strong>OFFLINE PREVIEW</strong> &middot; Simulated 722.6 pull (no ESP32 connected). '
    'Open <strong>8&times;8 Maps &amp; 3D</strong> to drag-orbit the 3D surface and test the OFGear &plusmn;2% rater.'
    '</div>'
)


def build(project: Path = ROOT) -> Path:
    html = bundle(project).decode('utf-8')
    html = html.replace('<title>722.6 TCU Studio</title>',
                        '<title>OFFLINE PREVIEW &middot; 722.6 TCU Studio</title>', 1)
    html = html.replace('<body>', '<body>\n' + PREVIEW_BANNER, 1)
    html = html.replace('<script>', '<script>\n' + PREVIEW_MOCK_JS + '\n</script>\n<script>', 1)
    out = project / 'preview.html'
    if not out.exists() or out.read_text(encoding='utf-8') != html:
        out.write_text(html, encoding='utf-8')
    return out


if __name__ == '__main__':
    out = build(ROOT)
    print(f'Created offline preview: {out} ({out.stat().st_size} bytes)')
