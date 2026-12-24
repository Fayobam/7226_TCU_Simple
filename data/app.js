(() => {
  const $ = (id) => document.getElementById(id);
  const TPS_AXIS = [0, 5, 12, 22, 35, 50, 70, 100];
  const RANGES = ['P/N', 'DRIVE', 'REVERSE'];
  const SHIFT_LABELS = [
    { name: '1→2', tag: 'Y3', cls: '' },
    { name: '2→3', tag: 'Y5', cls: 'y5' },
    { name: '3→4', tag: 'Y4', cls: 'y4' },
    { name: '4→5', tag: 'Y3', cls: '' },
    { name: '2→1', tag: 'Y3', cls: '' },
    { name: '3→2', tag: 'Y5', cls: 'y5' },
    { name: '4→3', tag: 'Y4', cls: 'y4' },
    { name: '5→4', tag: 'Y3', cls: '' }
  ];
  const GEAR_LABELS = ['1st', '2nd', '3rd', '4th', '5th'];

  const NUM_FIELDS = [
    'trans_variant', 'launch_pulse_ms', 'out_ppr', 'eng_ppr',
    'tps_closed_v', 'tps_wot_v', 'mpc_pn_pct', 'spc_pn_pct',
    'firmness_trim', 'bleed_spc_pct', 'fill_spc_pct',
    'overlap_ramp_span', 'overlap_ramp_ms', 'shift_timeout_ms',
    'sol_kick_pct', 'sol_kick_ms', 'sol_hold_pct',
    'lock_hold_ms', 'open_loop_overlap_ms',
    'downshift_max_rpm', 'redline_rpm', 'redline_hold_ms',
    'tcc_min_gear', 'tcc_min_out_rpm', 'tcc_min_tps', 'tcc_max_tps',
    'tcc_min_temp_c', 'tcc_max_pct', 'tcc_ramp_pct_s', 'tcc_bite_pct',
    'auto_sport_pct', 'auto_override_ms'
  ];
  const CHK_FIELDS = ['launch_first_en', 'out_speed_en', 'tcc_enable', 'tcc_learn_en', 'tcc_fast_relock_en', 'auto_learn_en', 'adapt_enable'];
  const TCC_GEAR_LABELS = ['2nd', '3rd', '4th', '5th'];
  const TCC_STATE_NAMES = ['UNLOCKED', 'OPEN-LOOP MAP', 'MICRO-SLIP PI', 'GLAZE COOLDOWN'];
  const AUTO_UP_NAMES = ['1→2', '2→3', '3→4', '4→5'];
  const AUTO_DN_NAMES = ['2→1', '3→2', '4→3', '5→4'];
  const PROFILE_META = [
    { code: 'M', name: 'MANUAL',   upScale: 1.00, dnScale: 1.00, minSp: 0,  spcOff: 0,  summary: '<strong>M · Manual:</strong> Pure paddle control · 1:1 Base SPC/MPC maps · 0.92× crisp overlap' },
    { code: 'C', name: 'COMFORT',  upScale: 0.88, dnScale: 0.85, minSp: 0,  spcOff: -3, summary: '<strong>C · Comfort (W/C):</strong> 2nd-gear / R2 velvet launch · 0.88× early shifts · −3% plush SPC · 1.20× smooth ramp' },
    { code: 'S', name: 'STANDARD', upScale: 1.00, dnScale: 1.00, minSp: 0,  spcOff: 0,  summary: '<strong>S · Standard:</strong> 1st-gear launch · 1:1 learned shift schedule & maps · 2.5s corner hold' },
    { code: 'A', name: 'AGILITY',  upScale: 1.04, dnScale: 1.08, minSp: 68, spcOff: 4,  summary: '<strong>A · Agility (Rand Ash):</strong> Eager sport curves (≥68% sport) · +4% SPC & MPC · 0.72× rapid overlap · 4.5s corner hold · 2nd+ fast TCC' }
  ];
  const GRADE_META = [
    { txt: 'IDLE',   cls: 'muted' },
    { txt: 'SPORTY', cls: 'ok' },
    { txt: 'FLARE',  cls: 'bad' },
    { txt: 'LAZY',   cls: 'warn' },
    { txt: 'BIND',   cls: 'warn' },
    { txt: 'HARSH',  cls: 'bad' }
  ];

  let ws = null;
  let cfg = {
    mpc_map: Array.from({ length: 5 }, () => [70, 70, 74, 84, 96, 100, 100, 100]),
    spc_map: Array.from({ length: 8 }, () => [66, 70, 74, 78, 83, 88, 92, 96]),
    spc_adapt: Array.from({ length: 8 }, () => [0, 0, 0, 0, 0, 0, 0, 0]),
    fill_ms: [140, 150, 190, 130, 120, 140, 160, 120],
    fill_adapt_ms: [0, 0, 0, 0, 0, 0, 0, 0],
    adapt_enable: 0, adapt_count: 0,
    tcc_learn_en: 1, tcc_adapt_count: 0,
    tcc_slip_target: [40, 20, 28, 42, 65, 95, 140, 200],
    tcc_map: [
      [24, 38, 44, 50, 52, 44, 24, 0],
      [28, 46, 54, 60, 62, 52, 28, 0],
      [32, 54, 62, 68, 70, 60, 32, 0],
      [34, 58, 68, 74, 76, 65, 35, 0]
    ],
    tcc_adapt: Array.from({ length: 4 }, () => [0, 0, 0, 0, 0, 0, 0, 0]),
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
    drive_mode: 0, auto_learn_en: 0, auto_sport_pct: 25, auto_override_ms: 10000, auto_learned_cnt: 0,
    firmness_trim: 0, redline_rpm: 6200,
    tcc_min_gear: 3, tcc_min_out_rpm: 1200, tcc_min_tps: 5, tcc_max_tps: 75, tcc_min_temp_c: 35,
    tcc_fast_relock_en: 1, tcc_bite_pct: 28, spc_bite_pct: [0,0,0,0,0,0,0,0],
    temp_spc_adapt: [0,0,0,0], temp_fill_adapt: [0,0,0,0], temp_adapt_count: 0
  };
  let lastTelem = { tps: 0, tpsBin: 0, gear: 0, shiftRow: 255, lastRow: 255, lastBin: 0 };
  let activeMap = 'spc';
  let multiTapMode = false;
  let selCells = new Set(['0,0']);
  let dragStart = null;
  let activeRow = 0;
  let benchSol = 0;
  let toastTimer = null;

  // 3D Surface Orbit Camera state (drag to rotate/tilt, dblclick to reset)
  const DEF_YAW = -0.62, DEF_PITCH = 0.56;
  let camYaw = DEF_YAW;
  let camPitch = DEF_PITCH;
  let orbitDrag = null;

  const SCOPE_WINDOW_MS = 6000;
  const CSV_MAX_ROWS = 2400;
  const MAX_SHIFT_LOG = 100;
  const VAULT_STORAGE_KEY = 'simpletcu_shift_vault_v2';
  const STAGE_NAMES = ['IDLE', 'BLEED', 'FILL', 'OVERLAP', 'FINISH'];
  const scopeBuf = [];
  const csvLog = [];
  const shiftHistory = []; // [{id, seq, row, bin, ms, flare, atf, toFlag, savedAt, trace}]
  const traceVis = { eng: true, turb: true, n2: true, n3: true, out: true, tps: true, spc: true, mpc: false, tcc: false };

  let scopePaused = false;
  let scopePauseTs = 0;
  let scopeTrigOn = true;
  let activeSnapshot = null;
  let lastTraceSeq = 0;
  let syncingTraces = false;
  let shiftCounter = 0;
  let scrubFrac = null;
  let dispEng = 0, dispTurb = 0, targetEng = 0, targetTurb = 0;
  let lastDialScaleMax = 0;

  // =========================================================================
  // Persistent 200 Hz Shift Vault (Browser localStorage + ESP32 8-Shift Ring)
  // =========================================================================
  function loadVaultFromStorage() {
    try {
      const raw = localStorage.getItem(VAULT_STORAGE_KEY);
      if (!raw) return;
      const arr = JSON.parse(raw);
      if (!Array.isArray(arr)) return;
      arr.slice(0, MAX_SHIFT_LOG).forEach((item) => {
        if (item && item.trace && Array.isArray(item.trace.pts)) {
          shiftHistory.push(item);
          if ((item.id || 0) > shiftCounter) shiftCounter = item.id;
        }
      });
    } catch (_) {}
  }

  function saveVaultToStorage() {
    try {
      localStorage.setItem(VAULT_STORAGE_KEY, JSON.stringify(shiftHistory.slice(0, MAX_SHIFT_LOG)));
    } catch (_) {
      // If browser storage quota is tight, trim gracefully (60 -> 30) and retry
      try {
        localStorage.setItem(VAULT_STORAGE_KEY, JSON.stringify(shiftHistory.slice(0, 60)));
      } catch (__) {
        try {
          localStorage.setItem(VAULT_STORAGE_KEY, JSON.stringify(shiftHistory.slice(0, 30)));
        } catch (___) {}
      }
    }
  }

  // =========================================================================
  // VDO Chronometer Dial Ticks, Numerals & Redline Marker
  // =========================================================================
  function buildChronoDial(maxRpm) {
    if (maxRpm === lastDialScaleMax) return;
    lastDialScaleMax = maxRpm;
    const gTicks = $('tachTicks');
    const gNums = $('tachNums');
    const ns = 'http://www.w3.org/2000/svg';
    if (!gTicks || !gNums) return;
    gTicks.innerHTML = '';
    gNums.innerHTML = '';

    const kMax = Math.max(6, Math.round(maxRpm / 1000));
    const sub = 5; // 5 subdivisions per 1000 RPM (every 200 RPM)
    const total = kMax * sub;
    const redlineRpm = cfg.redline_rpm || 6200;

    for (let i = 0; i <= total; i++) {
      const rpmHere = (i / total) * (kMax * 1000);
      const deg = -210 + (rpmHere / maxRpm) * 240;
      if (deg > 32) break;
      const rad = (deg * Math.PI) / 180;
      const major = (i % sub === 0);
      const r1 = major ? 111 : 114.5;
      const r2 = 118.5;
      const ln = document.createElementNS(ns, 'line');
      ln.setAttribute('x1', (140 + r1 * Math.cos(rad)).toFixed(1));
      ln.setAttribute('y1', (136 + r1 * Math.sin(rad)).toFixed(1));
      ln.setAttribute('x2', (140 + r2 * Math.cos(rad)).toFixed(1));
      ln.setAttribute('y2', (136 + r2 * Math.sin(rad)).toFixed(1));
      const isRed = rpmHere >= redlineRpm - 50;
      ln.setAttribute('class', `${major ? 'major' : ''}${isRed ? ' red' : ''}`.trim());
      gTicks.appendChild(ln);

      if (major) {
        const tx = 140 + 96.5 * Math.cos(rad);
        const ty = 136 + 96.5 * Math.sin(rad);
        const txt = document.createElementNS(ns, 'text');
        txt.setAttribute('x', tx.toFixed(1));
        txt.setAttribute('y', ty.toFixed(1));
        if (isRed) txt.setAttribute('class', 'red');
        txt.textContent = String(i / sub);
        gNums.appendChild(txt);
      }
    }

    const rl = $('redlineTick');
    if (rl) {
      const rDeg = -210 + Math.min(1, redlineRpm / maxRpm) * 240;
      const rRad = (rDeg * Math.PI) / 180;
      rl.setAttribute('x1', (140 + 100 * Math.cos(rRad)).toFixed(1));
      rl.setAttribute('y1', (136 + 100 * Math.sin(rRad)).toFixed(1));
      rl.setAttribute('x2', (140 + 119 * Math.cos(rRad)).toFixed(1));
      rl.setAttribute('y2', (136 + 119 * Math.sin(rRad)).toFixed(1));
    }
  }

  const arcEng = $('arcEng');
  const arcTurb = $('arcTurb');
  const tachNeedle = $('tachNeedle');
  const slWrap = $('shiftLights');
  const slLeds = slWrap ? Array.from(slWrap.querySelectorAll('i')) : [];
  const ENG_LEN = arcEng.getTotalLength();
  const TURB_LEN = arcTurb.getTotalLength();
  arcEng.style.strokeDasharray = ENG_LEN;
  arcEng.style.strokeDashoffset = ENG_LEN;
  arcTurb.style.strokeDasharray = TURB_LEN;
  arcTurb.style.strokeDashoffset = TURB_LEN;
  buildChronoDial(7000);

  function showToast(msg, ok = true) {
    const t = $('toast');
    t.textContent = msg;
    t.className = ok ? 'toast' : 'toast err';
    t.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { t.hidden = true; }, 2800);
  }

  function sendJson(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(obj));
    } else {
      showToast('Not connected to TCU', false);
    }
  }

  // Authentic German/VDO thermal scale (Graphite -> Slate-Emerald -> VDO Gold -> Burnt Copper -> AMG Crimson)
  function heatRgb(val) {
    const p = Math.max(0, Math.min(1, (val - 20) / 80));
    const stops = [
      [0.00, 40, 46, 56],
      [0.35, 64, 92, 76],
      [0.68, 192, 132, 36],
      [0.86, 206, 86, 32],
      [1.00, 192, 42, 34]
    ];
    for (let i = 0; i < stops.length - 1; i++) {
      const a = stops[i], b = stops[i + 1];
      if (p >= a[0] && p <= b[0]) {
        const f = (p - a[0]) / (b[0] - a[0]);
        return [
          Math.round(a[1] + f * (b[1] - a[1])),
          Math.round(a[2] + f * (b[2] - a[2])),
          Math.round(a[3] + f * (b[3] - a[3]))
        ];
      }
    }
    return [192, 42, 34];
  }
  function heatColor(val) {
    const [r, g, b] = heatRgb(val);
    return `rgb(${r},${g},${b})`;
  }

  // Tabs
  document.querySelectorAll('.tab').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.tab').forEach((b) => b.classList.remove('active'));
      document.querySelectorAll('.panel').forEach((p) => p.classList.remove('active'));
      btn.classList.add('active');
      $('tab-' + btn.dataset.tab).classList.add('active');
      if (btn.dataset.tab === 'maps') { drawCurve(); drawSurface3D(); }
      if (btn.dataset.tab === 'auto') { renderAutoTables(); drawAutoSchedule(); }
    });
  });

  // Map switcher (8x8 SPC / 5x8 MPC / 8x8 Learned Trims)
  document.querySelectorAll('.seg[data-map]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.seg[data-map]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      activeMap = btn.dataset.map;
      $('mapSpcWrap').hidden = (activeMap !== 'spc');
      $('mapMpcWrap').hidden = (activeMap !== 'mpc');
      if ($('mapTccWrap')) $('mapTccWrap').hidden = (activeMap !== 'tcc');
      if ($('mapAdaptWrap')) $('mapAdaptWrap').hidden = (activeMap !== 'adapt');
      if ($('mapEditBar')) $('mapEditBar').hidden = (activeMap === 'adapt');
      if ($('adaptEditBar')) $('adaptEditBar').hidden = (activeMap !== 'adapt');
      selCells = new Set(['0,0']);
      activeRow = 0;
      renderMaps();
      drawCurve();
      drawSurface3D();
    });
  });

  function adaptColor(v) {
    if (v === 0) return 'rgba(14,16,21,0.85)';
    if (v < 0) {
      const f = Math.min(1, Math.abs(v) / 5);
      return `rgba(${Math.round(38 + f * 24)},${Math.round(78 + f * 52)},${Math.round(135 + f * 75)},0.85)`;
    }
    const f = Math.min(1, v / 12);
    return `rgba(${Math.round(60 + f * 155)},${Math.round(135 - f * 25)},${Math.round(70 - f * 35)},0.88)`;
  }

  function renderAdaptTable() {
    const el = $('adaptTable');
    if (!el || !Array.isArray(cfg.spc_adapt)) return;
    let html = '<thead><tr><th>Shift</th>';
    TPS_AXIS.forEach((v) => { html += `<th>${v}%</th>`; });
    html += '<th>Fill Trim</th></tr></thead><tbody>';
    cfg.spc_adapt.forEach((row, r) => {
      const m = SHIFT_LABELS[r];
      const liveR = (lastTelem.shiftRow < 8) ? lastTelem.shiftRow : lastTelem.lastRow;
      const liveC = (lastTelem.shiftRow < 8) ? lastTelem.tpsBin : lastTelem.lastBin;
      html += `<tr><th class="rh" data-row="${r}">${m.name}<span class="vtag ${m.cls}">${m.tag}</span></th>`;
      row.forEach((val, c) => {
        const isLive = (r === liveR && c === liveC);
        const txt = val > 0 ? `+${val}%` : `${val}%`;
        html += `<td class="hcell${isLive ? ' live' : ''}" style="background:${adaptColor(val)}">${txt}</td>`;
      });
      const fd = (cfg.fill_adapt_ms && cfg.fill_adapt_ms[r]) || 0;
      const fTxt = fd > 0 ? `+${fd}ms` : `${fd}ms`;
      html += `<td class="hcell" style="background:${adaptColor(Math.round(fd / 3))}">${fTxt}</td></tr>`;
    });
    html += '</tbody>';
    el.innerHTML = html;

    const tel = $('tccAdaptTable');
    if (tel && Array.isArray(cfg.tcc_adapt)) {
      let th = '<thead><tr><th>Gear</th>';
      TPS_AXIS.forEach((v) => { th += `<th>${v}%</th>`; });
      th += '</tr></thead><tbody>';
      cfg.tcc_adapt.forEach((row, g) => {
        const isLiveG = (lastTelem.gear >= 2 && (g === lastTelem.gear - 2));
        th += `<tr><th class="rh">${TCC_GEAR_LABELS[g]}</th>`;
        row.forEach((val, c) => {
          const isLive = isLiveG && (c === lastTelem.tpsBin);
          const txt = val > 0 ? `+${val}%` : `${val}%`;
          th += `<td class="hcell${isLive ? ' live' : ''}" style="background:${adaptColor(val)}">${txt}</td>`;
        });
        th += '</tr>';
      });
      th += '</tbody>';
      tel.innerHTML = th;
    }
  }

  function renderTccSlipTable() {
    const el = $('tccSlipTable');
    if (!el || !Array.isArray(cfg.tcc_slip_target)) return;
    let h = '<thead><tr><th>TPS</th>';
    TPS_AXIS.forEach((v) => { h += `<th>${v}%</th>`; });
    h += '</tr></thead><tbody><tr><th class="rh">Slip RPM</th>';
    cfg.tcc_slip_target.forEach((val, c) => {
      h += `<td class="fill-cell"><input class="auto-in" type="number" min="10" max="400" step="5" data-tslip="${c}" value="${val}"></td>`;
    });
    h += '</tr></tbody>';
    el.innerHTML = h;
    el.querySelectorAll('input[data-tslip]').forEach((inp) => {
      inp.addEventListener('change', () => {
        const c = Number(inp.dataset.tslip);
        cfg.tcc_slip_target[c] = Math.max(10, Math.min(400, Math.round(Number(inp.value) || 30)));
        inp.value = cfg.tcc_slip_target[c];
      });
    });
  }

  function buildTable(tableEl, rowsMeta, data, mapKind) {
    if (!tableEl || !Array.isArray(data)) return;
    const isSpc = (mapKind === 'spc');
    let html = '<thead><tr><th>' + (isSpc ? 'Shift' : 'Gear') + '</th>';
    TPS_AXIS.forEach((v) => { html += `<th>${v}%</th>`; });
    if (isSpc) html += '<th>Fill ms</th>';
    html += '</tr></thead><tbody>';

    data.forEach((row, r) => {
      const meta = rowsMeta[r];
      const lbl = isSpc ? `${meta.name}<span class="vtag ${meta.cls}">${meta.tag}</span>` : meta;
      html += `<tr><th class="rh" data-row="${r}">${lbl}</th>`;
      row.forEach((val, c) => {
        const key = `${r},${c}`;
        const isSel = (activeMap === mapKind) && selCells.has(key);
        let isLive = false;
        if (isSpc) {
          const liveRow = (lastTelem.shiftRow < 8) ? lastTelem.shiftRow : lastTelem.lastRow;
          const liveCol = (lastTelem.shiftRow < 8) ? lastTelem.tpsBin : lastTelem.lastBin;
          isLive = (r === liveRow && c === liveCol);
        } else if (mapKind === 'mpc') {
          isLive = (lastTelem.gear >= 1 && (r === lastTelem.gear - 1) && c === lastTelem.tpsBin);
        } else if (mapKind === 'tcc') {
          isLive = (lastTelem.gear >= 2 && (r === lastTelem.gear - 2) && c === lastTelem.tpsBin);
        }
        html += `<td class="hcell${isSel ? ' sel' : ''}${isLive ? ' live' : ''}" data-r="${r}" data-c="${c}" style="background:${heatColor(val)}">${val}</td>`;
      });
      if (isSpc) {
        html += `<td class="fill-cell"><input class="fill-in" type="number" min="40" max="500" data-fr="${r}" value="${cfg.fill_ms[r] || 150}"></td>`;
      }
      html += '</tr>';
    });
    html += '</tbody>';
    tableEl.innerHTML = html;

    tableEl.querySelectorAll('th.rh').forEach((th) => {
      th.addEventListener('click', () => {
        const r = Number(th.dataset.row);
        activeRow = r;
        selCells.clear();
        for (let c = 0; c < 8; c++) selCells.add(`${r},${c}`);
        updateSelInfo();
        renderMaps();
        drawCurve();
        drawSurface3D();
      });
    });

    tableEl.querySelectorAll('td.hcell').forEach((td) => {
      td.addEventListener('pointerdown', (e) => {
        const r = Number(td.dataset.r), c = Number(td.dataset.c);
        const key = `${r},${c}`;
        activeRow = r;
        if (multiTapMode || e.shiftKey || e.ctrlKey || e.metaKey) {
          if (selCells.has(key) && selCells.size > 1) selCells.delete(key);
          else selCells.add(key);
        } else {
          if (e.pointerType === 'mouse') {
            e.preventDefault();
            dragStart = { r, c };
          }
          selCells = new Set([key]);
        }
        updateSelInfo();
        renderMaps();
        drawCurve();
        drawSurface3D();
      });
      td.addEventListener('mouseenter', () => {
        if (!dragStart) return;
        const r2 = Number(td.dataset.r), c2 = Number(td.dataset.c);
        const rMin = Math.min(dragStart.r, r2), rMax = Math.max(dragStart.r, r2);
        const cMin = Math.min(dragStart.c, c2), cMax = Math.max(dragStart.c, c2);
        selCells.clear();
        for (let r = rMin; r <= rMax; r++)
          for (let c = cMin; c <= cMax; c++) selCells.add(`${r},${c}`);
        updateSelInfo();
        renderMaps();
      });
    });

    if (isSpc) {
      tableEl.querySelectorAll('input.fill-in').forEach((inp) => {
        inp.addEventListener('change', () => {
          const r = Number(inp.dataset.fr);
          cfg.fill_ms[r] = Math.max(40, Math.min(500, Number(inp.value) || 140));
          inp.value = cfg.fill_ms[r];
        });
      });
    }
  }
  window.addEventListener('mouseup', () => { dragStart = null; orbitDrag = null; });

  function updateSelInfo() {
    if (activeMap === 'adapt') return;
    const n = selCells.size;
    const labels = activeMap === 'spc' ? SHIFT_LABELS.map((x) => x.name) : (activeMap === 'mpc' ? GEAR_LABELS : TCC_GEAR_LABELS);
    const rowName = labels[activeRow] || labels[0];
    $('selInfo').textContent = `${activeMap.toUpperCase()} · ${n} cell${n === 1 ? '' : 's'} (${rowName})`;
  }

  function renderTempZoneStrip() {
    const g = $('tempZoneGrid');
    if (!g) return;
    const zNames = ['COLD (<35°C)', 'COOL (35–55°C)', 'WARM (55–85°C)', 'HOT (>85°C)'];
    const spcZ = cfg.temp_spc_adapt || [0,0,0,0];
    const flZ  = cfg.temp_fill_adapt || [0,0,0,0];
    g.innerHTML = zNames.map((nm, i) => {
      if (i === 2) {
        return `<div class="wiz-chip done"><div class="w-top"><span>${nm}</span><span>REF</span></div><div class="w-sub">8&times;8 Master Adapt (${cfg.adapt_count || 0})</div></div>`;
      }
      const s = spcZ[i] || 0, f = flZ[i] || 0;
      const cls = (s !== 0 || f !== 0) ? 'part' : '';
      const sTxt = `${s > 0 ? '+' : ''}${s}% SPC`;
      const fTxt = `${f > 0 ? '+' : ''}${f}ms Fill`;
      return `<div class="wiz-chip ${cls}"><div class="w-top"><span>${nm}</span><span>${s !== 0 || f !== 0 ? 'ADAPTED' : '0'}</span></div><div class="w-sub">${sTxt} &middot; ${fTxt}</div></div>`;
    }).join('');
  }

  function renderMaps() {
    renderTempZoneStrip();
    buildTable($('spcTable'), SHIFT_LABELS, cfg.spc_map, 'spc');
    buildTable($('mpcTable'), GEAR_LABELS, cfg.mpc_map, 'mpc');
    buildTable($('tccTable'), TCC_GEAR_LABELS, cfg.tcc_map, 'tcc');
    renderAdaptTable();
    updateSelInfo();
  }

  document.querySelectorAll('[data-delta]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const d = Number(btn.dataset.delta);
      const tbl = activeMap === 'spc' ? cfg.spc_map : (activeMap === 'mpc' ? cfg.mpc_map : cfg.tcc_map);
      const minV = activeMap === 'spc' ? 15 : (activeMap === 'mpc' ? 25 : 0);
      selCells.forEach((k) => {
        const [r, c] = k.split(',').map(Number);
        if (tbl[r] && tbl[r][c] !== undefined) {
          tbl[r][c] = Math.max(minV, Math.min(100, tbl[r][c] + d));
        }
      });
      renderMaps();
      drawCurve();
      drawSurface3D();
    });
  });

  $('btnSmoothRow').addEventListener('click', () => {
    const tbl = activeMap === 'spc' ? cfg.spc_map : (activeMap === 'mpc' ? cfg.mpc_map : cfg.tcc_map);
    const row = tbl[activeRow];
    if (!row) return;
    const next = row.slice();
    for (let c = 1; c < 7; c++) next[c] = Math.round((row[c - 1] + row[c] * 2 + row[c + 1]) / 4);
    tbl[activeRow] = next;
    renderMaps();
    drawCurve();
    drawSurface3D();
    showToast('Row smoothed — click Save Maps to persist');
  });

  $('f_firmness_trim').addEventListener('input', (e) => {
    cfg.firmness_trim = Number(e.target.value);
    $('trimLbl').textContent = `${cfg.firmness_trim > 0 ? '+' : ''}${cfg.firmness_trim}%`;
    drawCurve();
    drawSurface3D();
  });

  // =========================================================================
  // Slope-Shaded 3D Perspective Calibration Surface
  // =========================================================================
  const surfCv = $('surface3d');
  if (surfCv) {
    const startOrbit = (x, y) => { orbitDrag = { x, y, yaw: camYaw, pitch: camPitch, locked: false }; };
    const moveOrbit = (x, y, isTouch, ev) => {
      if (!orbitDrag) return;
      const dx = x - orbitDrag.x, dy = y - orbitDrag.y;
      if (isTouch && !orbitDrag.locked) {
        if (Math.abs(dy) > Math.abs(dx) + 6) { orbitDrag = null; return; } // Let vertical page scroll pass through!
        if (Math.abs(dx) > 6) orbitDrag.locked = true;
      }
      if (isTouch && orbitDrag.locked && ev && ev.cancelable) ev.preventDefault();
      camYaw = orbitDrag.yaw + dx * 0.008;
      camPitch = Math.max(0.18, Math.min(1.28, orbitDrag.pitch + dy * 0.007));
      drawSurface3D();
    };
    surfCv.addEventListener('mousedown', (e) => startOrbit(e.clientX, e.clientY));
    surfCv.addEventListener('dblclick', () => { camYaw = DEF_YAW; camPitch = DEF_PITCH; drawSurface3D(); });
    window.addEventListener('mousemove', (e) => moveOrbit(e.clientX, e.clientY, false, e));
    surfCv.addEventListener('touchstart', (e) => {
      if (e.touches[0]) startOrbit(e.touches[0].clientX, e.touches[0].clientY);
    }, { passive: true });
    surfCv.addEventListener('touchmove', (e) => {
      if (e.touches[0]) moveOrbit(e.touches[0].clientX, e.touches[0].clientY, true, e);
    }, { passive: false });
  }

  function drawSurface3D() {
    if (!surfCv) return;
    const ctx = surfCv.getContext('2d');
    const W = surfCv.width, H = surfCv.height;
    ctx.clearRect(0, 0, W, H);

    const isMpc = (activeMap === 'mpc');
    const isTcc = (activeMap === 'tcc');
    const isSpc = !isMpc && !isTcc;
    const tbl = isMpc ? cfg.mpc_map : (isTcc ? cfg.tcc_map : cfg.spc_map);
    const pmOff = isSpc ? PROFILE_META[Math.max(0, Math.min(3, Number(cfg.drive_mode) || 0))].spcOff : 0;
    const trim = isSpc ? ((cfg.firmness_trim || 0) + pmOff) : 0;
    const R = tbl.length, C = 8;
    $('surfTitle').textContent = isSpc
      ? '3D Effective Shift Pressure (SPC)'
      : (isTcc ? '3D Effective TCC Duty (Base + Torque Trim)' : '3D Line Pressure Surface (5×8 MPC)');

    const cy = Math.cos(camYaw), sy = Math.sin(camYaw);
    const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
    const scale = Math.min(W, H) * 0.74;

    const proj = (x, y, z) => {
      const rx = x * cy - y * sy;
      const ry = x * sy + y * cy;
      const pz = (z - 0.35) * 0.95;
      const depth = ry * sp + pz * cp;
      const persp = 3.2 / (3.2 - depth * 0.45);
      return {
        x: W * 0.5 + rx * scale * 0.52 * persp,
        y: H * 0.57 - (pz * cp + ry * sp) * scale * 0.52 * persp,
        d: depth
      };
    };

    ctx.strokeStyle = 'rgba(255,255,255,0.07)';
    ctx.lineWidth = 1;
    for (let c = 0; c < C; c++) {
      const nx = (c / (C - 1)) * 2 - 1;
      const p0 = proj(nx, -1, 0), p1 = proj(nx, 1, 0);
      ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
    }
    for (let r = 0; r < R; r++) {
      const ny = (r / Math.max(1, R - 1)) * 2 - 1;
      const p0 = proj(-1, ny, 0), p1 = proj(1, ny, 0);
      ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
    }

    const quads = [];
    const valAt = (r, c) => {
      const ad = isSpc
        ? ((cfg.spc_adapt && cfg.spc_adapt[r]) ? (cfg.spc_adapt[r][c] || 0) : 0)
        : (isTcc && cfg.tcc_adapt && cfg.tcc_adapt[r] ? (cfg.tcc_adapt[r][c] || 0) : 0);
      return Math.max(0, Math.min(100, (tbl[r][c] || 0) + trim + ad));
    };
    for (let r = 0; r < R - 1; r++) {
      for (let c = 0; c < C - 1; c++) {
        const x0 = (c / (C - 1)) * 2 - 1, x1 = ((c + 1) / (C - 1)) * 2 - 1;
        const y0 = (r / (R - 1)) * 2 - 1, y1 = ((r + 1) / (R - 1)) * 2 - 1;
        const v00 = valAt(r, c), v10 = valAt(r, c + 1), v11 = valAt(r + 1, c + 1), v01 = valAt(r + 1, c);
        const p00 = proj(x0, y0, v00 / 100);
        const p10 = proj(x1, y0, v10 / 100);
        const p11 = proj(x1, y1, v11 / 100);
        const p01 = proj(x0, y1, v01 / 100);
        const avgV = (v00 + v10 + v11 + v01) / 4;
        const avgD = (p00.d + p10.d + p11.d + p01.d) / 4;
        const slopeShade = 1 + (((v10 + v11) - (v00 + v01)) * 0.004) - (((v01 + v11) - (v00 + v10)) * 0.0025);
        const highlight = (r === activeRow || r + 1 === activeRow);
        quads.push({ pts: [p00, p10, p11, p01], v: avgV, d: avgD, sh: slopeShade, hi: highlight });
      }
    }
    quads.sort((a, b) => a.d - b.d);

    quads.forEach((q) => {
      const [cr, cg, cb] = heatRgb(q.v);
      const sr = Math.min(255, Math.round(cr * q.sh));
      const sg = Math.min(255, Math.round(cg * q.sh));
      const sb = Math.min(255, Math.round(cb * q.sh));
      ctx.beginPath();
      ctx.moveTo(q.pts[0].x, q.pts[0].y);
      ctx.lineTo(q.pts[1].x, q.pts[1].y);
      ctx.lineTo(q.pts[2].x, q.pts[2].y);
      ctx.lineTo(q.pts[3].x, q.pts[3].y);
      ctx.closePath();
      ctx.fillStyle = `rgba(${sr},${sg},${sb},0.88)`;
      ctx.fill();
      ctx.strokeStyle = q.hi ? 'rgba(255,208,107,0.75)' : 'rgba(255,255,255,0.2)';
      ctx.lineWidth = q.hi ? 1.4 : 0.8;
      ctx.stroke();
    });

    const liveRow = isSpc
      ? ((lastTelem.shiftRow < R) ? lastTelem.shiftRow : (lastTelem.lastRow < R ? lastTelem.lastRow : -1))
      : ((lastTelem.gear >= 1 && lastTelem.gear <= R) ? lastTelem.gear - 1 : -1);
    const liveCol = isSpc
      ? ((lastTelem.shiftRow < R) ? lastTelem.tpsBin : lastTelem.lastBin)
      : lastTelem.tpsBin;

    if (liveRow >= 0 && liveCol >= 0 && liveCol < C) {
      const lx = (liveCol / (C - 1)) * 2 - 1;
      const ly = (liveRow / Math.max(1, R - 1)) * 2 - 1;
      const lz = valAt(liveRow, liveCol) / 100;
      const base = proj(lx, ly, 0);
      const top  = proj(lx, ly, lz);
      ctx.strokeStyle = 'rgba(255,208,107,0.85)';
      ctx.lineWidth = 1.6;
      ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(base.x, base.y); ctx.lineTo(top.x, top.y); ctx.stroke();
      ctx.setLineDash([]);

      ctx.beginPath(); ctx.arc(top.x, top.y, 6.2, 0, Math.PI * 2);
      ctx.fillStyle = '#ffd06b'; ctx.fill();
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();
    }

    ctx.fillStyle = 'rgba(244,242,236,0.68)';
    ctx.font = '650 10.5px system-ui';
    const axTps = proj(0.95, 1.15, 0), axRow = proj(-1.18, 0.0, 0);
    ctx.fillText('TPS 0→100%', Math.max(12, Math.min(W - 85, axTps.x - 32)), Math.min(H - 8, axTps.y + 12));
    ctx.fillText(isSpc ? 'SHIFTS' : 'GEARS', Math.max(8, Math.min(W - 55, axRow.x - 16)), Math.max(16, axRow.y));
  }

  // 2D Selected Row Curve Plot
  function drawCurve() {
    const cv = $('curveCanvas');
    if (!cv) return;
    const ctx = cv.getContext('2d');
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);

    const pad = { l: 44, r: 18, t: 18, b: 30 };
    const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;

    ctx.strokeStyle = 'rgba(255,255,255,0.075)';
    ctx.fillStyle = '#a7aeb8';
    ctx.font = '11px system-ui';
    [20, 40, 60, 80, 100].forEach((v) => {
      const y = pad.t + ph * (1 - v / 100);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(W - pad.r, y); ctx.stroke();
      ctx.fillText(v + '%', 6, y + 4);
    });
    TPS_AXIS.forEach((tps) => {
      const x = pad.l + pw * (tps / 100);
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, H - pad.b); ctx.stroke();
      ctx.fillText(tps + '%', x - 11, H - 8);
    });

    const isMpc = (activeMap === 'mpc');
    const isTcc = (activeMap === 'tcc');
    const isSpc = !isMpc && !isTcc;
    const tbl = isMpc ? cfg.mpc_map : (isTcc ? cfg.tcc_map : cfg.spc_map);
    const rowIdx = Math.min(activeRow, tbl.length - 1);
    const row = tbl[rowIdx] || [];
    const adRow = isSpc
      ? ((cfg.spc_adapt && cfg.spc_adapt[rowIdx]) ? cfg.spc_adapt[rowIdx] : [])
      : (isTcc && cfg.tcc_adapt && cfg.tcc_adapt[rowIdx] ? cfg.tcc_adapt[rowIdx] : []);
    const pmOff = isSpc ? PROFILE_META[Math.max(0, Math.min(3, Number(cfg.drive_mode) || 0))].spcOff : 0;
    const trim = isSpc ? ((cfg.firmness_trim || 0) + pmOff) : 0;
    const rowLabel = isSpc
      ? `Shift ${SHIFT_LABELS[rowIdx].name} Effective SPC`
      : (isTcc ? `Gear ${TCC_GEAR_LABELS[rowIdx]} Effective TCC Duty` : `Gear ${GEAR_LABELS[rowIdx]} MPC`);
    $('curveTitle').textContent = `${rowLabel} vs TPS`;

    const pts = row.map((v, i) => ({
      x: pad.l + pw * (TPS_AXIS[i] / 100),
      y: pad.t + ph * (1 - Math.max(0, Math.min(100, v + trim + (adRow[i] || 0))) / 100),
      v: Math.max(0, Math.min(100, v + trim + (adRow[i] || 0)))
    }));
    if (pts.length) {
      const grad = ctx.createLinearGradient(0, pad.t, 0, H - pad.b);
      grad.addColorStop(0, activeMap === 'spc' ? 'rgba(232,164,44,0.36)' : 'rgba(244,242,236,0.22)');
      grad.addColorStop(1, 'rgba(0,0,0,0)');
      ctx.beginPath();
      ctx.moveTo(pts[0].x, H - pad.b);
      pts.forEach((p) => ctx.lineTo(p.x, p.y));
      ctx.lineTo(pts[pts.length - 1].x, H - pad.b);
      ctx.closePath();
      ctx.fillStyle = grad;
      ctx.fill();

      ctx.beginPath();
      pts.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
      ctx.strokeStyle = activeMap === 'spc' ? '#ffd06b' : '#f4f2ec';
      ctx.lineWidth = 2.5;
      ctx.stroke();

      pts.forEach((p) => {
        ctx.beginPath(); ctx.arc(p.x, p.y, 4.6, 0, Math.PI * 2);
        ctx.fillStyle = '#0d0f13'; ctx.fill();
        ctx.strokeStyle = '#ffd06b'; ctx.lineWidth = 2.2; ctx.stroke();
      });
    }

    const tx = pad.l + pw * (Math.max(0, Math.min(100, lastTelem.tps || 0)) / 100);
    ctx.strokeStyle = 'rgba(255, 208, 107, 0.82)';
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(tx, pad.t); ctx.lineTo(tx, H - pad.b); ctx.stroke();
    ctx.setLineDash([]);
  }

  // =========================================================================
  // Smart Auto Shift-Curve Studio (4x8 Upshift/Downshift Tables + Live Plot)
  // =========================================================================
  function syncAutoModeWidgets(mode, learnEn, learnedCnt) {
    const pm = Math.max(0, Math.min(3, Number(mode) || 0));
    document.querySelectorAll('[data-set-mode]').forEach((b) => {
      b.classList.toggle('active', Number(b.dataset.setMode) === pm);
    });
    const tb = $('btnCockpitTeach');
    if (tb) tb.classList.toggle('on', !!learnEn);
    if ($('teachCntLbl')) $('teachCntLbl').textContent = `(${learnedCnt || 0})`;
    if ($('autoLearnedStat')) $('autoLearnedStat').textContent = String(learnedCnt || 0);
    if ($('f_auto_learn_en')) $('f_auto_learn_en').checked = !!learnEn;
    if ($('profileSummary')) $('profileSummary').innerHTML = PROFILE_META[pm].summary;
  }

  function renderAutoTables() {
    const buildAutoTbl = (el, labels, tbl, isUp) => {
      if (!el || !Array.isArray(tbl)) return;
      let h = '<thead><tr><th>Pair</th>';
      TPS_AXIS.forEach((v) => { h += `<th>${v}%</th>`; });
      h += '</tr></thead><tbody>';
      tbl.forEach((row, r) => {
        h += `<tr><th class="rh">${labels[r]}</th>`;
        row.forEach((val, c) => {
          h += `<td class="fill-cell"><input class="auto-in" type="number" min="160" max="6800" step="20" data-up="${isUp ? 1 : 0}" data-r="${r}" data-c="${c}" value="${val}"></td>`;
        });
        h += '</tr>';
      });
      h += '</tbody>';
      el.innerHTML = h;
      el.querySelectorAll('input.auto-in').forEach((inp) => {
        inp.addEventListener('change', () => {
          const r = Number(inp.dataset.r), c = Number(inp.dataset.c);
          const target = Number(inp.dataset.up) ? cfg.auto_up_rpm : cfg.auto_dn_rpm;
          target[r][c] = Math.max(160, Math.min(6800, Math.round(Number(inp.value) || 500)));
          inp.value = target[r][c];
          drawAutoSchedule();
        });
      });
    };
    buildAutoTbl($('autoUpTable'), AUTO_UP_NAMES, cfg.auto_up_rpm, true);
    buildAutoTbl($('autoDnTable'), AUTO_DN_NAMES, cfg.auto_dn_rpm, false);
  }

  function drawAutoSchedule() {
    const cv = $('autoCurveCanvas');
    if (!cv || !Array.isArray(cfg.auto_up_rpm)) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = cv.getBoundingClientRect();
    if (rect.width > 0 && rect.height > 0) {
      const tw = Math.round(rect.width * dpr), th = Math.round(rect.height * dpr);
      if (cv.width !== tw || cv.height !== th) { cv.width = tw; cv.height = th; }
    }
    const ctx = cv.getContext('2d');
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);

    const pad = { l: 54 * dpr, r: 52 * dpr, t: 16 * dpr, b: 28 * dpr };
    const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
    const pm = PROFILE_META[Math.max(0, Math.min(3, Number(cfg.drive_mode) || 0))];
    const rawSp = (cfg.drive_mode === 1) ? 0 : Math.max(pm.minSp, (lastTelem.sport !== undefined ? lastTelem.sport : (cfg.auto_sport_pct ?? 25)));
    const spPct = rawSp / 100;
    const sportMult = (spPct <= 0.25 ? (0.92 + (spPct / 0.25) * 0.08) : (1.0 + ((spPct - 0.25) / 0.75) * 0.22)) * pm.upScale;
    const dnScale = pm.dnScale * (spPct > 0.25 ? (1.0 + ((spPct - 0.25) / 0.75) * 0.10) : 1.0);
    const maxY = 6000;

    ctx.strokeStyle = 'rgba(255,255,255,0.065)';
    ctx.fillStyle = '#a7aeb8';
    ctx.lineWidth = dpr;
    ctx.font = `600 ${Math.round(10 * dpr)}px system-ui`;
    [1000, 2000, 3000, 4000, 5000, 6000].forEach((rpm) => {
      const y = pad.t + ph * (1 - rpm / maxY);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(W - pad.r, y); ctx.stroke();
      ctx.textAlign = 'right';
      ctx.fillText(`${rpm}`, pad.l - 6 * dpr, y + 3.5 * dpr);
      ctx.textAlign = 'left';
      ctx.fillStyle = 'rgba(167,174,184,0.55)';
      ctx.fillText(`~${Math.round(rpm / 27)}km/h`, W - pad.r + 5 * dpr, y + 3.5 * dpr);
      ctx.fillStyle = '#a7aeb8';
    });
    ctx.textAlign = 'center';
    TPS_AXIS.forEach((tps) => {
      const x = pad.l + pw * (tps / 100);
      ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, H - pad.b); ctx.stroke();
      ctx.fillText(`${tps}%`, x, H - 8 * dpr);
    });
    ctx.textAlign = 'left';

    const upColors = ['#f4f2ec', '#ffd06b', '#f09336', '#e04832'];
    const dnColors = ['rgba(148,179,110,0.85)', 'rgba(88,196,138,0.88)', 'rgba(88,180,255,0.85)', 'rgba(201,139,255,0.85)'];

    // Plot Downshift curves (dashed + profile scaled)
    cfg.auto_dn_rpm.forEach((row, r) => {
      ctx.save();
      ctx.beginPath();
      ctx.setLineDash([5 * dpr, 4 * dpr]);
      row.forEach((v, i) => {
        const x = pad.l + pw * (TPS_AXIS[i] / 100);
        const dv = Math.min(v * dnScale, cfg.auto_up_rpm[r][i] * sportMult * 0.80);
        const y = pad.t + ph * (1 - Math.min(maxY, dv) / maxY);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.strokeStyle = dnColors[r];
      ctx.lineWidth = 1.8 * dpr;
      ctx.stroke();
      ctx.restore();
    });

    // Plot Upshift curves (solid + sportiness scaled)
    cfg.auto_up_rpm.forEach((row, r) => {
      ctx.save();
      ctx.beginPath();
      row.forEach((v, i) => {
        const x = pad.l + pw * (TPS_AXIS[i] / 100);
        const sv = Math.min(maxY, v * sportMult);
        const y = pad.t + ph * (1 - sv / maxY);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.strokeStyle = upColors[r];
      ctx.lineWidth = 2.3 * dpr;
      ctx.shadowColor = upColors[r];
      ctx.shadowBlur = 5 * dpr;
      ctx.stroke();
      ctx.restore();

      const yLbl = pad.t + ph * (1 - Math.min(maxY, row[7] * sportMult) / maxY);
      ctx.fillStyle = upColors[r];
      ctx.font = `750 ${Math.round(9.5 * dpr)}px system-ui`;
      ctx.fillText(AUTO_UP_NAMES[r], W - pad.r - 28 * dpr, Math.max(pad.t + 10 * dpr, yLbl - 5 * dpr));
    });

    // Live operating crosshair beacon (effTps, effOut)
    const lx = pad.l + pw * (Math.max(0, Math.min(100, lastTelem.effTps ?? lastTelem.tps ?? 0)) / 100);
    const ly = pad.t + ph * (1 - Math.max(0, Math.min(maxY, lastTelem.effOut ?? lastTelem.out ?? 0)) / maxY);
    ctx.strokeStyle = 'rgba(255,208,107,0.45)';
    ctx.setLineDash([3 * dpr, 3 * dpr]);
    ctx.beginPath(); ctx.moveTo(lx, pad.t); ctx.lineTo(lx, H - pad.b); ctx.moveTo(pad.l, ly); ctx.lineTo(W - pad.r, ly); ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(lx, ly, 5.5 * dpr, 0, Math.PI * 2);
    ctx.fillStyle = '#ffd06b'; ctx.fill();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 2 * dpr; ctx.stroke();
  }

  // =========================================================================
  // Pit-Wall 60 FPS Oscilloscope + 200 Hz Logic-Analyzer Waveform
  // =========================================================================
  const scopeCv = $('scopeCanvas');
  if (scopeCv) {
    const setScrub = (clientX) => {
      const r = scopeCv.getBoundingClientRect();
      if (r.width > 0) scrubFrac = Math.max(0, Math.min(1, (clientX - r.left) / r.width));
    };
    scopeCv.addEventListener('mousemove', (e) => setScrub(e.clientX));
    scopeCv.addEventListener('mouseleave', () => { scrubFrac = null; });
    scopeCv.addEventListener('touchstart', (e) => { if (e.touches[0]) setScrub(e.touches[0].clientX); }, { passive: true });
    scopeCv.addEventListener('touchmove', (e) => { if (e.touches[0]) setScrub(e.touches[0].clientX); }, { passive: true });
  }

  function updateScopeBadges() {
    const b = $('scopeModeBadge');
    const pb = $('btnScopePause');
    if (activeSnapshot) {
      const rn = SHIFT_LABELS[activeSnapshot.row]?.name || 'SHIFT';
      b.textContent = `200Hz CAPTURE · ${rn} (${activeSnapshot.n} pts)`;
      b.className = 'badge warn';
      pb.innerHTML = '&#9654; Live';
    } else if (scopePaused) {
      b.textContent = 'PAUSED (LIVE)';
      b.className = 'badge warn';
      pb.innerHTML = '&#9654; Live';
    } else {
      b.textContent = 'LIVE 20Hz';
      b.className = 'badge ok';
      pb.innerHTML = '&#9208; Pause';
    }
    renderShiftLog();
  }

  function drawPhaseBands(ctx, W, H, pts, xOf, dpr) {
    const colors = [null, 'rgba(148,156,168,0.12)', 'rgba(232,164,44,0.13)', 'rgba(222,108,38,0.16)', 'rgba(56,184,116,0.13)'];
    const labels = ['', 'BLEED', 'FILL', 'OVERLAP', 'FINISH'];
    ctx.font = `750 ${Math.round(9.5 * dpr)}px system-ui`;
    let i = 0;
    while (i < pts.length) {
      const st = pts[i].st || 0;
      let j = i + 1;
      while (j < pts.length && (pts[j].st || 0) === st) j++;
      if (st >= 1 && st <= 4) {
        const x0 = xOf(pts[i]);
        const x1 = xOf(pts[Math.min(j, pts.length - 1)]);
        if (x1 > x0 + 2) {
          ctx.fillStyle = colors[st];
          ctx.fillRect(x0, 0, x1 - x0, H);
          if (x1 - x0 > 30 * dpr) {
            ctx.fillStyle = 'rgba(255,208,107,0.72)';
            ctx.fillText(labels[st], x0 + 4 * dpr, 13 * dpr);
          }
        }
      }
      i = j;
    }
  }

  function drawScope(nowMs) {
    const cv = scopeCv;
    if (!cv) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = cv.getBoundingClientRect();
    if (rect.width > 0 && rect.height > 0) {
      const tw = Math.round(rect.width * dpr), th = Math.round(rect.height * dpr);
      if (cv.width !== tw || cv.height !== th) { cv.width = tw; cv.height = th; }
    }
    const ctx = cv.getContext('2d');
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);

    ctx.strokeStyle = 'rgba(255,255,255,0.055)';
    ctx.lineWidth = dpr;
    for (let i = 1; i < 4; i++) {
      const y = (H / 4) * i;
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
    }

    const padY = 10 * dpr;
    const maxRpm = Math.max(6500, (cfg.redline_rpm || 6200) + 500);
    let pts = null;
    let xOf = null;
    let extendEdge = false;

    if (activeSnapshot && activeSnapshot.pts.length >= 2) {
      pts = activeSnapshot.pts;
      const tMax = Math.max(100, pts[pts.length - 1].dt);
      xOf = (s) => (s.dt / tMax) * W;
      ctx.strokeStyle = 'rgba(255,255,255,0.05)';
      for (let t = 100; t < tMax; t += 100) {
        const x = (t / tMax) * W;
        ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
      }
      drawPhaseBands(ctx, W, H, pts, xOf, dpr);
    } else {
      const refNow = scopePaused ? scopePauseTs : nowMs;
      const firstTick = Math.floor(refNow / 1000) * 1000;
      ctx.strokeStyle = 'rgba(255,255,255,0.045)';
      for (let ts = firstTick; ts > refNow - SCOPE_WINDOW_MS; ts -= 1000) {
        const x = W - ((refNow - ts) / SCOPE_WINDOW_MS) * W;
        ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
      }
      if (!scopePaused) {
        const cutoff = refNow - SCOPE_WINDOW_MS - 300;
        while (scopeBuf.length > 2 && scopeBuf[0].ts < cutoff) scopeBuf.shift();
      }
      if (scopeBuf.length >= 2) {
        pts = scopeBuf;
        xOf = (s) => W - ((refNow - s.ts) / SCOPE_WINDOW_MS) * W;
        extendEdge = !scopePaused;
        drawPhaseBands(ctx, W, H, pts, xOf, dpr);
      }
    }

    // Subtle right-edge scale labels
    ctx.fillStyle = 'rgba(167,174,184,0.45)';
    ctx.font = `600 ${Math.round(9.5 * dpr)}px system-ui`;
    ctx.textAlign = 'right';
    ctx.fillText(`${maxRpm} RPM / 100%`, W - 6 * dpr, 12 * dpr);
    ctx.fillText(`${Math.round(maxRpm / 2)} / 50%`, W - 6 * dpr, H * 0.5 - 3 * dpr);
    ctx.textAlign = 'left';

    if (!pts) return;

    const plot = (getter, maxVal, color, lw = 2, dash = null, glow = false) => {
      ctx.save();
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const x = xOf(pts[i]);
        const y = H - padY - Math.max(0, Math.min(1, getter(pts[i]) / maxVal)) * (H - padY * 2);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      if (extendEdge) {
        const last = pts[pts.length - 1];
        const ly = H - padY - Math.max(0, Math.min(1, getter(last) / maxVal)) * (H - padY * 2);
        ctx.lineTo(W, ly);
      }
      ctx.strokeStyle = color;
      ctx.lineWidth = lw * dpr;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      if (glow) { ctx.shadowColor = color; ctx.shadowBlur = 7 * dpr; }
      if (dash) ctx.setLineDash(dash.map((v) => v * dpr));
      ctx.stroke();
      ctx.restore();
    };

    const hasN2N3 = pts[0] && pts[0].n2 !== undefined;
    if (traceVis.tcc)  plot((s) => s.tcc || 0, 100, '#94b36e', 1.5);
    if (traceVis.mpc)  plot((s) => s.mpc || 0, 100, '#de6c26', 1.5);
    if (traceVis.spc)  plot((s) => s.spc, 100, 'rgba(224,54,40,0.88)', 1.7);
    if (traceVis.tps)  plot((s) => s.tps, 100, 'rgba(232,164,44,0.9)', 1.6);
    if (traceVis.out)  plot((s) => s.out, maxRpm, '#949ca8', 1.7);
    if (traceVis.n2 && hasN2N3) plot((s) => s.n2 || 0, maxRpm, '#58b4ff', 1.8);
    if (traceVis.n3 && hasN2N3) plot((s) => s.n3 || 0, maxRpm, '#c98bff', 1.7, [5, 4]);
    if (traceVis.turb) plot((s) => s.turb, maxRpm, '#38b874', 2.0, null, true);
    if (traceVis.eng)  plot((s) => s.eng, maxRpm, '#f4f2ec', 2.2, null, true);

    if (scrubFrac !== null && pts.length) {
      const cx = scrubFrac * W;
      let best = pts[0], bd = Infinity;
      for (let i = 0; i < pts.length; i++) {
        const d = Math.abs(xOf(pts[i]) - cx);
        if (d < bd) { bd = d; best = pts[i]; }
      }
      const bx = xOf(best);
      ctx.strokeStyle = 'rgba(255,208,107,0.88)';
      ctx.lineWidth = 1.3 * dpr;
      ctx.setLineDash([4 * dpr, 3 * dpr]);
      ctx.beginPath(); ctx.moveTo(bx, 0); ctx.lineTo(bx, H); ctx.stroke();
      ctx.setLineDash([]);

      const tLbl = activeSnapshot
        ? `+${best.dt}ms`
        : `${Math.round(best.ts - (scopePaused ? scopePauseTs : nowMs))}ms`;
      const ratio = best.out > 50 ? (best.turb / best.out).toFixed(3) : '0.000';
      const n2n3Txt = (best.n2 !== undefined) ? ` &middot; N2 <strong>${best.n2}</strong> &middot; N3 <strong>${best.n3}</strong>` : '';
      $('scrubHud').innerHTML =
        `<strong>${tLbl}</strong> [${STAGE_NAMES[best.st || 0]}] &nbsp;` +
        `ENG <strong>${best.eng}</strong> &middot; TURB <strong>${best.turb}</strong>${n2n3Txt} &middot; OUT ${best.out} &middot; ` +
        `R ${ratio} &middot; TPS ${Math.round(best.tps)}% &middot; SPC <strong>${best.spc}%</strong> &middot; MPC ${best.mpc ?? '--'}%`;
    } else if (activeSnapshot) {
      const rn = SHIFT_LABELS[activeSnapshot.row]?.name || 'SHIFT';
      $('scrubHud').innerHTML =
        `200 Hz Vault Capture: <strong>${rn} @ ${TPS_AXIS[activeSnapshot.bin] ?? 0}% TPS</strong> &middot; ` +
        `${activeSnapshot.ms} ms &middot; Flare +${activeSnapshot.flare} RPM &middot; Hover across waveform to inspect`;
    }
  }

  function exportSingleTraceCsv(item) {
    if (!item || !item.trace || !item.trace.pts) return;
    const rn = (SHIFT_LABELS[item.row]?.name || 'shift').replace('→', '-');
    const hdr = 'dt_ms,stage,eng_rpm,turb_rpm,n2_rpm,n3_rpm,out_rpm,tps_pct,spc_pct,mpc_pct\n';
    const rows = item.trace.pts.map((p) =>
      `${p.dt},${STAGE_NAMES[p.st || 0]},${p.eng},${p.turb},${p.n2 ?? 0},${p.n3 ?? 0},${p.out},${p.tps},${p.spc},${p.mpc ?? 0}`
    ).join('\n');
    const blob = new Blob([hdr + rows], { type: 'text/csv' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `7226-200Hz-${rn}-seq${item.seq || item.id}.csv`;
    a.click();
    showToast(`Exported 200 Hz trace #${item.id} (${item.trace.n} samples)`);
  }

  function renderShiftLog() {
    const tbody = $('shiftLogBody');
    const pBadge = $('logPersistBadge');
    if (pBadge) {
      pBadge.textContent = `${shiftHistory.length} / ${MAX_SHIFT_LOG} Saved`;
      pBadge.className = shiftHistory.length ? 'badge ok' : 'badge muted';
    }
    if (!tbody) return;
    if (!shiftHistory.length) {
      tbody.innerHTML = '<tr><td colspan="7" class="log-empty">No completed shifts in vault yet &mdash; shift gears to capture 200 Hz waveforms.</td></tr>';
      return;
    }
    tbody.innerHTML = shiftHistory.map((item, idx) => {
      const rn = SHIFT_LABELS[item.row]?.name || '?';
      const bp = TPS_AXIS[item.bin] ?? 0;
      const baseV = (cfg.spc_map[item.row] && cfg.spc_map[item.row][item.bin] !== undefined) ? cfg.spc_map[item.row][item.bin] : null;
      const adV = (cfg.spc_adapt && cfg.spc_adapt[item.row]) ? (cfg.spc_adapt[item.row][item.bin] || 0) : 0;
      const cellVal = baseV !== null ? `${baseV}%${adV ? (adV > 0 ? ` (+${adV})` : ` (${adV})`) : ''}` : '--';
      const gm = GRADE_META[item.grade || 0] || GRADE_META[0];
      const gTag = item.grade ? ` <span class="badge ${gm.cls}">${gm.txt}</span>` : '';
      const modeCodes = ['M', 'C', 'S', 'A'];
      const mTag = (item.mode !== undefined && item.mode !== null) ? ` <span class="badge">${modeCodes[item.mode] || '?'}</span>` : '';
      const toTag = item.toFlag ? ' <span class="badge warn">TO</span>' : '';
      const xferTxt = item.xfer ? `${item.xfer} / ${item.ms} ms` : `${item.ms} ms`;
      const isViewing = activeSnapshot && item.trace && activeSnapshot === item.trace;
      return `<tr class="${isViewing ? 'active-trace' : ''}">
        <td><strong>#${item.id}</strong></td>
        <td><strong>${rn}</strong> @ ${bp}%${mTag}${gTag}${toTag}</td>
        <td>${xferTxt}</td>
        <td>+${Math.round(item.flare)} RPM</td>
        <td>${Number(item.atf).toFixed(0)}&deg;C</td>
        <td><strong>${cellVal}</strong></td>
        <td class="log-acts">
          <button class="btn sm" data-view-log="${idx}">200Hz</button>
          <button class="btn sm" data-csv-log="${idx}" title="Export 200 Hz CSV">&#8681; CSV</button>
          <button class="btn sm soft-btn" data-nudge-log="${idx}" data-d="-2">&minus;2%</button>
          <button class="btn sm firm-btn" data-nudge-log="${idx}" data-d="2">+2%</button>
        </td>
      </tr>`;
    }).join('');

    tbody.querySelectorAll('[data-view-log]').forEach((b) => {
      b.addEventListener('click', () => {
        const item = shiftHistory[Number(b.dataset.viewLog)];
        if (item && item.trace) {
          activeSnapshot = item.trace;
          updateScopeBadges();
          drawScope(performance.now());
          window.scrollTo({ top: 0, behavior: 'smooth' });
        }
      });
    });
    tbody.querySelectorAll('[data-csv-log]').forEach((b) => {
      b.addEventListener('click', () => exportSingleTraceCsv(shiftHistory[Number(b.dataset.csvLog)]));
    });
    tbody.querySelectorAll('[data-nudge-log]').forEach((b) => {
      b.addEventListener('click', () => {
        const item = shiftHistory[Number(b.dataset.nudgeLog)];
        if (item) sendJson({ cmd: 'nudge_cell', row: item.row, bin: item.bin, delta: Number(b.dataset.d) });
      });
    });
  }

  function ingestTraceData(d, autoFocus) {
    if (!d || !d.n || !Array.isArray(d.t)) return;
    // Deduplicate against same boot session seq if already pulled
    if (d.seq && shiftHistory.some((x) => x.bootSession && x.seq === d.seq)) return;

    const hasN2 = Array.isArray(d.n2);
    const hasN3 = Array.isArray(d.n3);
    const pts = [];
    for (let i = 0; i < d.n; i++) {
      pts.push({
        dt: d.t[i], eng: d.eng[i], turb: d.turb[i],
        n2: hasN2 ? d.n2[i] : undefined,
        n3: hasN3 ? d.n3[i] : undefined,
        out: d.out[i], tps: d.tps[i], spc: d.spc[i], mpc: d.mpc[i], tcc: 0, st: d.st[i]
      });
    }
    const snap = {
      seq: d.seq, row: d.row, bin: d.bin, ms: d.ms, xfer: d.xfer || 0, grade: d.grade || 0,
      mode: d.mode ?? null, sClass: d.sClass || 0, jerk: d.jerk || 0,
      flare: d.flare, atf: d.atf, toFlag: d.toFlag, n: d.n, pts
    };
    shiftHistory.unshift({
      id: ++shiftCounter, seq: d.seq, bootSession: true, row: d.row, bin: d.bin,
      ms: d.ms, xfer: d.xfer || 0, grade: d.grade || 0, mode: d.mode ?? null,
      sClass: d.sClass || 0, jerk: d.jerk || 0, flare: d.flare, atf: d.atf, toFlag: d.toFlag, trace: snap
    });
    if (shiftHistory.length > MAX_SHIFT_LOG) shiftHistory.length = MAX_SHIFT_LOG;
    saveVaultToStorage();

    if (autoFocus && scopeTrigOn) {
      activeSnapshot = snap;
    }
    updateScopeBadges();
  }

  async function syncTraceRing(targetSeq) {
    if (syncingTraces) return;
    syncingTraces = true;
    try {
      const idxRes = await fetch(`/api/traces?after=${lastTraceSeq}`, { cache: 'no-store' });
      if (idxRes.ok) {
        const idx = await idxRes.json();
        if (idx && Array.isArray(idx.seqs) && idx.seqs.length) {
          for (let i = 0; i < idx.seqs.length; i++) {
            const sq = idx.seqs[i];
            const r = await fetch(`/api/trace?seq=${sq}`, { cache: 'no-store' });
            if (r.ok) ingestTraceData(await r.json(), i === idx.seqs.length - 1);
            if (sq > lastTraceSeq) lastTraceSeq = sq;
          }
          return;
        }
      }
      // Fallback single-trace endpoint
      const res = await fetch('/api/trace', { cache: 'no-store' });
      if (res.ok) {
        ingestTraceData(await res.json(), true);
        if (targetSeq > lastTraceSeq) lastTraceSeq = targetSeq;
      }
    } catch (_) {
    } finally {
      syncingTraces = false;
    }
  }

  function animLoop(nowMs) {
    dispEng  += (targetEng  - dispEng)  * 0.24;
    dispTurb += (targetTurb - dispTurb) * 0.24;
    const maxRpm = Math.max(6500, (cfg.redline_rpm || 6200) + 500);
    buildChronoDial(maxRpm);

    const engFrac = Math.max(0, Math.min(1, dispEng / maxRpm));
    const turbFrac = Math.max(0, Math.min(1, dispTurb / maxRpm));
    arcEng.style.strokeDashoffset  = ENG_LEN  * (1 - engFrac);
    arcTurb.style.strokeDashoffset = TURB_LEN * (1 - turbFrac);
    if (tachNeedle) {
      const deg = -210 + engFrac * 240;
      tachNeedle.setAttribute('transform', `rotate(${deg.toFixed(1)} 140 136)`);
    }

    // 12-LED Progressive Motorsport Shift-Light Strip
    if (slLeds.length) {
      const rl = Math.max(3000, cfg.redline_rpm || 6200);
      const startRpm = rl * 0.48;
      const lit = dispEng <= startRpm ? 0 : Math.min(12, Math.ceil(((dispEng - startRpm) / (rl - startRpm)) * 12));
      for (let i = 0; i < slLeds.length; i++) {
        slLeds[i].className = i < lit ? (i < 5 ? 'g' : (i < 9 ? 'a' : 'r')) : '';
      }
      slWrap.classList.toggle('flash', dispEng >= rl * 0.98);
    }

    if ($('tab-live').classList.contains('active')) {
      drawScope(nowMs);
    }
    requestAnimationFrame(animLoop);
  }

  let settingsLoaded = false;
  let settingsFallbackTimer = null;

  function applySettings(s) {
    settingsLoaded = true;
    if (settingsFallbackTimer) { clearTimeout(settingsFallbackTimer); settingsFallbackTimer = null; }
    cfg = Object.assign({}, cfg, s);
    if (s.fw || s.fwBuild) setFwLabel(s.fw, s.fwBuild);
    lastDialScaleMax = 0;
    NUM_FIELDS.forEach((k) => {
      const el = $('f_' + k);
      if (el && s[k] !== undefined) el.value = s[k];
    });
    CHK_FIELDS.forEach((k) => {
      const el = $('f_' + k);
      if (el && s[k] !== undefined) el.checked = !!s[k];
    });
    $('trimLbl').textContent = `${cfg.firmness_trim > 0 ? '+' : ''}${cfg.firmness_trim}%`;
    if ($('autoSportLbl')) $('autoSportLbl').textContent = `${cfg.auto_sport_pct ?? 25}%`;
    syncAutoModeWidgets(cfg.drive_mode ?? 0, cfg.auto_learn_en ?? 0, cfg.auto_learned_cnt ?? 0);
    if ($('btnCockpitAdapt')) $('btnCockpitAdapt').classList.toggle('on', !!cfg.adapt_enable);
    if ($('adaptCntLbl')) $('adaptCntLbl').textContent = `(${cfg.adapt_count || 0})`;
    renderMaps();
    renderAutoTables();
    renderTccSlipTable();
    renderShiftLog();
    drawCurve();
    drawSurface3D();
    drawAutoSchedule();
    if (s.msg && s.msg !== 'loaded') showToast(s.msg, !!s.ok);
  }

  function applyTelem(t) {
    const prevBin = lastTelem.tpsBin, prevGear = lastTelem.gear, prevRow = lastTelem.shiftRow, prevLast = lastTelem.lastRow;
    lastTelem = t;

    const atfC = Number(t.atfC);
    const atfEl = $('atfPill');
    atfEl.textContent = `ATF ${atfC.toFixed(1)}°C`;
    atfEl.classList.toggle('warm', atfC >= 65 && atfC <= 105);
    atfEl.classList.toggle('danger-pill', atfC > 115);

    const tcuC = Number(t.tcuC ?? 0);
    const tcuEl = $('tcuPill');
    if (tcuEl) {
      tcuEl.textContent = `TCU ${tcuC.toFixed(1)}°C`;
      tcuEl.classList.toggle('danger-pill', tcuC >= 105);
    }
    $('tpsPill').textContent = `TPS ${Math.round(t.tps)}%`;
    $('loopPill').textContent = `Loop ${t.loopUs}us`;
    $('benchPill').hidden = !t.bench;

    // Update Cockpit Smart Auto & Never-Strand Sensor Tier strip
    if (t.mode !== undefined) {
      syncAutoModeWidgets(t.mode, t.learnEn, t.learnedCnt);
      const af = Number(t.aFlags || 0);
      const vb = $('vssTierBadge');
      if (vb) {
        const n3f  = !!(af & 32);
        const virt = !!(af & 1);
        vb.textContent = n3f ? 'N3 FAULT (N2 SAFE)' : (virt ? 'SPEED: VIRT N2/N3' : 'SPEED: HW VSS');
        vb.className = n3f ? 'badge err' : (virt ? 'badge warn' : 'badge ok');
      }
      const lb = $('loadTierBadge');
      if (lb) {
        const acc = !!(af & 2);
        lb.textContent = acc ? `LOAD: ACCEL ${Math.round(t.effTps || 0)}%` : 'LOAD: LIVE TPS';
        lb.className = acc ? 'badge warn' : 'badge ok';
      }
      const spb = $('sportBadge');
      if (spb) {
        const fNames = ['CRUISE', 'GRADE', 'SPIRITED', 'DECEL'];
        const fTxt = fNames[Number(t.fState || 0)] || 'CRUISE';
        spb.textContent = `${fTxt} · ${t.sport ?? 25}%`;
        spb.className = (t.fState === 1 || t.sport >= 55) ? 'badge warn' : 'badge muted';
      }
      const asb = $('autoStateBadge');
      if (asb) {
        if (af & 4) {
          const sRem = t.ovRem ? ` ${Math.ceil(t.ovRem / 1000)}s` : '';
          asb.textContent = `PADDLE HOLD${sRem}`;
          asb.hidden = false;
        } else if (af & 8) {
          asb.textContent = 'CORNER HOLD';
          asb.hidden = false;
        } else if (af & 16) {
          asb.textContent = 'LEARN 1.5s...';
          asb.hidden = false;
        } else {
          asb.hidden = true;
        }
      }
    }

    targetEng = t.eng;
    targetTurb = t.turb;

    let gText = 'P/N';
    let activeGate = 'PN';
    let targetGate = '';
    if (t.range === 2) {
      gText = 'R';
      activeGate = 'R';
    } else if (t.range === 1) {
      activeGate = t.gear ? String(t.gear) : '';
      if (t.stage !== 0 && t.targetGear && t.targetGear !== t.gear) {
        gText = `${t.gear}→${t.targetGear}`;
        targetGate = String(t.targetGear);
      } else {
        gText = t.gear ? String(t.gear) : 'D';
      }
    }
    $('gearVal').textContent = gText;
    $('svgEngTxt').textContent = `${t.eng} RPM`;
    $('svgTurbTxt').textContent = `TURB ${t.turb} · OUT ${t.out}`;

    const gs = $('gateStrip');
    if (gs) {
      gs.querySelectorAll('span').forEach((sp) => {
        const g = sp.dataset.g;
        sp.classList.toggle('on', g === activeGate);
        sp.classList.toggle('targ', g === targetGate && g !== activeGate);
      });
    }

    for (let i = 1; i <= 4; i++) $('st' + i).classList.toggle('on', t.stage === i);
    $('progBar').style.width = `${t.prog || 0}%`;
    const pCode = PROFILE_META[Math.max(0, Math.min(3, Number(t.mode ?? cfg.drive_mode ?? 0)))].code;
    $('rangeBadge').textContent = `${pCode} · ${RANGES[t.range] || '?'}`;
    $('confBadge').textContent = t.confirmed ? 'CONFIRMED' : 'ESTIMATED';
    $('confBadge').className = t.confirmed ? 'badge ok' : 'badge muted';
    $('ratioBadge').textContent = `RATIO ${Number(t.ratio).toFixed(3)}`;

    $('vMpc').textContent = `${t.mpc}%`; $('bMpc').style.width = `${t.mpc}%`;
    $('vSpc').textContent = `${t.spc}%`; $('bSpc').style.width = `${t.spc}%`;
    const ts = Number(t.tccState || 0);
    let tccTxt = `${t.tcc}%`;
    if (ts === 2) tccTxt = `${t.tcc}% · Slip ${t.convSlip}/${t.tccTargSlip} RPM`;
    else if (ts === 1) tccTxt = `${t.tcc}% · Map`;
    else if (ts === 3) tccTxt = `GLAZE COOL`;
    $('vTcc').textContent = tccTxt; $('bTcc').style.width = `${t.tcc}%`;

    if ($('vTccMode')) $('vTccMode').textContent = TCC_STATE_NAMES[ts] || 'UNLOCKED';
    if ($('vTccSlipPair')) $('vTccSlipPair').textContent = `${ts === 2 ? t.convSlip : '--'} / ${t.tccTargSlip ?? 28} RPM`;
    if ($('vTccPi')) $('vTccPi').textContent = `${(t.tccPi || 0) > 0 ? '+' : ''}${t.tccPi || 0}%`;
    if ($('vTccLearnCnt')) $('vTccLearnCnt').textContent = `${t.tccAdaptCnt ?? cfg.tcc_adapt_count ?? 0} nudges`;
    $('sY3').classList.toggle('on', t.sol === 1);
    $('sY5').classList.toggle('on', t.sol === 2);
    $('sY4').classList.toggle('on', t.sol === 3);

    $('vN2').textContent = `${t.n2} RPM`;
    $('vN3').textContent = `${t.n3} RPM`;
    $('vTps').textContent = `${Number(t.tps).toFixed(1)}% (${Number(t.tpsV).toFixed(2)}V)${t.tpsOk ? '' : ' !'}`;
    $('vAtf').textContent = `${atfC.toFixed(1)}°C (${Number(t.atfV).toFixed(2)}V)`;
    $('vAtfCkt').textContent = t.atfPn ? 'OPEN (P/N)' : (t.atfOk ? 'ENGAGED' : 'SHORT');
    $('vPad').textContent = `UP:${t.pUp} DN:${t.pDn}`;
    $('liveTpsV1').textContent = `${Number(t.tpsV).toFixed(2)}V`;
    $('liveTpsV2').textContent = `${Number(t.tpsV).toFixed(2)}V`;

    $('vExpTurb').textContent = `${t.expTurb} RPM`;
    $('vSlip').textContent = `${t.slipRpm > 0 ? '+' : ''}${t.slipRpm} RPM`;
    $('vRErr').textContent = `${t.ratioErr > 0 ? '+' : ''}${Number(t.ratioErr).toFixed(3)}`;
    $('vOverrev').textContent = t.overrevBlk;
    $('vRedlineUp').textContent = t.redlineUp;
    $('vActiveBin').textContent = `${TPS_AXIS[t.tpsBin] ?? 0}% TPS`;
    const sb = $('slipBadge');
    sb.textContent = t.slipWarn ? 'SLIP WARN' : 'OK';
    sb.className = t.slipWarn ? 'badge warn' : 'badge ok';

    if (t.adaptEn !== undefined) {
      if ($('btnCockpitAdapt')) $('btnCockpitAdapt').classList.toggle('on', !!t.adaptEn);
      if ($('adaptCntLbl')) $('adaptCntLbl').textContent = `(${t.adaptCnt || 0})`;
    }

    if (t.lastRow < 8) {
      const rName = SHIFT_LABELS[t.lastRow].name;
      const bPct = TPS_AXIS[t.lastBin] ?? 0;
      $('raterCellBadge').textContent = `${rName} @ ${bPct}% TPS`;
      $('raterCellBadge').className = 'badge ok';

      const gm = GRADE_META[t.grade || 0] || GRADE_META[0];
      const gbEl = $('gradeBadge');
      if (gbEl) {
        gbEl.textContent = gm.txt;
        gbEl.className = `badge ${gm.cls}`;
      }

      $('vLastMs').textContent = t.xferMs ? `${t.xferMs} / ${t.lastMs}ms` : `${t.lastMs} ms`;
      $('vLastFlare').textContent = `+${t.lastFlare} RPM`;
      const baseSpc = cfg.spc_map[t.lastRow][t.lastBin];
      const adSpc = (cfg.spc_adapt && cfg.spc_adapt[t.lastRow]) ? (cfg.spc_adapt[t.lastRow][t.lastBin] || 0) : 0;
      $('vLastCellSpc').textContent = adSpc ? `${baseSpc}% (${adSpc > 0 ? '+' : ''}${adSpc})` : `${baseSpc}%`;

      if (t.lastTo) {
        $('vLastTo').textContent = 'TIMEOUT';
      } else if (t.adaptSpcD || t.adaptFillD) {
        const sd = t.adaptSpcD ? `${t.adaptSpcD > 0 ? '+' : ''}${t.adaptSpcD}%` : '';
        const fd = t.adaptFillD ? `${t.adaptFillD > 0 ? '+' : ''}${t.adaptFillD}ms` : '';
        $('vLastTo').textContent = `${[sd, fd].filter(Boolean).join(' ')}${t.adaptApp ? ' ✓' : ' (mon)'}`;
      } else {
        $('vLastTo').textContent = '0% (Ideal)';
      }
    }

    $('gGear').classList.toggle('ok', t.range === 1 && t.gear >= cfg.tcc_min_gear);
    $('gRpm').classList.toggle('ok', t.out >= cfg.tcc_min_out_rpm);
    $('gTps').classList.toggle('ok', t.tps >= cfg.tcc_min_tps && t.tps <= cfg.tcc_max_tps);
    $('gTemp').classList.toggle('ok', atfC >= cfg.tcc_min_temp_c);
    if (t.tccRelock && $('vTccMode')) {
      $('vTccMode').textContent = 'FAST RE-LOCK';
      $('vTccMode').style.color = '#92ebb9';
    }
    if (t.wizMode !== undefined) {
      updateWizStatusBadge(t.wizMode, t.wizDone || 0, t.wizTccBite || 0);
    }

    $('bwTpsV').textContent = `${Number(t.tpsV).toFixed(3)} V`;
    $('bwAtfV').textContent = `${Number(t.atfV).toFixed(3)} V`;
    $('bwPad').textContent = `${t.pUp} / ${t.pDn}`;
    $('bwActive').textContent = t.bench ? 'YES' : 'NO';
    $('bwN2').textContent = `${t.n2} RPM`;
    $('bwN3').textContent = `${t.n3} RPM`;
    $('bwOut').textContent = `${t.out} RPM`;
    $('bwEng').textContent = `${t.eng} RPM`;
    // Estimated road speed (3.07 diff, 225/45R17 ~1.97m circumference => 0.03850 km/h per driveshaft RPM)
    const estKmh = Math.round(Math.max(0, Number(t.effOut || t.out || 0)) * 0.03850);
    if ($('spdPill')) $('spdPill').textContent = `${estKmh} km/h`;
    updateOtaSafety(t);
    updateRaceDeck(t, estKmh);

    if (!scopePaused) {
      scopeBuf.push({
        ts: performance.now(), eng: t.eng, turb: t.turb, n2: t.n2, n3: t.n3, out: t.out,
        tps: t.tps, spc: t.spc, mpc: t.mpc, tcc: t.tcc, st: t.stage
      });
    }
    csvLog.push([
      t.up, t.range, t.gear, t.stage, t.eng, t.turb, t.n2, t.n3, t.out,
      Number(t.ratio).toFixed(3), Number(t.tps).toFixed(1), atfC.toFixed(1),
      t.mpc, t.spc, t.tcc, t.slipRpm
    ]);
    if (csvLog.length > CSV_MAX_ROWS) csvLog.shift();

    // Sync any new or missed shifts from the ESP32 8-shift ring buffer
    if (t.traceSeq && t.traceSeq > lastTraceSeq) {
      syncTraceRing(t.traceSeq);
    } else if (t.traceSeq === 0 && lastTraceSeq > 0) {
      // Cold ESP32 power cycle detected; reset session seq tracker while keeping device vault!
      lastTraceSeq = 0;
      shiftHistory.forEach((x) => { x.bootSession = false; });
    }

    if (prevBin !== t.tpsBin || prevGear !== t.gear || prevRow !== t.shiftRow || prevLast !== t.lastRow) {
      renderMaps();
    }
    if ($('tab-maps').classList.contains('active')) {
      drawCurve();
      drawSurface3D();
    }
    if ($('tab-auto').classList.contains('active')) {
      drawAutoSchedule();
    }
  }

  function buildFullSavePayload() {
    const payload = {
      cmd: 'save_settings',
      drive_mode: cfg.drive_mode ?? 0,
      mpc_map: cfg.mpc_map,
      spc_map: cfg.spc_map,
      fill_ms: cfg.fill_ms,
      auto_up_rpm: cfg.auto_up_rpm,
      auto_dn_rpm: cfg.auto_dn_rpm,
      tcc_slip_target: cfg.tcc_slip_target,
      tcc_map: cfg.tcc_map
    };
    NUM_FIELDS.forEach((k) => {
      const el = $('f_' + k);
      if (el) payload[k] = Number(el.value);
    });
    CHK_FIELDS.forEach((k) => {
      const el = $('f_' + k);
      if (el) payload[k] = el.checked ? 1 : 0;
    });
    return payload;
  }

  $('btnSave').addEventListener('click', () => sendJson(buildFullSavePayload()));
  $('btnSaveMaps').addEventListener('click', () => sendJson(buildFullSavePayload()));
  $('btnSaveAuto').addEventListener('click', () => sendJson(buildFullSavePayload()));
  if ($('btnMultiSel')) {
    $('btnMultiSel').addEventListener('click', () => {
      multiTapMode = !multiTapMode;
      $('btnMultiSel').classList.toggle('multi-on', multiTapMode);
      showToast(multiTapMode ? 'Multi-Tap ON — tap multiple cells to select together' : 'Single-Tap select mode');
    });
  }
  if ($('btnCockpitAdapt')) {
    $('btnCockpitAdapt').addEventListener('click', () => {
      const next = cfg.adapt_enable ? 0 : 1;
      cfg.adapt_enable = next;
      $('btnCockpitAdapt').classList.toggle('on', !!next);
      if ($('f_adapt_enable')) $('f_adapt_enable').checked = !!next;
      sendJson({ cmd: 'set_auto_quick', adapt_enable: next });
    });
  }
  if ($('f_adapt_enable')) {
    $('f_adapt_enable').addEventListener('change', (e) => {
      const next = e.target.checked ? 1 : 0;
      cfg.adapt_enable = next;
      if ($('btnCockpitAdapt')) $('btnCockpitAdapt').classList.toggle('on', !!next);
      sendJson({ cmd: 'set_auto_quick', adapt_enable: next });
    });
  }
  if ($('btnBakeAdapt')) {
    $('btnBakeAdapt').addEventListener('click', () => {
      if (confirm('Merge all learned Adaptive Trims permanently into your Base 8x8 SPC & Fill maps?')) {
        sendJson({ cmd: 'bake_adaptives' });
      }
    });
  }
  if ($('btnResetAdapt')) {
    $('btnResetAdapt').addEventListener('click', () => {
      if (confirm('Clear all learned Adaptive Trims back to 0% (Base maps stay untouched)?')) {
        sendJson({ cmd: 'reset_adaptives' });
      }
    });
  }
  if ($('btnBakeTccAdapt')) {
    $('btnBakeTccAdapt').addEventListener('click', () => {
      if (confirm('Merge learned Engine-Torque TCC trims permanently into Base 4x8 TCC Map?')) {
        sendJson({ cmd: 'bake_tcc_adapt' });
      }
    });
  }
  if ($('btnResetTccAdapt')) {
    $('btnResetTccAdapt').addEventListener('click', () => {
      if (confirm('Clear learned TCC Engine-Torque trims back to 0%?')) {
        sendJson({ cmd: 'reset_tcc_adapt' });
      }
    });
  }
  $('btnResetAutoCurves').addEventListener('click', () => {
    if (confirm('Reset Smart Auto shift curves back to baseline (keeps 8x8 SPC & 5x8 MPC untouched)?')) {
      sendJson({ cmd: 'reset_auto_curves' });
    }
  });
  document.querySelectorAll('[data-set-mode]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const m = Number(btn.dataset.setMode);
      cfg.drive_mode = m;
      syncAutoModeWidgets(m, cfg.auto_learn_en, cfg.auto_learned_cnt);
      drawAutoSchedule();
      drawCurve();
      drawSurface3D();
      sendJson({ cmd: 'set_auto_quick', drive_mode: m });
    });
  });
  $('btnCockpitTeach').addEventListener('click', () => {
    const next = cfg.auto_learn_en ? 0 : 1;
    cfg.auto_learn_en = next;
    syncAutoModeWidgets(cfg.drive_mode, next, cfg.auto_learned_cnt);
    sendJson({ cmd: 'set_auto_quick', auto_learn_en: next });
  });
  $('f_auto_learn_en').addEventListener('change', (e) => {
    const next = e.target.checked ? 1 : 0;
    cfg.auto_learn_en = next;
    syncAutoModeWidgets(cfg.drive_mode, next, cfg.auto_learned_cnt);
    sendJson({ cmd: 'set_auto_quick', auto_learn_en: next });
  });
  $('f_auto_sport_pct').addEventListener('input', (e) => {
    cfg.auto_sport_pct = Number(e.target.value);
    $('autoSportLbl').textContent = `${cfg.auto_sport_pct}%`;
    drawAutoSchedule();
  });
  $('f_auto_sport_pct').addEventListener('change', (e) => {
    sendJson({ cmd: 'set_auto_quick', auto_sport_pct: Number(e.target.value) });
  });
  $('btnReset').addEventListener('click', () => {
    const v = Number($('f_trans_variant').value) === 1 ? 1 : 0;
    const vName = v === 1 ? 'W5A580 Big NAG' : 'W5A330 Small NAG';
    if (confirm(`Reset ALL settings and maps to ${vName} factory defaults?`)) {
      sendJson({ cmd: 'reset_settings', variant: v });
    }
  });
  if ($('btnLoadVariant')) {
    $('btnLoadVariant').addEventListener('click', () => {
      const v = Number($('f_trans_variant').value) === 1 ? 1 : 0;
      const vName = v === 1 ? 'W5A580 Big NAG' : 'W5A330 Small NAG';
      if (confirm(`Load ${vName} baseline maps (SPC, MPC, Fill, Auto curves, TCC) and zero old adaptives?\n\nYour TPS voltages, PPR, and redline settings will be preserved.`)) {
        sendJson({ cmd: 'load_variant_preset', variant: v });
      }
    });
  }
  $('btnCalClosed').addEventListener('click', () => sendJson({ cmd: 'cal_tps', point: 'closed' }));
  $('btnCalWot').addEventListener('click', () => sendJson({ cmd: 'cal_tps', point: 'wot' }));
  $('btnNudgeSoft').addEventListener('click', () => sendJson({ cmd: 'nudge_last', delta: -2 }));
  $('btnNudgeFirm').addEventListener('click', () => sendJson({ cmd: 'nudge_last', delta: 2 }));
  $('btnShiftUp').addEventListener('click', () => sendJson({ cmd: 'shift', dir: 'up' }));
  $('btnShiftDown').addEventListener('click', () => sendJson({ cmd: 'shift', dir: 'down' }));

  document.querySelectorAll('#scopeLegend .leg-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      const k = btn.dataset.trace;
      traceVis[k] = !traceVis[k];
      btn.classList.toggle('on', traceVis[k]);
    });
  });

  $('btnScopePause').addEventListener('click', () => {
    if (activeSnapshot) {
      activeSnapshot = null;
      scopePaused = false;
      $('scrubHud').textContent = 'Hover or drag across paused / 200Hz waveform to inspect exact 5 ms telemetry';
    } else {
      scopePaused = !scopePaused;
      if (scopePaused) scopePauseTs = performance.now();
    }
    updateScopeBadges();
  });

  $('btnScopeTrig').addEventListener('click', () => {
    scopeTrigOn = !scopeTrigOn;
    $('btnScopeTrig').classList.toggle('on', scopeTrigOn);
    showToast(scopeTrigOn ? '200 Hz Shift Auto-Trigger ON' : '200 Hz Auto-Trigger OFF (Vault still saves)');
  });

  if ($('btnDownloadAllLogs')) {
    $('btnDownloadAllLogs').addEventListener('click', () => {
      if (!shiftHistory.length) { showToast('No saved 200 Hz shifts in vault yet', false); return; }
      const hdr = 'seq,shift,mode,shift_class,grade,tps_bin,atf_c,dur_ms,xfer_ms,flare_rpm,lock_jerk,timed_out,dt_ms,stage,eng_rpm,turb_rpm,n2_rpm,n3_rpm,out_rpm,tps_pct,spc_pct,mpc_pct\n';
      const lines = [];
      const modeNames = ['M', 'C', 'S', 'A'];
      const classNames = ['NONE', 'PWR_ON_UP', 'PWR_OFF_UP', 'PWR_OFF_DN', 'PWR_ON_DN'];
      // Export chronologically (oldest -> newest) for clean full-drive analysis
      const ordered = shiftHistory.slice().reverse();
      ordered.forEach((item) => {
        if (!item || !item.trace || !Array.isArray(item.trace.pts)) return;
        const lbl = (SHIFT_LABELS[item.row] ? SHIFT_LABELS[item.row].name : 'shift').replace('→', '-');
        const tBin = TPS_AXIS[item.bin] ?? 0;
        const mName = (item.mode !== undefined && item.mode !== null) ? (modeNames[item.mode] || '') : '';
        const cName = classNames[item.sClass || 0] || '';
        const gName = (GRADE_META[item.grade || 0] || GRADE_META[0]).txt || '';
        item.trace.pts.forEach((p) => {
          lines.push([
            item.seq || item.id || 0, lbl, mName, cName, gName, tBin, Number(item.atf || 0).toFixed(1),
            item.ms || 0, item.xfer || 0, Math.round(item.flare || 0), Number(item.jerk || 0).toFixed(1), item.toFlag ? 1 : 0,
            p.dt, STAGE_NAMES[p.st] || p.st, p.eng, p.turb, p.n2 ?? '', p.n3 ?? '', p.out, p.tps, p.spc, p.mpc
          ].join(','));
        });
      });
      const blob = new Blob([hdr + lines.join('\n')], { type: 'text/csv' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = `7226-drive-vault-${ordered.length}shifts-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv`;
      a.click();
      showToast(`Downloaded all ${ordered.length} shifts (${lines.length} 200Hz rows)`);
    });
  }

  $('btnClearLog').addEventListener('click', () => {
    if (!shiftHistory.length || !confirm('Clear all saved 200 Hz shift traces from this device?')) return;
    shiftHistory.length = 0;
    activeSnapshot = null;
    saveVaultToStorage();
    updateScopeBadges();
  });

  $('btnExportCsv').addEventListener('click', () => {
    if (!csvLog.length) { showToast('No telemetry samples yet', false); return; }
    const header = 'uptime_ms,range,gear,stage,eng_rpm,turb_rpm,n2_rpm,n3_rpm,out_rpm,ratio,tps_pct,atf_c,mpc_pct,spc_pct,tcc_pct,slip_rpm\n';
    const body = csvLog.map((r) => r.join(',')).join('\n');
    const blob = new Blob([header + body], { type: 'text/csv' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `7226-log-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv`;
    a.click();
    showToast(`Exported ${csvLog.length} samples to CSV`);
  });

  $('btnExportTune').addEventListener('click', () => {
    const dump = buildFullSavePayload();
    delete dump.cmd;
    const blob = new Blob([JSON.stringify(dump, null, 2)], { type: 'application/json' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `7226-tune-${new Date().toISOString().slice(0, 10)}.json`;
    a.click();
    showToast('Tune exported to JSON');
  });

  $('btnImportTune').addEventListener('click', () => $('importFile').click());
  $('importFile').addEventListener('change', (e) => {
    const file = e.target.files && e.target.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      try {
        const obj = JSON.parse(reader.result);
        applySettings(Object.assign({}, obj, { msg: 'Tune loaded — click Save to persist to NVS', ok: true }));
      } catch (_) {
        showToast('Invalid JSON tune file', false);
      }
    };
    reader.readAsText(file);
    e.target.value = '';
  });

  let benchSolTimer = null;
  function sendBench() {
    const mpc = Number($('benchMpc').value);
    const spc = Number($('benchSpc').value);
    const tcc = Number($('benchTcc').value);
    $('bMpcLbl').textContent = `${mpc}% (Pin PWM ${100 - mpc}%)`;
    $('bSpcLbl').textContent = `${spc}% (Pin PWM ${100 - spc}%)`;
    $('bTccLbl').textContent = `${tcc}% (Pin PWM ${tcc}%)`;
    if (!$('benchActive').checked && benchSol !== 0) {
      clearTimeout(benchSolTimer);
      benchSolTimer = null;
      benchSol = 0;
      document.querySelectorAll('.sol-btn').forEach((b) => b.classList.remove('active'));
    }
    sendJson({ cmd: 'bench', active: $('benchActive').checked, mpc, spc, tcc, sol: benchSol });
  }
  function releaseBenchSol() {
    clearTimeout(benchSolTimer);
    benchSolTimer = null;
    if (benchSol === 0) return;
    benchSol = 0;
    document.querySelectorAll('.sol-btn').forEach((b) => b.classList.remove('active'));
    sendBench();
  }
  ['benchActive', 'benchMpc', 'benchSpc', 'benchTcc'].forEach((id) => {
    $(id).addEventListener('input', sendBench);
    $(id).addEventListener('change', sendBench);
  });
  document.querySelectorAll('.sol-btn').forEach((btn) => {
    const startHold = (e) => {
      e.preventDefault();
      if (!$('benchActive').checked) {
        showToast('Enable Bench Mode first', true);
        return;
      }
      clearTimeout(benchSolTimer);
      document.querySelectorAll('.sol-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      benchSol = Number(btn.dataset.sol);
      sendBench();
      benchSolTimer = setTimeout(() => {
        releaseBenchSol();
        showToast('Coil auto-cutoff (3 s max)', false);
      }, 3000);
    };
    btn.addEventListener('pointerdown', startHold);
    btn.addEventListener('pointerup', releaseBenchSol);
    btn.addEventListener('pointercancel', releaseBenchSol);
    btn.addEventListener('pointerleave', releaseBenchSol);
    btn.addEventListener('contextmenu', (e) => e.preventDefault());
  });
  window.addEventListener('blur', releaseBenchSol);
  document.addEventListener('visibilitychange', () => { if (document.hidden) releaseBenchSol(); });

  function connect() {
    const proto = location.protocol === 'https:' ? 'wss' : 'ws';
    ws = new WebSocket(`${proto}://${location.host}/ws`);
    ws.onopen = () => {
      $('wsDot').classList.add('ok');
      $('wsText').textContent = 'Connected · AP 192.168.4.1';
      if (settingsFallbackTimer) clearTimeout(settingsFallbackTimer);
      settingsFallbackTimer = setTimeout(async () => {
        if (settingsLoaded) return;
        try {
          const r = await fetch('/api/settings', { cache: 'no-store' });
          if (r.ok) applySettings(await r.json());
        } catch (_) {}
      }, 900);
    };
    ws.onclose = () => {
      $('wsDot').classList.remove('ok');
      $('wsText').textContent = 'Reconnecting...';
      setTimeout(connect, 1200);
    };
    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg.type === 'telem') applyTelem(msg);
        else if (msg.type === 'settings') applySettings(msg);
      } catch (_) {}
    };
  }

  // =========================================================================
  // Guided Kiss-Point & Fill-Time Learn Wizard UI
  // =========================================================================
  let lastWizPollMs = 0;
  let lastWizSig = '';
  const TCC_WIZ_ST = ['IDLE', 'WAIT STEADY', 'BASE SLIP...', 'SWEEPING...', 'LOCKED ✓'];

  function renderWizGrid(w) {
    const grid = $('wizShiftGrid');
    if (!grid) return;
    const hits = (w && w.hits) || [0,0,0,0,0,0,0,0];
    const spcs = (w && w.biteSpc) || [0,0,0,0,0,0,0,0];
    const bms  = (w && w.biteMs) || [0,0,0,0,0,0,0,0];
    const rfs  = (w && w.recFill) || [0,0,0,0,0,0,0,0];
    let html = SHIFT_LABELS.map((sh, r) => {
      const h = hits[r] || 0;
      const cls = h >= 3 ? 'done' : (h > 0 ? 'part' : '');
      const badge = h >= 3 ? 'LOCKED ✓' : `${h}/3`;
      const savedBite = (cfg.spc_bite_pct && cfg.spc_bite_pct[r]) ? `${cfg.spc_bite_pct[r]}%` : '--';
      const detail = h > 0
        ? `Kiss ${spcs[r]}% · ${bms[r]}ms → Fill ${rfs[r]}ms`
        : `Saved Kiss: ${savedBite} · Fill ${cfg.fill_ms[r]}ms`;
      return `<div class="wiz-chip ${cls}"><div class="w-top"><span>${sh.name}</span><span>${badge}</span></div><div class="w-sub">${detail}</div></div>`;
    }).join('');

    const ts = w ? (w.tccState || 0) : 0;
    const tb = (w && w.tccBite) ? w.tccBite : 0;
    const tCls = tb > 0 ? 'done' : (ts > 0 ? 'part' : '');
    const tSub = tb > 0
      ? `Locked Kiss: ${tb}% (base ${w.tccBaseSlip || 0} RPM)`
      : (ts > 0 ? `${TCC_WIZ_ST[ts] || 'ACTIVE'}` : `Saved Kiss: ${cfg.tcc_bite_pct || 28}%`);
    html += `<div class="wiz-chip ${tCls}"><div class="w-top"><span>TCC Kiss</span><span>${tb > 0 ? 'LOCKED ✓' : (TCC_WIZ_ST[ts] || 'IDLE')}</span></div><div class="w-sub">${tSub}</div></div>`;
    grid.innerHTML = html;
  }

  async function pollWizState() {
    try {
      const r = await fetch('/api/learn_wiz', { cache: 'no-store' });
      if (r.ok) renderWizGrid(await r.json());
    } catch (_) {}
  }

  function updateWizStatusBadge(mode, doneMask, tccBite) {
    const p = $('wizStatusPill');
    if (p) {
      if (mode === 1) { p.textContent = 'LEARNING CLUTCHES...'; p.className = 'badge warn'; }
      else if (mode === 2) { p.textContent = 'SWEEPING TCC KISS...'; p.className = 'badge warn'; }
      else if (doneMask || tccBite) { p.textContent = 'READY TO APPLY'; p.className = 'badge ok'; }
      else { p.textContent = 'IDLE'; p.className = 'badge muted'; }
    }
    const sig = `${mode}:${doneMask}:${tccBite}`;
    const now = performance.now();
    const tuneOpen = $('tab-tune') && $('tab-tune').classList.contains('active');
    if (sig !== lastWizSig || (tuneOpen && mode > 0 && (now - lastWizPollMs) >= 1200)) {
      lastWizSig = sig;
      lastWizPollMs = now;
      pollWizState();
    }
  }

  if ($('btnWizClutch')) $('btnWizClutch').addEventListener('click', () => { sendJson({ cmd: 'wiz_start', mode: 1 }); setTimeout(pollWizState, 250); });
  if ($('btnWizTcc'))    $('btnWizTcc').addEventListener('click', () => { sendJson({ cmd: 'wiz_start', mode: 2 }); setTimeout(pollWizState, 250); });
  if ($('btnWizStop'))   $('btnWizStop').addEventListener('click', () => { sendJson({ cmd: 'wiz_stop' }); setTimeout(pollWizState, 250); });
  if ($('btnWizReset'))  $('btnWizReset').addEventListener('click', () => { sendJson({ cmd: 'wiz_reset' }); setTimeout(pollWizState, 250); });
  if ($('btnWizApply'))  $('btnWizApply').addEventListener('click', () => { sendJson({ cmd: 'wiz_apply' }); setTimeout(pollWizState, 350); });

  // --- Standstill-Interlocked Wi-Fi OTA Firmware Update ---
  let otaSafeNow = false;
  let otaUploading = false;

  function updateOtaSafety(t) {
    const b = $('otaSafetyBadge');
    const btn = $('btnOtaUpload');
    const fi = $('otaFile');
    if (!b || !btn) return;
    otaSafeNow = (t.range === 0 && (t.out || 0) < 20 && (t.n2 || 0) < 50 && (t.n3 || 0) < 50 && (t.eng || 0) < 150);
    b.textContent = otaSafeNow ? 'READY (P/N · ENGINE OFF)' : 'LOCKED (PARK & ENGINE OFF)';
    b.className = otaSafeNow ? 'badge ok' : 'badge err';
    const hasFile = !!(fi && fi.files && fi.files.length > 0);
    btn.disabled = otaUploading || !otaSafeNow || !hasFile;
  }

  function setFwLabel(fw, build) {
    const label = fw ? (build ? `${fw} · ${build}` : fw) : (build || '--');
    if ($('otaBuildInfo')) $('otaBuildInfo').textContent = label;
    if ($('fwPill')) {
      // Compact pill for mobile topbar: "v1.4.0 · Dec 22" (full timestamp on tap/hover)
      const shortDate = build ? build.split(/\s+/).slice(0, 2).join(' ') : '';
      $('fwPill').textContent = fw ? (shortDate ? `${fw} · ${shortDate}` : fw) : 'FW --';
      $('fwPill').title = `Firmware ${label}`;
      $('fwPill').dataset.full = label;
    }
  }

  if ($('fwPill')) {
    $('fwPill').style.cursor = 'pointer';
    $('fwPill').addEventListener('click', () => {
      const full = $('fwPill').dataset.full;
      if (full) showToast(`Running Firmware: ${full}`, true);
    });
  }

  async function fetchOtaInfo() {
    try {
      const r = await fetch('/api/ota_info', { cache: 'no-store' });
      if (!r.ok) return;
      const d = await r.json();
      setFwLabel(d.fw, d.build);
      if ($('otaSlotInfo') && d.maxBytes) $('otaSlotInfo').textContent = `${(d.maxBytes / 1024).toFixed(0)} KB`;
    } catch (_) {}
  }

  if ($('otaFile')) {
    $('otaFile').addEventListener('change', () => {
      const btn = $('btnOtaUpload');
      if (btn) btn.disabled = otaUploading || !otaSafeNow || !$('otaFile').files.length;
    });
  }

  if ($('btnOtaUpload')) {
    $('btnOtaUpload').addEventListener('click', () => {
      const fi = $('otaFile');
      const file = fi && fi.files && fi.files[0];
      if (!file || !otaSafeNow || otaUploading) return;
      if (!file.name.toLowerCase().endsWith('.bin')) {
        showToast('Please select an ESP32 firmware .bin file', false);
        return;
      }
      if (!confirm(`Flash "${file.name}" (${(file.size / 1024).toFixed(1)} KB) to TCU over Wi-Fi?\nKeep ignition ON in P/N until reboot completes.`)) {
        return;
      }
      otaUploading = true;
      $('btnOtaUpload').disabled = true;
      if ($('otaProgWrap')) $('otaProgWrap').style.display = 'block';
      if ($('otaProgBar')) $('otaProgBar').style.width = '0%';
      if ($('otaStatusTxt')) $('otaStatusTxt').textContent = 'Uploading firmware... 0%';

      // Pause WebSocket traffic during 1.2 MB OTA upload so SoftAP radio & flash bus are 100% dedicated
      if (ws) { try { ws.close(); } catch (_) {} }
      const fd = new FormData();
      fd.append('firmware', file, file.name);
      const xhr = new XMLHttpRequest();
      xhr.open('POST', '/api/ota', true);
      xhr.setRequestHeader('X-Ota-Size', String(file.size));
      xhr.upload.onprogress = (ev) => {
        if (ev.lengthComputable) {
          const pct = Math.min(100, Math.round((ev.loaded / ev.total) * 100));
          if ($('otaProgBar')) $('otaProgBar').style.width = `${pct}%`;
          if ($('otaStatusTxt')) $('otaStatusTxt').textContent = pct < 100 ? `Uploading & flashing... ${pct}%` : 'Verifying image & rebooting...';
        }
      };
      xhr.onload = () => {
        otaUploading = false;
        let msg = 'OTA complete! Rebooting TCU...';
        let ok = (xhr.status >= 200 && xhr.status < 300);
        try { const j = JSON.parse(xhr.responseText); if (j.msg) msg = j.msg; if (j.ok !== undefined) ok = !!j.ok; } catch (_) {}
        if ($('otaStatusTxt')) $('otaStatusTxt').textContent = msg;
        showToast(msg, ok);
        if (ok) {
          setTimeout(() => { location.reload(); }, 5000);
        } else {
          $('btnOtaUpload').disabled = !otaSafeNow;
        }
      };
      xhr.onerror = () => {
        otaUploading = false;
        if ($('otaStatusTxt')) $('otaStatusTxt').textContent = 'Upload interrupted — check Wi-Fi connection';
        showToast('OTA upload interrupted', false);
        $('btnOtaUpload').disabled = !otaSafeNow;
      };
      xhr.send(fd);
    });
  }

  // --- Dedicated Race / WOT Paddle Deck & 15-LED F1 Shift-Light ---
  const RACE_LED_COUNT = 15;
  const raceLedEls = [];
  if ($('raceLeds')) {
    for (let i = 0; i < RACE_LED_COUNT; i++) {
      const el = document.createElement('span');
      el.className = 's-led';
      $('raceLeds').appendChild(el);
      raceLedEls.push(el);
    }
  }

  function updateRaceDeck(t, estKmh) {
    if (!$('raceGear')) return;
    if ($('raceKmh')) $('raceKmh').textContent = `${estKmh ?? 0} km/h`;
    const rl = Number(cfg.redline_rpm || 6200);
    const hasEng = (t.eng || 0) >= 300;
    const rpm = Math.round(hasEng ? (t.eng || 0) : (t.turb || 0));

    let gTxt = 'P/N';
    if (t.range === 2) gTxt = 'R';
    else if (t.range === 1) {
      gTxt = (t.stage > 0 && t.targetGear && t.targetGear !== t.gear)
        ? `${t.gear}→${t.targetGear}`
        : `${t.gear || 1}`;
    }
    $('raceGear').textContent = gTxt;
    $('raceRpm').textContent = rpm;
    $('raceRpmSrc').textContent = hasEng ? 'ENG RPM' : 'TURB RPM';

    const tps = Math.max(0, Math.min(100, Number(t.tpsOk ? t.tps : (t.effTps || 0))));
    if ($('raceTpsFill')) $('raceTpsFill').style.width = `${tps.toFixed(0)}%`;
    if ($('raceTpsTxt'))  $('raceTpsTxt').textContent = `${tps.toFixed(0)}%`;
    if ($('raceRlTxt'))   $('raceRlTxt').textContent = `${rl}`;
    if ($('raceStage')) {
      $('raceStage').textContent = STAGE_NAMES[t.stage] || 'IDLE';
      $('raceStage').className = t.stage > 0 ? 'badge warn' : 'badge muted';
    }
    if ($('raceAtf')) $('raceAtf').textContent = t.atfOk ? `ATF ${Number(t.atfC).toFixed(0)}°C` : 'ATF --';

    document.querySelectorAll('.race-mbtn').forEach((b) => {
      b.classList.toggle('active', Number(b.dataset.rmode) === Number(t.mode || 0));
    });

    // Sequential 15-LED Shift Light: lights progressively from 65% -> 96% of redline, strobes >= 94%!
    const startRpm = rl * 0.65;
    const flashRpm = rl * 0.94;
    const frac = (rpm > startRpm && rl > startRpm) ? Math.min(1, (rpm - startRpm) / (flashRpm - startRpm)) : 0;
    const lit = Math.round(frac * RACE_LED_COUNT);
    const strobe = (t.range === 1 && rpm >= flashRpm);

    for (let i = 0; i < raceLedEls.length; i++) {
      let cls = 's-led';
      if (strobe) {
        cls += ' on-w';
      } else if (i < lit) {
        if (i < 6) cls += ' on-g';
        else if (i < 11) cls += ' on-a';
        else cls += ' on-r';
      }
      if (raceLedEls[i].className !== cls) raceLedEls[i].className = cls;
    }
    if ($('raceDeck')) $('raceDeck').classList.toggle('shift-flash', strobe);
  }

  let lastRaceTapMs = 0;
  function fireRaceShift(dir, btn) {
    const now = performance.now();
    if ((now - lastRaceTapMs) < 180) return; // Anti-bounce on bumpy roads
    lastRaceTapMs = now;
    sendJson({ cmd: 'shift', dir: dir > 0 ? 'up' : 'down' });
    if (navigator.vibrate) { try { navigator.vibrate(25); } catch (_) {} }
    if (btn) {
      btn.classList.add('hit');
      setTimeout(() => btn.classList.remove('hit'), 130);
    }
  }

  if ($('raceUp')) {
    $('raceUp').addEventListener('pointerdown', (e) => { e.preventDefault(); fireRaceShift(1, $('raceUp')); });
  }
  if ($('raceDn')) {
    $('raceDn').addEventListener('pointerdown', (e) => { e.preventDefault(); fireRaceShift(-1, $('raceDn')); });
  }
  document.querySelectorAll('.race-mbtn').forEach((b) => {
    b.addEventListener('click', () => sendJson({ cmd: 'set_auto_quick', drive_mode: Number(b.dataset.rmode) }));
  });
  if ($('btnRaceFs') && $('raceDeck')) {
    $('btnRaceFs').addEventListener('click', () => {
      if (!document.fullscreenElement) {
        $('raceDeck').requestFullscreen?.().catch(() => {});
      } else {
        document.exitFullscreen?.().catch(() => {});
      }
    });
  }
  document.addEventListener('keydown', (e) => {
    if (!$('tab-race') || !$('tab-race').classList.contains('active')) return;
    if (e.code === 'ArrowUp' || e.code === 'ArrowRight' || e.code === 'Space') {
      e.preventDefault();
      fireRaceShift(1, $('raceUp'));
    } else if (e.code === 'ArrowDown' || e.code === 'ArrowLeft') {
      e.preventDefault();
      fireRaceShift(-1, $('raceDn'));
    }
  });

  loadVaultFromStorage();
  renderMaps();
  renderAutoTables();
  renderTccSlipTable();
  renderWizGrid(null);
  updateScopeBadges();
  fetchOtaInfo();
  requestAnimationFrame(animLoop);
  connect();
})();
