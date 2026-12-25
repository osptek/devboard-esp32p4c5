// SPDX-FileCopyrightText: 2026 Stephen Cox
// SPDX-License-Identifier: Apache-2.0
// MIPI camera module view (SC2336): V4L2 controls, white balance and live status,
// ISP image processing, presets. All of it is the detected module's own (saved per module).
(function() {
'use strict';

function showStatus(type, msg) { App.status('ctrl-status', msg, type); }

// ── Fetch and render V4L2 controls ──────────────────────────────────────

window.loadControls = function() {
  document.getElementById('loading').style.display = 'block';
  document.getElementById('controls-container').style.display = 'none';

  fetch('/api/controls')
    .then(r => r.json())
    .then(function(controls) {
      document.getElementById('loading').style.display = 'none';
      document.getElementById('controls-container').style.display = 'block';

      const list = document.getElementById('controls-list');
      list.innerHTML = '';

      if (!controls || controls.length === 0) {
        document.getElementById('v4l2-card').style.display = 'none';
        list.innerHTML =
          '<p style="color:var(--subtext);font-size:0.85rem;">' +
          'No V4L2 controls reported by camera driver.</p>';
        return;
      }

      controls.forEach(function(ctrl) {
        const row = document.createElement('div');
        row.className = 'control-row';

        // V4L2_CTRL_TYPE_BOOLEAN = 2
        if (ctrl.type === 2) {
          row.innerHTML =
            '<div class="control-header">' +
              '<label class="control-name" for="ctrl-' + ctrl.id + '">' +
                App.escHtml(ctrl.name) +
              '</label>' +
              '<input type="checkbox" id="ctrl-' + ctrl.id + '"' +
                (ctrl.value ? ' checked' : '') +
                ' onchange="setControl(' + ctrl.id + ', this.checked ? 1 : 0)">' +
            '</div>';
        } else {
          // Range / integer controls
          row.innerHTML =
            '<div class="control-header">' +
              '<span class="control-name">' + App.escHtml(ctrl.name) + '</span>' +
              '<span class="control-value" id="val-' + ctrl.id + '">' +
                ctrl.value +
              '</span>' +
            '</div>' +
            '<input type="range"' +
              ' id="ctrl-' + ctrl.id + '"' +
              ' min="' + ctrl.min + '"' +
              ' max="' + ctrl.max + '"' +
              ' step="' + (ctrl.step || 1) + '"' +
              ' value="' + ctrl.value + '"' +
              ' oninput="document.getElementById(\'val-' + ctrl.id + '\').textContent=this.value"' +
              ' onchange="setControl(' + ctrl.id + ', parseInt(this.value))">' +
            '<div style="display:flex;justify-content:space-between;' +
              'font-size:0.7rem;color:var(--subtext);margin-top:2px;">' +
              '<span>' + ctrl.min + '</span>' +
              '<span>default: ' + ctrl.default + '</span>' +
              '<span>' + ctrl.max + '</span>' +
            '</div>';
        }
        list.appendChild(row);
      });
    })
    .catch(function(e) {
      document.getElementById('loading').style.display = 'none';
      document.getElementById('controls-container').style.display = 'block';
      document.getElementById('controls-list').innerHTML =
        '<p style="color:var(--subtext);">Failed to load controls.</p>';
      console.error('Controls fetch error:', e);
    });
};

// ── Set a single V4L2 control ────────────────────────────────────────────

window.setControl = function(id, value) {
  fetch('/api/control?id=' + id, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ value: value })
  })
  .then(r => r.json())
  .then(function(data) {
    showStatus('ok', 'Control updated: ' + data.value);
  })
  .catch(function(e) {
    showStatus('err', 'Failed to set control: ' + e.message);
  });
};

// ── White balance and live status (/api/sensor) ────────────────────────

let aecBusy = false;

function aecShow(msg, type) {
  const el = document.getElementById('aec-status');
  el.className = 'status ' + type;
  el.textContent = msg;
  setTimeout(function() { el.className = 'status'; }, 4000);
}

function aecLabels() {
  const auto = document.getElementById('aec-auto').checked;
  document.getElementById('aec-interval-row').style.opacity = auto ? '1' : '0.4';
  document.getElementById('aec-interval').disabled = !auto;
  const w = parseInt(document.getElementById('wb-warmth').value);
  document.getElementById('wb-warmth-val').textContent =
    w === 0 ? 'neutral' : (w > 0 ? '+' + w + ' warmer' : w + ' cooler');
  document.getElementById('wb-warmth').disabled = !auto;
  document.getElementById('wb-warmth-row').style.opacity = auto ? '1' : '0.4';
  ['wb-red', 'wb-blue'].forEach(function(id) {
    document.getElementById(id).disabled = auto;
    document.getElementById(id + '-row').style.opacity = auto ? '0.4' : '1';
    document.getElementById(id + '-val').textContent =
      parseFloat(document.getElementById(id).value).toFixed(2);
  });
}

function aecRenderSettings(s) {
  document.getElementById('aec-auto').checked = !!s.auto_enabled;
  document.getElementById('wb-red').value = s.wb_red;
  document.getElementById('wb-blue').value = s.wb_blue;
  document.getElementById('wb-warmth').value = s.awb_warmth;
  const iv = document.getElementById('aec-interval');
  iv.value = String(s.auto_interval_s);
  if (iv.value !== String(s.auto_interval_s)) {   // value set via API, not in the list
    const o = document.createElement('option');
    o.value = String(s.auto_interval_s);
    o.textContent = s.auto_interval_s + ' s';
    iv.appendChild(o);
    iv.value = o.value;
  }
  aecLabels();
}

function aecRenderStatus(st) {
  document.getElementById('st-exposure').textContent = st.exposure_ms.toFixed(1) + ' ms';
  document.getElementById('st-gain').textContent = st.gain.toFixed(1) + 'x';
  document.getElementById('st-fps').textContent = st.fps.toFixed(2);
  document.getElementById('st-clipped').textContent = st.clipped_pct.toFixed(1) + ' %';
  document.getElementById('st-dark').textContent = st.dark_pct.toFixed(0) + ' %';
  const fo = document.getElementById('aec-focus-overlay');
  if (document.activeElement !== fo) fo.checked = !!st.focus_overlay;
  document.getElementById('st-focus').textContent =
    st.focus.toFixed(1) + ' (' + st.focus_best.toFixed(1) + ')';
  document.getElementById('st-wb').textContent = st.wb_red.toFixed(2) + ' / ' + st.wb_blue.toFixed(2);
  const tint = [];
  if (Math.abs(st.tint_v) >= 2) tint.push((st.tint_v > 0 ? 'red ' : 'green ') + Math.abs(st.tint_v).toFixed(0));
  if (Math.abs(st.tint_u) >= 2) tint.push((st.tint_u < 0 ? 'yellow ' : 'blue ') + Math.abs(st.tint_u).toFixed(0));
  document.getElementById('st-tint').textContent = tint.length ? tint.join(', ') : 'neutral';
  document.getElementById('aec-auto-state').textContent = document.getElementById('aec-auto').checked
    ? 'White balance: ' + st.awb_state + '.'
    : 'Off: the gains below are used exactly.';
}

function aecRequest(url, body) {
  return fetch(url, body === undefined ? {} : {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body)
  }).then(function(r) {
    if (!r.ok) return r.text().then(function(t) { throw new Error(t || r.status); });
    return r.json();
  });
}

// Name the module and show only the controls it has
let moduleCaps = null;
function applyModule(d) {
  if (!d.capabilities || (moduleCaps && moduleCaps.name === d.sensor)) return;
  moduleCaps = { name: d.sensor, black_level: !!d.capabilities.black_level };
  App.setSensorName(d.sensor);
  document.querySelectorAll('#page-csi .sensor-black-level').forEach(function(e) { e.hidden = !moduleCaps.black_level; });
  document.getElementById('module-hint').textContent = d.sensor === 'unknown'
    ? 'The camera module was not recognised, so no module-specific tuning is applied.'
    : 'Detected at start-up. Settings and presets saved here apply to the ' + d.sensor + ' only.';
}

function aecLoad(withSettings) {
  return aecRequest('/api/sensor').then(function(d) {
    applyModule(d);
    if (withSettings) aecRenderSettings(d.settings);
    aecRenderStatus(d.status);
  });
}

function aecSend(body, okMsg) {
  aecBusy = true;
  aecRequest(body === null ? '/api/sensor/reset' : '/api/sensor', body === null ? {} : body)
    .then(function(d) {
      applyModule(d);
      aecRenderSettings(d.settings);
      aecRenderStatus(d.status);
      if (okMsg) aecShow(okMsg, 'ok');
    })
    .catch(function(e) { aecShow('Failed: ' + e.message, 'err'); aecLoad(true); })
    .finally(function() { aecBusy = false; });
}

window.aecSend = aecSend;   // used by inline handlers (focus reset)

function aecCurrent() {
  return {
    auto_enabled: document.getElementById('aec-auto').checked,
    auto_interval_s: parseFloat(document.getElementById('aec-interval').value),
    wb_red: parseFloat(document.getElementById('wb-red').value),
    wb_blue: parseFloat(document.getElementById('wb-blue').value),
    awb_warmth: parseInt(document.getElementById('wb-warmth').value)
  };
}

['wb-red', 'wb-blue', 'wb-warmth'].forEach(function(id) {
  const el = document.getElementById(id);
  el.addEventListener('input', aecLabels);
  el.addEventListener('change', function() { aecSend(aecCurrent()); });
});
['aec-auto', 'aec-interval'].forEach(function(id) {
  document.getElementById(id).addEventListener('change', function() { aecSend(aecCurrent()); });
});
document.getElementById('aec-focus-overlay').addEventListener('change', function() {
  aecSend({ focus_overlay: this.checked },
          this.checked ? 'Focus score shown on the video.' : 'Focus overlay removed.');
});
document.getElementById('aec-save').addEventListener('click', function() {
  const body = aecCurrent();
  body.save = true;
  aecSend(body, 'Saved; these settings will be used at startup.');
});
document.getElementById('aec-reset').addEventListener('click', function() {
  aecSend(null, 'Defaults restored.');
});

setInterval(function() {
  if (!aecBusy && App.active('csi')) aecLoad(false).catch(function() {});
}, 1000);

// ── ISP image processing (/api/isp) ────────────────────────────────────

const GX = [16,32,48,64,80,96,112,128,144,160,176,192,208,224,240,255];
// "default" (gamma and CCM) is the detected module's built-in default, from /api/isp
const GAMMA_PRESETS = {
  power72:  GX.map(function(x) { return Math.round(255 * Math.pow(x / 255, 0.72)); }),
  linear:   GX.slice(),
  shadows:  GX.map(function(x) { return Math.round(255 * Math.pow(x / 255, 0.5)); }),
  contrast: GX.map(function(x) { const t = x / 255;
              return Math.round(255 * (t < 0.5 ? 2 * t * t : 1 - 2 * (1 - t) * (1 - t)) * 0.5 + 0.5 * 255 * Math.pow(t, 0.72)); })
};
const CCM_PRESETS = {
  identity: [1,0,0, 0,1,0, 0,0,1]
};
function ispPreset(table, key, which) {
  if (which === 'default' && isp && isp.defaults) return isp.defaults[key].slice();
  return table[which] ? table[which].slice() : null;
}
let isp = null, ispTimer = null;

function ispShow(msg, type) {
  const el = document.getElementById('isp-status');
  el.className = 'status ' + type; el.textContent = msg;
  setTimeout(function() { el.className = 'status'; }, 4000);
}

function ispPost(body, okMsg) {
  return fetch(body === null ? '/api/isp/reset' : '/api/isp', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body === null ? {} : body)
  }).then(function(r) {
    if (!r.ok) return r.text().then(function(t) { throw new Error(t || r.status); });
    return r.json();
  }).then(function(d) { isp = d; ispRender(); if (okMsg) ispShow(okMsg, 'ok'); })
    .catch(function(e) { ispShow('Failed: ' + e.message, 'err'); });
}

// Send the changed keys after a short pause, so dragging stays smooth
function ispQueue(keys) {
  clearTimeout(ispTimer);
  ispTimer = setTimeout(function() {
    const body = {};
    keys.forEach(function(k) { body[k] = isp[k]; });
    ispPost(body);
  }, 250);
}

// ---- tone curve editor ----
const svgNS = 'http://www.w3.org/2000/svg';
let gammaDrag = -1;
function gammaDraw() {
  const svg = document.getElementById('gamma-svg');
  svg.innerHTML = '';
  function el(name, attrs) { const e = document.createElementNS(svgNS, name);
    for (const k in attrs) e.setAttribute(k, attrs[k]); svg.appendChild(e); return e; }
  for (let g = 32; g < 256; g += 32) {
    el('line', { x1: g, y1: 0, x2: g, y2: 256, stroke: 'rgba(255,255,255,0.07)' });
    el('line', { x1: 0, y1: g, x2: 256, y2: g, stroke: 'rgba(255,255,255,0.07)' });
  }
  el('line', { x1: 0, y1: 256, x2: 256, y2: 0, stroke: 'rgba(255,255,255,0.2)', 'stroke-dasharray': '4 4' });
  const pts = [[0, 0]].concat(GX.map(function(x, i) { return [x, isp.gamma[i]]; }));
  el('polyline', { points: pts.map(function(p) { return p[0] + ',' + (256 - p[1]); }).join(' '),
                   fill: 'none', stroke: '#e94560', 'stroke-width': 2 });
  GX.forEach(function(x, i) {
    const c = el('circle', { cx: x, cy: 256 - isp.gamma[i], r: 5, fill: '#fff', stroke: '#e94560', 'stroke-width': 2 });
    c.style.cursor = 'ns-resize';
    c.addEventListener('pointerdown', function(ev) { gammaDrag = i; svg.setPointerCapture(ev.pointerId); });
  });
}
(function() {
  const svg = document.getElementById('gamma-svg');
  svg.addEventListener('pointermove', function(ev) {
    if (gammaDrag < 0 || !isp) return;
    const r = svg.getBoundingClientRect();
    let y = Math.round(255 * (1 - (ev.clientY - r.top) / r.height));
    const lo = gammaDrag > 0 ? isp.gamma[gammaDrag - 1] : 0;
    const hi = gammaDrag < 15 ? isp.gamma[gammaDrag + 1] : 255;
    isp.gamma[gammaDrag] = Math.max(lo, Math.min(hi, y));   // keep the curve rising
    gammaDraw();
    ispQueue(['gamma']);
  });
  function end() { gammaDrag = -1; }
  svg.addEventListener('pointerup', end);
  svg.addEventListener('pointercancel', end);
})();

// ---- colour correction wheel ----
// Column k of the CCM is where pure primary k lands; plot its chroma (BT.601 U,V).
const UVS = 140 / 0.6;              // canvas px per unit of chroma
let ccmDrag = -1;
function col(k) { return [isp.ccm[k], isp.ccm[3 + k], isp.ccm[6 + k]]; }
function yuv(c) { return [0.299*c[0] + 0.587*c[1] + 0.114*c[2],
                          -0.169*c[0] - 0.331*c[1] + 0.5*c[2],
                          0.5*c[0] - 0.419*c[1] - 0.081*c[2]]; }
function toXY(u, v) { return [170 + u * UVS, 170 - v * UVS]; }
function ccmDraw() {
  const cv = document.getElementById('ccm-canvas'), g = cv.getContext('2d');
  const img = g.createImageData(340, 340);
  for (let py = 0; py < 340; py++) for (let px = 0; px < 340; px++) {
    const u = (px - 170) / UVS, v = (170 - py) / UVS, Y = 0.55;
    const i = 4 * (py * 340 + px);
    img.data[i]     = Math.max(0, Math.min(255, 255 * (Y + 1.402 * v)));
    img.data[i + 1] = Math.max(0, Math.min(255, 255 * (Y - 0.344 * u - 0.714 * v)));
    img.data[i + 2] = Math.max(0, Math.min(255, 255 * (Y + 1.772 * u)));
    img.data[i + 3] = 150;
  }
  g.putImageData(img, 0, 0);
  g.strokeStyle = 'rgba(255,255,255,0.25)'; g.beginPath(); g.arc(170, 170, 3, 0, 7); g.stroke();
  const names = ['R', 'G', 'B'];
  // uncorrected positions (rings)
  [[1,0,0],[0,1,0],[0,0,1]].forEach(function(c, k) {
    const q = yuv(c), p = toXY(q[1], q[2]);
    g.strokeStyle = 'rgba(255,255,255,0.6)'; g.setLineDash([3, 3]);
    g.beginPath(); g.arc(p[0], p[1], 11, 0, 7); g.stroke(); g.setLineDash([]);
  });
  // derived secondaries
  [[0,1,'Y'],[1,2,'C'],[0,2,'M']].forEach(function(s) {
    const a = col(s[0]), b = col(s[1]);
    const q = yuv([a[0]+b[0], a[1]+b[1], a[2]+b[2]]), p = toXY(q[1], q[2]);
    g.fillStyle = 'rgba(0,0,0,0.55)'; g.beginPath(); g.arc(p[0], p[1], 8, 0, 7); g.fill();
    g.fillStyle = '#fff'; g.font = '10px sans-serif'; g.textAlign = 'center'; g.fillText(s[2], p[0], p[1] + 3);
  });
  // primaries (draggable)
  for (let k = 0; k < 3; k++) {
    const q = yuv(col(k)), p = toXY(q[1], q[2]);
    g.strokeStyle = '#000'; g.lineWidth = 1; g.beginPath(); g.moveTo(170, 170); g.lineTo(p[0], p[1]); g.stroke();
    g.fillStyle = '#fff'; g.beginPath(); g.arc(p[0], p[1], 10, 0, 7); g.fill();
    g.fillStyle = '#000'; g.font = 'bold 12px sans-serif'; g.textAlign = 'center'; g.fillText(names[k], p[0], p[1] + 4);
  }
  const grid = document.getElementById('ccm-grid');
  if (!grid.children.length) {
    for (let i = 0; i < 9; i++) {
      const inp = document.createElement('input');
      inp.type = 'number'; inp.step = '0.05'; inp.min = '-3.9'; inp.max = '3.9';
      inp.addEventListener('change', function() {
        isp.ccm[i] = parseFloat(this.value) || 0;
        if (document.getElementById('ccm-neutral').checked) normaliseRows();
        ccmDraw(); ispQueue(['ccm']);
      });
      grid.appendChild(inp);
    }
  }
  for (let i = 0; i < 9; i++) {
    if (document.activeElement !== grid.children[i]) grid.children[i].value = isp.ccm[i].toFixed(3);
  }
}
function normaliseRows() {
  for (let r = 0; r < 3; r++) {
    const s = isp.ccm[3*r] + isp.ccm[3*r + 1] + isp.ccm[3*r + 2];
    if (Math.abs(s) > 0.2) for (let c = 0; c < 3; c++) isp.ccm[3*r + c] /= s;
  }
}
(function() {
  const cv = document.getElementById('ccm-canvas');
  function pos(ev) { const r = cv.getBoundingClientRect();
    return [(ev.clientX - r.left) * 340 / r.width, (ev.clientY - r.top) * 340 / r.height]; }
  cv.addEventListener('pointerdown', function(ev) {
    if (!isp) return;
    const m = pos(ev);
    for (let k = 0; k < 3; k++) {
      const q = yuv(col(k)), p = toXY(q[1], q[2]);
      if (Math.hypot(p[0] - m[0], p[1] - m[1]) < 16) { ccmDrag = k; cv.setPointerCapture(ev.pointerId); return; }
    }
  });
  cv.addEventListener('pointermove', function(ev) {
    if (ccmDrag < 0) return;
    const m = pos(ev), u = (m[0] - 170) / UVS, v = (170 - m[1]) / UVS;
    const Y = yuv(col(ccmDrag))[0];                // keep the primary's brightness
    const c = [Y + 1.402 * v, Y - 0.344 * u - 0.714 * v, Y + 1.772 * u];
    for (let r = 0; r < 3; r++) isp.ccm[3*r + ccmDrag] = Math.max(-3.9, Math.min(3.9, c[r]));
    if (document.getElementById('ccm-neutral').checked) normaliseRows();
    ccmDraw(); ispQueue(['ccm']);
  });
  function end() { ccmDrag = -1; }
  cv.addEventListener('pointerup', end);
  cv.addEventListener('pointercancel', end);
})();

// ---- sliders ----
const ISP_SLIDERS = [
  ['isp-black', 'black_level', function(v) { return v; }],
  ['isp-brightness', 'brightness', function(v) { return v; }],
  ['isp-contrast', 'contrast', function(v) { return v; }],
  ['isp-saturation', 'saturation', function(v) { return v; }],
  ['isp-hue', 'hue', function(v) { return v + '°'; }],
  ['isp-denoise', 'denoise_level', function(v) { return v == 0 ? 'off' : v; }],
  ['isp-sh-h', 'sharpen_h_coeff', function(v) { return parseFloat(v).toFixed(2); }],
  ['isp-sh-m', 'sharpen_m_coeff', function(v) { return parseFloat(v).toFixed(2); }],
  ['isp-sh-lt', 'sharpen_l_thresh', null],
  ['isp-sh-ht', 'sharpen_h_thresh', null]
];
function ispRender() {
  if (!isp) return;
  ISP_SLIDERS.forEach(function(s) {
    const el = document.getElementById(s[0]);
    if (document.activeElement !== el) el.value = isp[s[1]];
    if (s[2]) document.getElementById(s[0] + '-val').textContent = s[2](el.value);
  });
  document.getElementById('isp-sh-t-val').textContent = isp.sharpen_l_thresh + ' / ' + isp.sharpen_h_thresh;
  document.getElementById('isp-sharpen-en').checked = isp.sharpen_enable;
  gammaDraw(); ccmDraw();
}
ISP_SLIDERS.forEach(function(s) {
  const el = document.getElementById(s[0]);
  el.addEventListener('input', function() {
    isp[s[1]] = parseFloat(this.value);
    if (s[1] === 'sharpen_l_thresh' && isp.sharpen_l_thresh > isp.sharpen_h_thresh) isp.sharpen_h_thresh = isp.sharpen_l_thresh;
    if (s[1] === 'sharpen_h_thresh' && isp.sharpen_h_thresh < isp.sharpen_l_thresh) isp.sharpen_l_thresh = isp.sharpen_h_thresh;
    ispRender();
    ispQueue([s[1], 'sharpen_l_thresh', 'sharpen_h_thresh']);
  });
});
document.getElementById('isp-sharpen-en').addEventListener('change', function() {
  isp.sharpen_enable = this.checked; ispQueue(['sharpen_enable']);
});
document.querySelectorAll('[data-gamma]').forEach(function(b) {
  b.addEventListener('click', function() {
    const g = ispPreset(GAMMA_PRESETS, 'gamma', this.dataset.gamma);
    if (g) { isp.gamma = g; gammaDraw(); ispQueue(['gamma']); }
  });
});
document.querySelectorAll('[data-ccm]').forEach(function(b) {
  b.addEventListener('click', function() {
    const c = ispPreset(CCM_PRESETS, 'ccm', this.dataset.ccm);
    if (c) { isp.ccm = c; ccmDraw(); ispQueue(['ccm']); }
  });
});
document.getElementById('isp-save').addEventListener('click', function() {
  const body = Object.assign({}, isp, { save: true });
  ['gamma_x', 'defaults', 'sensor', 'black_level_supported'].forEach(function(k) { delete body[k]; });
  ispPost(body, 'Saved; these settings will be used at startup.');
});
document.getElementById('isp-reset').addEventListener('click', function() { ispPost(null, 'Defaults restored.'); });

// ── Presets (/api/presets) ──────────────────────────────────────────────

function presetShow(msg, type) {
  const el = document.getElementById('preset-status');
  el.className = 'status ' + type; el.textContent = msg;
  setTimeout(function() { el.className = 'status'; }, 4000);
}

let presetKeys = '';
// A built-in preset without a saved copy has nothing to delete
function presetDeleteState() {
  const o = document.getElementById('preset-select').selectedOptions[0];
  document.getElementById('preset-delete').disabled = !o || !o.value || o.dataset.builtin === '1';
}
document.getElementById('preset-select').addEventListener('change', presetDeleteState);
function presetRender(d, keepSelection) {
  const sel = document.getElementById('preset-select');
  const builtin = d.builtin || [];
  const keys = d.presets.join('\n') + '|' + builtin.join('\n') + '|' + d.active;
  if (keepSelection && keys === presetKeys) { presetAutoRender(d); return; }
  presetKeys = keys;
  sel.innerHTML = '';
  if (!d.presets.length) {
    const o = document.createElement('option');
    o.textContent = '(no presets saved)'; o.value = ''; sel.appendChild(o);
  }
  d.presets.forEach(function(n) {
    const o = document.createElement('option');
    o.value = n; o.textContent = builtin.indexOf(n) < 0 ? n : n + ' (built-in)';
    o.dataset.builtin = builtin.indexOf(n) < 0 ? '' : '1';
    sel.appendChild(o);
  });
  if (d.active) sel.value = d.active;
  presetDeleteState();
  document.getElementById('preset-active').textContent =
    d.active ? 'Last applied or saved: ' + d.active : '';
  document.getElementById('preset-other').textContent = d.other_modules
    ? d.other_modules + ' preset' + (d.other_modules > 1 ? 's' : '') + ' saved on other modules ' +
      (d.other_modules > 1 ? 'are' : 'is') + ' kept for them (' + d.free + ' of ' + d.max + ' slots free).'
    : '';
  presetAutoRender(d);
}

function presetAutoRender(d) {
  const a = d.auto; if (!a) return;
  ['pa-artificial', 'pa-natural', 'pa-low'].forEach(function(id) {
    const s = document.getElementById(id);
    const want = id === 'pa-artificial' ? a.artificial : id === 'pa-natural' ? a.natural : (a.low || '');
    if (document.activeElement === s) return;
    s.innerHTML = '';
    if (id === 'pa-low') {
      const o = document.createElement('option'); o.value = ''; o.textContent = '(none)'; s.appendChild(o);
    }
    const names = d.presets.indexOf(want) < 0 && want ? d.presets.concat([want]) : d.presets;
    names.forEach(function(n) {
      const o = document.createElement('option'); o.value = n;
      o.textContent = d.presets.indexOf(n) < 0 ? n + ' (missing)' : n; s.appendChild(o);
    });
    s.value = want;
  });
  document.getElementById('pa-enabled').checked = a.enabled;
  document.getElementById('pa-hold').value = String(a.hold_s);
  const ab = document.getElementById('pa-above'), be = document.getElementById('pa-below');
  if (document.activeElement !== ab) ab.value = a.natural_above.toFixed(2);
  if (document.activeElement !== be) be.value = a.artificial_below.toFixed(2);
  let t = 'Light: ' + a.light + (a.ratio ? ' (red/blue ' + a.ratio.toFixed(2) + ')' : '');
  if (a.enabled && a.held_s) t += ', switching in ' + Math.max(0, a.hold_s - a.held_s) + ' s';
  if (a.last_switch) t += '. Last switch: ' + a.last_switch;
  document.getElementById('pa-light').textContent = t;
}

function presetAutoSend() {
  aecRequest('/api/presets', {
    action: 'auto',
    enabled: document.getElementById('pa-enabled').checked,
    artificial: document.getElementById('pa-artificial').value,
    natural: document.getElementById('pa-natural').value,
    low: document.getElementById('pa-low').value,
    hold_s: parseInt(document.getElementById('pa-hold').value),
    natural_above: parseFloat(document.getElementById('pa-above').value),
    artificial_below: parseFloat(document.getElementById('pa-below').value)
  }).then(function(d) { presetRender(d); presetShow('Automatic switching settings saved.', 'ok'); })
    .catch(function(e) { presetShow('Failed: ' + e.message, 'err'); });
}
['pa-enabled', 'pa-artificial', 'pa-natural', 'pa-low', 'pa-hold', 'pa-above', 'pa-below'].forEach(function(id) {
  document.getElementById(id).addEventListener('change', presetAutoSend);
});
setInterval(function() {
  if (App.active('csi')) aecRequest('/api/presets').then(function(d) { presetRender(d, true); }).catch(function() {});
}, 5000);

function presetPost(action, name, okMsg) {
  return aecRequest('/api/presets', { action: action, name: name }).then(function(d) {
    presetRender(d);
    presetShow(okMsg, 'ok');
  }).catch(function(e) { presetShow('Failed: ' + e.message, 'err'); });
}

document.getElementById('preset-apply').addEventListener('click', function() {
  const name = document.getElementById('preset-select').value;
  if (!name) return;
  presetPost('apply', name, 'Applied "' + name + '".').then(function() {
    aecLoad(true).catch(function() {});
    fetch('/api/isp').then(function(r) { return r.json(); }).then(function(d) { isp = d; ispRender(); });
  });
});
document.getElementById('preset-delete').addEventListener('click', function() {
  const name = document.getElementById('preset-select').value;
  if (name && confirm('Delete preset "' + name + '"?')) presetPost('delete', name, 'Deleted "' + name + '".');
});
document.getElementById('preset-save').addEventListener('click', function() {
  const input = document.getElementById('preset-name');
  const name = input.value.trim() || document.getElementById('preset-select').value;
  if (!name) { presetShow('Enter a name for the preset.', 'err'); return; }
  presetPost('save', name, 'Saved the current settings as "' + name + '".').then(function() { input.value = ''; });
});

// First visit loads everything; later visits refresh the live parts
App.register('csi', function(first) {
  aecLoad(true).catch(function(e) { aecShow('Failed to load sensor settings: ' + e.message, 'err'); });
  aecRequest('/api/presets').then(function(d) { presetRender(d, !first); })
    .catch(function(e) { presetShow('Failed to load presets: ' + e.message, 'err'); });
  if (first) {
    fetch('/api/isp').then(function(r) { return r.json(); }).then(function(d) { isp = d; ispRender(); })
      .catch(function(e) { ispShow('Failed to load image settings: ' + e.message, 'err'); });
    loadControls();
  }
});
})();
