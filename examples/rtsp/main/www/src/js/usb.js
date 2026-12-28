// SPDX-FileCopyrightText: 2026 Stephen Cox
// SPDX-License-Identifier: Apache-2.0
// USB camera view: status and UVC controls
(function() {
'use strict';

// ── USB camera status (/api/usb_camera) ─────────────────────────────────

function usbLoad() {
  fetch('/api/usb_camera').then(function(r) { return r.json(); }).then(function(u) {
    if (!u.enabled) {
      document.getElementById('usb-state').textContent = 'Not built into this firmware';
      return;
    }
    const streaming = u.state === 'streaming';
    document.getElementById('usb-state').textContent = u.state_text;
    document.getElementById('usb-device').textContent =
      u.product ? u.product + ' (' + u.vid_pid + ')' : '–';
    document.getElementById('usb-format').textContent = streaming
      ? 'H.264 ' + u.width + '×' + u.height
      : (u.formats ? 'offers ' + u.formats : '–');
    document.getElementById('usb-fps').textContent = streaming
      ? u.measured_fps.toFixed(1) + ' / ' + u.fps.toFixed(0) + ' fps' : '–';
    document.getElementById('usb-kbps').textContent = streaming ? u.kbps + ' kbps' : '–';
    document.getElementById('usb-gop').textContent =
      streaming && u.keyframe_interval_s > 0 ? u.keyframe_interval_s.toFixed(1) + ' s' : '–';
    document.getElementById('usb-url').textContent = u.url;
    usbControls(u.controls || {});
  }).catch(function() {});
}

// Camera image controls (UVC processing unit), rows built from what the camera offers
const USB_CTRL_INFO = {
  brightness: ['Brightness', 'Moves the camera\'s automatic exposure brighter or darker.'],
  backlight:  ['Backlight compensation', 'Brightens subjects in front of a bright window or lamp.'],
  gain:       ['Gain', 'Sensor amplification. More brightens dim scenes but adds noise.'],
  power_line: ['Anti-flicker', 'Match the mains frequency (50 Hz in China and Europe, 60 Hz in North America) so lights do not flicker or band.'],
};
const POWER_LINE_NAMES = ['Off', '50 Hz', '60 Hz'];
let usbCtrlKeys = '';

// Option names for controls shown as a menu (null: slider). On/off controls get Off/On.
function usbCtrlOptions(name, c) {
  if (name === 'power_line') return POWER_LINE_NAMES;
  if (c.min === 0 && c.max === 1) return ['Off', 'On'];
  return null;
}

function usbCtrlShow(msg, type) {
  const el = document.getElementById('usb-ctrl-status');
  el.className = 'status ' + type;
  el.textContent = msg;
  setTimeout(function() { el.className = 'status'; }, 4000);
}

function usbCtrlSend(body) {
  return fetch('/api/usb_camera/control', {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  }).then(function(r) {
    if (!r.ok) return r.text().then(function(t) { throw new Error(t || r.status); });
    return r.json();
  }).then(function(u) { usbControls(u.controls || {}); return u; });
}

function usbCtrlText(name, c, v) {
  const opts = usbCtrlOptions(name, c);
  const val = opts ? (opts[v] || v) : v;
  if (!c.settable) return val + ' (set by the camera)';
  return v === c.default ? val + ' (default)' : val;
}

function usbControls(ctrls) {
  const box = document.getElementById('usb-ctrls');
  const names = Object.keys(ctrls).filter(function(k) { return USB_CTRL_INFO[k]; });
  box.style.display = names.length ? 'block' : 'none';
  const rows = document.getElementById('usb-ctrl-rows');
  const keys = names.map(function(k) { return k + ctrls[k].min + ':' + ctrls[k].max + ctrls[k].settable; }).join();
  if (keys !== usbCtrlKeys) {
    usbCtrlKeys = keys;
    rows.innerHTML = '';
    names.forEach(function(name) {
      const c = ctrls[name], info = USB_CTRL_INFO[name], opts = usbCtrlOptions(name, c);
      const row = document.createElement('div');
      row.className = 'control-row';
      let input;
      if (opts) {
        input = document.createElement('select');
        for (let v = c.min; v <= c.max; v++) {
          const o = document.createElement('option');
          o.value = v;
          o.textContent = opts[v] || v;
          input.appendChild(o);
        }
      } else {
        input = document.createElement('input');
        input.type = 'range';
        input.min = c.min; input.max = c.max; input.step = c.step;
      }
      input.id = 'usb-ctrl-' + name;
      input.disabled = !c.settable;
      const header = document.createElement('div');
      header.className = 'control-header';
      const label = document.createElement('label');
      label.className = 'control-name';
      label.htmlFor = input.id;
      label.textContent = info[0];
      const value = document.createElement('span');
      value.className = 'control-value';
      value.id = input.id + '-val';
      header.appendChild(label);
      header.appendChild(opts ? input : value);
      row.appendChild(header);
      if (!opts) row.appendChild(input);
      const hint = document.createElement('div');
      hint.className = 'control-hint';
      hint.textContent = info[1];
      row.appendChild(hint);
      rows.appendChild(row);
      input.addEventListener('input', function() {
        input.dataset.editing = '1';
        if (value) value.textContent = usbCtrlText(name, ctrls[name], Number(input.value));
      });
      input.addEventListener('change', function() {
        usbCtrlSend({ name: name, value: Number(input.value) })
          .catch(function(e) { usbCtrlShow('Failed: ' + e.message, 'err'); })
          .finally(function() { delete input.dataset.editing; });
      });
    });
  }
  names.forEach(function(name) {
    const c = ctrls[name], input = document.getElementById('usb-ctrl-' + name);
    if (!input || input.dataset.editing) return;
    input.value = c.value;
    const value = document.getElementById('usb-ctrl-' + name + '-val');
    if (value) value.textContent = usbCtrlText(name, c, c.value);
  });
}

document.getElementById('usb-ctrl-reset').addEventListener('click', function() {
  usbCtrlSend({ reset: true })
    .then(function() { usbCtrlShow('Camera defaults restored.', 'ok'); setTimeout(usbLoad, 500); })
    .catch(function(e) { usbCtrlShow('Failed: ' + e.message, 'err'); });
});
App.register('usb', function() { usbLoad(); });
setInterval(function() { if (App.active('usb')) usbLoad(); }, 2000);
})();
