// SPDX-FileCopyrightText: 2026 Stephen Cox
// SPDX-License-Identifier: Apache-2.0
// Overview: stream URLs, device info and a live summary of each camera
(function() {
'use strict';

function set(id, text) { document.getElementById(id).textContent = text; }

function duration(s) {
  const d = Math.floor(s / 86400), h = Math.floor(s / 3600) % 24, m = Math.floor(s / 60) % 60;
  return d ? d + 'd ' + h + 'h' : h ? h + 'h ' + m + 'm' : m + 'm ' + (s % 60) + 's';
}

// Streams and device: on each visit (the header IP badge is filled on any view)
function loadInfo() {
  App.request('/api/info').then(function(data) {
    set('ip-badge', data.ip || 'unknown');
    set('info-device', data.device || '–');
    set('info-ip', data.ip || '–');
    App.setSensorName(data.sensor && data.sensor.model);
    const streams = data.streams || [];
    const sc = document.getElementById('streams-container');
    sc.innerHTML = '';
    streams.forEach(function(s) {
      sc.innerHTML +=
        '<div class="stream-url">' +
          '<span class="label">' + App.escHtml(s.name) +
            (s.online === false ? ' <span style="color:var(--subtext)">(offline)</span>' : '') +
          '</span>' +
          '<span class="url">' + App.escHtml(s.url) + '</span>' +
          '<button onclick="copyUrl(\'' + App.escHtml(s.url) + '\')">Copy</button>' +
        '</div>';
    });
    if (streams.length >= 1) {
      const m = streams[0];
      set('info-main-res', m.resolution + ' @' + m.fps + 'fps / ' + m.bitrate_kbps + 'kbps');
    }
  }).catch(function(e) {
    set('ip-badge', 'Error');
    console.error('Failed to load info:', e);
  });
}

function loadFirmware() {
  App.request('/api/ota').then(function(o) {
    set('info-fw', o.version + ' (' + o.running + ')');
    set('info-uptime', duration(o.uptime_s));
  }).catch(function() {});
}

function loadOv() {
  App.request('/api/sensor').then(function(d) {
    const s = d.status;
    set('ov-exposure', s.exposure_ms.toFixed(1) + ' ms');
    set('ov-gain', s.gain.toFixed(2) + 'x');
    set('ov-fps', s.fps.toFixed(1) + ' fps');
    set('ov-mean', Math.round(s.mean_luma) + ' / 255');
    set('ov-auto', d.settings.auto_enabled ? 'on' : 'off');
    set('ov-awb', d.settings.auto_enabled ? s.awb_state : 'manual');
  }).catch(function() {});
  App.request('/api/presets').then(function(p) {
    set('ov-preset', p.active || 'none');
    const a = p.auto;
    set('ov-light', a ? a.light + (a.enabled ? '' : ' (switching off)') : '–');
  }).catch(function() {});
}

function loadUsb() {
  App.request('/api/usb_camera').then(function(u) {
    if (!u.enabled) { set('sum-usb-state', 'Not built into this firmware'); return; }
    const streaming = u.state === 'streaming';
    set('sum-usb-state', u.state_text);
    set('sum-usb-device', u.product ? u.product : '–');
    set('sum-usb-format', streaming ? 'H.264 ' + u.width + '×' + u.height : (u.formats ? 'offers ' + u.formats : '–'));
    set('sum-usb-fps', streaming ? u.measured_fps.toFixed(1) + ' fps' : '–');
    set('sum-usb-kbps', streaming ? u.kbps + ' kbps' : '–');
    set('sum-usb-gop', streaming && u.keyframe_interval_s > 0 ? u.keyframe_interval_s.toFixed(1) + ' s' : '–');
  }).catch(function() {});
}

// Network: active interface, Ethernet, Wi-Fi fallback and its settings
let netFormLoaded = false;
function loadNet() {
  App.request('/api/wifi').then(function(n) {
    const w = n.wifi, e = n.ethernet;
    set('net-active', n.active === 'ethernet' ? 'Ethernet' : n.active === 'wifi' ? 'Wi-Fi' : 'none');
    set('net-eth', e.enabled === false ? 'not in this build' : e.connected ? e.ip : (e.link ? 'link up, no address' : 'no link'));
    let ws = w.state;
    if (w.fallback_in_s >= 0 && !w.connected) ws += ' (starts in ' + w.fallback_in_s + ' s)';
    set('net-wifi', ws + (w.configured ? ' · ' + w.ssid : ''));
    set('net-wifi-ip', w.connected ? w.ip : '–');
    set('net-rssi', w.connected && w.rssi ? w.rssi + ' dBm, channel ' + w.channel : '–');
    set('net-fw', w.coprocessor_fw || '–');
    if (w.coprocessor) set('net-fw-key', w.coprocessor + ' firmware');
    if (n.video) {
      const v = n.video;
      set('net-kbps', (v.measured_kbps ? v.measured_kbps + ' kbps' : '–') + ' (target ' + v.target_kbps + ')');
      set('net-kbps-eth', v.ethernet_kbps);
      set('net-kbps-wifi', v.wifi_kbps !== undefined ? v.wifi_kbps : v.ethernet_kbps);
    }
    if (!netFormLoaded) {
      netFormLoaded = true;
      document.getElementById('net-ssid').value = w.ssid;
      document.getElementById('net-mode').value = w.mode;
    }
  }).catch(function() {});
}

function saveNet(body, msg) {
  App.request('/api/wifi', body).then(function() {
    document.getElementById('net-pass').value = '';
    App.status('net-status', msg, 'ok');
    netFormLoaded = false;
    loadNet();
  }).catch(function(e) { App.status('net-status', 'Not saved: ' + e.message, 'err'); });
}

document.getElementById('net-save').addEventListener('click', function() {
  const body = {
    ssid: document.getElementById('net-ssid').value.trim(),
    mode: document.getElementById('net-mode').value
  };
  const pass = document.getElementById('net-pass').value;
  if (pass) body.password = pass;
  saveNet(body, 'Saved');
});
document.getElementById('net-forget').addEventListener('click', function() {
  if (!confirm('Forget the saved Wi-Fi network and password?')) return;
  saveNet({ ssid: '' }, 'Network forgotten');
});

App.register('overview', function() {
  loadInfo();
  loadFirmware();
  loadOv();
  loadUsb();
  loadNet();
});
setInterval(function() {
  if (!App.active('overview')) return;
  loadOv();
  loadUsb();
  loadFirmware();
  loadNet();
}, 2000);

// The IP badge and module name are in the header, so fill them whichever view opens first
App.request('/api/info').then(function(d) {
  set('ip-badge', d.ip || 'unknown');
  App.setSensorName(d.sensor && d.sensor.model);
}).catch(function() {});
})();
