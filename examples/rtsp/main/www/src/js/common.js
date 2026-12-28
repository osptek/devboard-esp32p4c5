// SPDX-FileCopyrightText: 2026 Stephen Cox
// SPDX-License-Identifier: Apache-2.0
// Shared helpers and the view registry used by the router
const App = (function() {
  'use strict';
  const views = {};      // name -> show(first)
  const shown = {};      // name -> visited before
  let current = '';

  function request(url, body) {
    return fetch(url, body === undefined ? {} : {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body)
    }).then(function(r) {
      if (!r.ok) return r.text().then(function(t) { throw new Error(t || r.status); });
      return r.json();
    });
  }

  function escHtml(s) {
    return String(s)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;');
  }

  // Show a message in a .status element for 4 s
  function status(id, msg, type) {
    const el = document.getElementById(id);
    if (!el) return;
    el.className = 'status ' + type;
    el.textContent = msg;
    setTimeout(function() { el.className = 'status'; }, 4000);
  }

  // Fill every .sensor-name element with the detected camera module ("SC2336")
  function setSensorName(name) {
    if (!name) return;
    document.querySelectorAll('.sensor-name').forEach(function(e) { e.textContent = name; });
  }

  return {
    request: request,
    setSensorName: setSensorName,
    escHtml: escHtml,
    status: status,
    // A view's show(first) runs each time it is opened; first is true on the first visit
    register: function(name, show) { views[name] = show; },
    // Poll only the view on screen
    active: function(name) { return current === name && !document.hidden; },
    show: function(name) {
      current = name;
      const first = !shown[name];
      shown[name] = true;
      if (views[name]) views[name](first);
    }
  };
})();

window.copyUrl = function(url) {
  function done() { App.status('stream-status', 'Copied: ' + url, 'ok'); }
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(url).then(done).catch(function() { promptCopy(url); done(); });
  } else {
    promptCopy(url);
    done();
  }
  function promptCopy(u) {
    const el = document.createElement('textarea');
    el.value = u;
    document.body.appendChild(el);
    el.select();
    document.execCommand('copy');
    document.body.removeChild(el);
  }
};
