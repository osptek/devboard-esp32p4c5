// SPDX-FileCopyrightText: 2026 Stephen Cox
// SPDX-License-Identifier: Apache-2.0
// Hash router: #/ (overview), #/csi (MIPI camera module), #/usb
(function() {
'use strict';
const VIEWS = ['overview', 'csi', 'usb'];

function route() {
  const want = location.hash.replace(/^#\/?/, '') || 'overview';
  const name = VIEWS.indexOf(want) >= 0 ? want : 'overview';
  document.querySelectorAll('.page').forEach(function(p) { p.hidden = p.id !== 'page-' + name; });
  document.querySelectorAll('header nav a').forEach(function(a) {
    a.classList.toggle('active', a.dataset.page === name);
  });
  window.scrollTo(0, 0);
  App.show(name);
}

window.addEventListener('hashchange', route);
route();
})();
