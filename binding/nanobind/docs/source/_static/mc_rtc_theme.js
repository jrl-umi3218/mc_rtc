(function() {
  'use strict';

  const messageType = 'mc_rtc-theme';
  const lightOverrideKey = 'prefers-light-mode-in-dark-mode';
  const darkOverrideKey = 'prefers-dark-mode-in-light-mode';

  function systemDark() {
    return window.matchMedia('(prefers-color-scheme: dark)').matches;
  }

  function applyTheme(dark) {
    document.documentElement.dataset.theme = dark ? 'dark' : 'light';
    document.documentElement.classList.toggle('dark-mode', dark);
    document.documentElement.classList.toggle('light-mode', !dark);
    if (document.body) {
      document.body.dataset.theme = dark ? 'dark' : 'light';
    }
  }

  function currentTheme() {
    return (systemDark() && !localStorage.getItem(lightOverrideKey)) ||
      (!systemDark() && localStorage.getItem(darkOverrideKey));
  }

  applyTheme(currentTheme());
  window.addEventListener('message', function(event) {
    if (event.data && event.data.type === messageType) {
      applyTheme(Boolean(event.data.dark));
    }
  });
  window.parent.postMessage({ type: messageType, dark: currentTheme() }, '*');
})();
