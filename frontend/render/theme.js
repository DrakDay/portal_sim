// Light and dark. The colours are CSS variables in style.css; a canvas reads them here.
'use strict';

const THEME_KEY = 'portal.theme';
const themeCache = {};
function themeColour(name) {
  if (!themeCache[name]) themeCache[name] = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return themeCache[name];
}
const currentTheme = () => document.documentElement.dataset.theme;
function applyTheme(theme) {
  document.documentElement.dataset.theme = theme;
  for (const k of Object.keys(themeCache)) delete themeCache[k];
}
// The saved choice, or what the system asks for.
function initTheme() {
  const dark = window.matchMedia && window.matchMedia('(prefers-color-scheme: dark)').matches;
  applyTheme(localStorage.getItem(THEME_KEY) || (dark ? 'dark' : 'light'));
}
function toggleTheme() {
  const next = currentTheme() === 'dark' ? 'light' : 'dark';
  localStorage.setItem(THEME_KEY, next);
  applyTheme(next);
}

if (typeof module !== 'undefined') module.exports = { themeColour, applyTheme, initTheme, toggleTheme };
