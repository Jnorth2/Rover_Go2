// Gradient bar for the slope colours, on the 2D and the 3D page. colors: [[degrees, [r, g, b, a]], ...]
// The scale is the one of COLORS in go2_elevation's slope_grid.py: small slopes get more room.
function slopeLegend(el, colors) {
  const scale = deg => Math.log1p(deg / 5), top = colors.at(-1)[0], at = deg => `${100 * scale(deg) / scale(top)}%`;
  const bar = document.createElement('div'), ticks = document.createElement('div');
  // Over white, so it looks like it does on the map
  const stops = colors.map(([deg, [r, g, b, a]]) => `rgba(${r},${g},${b},${a / 255}) ${at(deg)}`);
  bar.style.cssText = `height:12px; border-radius:3px; background:linear-gradient(to right, ${stops}), #fff`;
  ticks.style.cssText = 'position:relative; height:18px; margin:2px 0 4px; font-variant-numeric:tabular-nums';
  for (const deg of [0, 2, 5, 10, 20, 30, 45]) {
    const t = document.createElement('span');
    t.textContent = `${deg}°${deg === 45 ? '+' : ''}`;
    t.style.cssText = `position:absolute; white-space:nowrap; left:${at(deg)}; transform:translateX(${deg === 0 ? 0 : deg === 45 ? -100 : -50}%)`;
    ticks.append(t);
  }
  el.replaceChildren(bar, ticks);
}
