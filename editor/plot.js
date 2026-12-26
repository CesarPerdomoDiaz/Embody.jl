// Scope windows, floating over the diagram.
import { byId, html, svg } from "./dom.js";

const layer = byId("scopes");
export const MOST_LINES = 8;      // as many as there are colours that can be told apart
const windows = new Map(); // scope name => its open window
let results = new Map(), stale = false, front = 1;

export function setResults(scopes) {
  results = new Map(scopes.map(s => [s.name, s]));
  stale = false;
  for (const w of windows.values()) w.draw();
}

export const anyOpen = () => windows.size > 0;

// The model has changed since the last run.
export function setStale(value) {
  if (value === stale) return;
  stale = value;
  for (const w of windows.values()) w.draw();
}

// Close the windows of scopes that no longer exist.
export function keepScopes(names) {
  for (const [name, w] of windows) if (!names.has(name)) w.close();
}

export function openScope(name) {
  if (windows.has(name)) { windows.get(name).raise(); return; }
  const body = html("div", { class: "scope-body" }), note = html("span", {}), clock = html("span", {});
  const close = () => { watcher.disconnect(); node.remove(); windows.delete(name); };
  const raise = () => { node.style.zIndex = ++front; };
  const title = html("header", {}, name, html("button", { class: "close", "aria-label": `Close ${name}`, onclick: close }, "×"));
  const node = html("section", { class: "scope-window", role: "dialog", "aria-label": `Scope ${name}`, tabindex: "-1" },
    title, body, html("footer", {}, note, clock));
  const draw = () => drawScope(body, note, clock, name);
  const offset = 24 * (windows.size % 6);
  node.style.left = `${Math.max(10, layer.clientWidth - 620 - offset)}px`;
  node.style.top = `${Math.max(10, layer.clientHeight - 400 - offset)}px`;
  node.addEventListener("pointerdown", raise);
  title.addEventListener("pointerdown", event => {
    if (event.target !== title) return;
    title.setPointerCapture(event.pointerId);
    const dx = event.clientX - node.offsetLeft, dy = event.clientY - node.offsetTop;
    title.onpointermove = move => {     // always leave part of the title bar in reach
      node.style.left = `${Math.min(layer.clientWidth - 60, Math.max(60 - node.offsetWidth, move.clientX - dx))}px`;
      node.style.top = `${Math.min(layer.clientHeight - 28, Math.max(0, move.clientY - dy))}px`;
    };
    title.onpointerup = title.onpointercancel = () => { title.onpointermove = null; };
  });
  const watcher = new ResizeObserver(draw);
  windows.set(name, { draw, raise, close });
  layer.append(node);
  raise();
  watcher.observe(body);
}

// Whole powers of ten, given as exponents, or every few of them if there are many.
function decades(low, high, most) {
  const first = Math.ceil(low - 1e-9), last = Math.floor(high + 1e-9), every = Math.max(1, Math.ceil((last - first + 1) / most));
  return Array.from({ length: Math.max(0, Math.floor((last - first) / every) + 1) }, (_, k) => first + k * every);
}

function ticks(low, high, count, steps = []) {
  const rough = (high - low) / count, power = 10 ** Math.floor(Math.log10(rough));
  const step = steps.find(s => s >= rough) ?? [1, 2, 5, 10].map(m => m * power).find(s => s >= rough);
  const first = Math.ceil(low / step - 1e-9), last = Math.floor(high / step + 1e-9);
  return Array.from({ length: last - first + 1 }, (_, k) => (first + k) * step);
}

export const show = v => v == null ? "–" : Number(v.toPrecision(5)).toString();

function drawScope(body, note, clock, name) {
  const scope = results.get(name) ?? { name, time: [0, 10], lines: [] };
  const lines = scope.lines.slice(0, MOST_LINES);
  note.textContent = !results.has(name) ? "Run the model to see this signal" : stale ? "The model has changed since this run"
    : scope.lines.length > lines.length ? `Showing ${MOST_LINES} of ${scope.lines.length} signals` : "Ready";
  const readouts = lines.map(() => html("strong", {}));
  const chart = svg("svg", { class: "plot-svg", role: "img", "aria-label": `Plot of ${name} against time` });
  body.replaceChildren(
    html("div", { class: "legend" }, lines.map((line, k) => html("span", {},
      html("span", { class: "key", style: `border-top: 3px ${k < 4 ? "solid" : "dashed"} var(--s${k + 1})` }), line.label || name, " ", readouts[k]))),
    chart);
  drawChart(chart, scope.time, lines, (k = scope.time.length - 1) => {
    clock.textContent = lines.length ? `T = ${show(scope.time[k])}` : "";
    lines.forEach((line, i) => { readouts[i].textContent = show(line.values[k]); });
  });
}

// Draw lines with `values` at the numbers `across`. `readOut(k)` is told which point the pointer is at, or
// nothing when it leaves. Returns a function that puts the crosshair at a point.
export function drawChart(chart, across, lines, readOut, { xLabel = "Time (s)", yLabel, log = false, stairs = false, steps } = {}) {
  const w = chart.clientWidth, h = chart.clientHeight;
  if (w < 80 || h < 60) return () => {};
  const m = { left: yLabel ? 66 : 52, right: 14, top: 8, bottom: xLabel ? 34 : 20 };
  const time = log ? across.map(Math.log10) : across;
  let low = Infinity, high = -Infinity;
  for (const line of lines) for (const v of line.values) if (v !== null) { low = Math.min(low, v); high = Math.max(high, v); }
  if (low > high) { low = 0; high = 1; }
  const middle = (low + high) / 2, half = Math.max((high - low) / 2 * 1.08, Math.abs(middle) * 1e-6, 1e-12);
  low = middle - half; high = middle + half;
  const t0 = time[0], t1 = time.at(-1);
  const x = t => m.left + (t - t0) / (t1 - t0) * (w - m.left - m.right);
  const y = v => h - m.bottom - (v - low) / (high - low) * (h - m.top - m.bottom);

  chart.append(svg("rect", { class: "screen", x: m.left, y: m.top, width: w - m.left - m.right, height: h - m.top - m.bottom }));
  for (const v of ticks(low, high, Math.max(2, h / 40), steps)) {
    chart.append(svg("line", { class: "rule", x1: m.left, x2: w - m.right, y1: y(v), y2: y(v) }),
      svg("text", { x: m.left - 7, y: y(v) + 4, "text-anchor": "end" }, show(v)));
  }
  for (const t of log ? decades(t0, t1, w / 60) : ticks(t0, t1, Math.max(2, w / 80))) {
    chart.append(svg("line", { class: "rule", x1: x(t), x2: x(t), y1: m.top, y2: h - m.bottom }),
      svg("text", { x: x(t), y: h - m.bottom + 15, "text-anchor": "middle" }, show(log ? 10 ** t : t)));
  }
  if (xLabel) chart.append(svg("text", { x: (m.left + w - m.right) / 2, y: h - 4, "text-anchor": "middle" }, xLabel));
  if (yLabel) chart.append(svg("text", { transform: `translate(13 ${(m.top + h - m.bottom) / 2}) rotate(-90)`, "text-anchor": "middle" }, yLabel));

  lines.forEach((line, k) => {
    let d = "", down = false;
    line.values.forEach((v, i) => {
      if (v !== null) d += `${down ? stairs ? `H${x(time[i]).toFixed(1)}L` : "L" : "M"}${x(time[i]).toFixed(1)} ${y(v).toFixed(1)}`;
      down = v !== null;
    });
    chart.append(svg("path", { class: "curve", d, "stroke-dasharray": k < 4 ? null : "7 3", style: `stroke: var(--s${k + 1})` }));
  });

  readOut();
  if (lines.length === 0) return () => {};
  const crosshair = svg("line", { class: "crosshair", y1: m.top, y2: h - m.bottom, visibility: "hidden" });
  chart.append(crosshair);
  const point = k => {
    crosshair.setAttribute("visibility", k === undefined ? "hidden" : "visible");
    if (k === undefined) return;
    crosshair.setAttribute("x1", x(time[k]));
    crosshair.setAttribute("x2", x(time[k]));
  };
  chart.addEventListener("pointermove", event => {
    const t = t0 + (event.clientX - chart.getBoundingClientRect().left - m.left) / (w - m.left - m.right) * (t1 - t0);
    let a = 0, b = time.length - 1;
    while (b - a > 1) { const c = (a + b) >> 1; if (time[c] <= t) a = c; else b = c; }
    const k = t - time[a] < time[b] - t ? a : b;
    point(k);
    readOut(k);
  });
  chart.addEventListener("pointerleave", () => { point(); readOut(); });
  return point;
}
