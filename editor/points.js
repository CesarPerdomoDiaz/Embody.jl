// Linear analysis points: marks on wires that say where a linear model begins and ends.
import { html, svg } from "./dom.js";
import { app, edit, fullName } from "./model.js";

export const POINT_TYPES = {
  input: "Input", output: "Output", openinput: "Open-loop input", openoutput: "Open-loop output",
  loopbreak: "Loop break", looptransfer: "Loop transfer", sensitivity: "Sensitivity", compsensitivity: "Complementary sensitivity",
};

// `from` is an output in the diagram shown, such as "gain.out".
export const pointOn = from => (app.root.linear_points ?? []).find(p => p.signal === fullName(from))?.type ?? "";

export function setPoint(signal, type) {
  edit((_, root) => {
    const points = (root.linear_points ?? []).filter(p => p.signal !== signal);
    if (type) points.push({ signal, type });
    if (points.length) root.linear_points = points; else delete root.linear_points;
  });
}

export const pointChoice = (from, attributes) => html("select", { ...attributes, onchange: event => setPoint(fullName(from), event.target.value) },
  Object.entries({ "": "None", ...POINT_TYPES }).map(([value, text]) => html("option", { value, selected: value === pointOn(from) }, text)));

// An arrow into the wire for an input, one out of it for an output, and a cross for a cut.
export function pointMark(type, x, y) {
  const arrow = (dx, d) => svg("path", { d, transform: `translate(${dx} 0)` });
  const into = "M0 -16V-4M-3 -8L0 -4L3 -8", out = "M0 -4V-16M-3 -12L0 -16L3 -12", cross = "M-3 -3L3 3M-3 3L3 -3";
  const parts = { input: [into], output: [out], openinput: [cross, into], openoutput: [out, cross], loopbreak: [cross],
    looptransfer: [out, cross, into], sensitivity: [into, out], compsensitivity: [out, into] }[type] ?? [cross];
  return svg("g", { class: "linear-point", transform: `translate(${x} ${y})` },
    svg("title", {}, `Linear analysis point: ${POINT_TYPES[type] ?? type}`), parts.map((d, k) => arrow(k * 9, d)));
}

let menu = null;
function closeMenu() { menu?.remove(); menu = null; }

export function openPointMenu(from, x, y) {
  closeMenu();
  const now = pointOn(from), signal = fullName(from);
  const item = ([type, text]) => html("button", { role: "menuitemradio", "aria-checked": String(type === now),
    onclick: () => { closeMenu(); setPoint(signal, type); } }, (type === now ? "✓ " : "") + text);
  menu = html("div", { class: "menu", role: "menu" }, html("div", { class: "menu-title" }, "Linear analysis point"),
    Object.entries({ "": "None", ...POINT_TYPES }).map(item));
  document.body.append(menu);
  menu.style.left = Math.min(x, innerWidth - menu.offsetWidth - 4) + "px";
  menu.style.top = Math.min(y, innerHeight - menu.offsetHeight - 4) + "px";
  menu.querySelector("button").focus();
}
addEventListener("pointerdown", event => { if (menu && !menu.contains(event.target)) closeMenu(); }, true);
addEventListener("keydown", event => {
  if (!menu) return;
  event.stopPropagation();
  const move = { ArrowDown: "nextElementSibling", ArrowUp: "previousElementSibling" }[event.key];
  if (event.key === "Escape") closeMenu();
  else if (move) { event.preventDefault(); const next = document.activeElement[move]; if (next?.matches("button")) next.focus(); }
}, true);
