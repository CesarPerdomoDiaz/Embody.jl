// How blocks look and where their ports are, using the usual symbols of control
// engineering. A type not mentioned here is shown as a box with its name, so new
// blocks work without any change to this file.
import { svg } from "./dom.js";
import { app, place, portsOf, settingValue, typeOf } from "./model.js";
import { formatValue } from "./values.js";

export const GRID = 10;
const PORT_GAP = 20;

// Line drawings around the middle of a block: faint axes, then the main line.
const DRAWINGS = {
  Step: ["", "M-12 9H0V-9H12"],
  Sine: ["M-13 0H13M-13 -12V12", "M-13 0C-9 -14 -4 -14 0 0S9 14 13 0"],
  Saturation: ["M-14 0H14M0 -13V13", "M-13 9H-7L7 -9H13"],
  Scope: ["", "M-13 -14H13V4H-13Z"],
};
const SIGNS = { Sum: "signs", Product: "operations" };
const SHOWN_SIGN = { "-": "−", "*": "×", "/": "÷" };

const value = (block, name) => {
  const setting = typeOf(block)?.settings.find(s => s.name === name);
  return setting ? formatValue(settingValue(block, setting), setting.kind) : "";
};

function polynomial(block, name) {
  const raw = settingValue(block, typeOf(block).settings.find(s => s.name === name));
  if (!Array.isArray(raw) || raw.some(Array.isArray)) return formatValue(raw);
  const power = n => n === 0 ? "" : n === 1 ? "s" : "s" + String(n).replace(/\d/g, d => "⁰¹²³⁴⁵⁶⁷⁸⁹"[d]);
  let text = "";
  raw.forEach((c, k) => {
    const n = raw.length - 1 - k;
    if (c === 0) return;
    const size = Math.abs(c) === 1 && n > 0 ? "" : String(Math.abs(c));
    text += (text ? (c < 0 ? " − " : " + ") : (c < 0 ? "−" : "")) + size + power(n);
  });
  return text || "0";
}

const shorten = (text, limit) => text.length > limit ? text.slice(0, limit - 1) + "…" : text;

// The outline, size and text of a block.
function form(block, { inputs, outputs }) {
  const rows = Math.max(inputs.length, outputs.length);
  const box = (texts = []) => {
    const longest = Math.max(0, ...texts.map(t => t.length));
    return { outline: "box", w: Math.max(40, Math.ceil((longest * 6.6 + 16) / 20) * 20), h: Math.max(40, PORT_GAP * rows), texts };
  };
  switch (block.type) {
    case "Gain": {
      const text = value(block, "k");
      if (text.length <= 4) return { outline: "triangle", w: 50, h: 40, texts: [text] };
      return { outline: "triangle", w: 80, h: 60, texts: [text.length <= 8 ? text : "-K-"] };
    }
    case "Sum": return inputs.length === 2 || inputs.length === 3 ? { outline: "circle", w: 40, h: 40, texts: [] } : box(["Σ"]);
    case "Product": return box(["×"]);
    case "Mux": case "Demux": return { outline: "bar", w: 10, h: Math.max(40, PORT_GAP * rows), texts: [] };
    case "Integrator": return { ...box(), fraction: ["1", "s"] };
    case "TransferFunction": {
      const fraction = ["num", "den"].map(name => shorten(polynomial(block, name), 28));
      return { ...box(fraction), texts: [], fraction };
    }
    case "Constant": return box([shorten(value(block, "value"), 20)]);
    default: return box(block.type in DRAWINGS ? [] : [shorten(block.type, 20)]);
  }
}

// Port positions relative to the block, and the direction (dx, dy) they face.
function portSpots({ outline, w, h }, count, output, flipped) {
  const turn = p => flipped ? { ...p, x: w - p.x, dx: -p.dx } : p;
  if (outline === "circle" && !output) {
    const left = { x: 0, y: h / 2, dx: -1, dy: 0 }, below = { x: w / 2, y: h, dx: 0, dy: 1 }, above = { x: w / 2, y: 0, dx: 0, dy: -1 };
    return (count === 2 ? [left, below] : [above, left, below]).map(turn);
  }
  return Array.from({ length: count }, (_, k) => turn({ x: output ? w : 0, y: h / 2 + (k - (count - 1) / 2) * PORT_GAP, dx: output ? 1 : -1, dy: 0 }));
}

// A sum with an input below has its name above, clear of the wire.
const nameIsAbove = (shape, ports) => shape.outline === "circle" && ports.inputs.length === 2;

export function boxOf(block) {
  const ports = portsOf(block), shape = form(block, ports), at = place(block.name);
  return { x: at.x, y: at.y, w: shape.w, h: shape.h, nameAbove: nameIsAbove(shape, ports) };
}

// Every port of a block, with its full name and position.
export function allPorts(block) {
  const ports = portsOf(block), shape = form(block, ports), at = place(block.name);
  return [[ports.inputs, false], [ports.outputs, true]].flatMap(([list, output]) => {
    const spots = portSpots(shape, list.length, output, !!at.flipped);
    return list.map((p, k) => ({ path: `${block.name}.${p.name}`, output, size: p.size, ...spots[k], x: at.x + spots[k].x, y: at.y + spots[k].y }));
  });
}

export function portPosition(block, name, output) {
  const found = allPorts(block).find(p => p.output === output && p.path === `${block.name}.${name}`);
  if (found) return found;
  // The port does not exist, so point at the middle of the side it would be on.
  const box = boxOf(block), right = output !== !!place(block.name).flipped;
  return { x: box.x + (right ? box.w : 0), y: box.y + box.h / 2, dx: right ? 1 : -1, dy: 0 };
}

function outlineOf({ outline, w, h }, flipped, attributes) {
  if (outline === "triangle") return svg("path", { d: flipped ? `M${w} 0L0 ${h / 2}L${w} ${h}Z` : `M0 0L${w} ${h / 2}L0 ${h}Z`, "stroke-linejoin": "round", ...attributes });
  if (outline === "circle") return svg("circle", { cx: w / 2, cy: h / 2, r: w / 2, ...attributes });
  return svg("rect", { width: w, height: h, ...attributes });
}

// The symbol alone, without position, name or port marks.
function symbol(block, shape, inputSpots, flipped) {
  const { outline, w, h, texts, fraction } = shape;
  const cx = outline === "triangle" ? w * (flipped ? 0.63 : 0.37) : w / 2, cy = h / 2;
  const parts = [outlineOf(shape, flipped, { class: "body" + (outline === "bar" ? " bar" : "") })];
  if (fraction) {
    const width = Math.min(w - 10, Math.max(...fraction.map(t => t.length)) * 6.6 + 6);
    parts.push(svg("text", { x: cx, y: cy - 9 }, fraction[0]), svg("text", { x: cx, y: cy + 10 }, fraction[1]),
      svg("path", { class: "line", d: `M${cx - width / 2} ${cy}h${width}` }));
  }
  if (texts[0]) parts.push(svg("text", { x: cx, y: cy, class: "Σ×".includes(texts[0]) ? "symbol" : null }, texts[0]));
  const drawing = DRAWINGS[block.type];
  if (drawing) parts.push(svg("g", { transform: `translate(${cx} ${cy})` },
    svg("path", { class: "axes", d: drawing[0] }), svg("path", { class: "line" + (block.type === "Scope" ? " screen" : ""), d: drawing[1] })));

  const signs = SIGNS[block.type] ? value(block, SIGNS[block.type]) : "";
  // A plain product needs no signs, only one that divides.
  if (block.type !== "Product" || signs.includes("/")) inputSpots.forEach((p, k) => {
    if (signs[k]) parts.push(svg("text", { class: "sign", x: p.x - p.dx * 9, y: p.y - p.dy * 9 }, SHOWN_SIGN[signs[k]] ?? signs[k]));
  });
  return parts;
}

// An open arrowhead marks a port with nothing connected to it.
function openPort({ x, y, dx, dy }, output) {
  const angle = Math.atan2(dy, dx) * 180 / Math.PI + (output ? 0 : 180);
  return svg("path", { class: "port", d: output ? "M1 -4L6 0L1 4" : "M-6 -4L-1 0L-6 4", transform: `translate(${x} ${y}) rotate(${angle})` });
}

export function drawBlock(block, wrong, connected) {
  const ports = portsOf(block), shape = form(block, ports), at = place(block.name), flipped = !!at.flipped;
  const { w, h, outline } = shape;
  const inputs = portSpots(shape, ports.inputs.length, false, flipped), outputs = portSpots(shape, ports.outputs.length, true, flipped);
  const open = (list, spots, output) => list.flatMap((p, k) => connected.has(`${block.name}.${p.name}`) ? [] : [openPort(spots[k], output)]);
  const name = outline !== "circle" ? { x: w / 2, y: h + 5 } : nameIsAbove(shape, ports) ? { x: w / 2, y: -16 } : { x: w / 2 + 6, y: h + 5, style: "text-anchor: start" };
  return svg("g", { class: ["block", wrong && "wrong", app.selection.has(block.name) && "selected"].filter(Boolean).join(" "),
      transform: `translate(${at.x} ${at.y})` },
    outlineOf(shape, flipped, { class: "halo" }),
    symbol(block, shape, inputs, flipped),
    open(ports.inputs, inputs, false), open(ports.outputs, outputs, true),
    svg("text", { class: "name", ...name }, (wrong ? "⚠ " : "") + block.name));
}

// A small picture of a block type for the library.
export function thumbnail(type) {
  const block = { name: "", type: type.name }, shape = form(block, type.ports);
  const inputs = portSpots(shape, type.ports.inputs.length, false, false), outputs = portSpots(shape, type.ports.outputs.length, true, false);
  return svg("svg", { class: "thumbnail", viewBox: `${shape.w / 2 - 38} ${shape.h / 2 - 27} 76 54`, "aria-hidden": "true" },
    svg("g", { class: "block" }, symbol(block, shape, inputs, false), inputs.map(p => openPort(p, false)), outputs.map(p => openPort(p, true))));
}
