// The model being edited, with undo. It has the same layout as a model file.
import { call } from "./api.js";

export const app = {
  doc: emptyDocument(),
  library: new Map(),       // type name => its description
  ports: {},                // block name => { inputs, outputs }
  problems: [],             // from the last check or run
  workspace: [],            // variables of the Julia workspace: { name, value }
  sharesWorkspace: false,
  selection: new Set(),     // block names
  wire: null,               // selected wire, named by the input it feeds
  onChange: () => {},       // redraw everything
};

export function emptyDocument() {
  return { name: "untitled", simulation: { stop: 10 }, variables: {}, blocks: [], connections: [], layout: {} };
}

export const findBlock = name => app.doc.blocks.find(b => b.name === name);
export const typeOf = block => app.library.get(block.type);
export const place = name => app.doc.layout[name] ??= { x: 0, y: 0 };
export const portsOf = block => app.ports[block.name] ?? typeOf(block)?.ports ?? { inputs: [], outputs: [] };
export const split = path => { const k = path.indexOf("."); return [path.slice(0, k), path.slice(k + 1)]; };
export const settingValue = (block, setting) => block[setting.name] ?? setting.default;

// ---- History ----

let past = [], future = [], saved = JSON.stringify(app.doc);
const snapshot = () => JSON.stringify(app.doc);
export const canUndo = () => past.length > 0;
export const canRedo = () => future.length > 0;
export const isDirty = () => snapshot() !== saved;
export const markSaved = (text = snapshot()) => { saved = text; app.onChange(); };
export { snapshot };

// Make one undoable change. Returns whether anything changed.
export function edit(change) {
  const before = snapshot();
  change(app.doc);
  return commit(before);
}

// Finish a change made gradually, such as a drag, that began at `before`.
export function commit(before) {
  if (snapshot() === before) return false;
  past.push(before);
  if (past.length > 200) past.shift();
  future = [];
  changed();
  return true;
}

function travel(from, to) {
  if (from.length === 0) return;
  to.push(snapshot());
  app.doc = JSON.parse(from.pop());
  changed();
}
export const undo = () => travel(past, future);
export const redo = () => travel(future, past);

export function replaceDocument(doc) {
  app.doc = { ...emptyDocument(), ...doc };
  past = []; future = [];
  app.ports = {};
  app.selection.clear();
  app.wire = null;
  const lost = tidyDocument(app.doc);
  arrange(app.doc);
  changed();
  saved = snapshot();
  return lost;
}

// Leave out entries the editor cannot show. Returns how many.
function tidyDocument(doc) {
  const names = new Set();
  const count = () => doc.blocks.length + doc.connections.length;
  for (const key of ["blocks", "connections"]) if (!Array.isArray(doc[key])) doc[key] = [];
  for (const key of ["simulation", "variables", "layout"]) {
    if (typeof doc[key] !== "object" || Array.isArray(doc[key])) doc[key] = {};
  }
  const before = count();
  doc.blocks = doc.blocks.filter(b => typeof b?.name === "string" && typeof b.type === "string"
    && !names.has(b.name) && names.add(b.name));
  doc.connections = doc.connections.filter(c => typeof c?.from === "string" && typeof c.to === "string");
  return before - count();
}

function changed() {
  const names = new Set(app.doc.blocks.map(b => b.name));
  for (const name of app.selection) if (!names.has(name)) app.selection.delete(name);
  for (const name of Object.keys(app.doc.layout)) if (!names.has(name)) delete app.doc.layout[name];
  if (!app.doc.connections.some(c => c.to === app.wire)) app.wire = null;
  app.onChange();
  scheduleCheck();
}

// ---- Checking, done by Julia so that the rules exist only once ----

let checkTimer, checkNumber = 0;
let lastRun = { number: -1, problems: [] };

// Show what a run found. It stays until the model changes, even if a check of the
// same model finishes later, because a run also reports unfinished work.
export function setRunProblems(problems) {
  lastRun = { number: checkNumber, problems };
  app.problems = problems;
}

function scheduleCheck() {
  clearTimeout(checkTimer);
  checkNumber++;
  checkTimer = setTimeout(check, 60);
}

// Also called when only the Julia workspace may have changed.
export async function check() {
  const number = checkNumber;
  try {
    const answer = await call("check", { document: app.doc });
    if (number !== checkNumber) return;     // the model has changed since
    Object.assign(app.ports, answer.blocks);
    if (JSON.stringify(answer.workspace) !== JSON.stringify(app.workspace)) lastRun.number = -1;
    app.workspace = answer.workspace;
    app.sharesWorkspace = answer.shares_workspace;
    app.problems = lastRun.number === number ? lastRun.problems : answer.problems.filter(p => p.level === "error");
  } catch (error) {
    app.problems = [{ level: "error", message: error.message, blocks: [], connection: null }];
  }
  app.onChange();
}

// The workspace variables this model uses. Its own variables come first.
export function usedFromWorkspace() {
  const wanted = new Set(app.doc.blocks.flatMap(b => Object.values(b).map(v => v?.param)));
  return app.workspace.filter(v => wanted.has(v.name) && !(v.name in app.doc.variables));
}

// ---- Changes to the model ----

export function freeName(wanted, taken = new Set(app.doc.blocks.map(b => b.name))) {
  if (!taken.has(wanted)) return wanted;
  const stem = wanted.replace(/\d+$/, "") || "block";
  let k = 2;
  while (taken.has(stem + k)) k++;
  return stem + k;
}

export function addBlock(type, x, y) {
  const name = freeName(type.replace(/(?<=[a-z])(?=[A-Z])/g, "_").toLowerCase());
  app.selection = new Set([name]);
  app.wire = null;
  edit(doc => {
    doc.blocks.push({ name, type });
    doc.layout[name] = { x, y };
  });
  return name;
}

// An input has one source, so a new wire replaces the old one.
export function connect(from, to) {
  const replaced = app.doc.connections.some(c => c.to === to && c.from !== from);
  app.selection.clear();
  app.wire = to;
  edit(doc => {
    if (doc.connections.some(c => c.to === to && c.from === from)) return;
    doc.connections = doc.connections.filter(c => c.to !== to);
    doc.connections.push({ from, to });
  });
  return replaced;
}

export function deleteSelection() {
  const gone = app.selection;
  edit(doc => {
    doc.blocks = doc.blocks.filter(b => !gone.has(b.name));
    doc.connections = doc.connections.filter(c => c.to !== app.wire
      && !gone.has(split(c.from)[0]) && !gone.has(split(c.to)[0]));
  });
}

export function rename(from, to) {
  if (app.selection.delete(from)) app.selection.add(to);
  if (app.ports[from]) app.ports[to] = app.ports[from];
  delete app.ports[from];
  edit(doc => {
    findBlock(from).name = to;
    doc.layout[to] = doc.layout[from];
    delete doc.layout[from];
    const move = path => split(path)[0] === from ? to + path.slice(from.length) : path;
    for (const c of doc.connections) { c.from = move(c.from); c.to = move(c.to); }
  });
}

// Changing a setting can remove ports, such as an input of a Sum. Wires to those
// ports go too, as part of the same undo step. `values` maps settings to values,
// with undefined for the default. Resolves to what is now wrong with the block.
let settingChange = Promise.resolve([]);
export const settled = () => settingChange;      // wait for this before using the model
export function changeSettings(name, values) {
  settingChange = settingChange.then(() => applySettings(name, values));
  return settingChange;
}

async function applySettings(name, values) {
  if (!findBlock(name)) return [];
  const set = block => {
    for (const [setting, value] of Object.entries(values)) {
      if (value === undefined) delete block[setting]; else block[setting] = value;
    }
  };
  const trial = structuredClone(app.doc);
  set(trial.blocks.find(b => b.name === name));
  let ports, problems = [];
  try {
    const answer = await call("check", { document: trial });
    ports = answer.blocks[name];
    problems = answer.problems.filter(p => p.level === "error" && p.blocks.includes(name)).map(p => p.message);
  } catch { /* the normal check after the edit reports this */ }
  if (!findBlock(name)) return [];
  edit(doc => {
    set(findBlock(name));
    if (!ports) return;                    // the value is wrong; keep the wires while it is fixed
    app.ports[name] = ports;
    const exists = (path, list) => split(path)[0] !== name || list.some(p => p.name === split(path)[1]);
    doc.connections = doc.connections.filter(c => exists(c.from, ports.outputs) && exists(c.to, ports.inputs));
  });
  return problems;
}

export function flipSelection() {
  edit(() => {
    for (const name of app.selection) {
      const at = place(name);
      if (at.flipped) delete at.flipped; else at.flipped = true;
    }
  });
}

let clipboard = null;
export function copySelection() {
  if (app.selection.size === 0) return false;
  const chosen = app.selection;
  clipboard = structuredClone({
    blocks: app.doc.blocks.filter(b => chosen.has(b.name)),
    connections: app.doc.connections.filter(c => chosen.has(split(c.from)[0]) && chosen.has(split(c.to)[0])),
    layout: Object.fromEntries([...chosen].map(name => [name, place(name)])),
  });
  return true;
}

export function paste() {
  if (!clipboard) return;
  const taken = new Set(app.doc.blocks.map(b => b.name)), names = {};
  for (const b of clipboard.blocks) taken.add(names[b.name] = freeName(b.name, taken));
  const move = path => { const [block, port] = split(path); return names[block] + "." + port; };
  app.selection = new Set(Object.values(names));
  app.wire = null;
  for (const at of Object.values(clipboard.layout)) { at.x += 30; at.y += 30; }
  const copy = structuredClone(clipboard);
  edit(doc => {
    for (const b of copy.blocks) {
      doc.layout[names[b.name]] = copy.layout[b.name];
      if (app.ports[b.name]) app.ports[names[b.name]] = app.ports[b.name];
      doc.blocks.push({ ...b, name: names[b.name] });
    }
    for (const c of copy.connections) doc.connections.push({ from: move(c.from), to: move(c.to) });
  });
}

// Give a position to blocks without one, such as a model saved from Julia code:
// in columns, each block to the right of what feeds it.
function arrange(doc) {
  const known = new Set(doc.blocks.map(b => b.name));
  for (const [name, at] of Object.entries(doc.layout)) {
    if (!known.has(name) || !Number.isFinite(at?.x) || !Number.isFinite(at?.y)) delete doc.layout[name];
  }
  const lost = doc.blocks.filter(b => !doc.layout[b.name]);
  if (lost.length === 0) return;
  const sources = name => doc.connections.filter(c => split(c.to)[0] === name).map(c => split(c.from)[0]);
  const column = new Map(), active = new Set();
  const depth = name => {
    if (column.has(name)) return column.get(name);
    if (active.has(name) || !known.has(name)) return -1;    // a feedback wire
    active.add(name);
    const value = 1 + Math.max(-1, ...sources(name).map(depth));
    active.delete(name);
    column.set(name, value);
    return value;
  };
  const starts = lost.filter(b => sources(b.name).length === 0);
  for (const b of [...starts, ...lost]) depth(b.name);
  const placed = Object.values(doc.layout);
  const top = placed.length ? Math.max(...placed.map(at => at.y)) + 120 : 60;
  const rows = {};
  for (const b of lost) {
    const k = column.get(b.name) ?? 0;
    rows[k] = (rows[k] ?? -1) + 1;
    doc.layout[b.name] = { x: 60 + 150 * k, y: top + 90 * rows[k] };
  }
}
