// The "Trim and linearise" window. Its choices are part of the model, as `analysis`.
import { call } from "./api.js";
import { byId, html, toast } from "./dom.js";
import { allBlocks, app, edit, settled } from "./model.js";
import { responsePlots } from "./responses.js";
import { formatValue, parseValue } from "./values.js";

const dialog = byId("dialog");
const chosen = { kind: "bode" };        // which plot was last looked at

// Signals are named by the output that makes them. The ports of the whole model count too.
function signalNames() {
  const names = [];
  for (const { block, name } of allBlocks()) {
    for (const port of app.ports[name]?.outputs ?? []) names.push(`${name}.${port.name}`);
    if (block.type === "Outport" && !name.includes("/")) names.push(`${name}.in`);
  }
  return names;
}

export function openAnalysis(onProblems) {
  const saved = app.root.analysis ?? {};
  const list = value => Array.isArray(value) ? value : [];
  const signals = html("datalist", { id: "signal-names" }, signalNames().map(value => html("option", { value })));
  const blocks = html("datalist", { id: "block-names" }, [...allBlocks()].map(({ name }) => html("option", { value: name })));
  const button = (label, action, attributes = {}) => html("button", { type: "button", onclick: action, ...attributes }, label);

  // A list of signals, each with a value if `values` is given. There is always an empty row at the end.
  function table(title, help, entries, { values, options = "signal-names" } = {}) {
    const rows = html("div", { class: "rows" });
    const add = (name = "", value) => {
      const row = html("div", { class: "row" },
        html("input", { value: name, list: options, spellcheck: "false", autocomplete: "off", "aria-label": title, placeholder: options === "block-names" ? "block" : "signal", oninput: extend }),
        values && html("input", { class: "value", value: formatValue(value, "number"), spellcheck: "false", autocomplete: "off", "aria-label": `${title}: ${values}`, placeholder: values }),
        button("×", () => { row.remove(); extend(); }, { class: "remove", "aria-label": "Remove", title: "Remove" }));
      rows.append(row);
    };
    const extend = () => { if (!rows.lastElementChild || rows.lastElementChild.querySelector("input").value.trim()) add(); };
    for (const entry of entries) if (typeof entry === "string") add(entry); else add(entry?.signal, entry?.value);
    extend();
    const read = () => [...rows.children].flatMap(row => {
      const [name, value] = [...row.querySelectorAll("input")];
      name.classList.remove("wrong"); value?.classList.remove("wrong");
      if (!name.value.trim()) return [];
      if (!values) return [name.value.trim()];
      try {
        const number = parseValue(value.value, "number");
        return [{ signal: name.value.trim(), ...(number === undefined ? {} : { value: number }) }];
      } catch (error) {
        value.classList.add("wrong");
        throw new Error(`${name.value}: ${error.message}`);
      }
    });
    return { node: html("div", { class: "field" }, html("label", {}, title), html("small", {}, help), rows), read };
  }

  const seconds = (value, label) => html("input", { class: "seconds", value: value ?? 0, inputmode: "decimal", "aria-label": label });
  const readSeconds = input => {
    const value = Number(input.value);
    input.classList.toggle("wrong", !(value >= 0 && Number.isFinite(value) && input.value.trim()));
    if (input.classList.contains("wrong")) throw new Error("A time must be a number of seconds, 0 or more.");
    return value;
  };
  const free = table("Free signals", "Trim may choose these. A first guess is optional.", list(saved.free), { values: "first guess" });
  const targets = table("Targets", "Signals that must have a certain value.", list(saved.targets), { values: "value" });
  const moving = table("Moving", "Blocks whose state need not be steady, such as a distance flown.", list(saved.moving), { options: "block-names" });
  const time = seconds(saved.time, "Time at which to read the sources");
  const startThere = html("input", { type: "checkbox", id: "start-there", checked: app.root.simulation.from === "trim" });
  const inputs = table("Inputs", "Leave both lists empty to use the points marked on wires, or else the Inport and Outport blocks.", list(saved.inputs));
  const outputs = table("Outputs", "To mark a wire, right-click it in the diagram.", list(saved.outputs));
  const places = { trim: "At the trimmed point", start: "At the start", time: "After running for" };
  const at = html("select", { "aria-label": "Where to linearise" }, Object.entries(places).map(([value, text]) =>
    html("option", { value, selected: value === (saved.at ?? "trim") }, text)));
  const atTime = seconds(saved.at_time, "Seconds to run first");
  const after = html("span", {}, atTime, " s");
  const showTime = () => { after.hidden = at.value !== "time"; };
  at.addEventListener("change", showTime);
  showTime();
  const openLoop = html("input", { type: "checkbox", id: "open-loop", checked: saved.open_loop === true });
  let stepTime = saved.step_time ?? 0;
  const results = html("div", { id: "analysis-results", "aria-live": "polite" });

  function keep() {
    const choices = { free: free.read(), targets: targets.read(), moving: moving.read(), time: readSeconds(time),
      inputs: inputs.read(), outputs: outputs.read(), at: at.value, at_time: at.value === "time" ? readSeconds(atTime) : 0, open_loop: openLoop.checked, step_time: stepTime };
    // Only what differs from the default goes into the file.
    for (const [key, value] of Object.entries(choices)) if (!value || value.length === 0 || (key === "at" && value === "trim")) delete choices[key];
    edit((_, root) => {
      if (Object.keys(choices).length) root.analysis = choices; else delete root.analysis;
      if (startThere.checked) root.simulation.from = "trim"; else delete root.simulation.from;
    });
  }

  const say = (...nodes) => { results.replaceChildren(...nodes); results.scrollIntoView({ block: "nearest" }); };
  const complain = message => say(html("p", { class: "complaint", role: "alert" }, "⚠ " + message));

  async function analyse(action, show) {
    try { keep(); } catch (error) { return complain(error.message); }
    for (const b of actions) b.disabled = true;
    say(html("p", {}, "Working…"));
    try {
      await settled();
      const answer = await call(action, { document: app.root });
      if (answer.problems) {
        onProblems(answer.problems);
        complain(answer.problems.map(p => (p.blocks.length === 1 ? p.blocks[0] + ": " : "") + p.message).join(". "));
      } else if (answer.error) complain(answer.error);
      else {
        say(...show(answer));
        if (answer.not_set.length && app.sharesWorkspace) toast(`Not stored in the workspace: ${answer.not_set.join(", ")}. The name is already something else there.`, 8);
      }
    } catch (error) { complain(error.message); }
    for (const b of actions) b.disabled = false;
  }

  const grid = (headings, rows) => html("table", { class: "numbers" },
    html("thead", {}, html("tr", {}, headings.map(h => html("th", {}, h)))),
    html("tbody", {}, rows.map(row => html("tr", {}, row.map((cell, k) => html(k ? "td" : "th", {}, cell))))));
  const stored = names => app.sharesWorkspace && html("p", { class: "stored" }, `Stored in the Julia workspace as ${names}.`);

  const showTrim = answer => [html("h2", {}, "Trimmed point"),
    answer.free.length > 0 && grid(["Free signal", "Value"], answer.free.map(v => [v.name, v.value])),
    answer.states.length > 0 && grid(["State", "Value"], answer.states.map(v => [v.name, v.value])),
    stored("op")].filter(Boolean);
  function setStepTime(input) {
    const value = input.value.trim() === "" ? 0 : Number(input.value);
    input.classList.toggle("wrong", !(value >= 0 && Number.isFinite(value)));
    if (input.classList.contains("wrong")) return;
    stepTime = value;
    analyse("linearise", showLinear);
  }
  const showLinear = answer => {
    const labels = { A: [answer.states, answer.states], B: [answer.states, answer.inputs], C: [answer.outputs, answer.states], D: [answer.outputs, answer.inputs] };
    return [html("h2", {}, answer.period ? `Linear model, sampled every ${answer.period} s` : "Linear model"),
      ...answer.notes.map(note => html("p", { class: "note" }, "Note: " + note + ".")),
      responsePlots(answer.plots, answer.period, stepTime, chosen, setStepTime),
      answer.poles.length > 0 && html("p", {}, answer.stable ? "Stable: all poles are " + (answer.period ? "inside the unit circle." : "left of the imaginary axis.") : "Not stable."),
      answer.poles.length > 0 && grid(["Pole", "Frequency (rad/s)", "Damping"], answer.poles.map(p => [p.value, p.frequency, p.damping])),
      ...answer.matrices.map(m => grid([m.name, ...labels[m.name][1]], m.rows.map((row, k) => [labels[m.name][0][k], ...row]))),
      stored(at.value === "trim" ? "lin, and the trimmed point as op" : "lin")].filter(Boolean);
  };

  const actions = [button("Trim", () => analyse("trim", showTrim), { class: "primary" }), button("Linearise", () => analyse("linearise", showLinear), { class: "primary" })];
  const close = () => {
    try { keep(); } catch (error) { return complain(error.message); }
    dialog.close();
  };
  const form = html("form", { class: "analysis" }, signals, blocks,
    html("header", {}, "Trim and linearise", button("×", () => dialog.close(), { class: "close", "aria-label": "Close without keeping changes", title: "Close without keeping changes" })),
    html("div", { class: "columns" },
      html("fieldset", {}, html("legend", {}, "Trim: find a steady point"), free.node, targets.node, moving.node,
        html("p", {}, "Read the sources at ", time, " s"),
        html("p", {}, startThere, html("label", { for: "start-there" }, " Start each run from this point")), actions[0]),
      html("fieldset", {}, html("legend", {}, "Linearise: small changes about a point"), inputs.node, outputs.node,
        html("p", {}, at, " ", after),
        html("p", {}, openLoop, html("label", { for: "open-loop" }, " Cut the loop at the inputs (open loop)")), actions[1])),
    results,
    html("footer", {}, button("Close", close)));
  form.addEventListener("submit", event => event.preventDefault());     // Enter in a text box
  dialog.replaceChildren(form);
  dialog.showModal();
  free.node.querySelector("input").focus();
}
