// Bode and step plots of a linear model, in the "Trim and linearise" window.
import { html, svg } from "./dom.js";
import { drawChart, MOST_LINES, show } from "./plot.js";

const ALL = "";

// `chosen` remembers what was shown, for the next result. `setTime` asks for a step plot of
// that many seconds, or of a suitable length for nothing.
export function responsePlots(plots, period, stepTime, chosen, setTime) {
  const inputs = [...new Set(plots.curves.map(c => c.input))], outputs = name => plots.curves.filter(c => c.input === name).map(c => c.output);
  const legend = html("div", { class: "legend" }), charts = html("div", { class: "charts" });
  const readout = html("div", { class: "readout" });
  const pick = (label, onchange) => html("select", { "aria-label": label, onchange });
  const input = pick("Input to plot", () => { chosen.input = input.value; fillOutputs(); draw(); });
  const output = pick("Output to plot", () => { chosen.output = output.value; draw(); });
  const option = (value, text, selected) => html("option", { value, selected }, text);
  input.append(...inputs.map(name => option(name, name, name === chosen.input)));
  function fillOutputs() {
    const names = outputs(input.value);
    output.replaceChildren(...names.map(name => option(name, name, name === chosen.output)),
      ...(names.length > 1 ? [option(ALL, "All outputs", chosen.output === ALL)] : []));
  }
  fillOutputs();

  const tab = (kind, text) => html("button", { type: "button", onclick: () => { chosen.kind = kind; draw(); } }, text);
  const tabs = { bode: tab("bode", "Bode"), step: tab("step", "Step") };
  const time = html("input", { class: "seconds", id: "step-time", value: stepTime || "", inputmode: "decimal", placeholder: show(plots.time.at(-1)), title: "Leave empty for a suitable time",
    onchange: () => setTime(time) });
  const timeField = html("span", {}, html("label", { for: "step-time" }, "Length "), time, " s");

  function draw() {
    const bode = chosen.kind !== "step";
    tabs.bode.setAttribute("aria-pressed", bode);
    tabs.step.setAttribute("aria-pressed", !bode);
    timeField.hidden = bode;
    const curves = plots.curves.filter(c => c.input === input.value && (output.value === ALL || c.output === output.value));
    const shown = curves.slice(0, MOST_LINES), values = shown.map(() => html("strong", {}));
    legend.replaceChildren(...shown.map((c, k) => html("span", {},
      html("span", { class: "key", style: `border-top: 3px ${k < 4 ? "solid" : "dashed"} var(--s${k + 1})` }), c.output, " ", values[k])),
      ...(curves.length > shown.length ? [html("span", {}, `Showing ${MOST_LINES} of ${curves.length} outputs`)] : []));
    const chart = (name, height) => svg("svg", { class: "plot-svg", style: `height: ${height}px`, role: "img", "aria-label": `${name} from ${input.value} to ${shown.map(c => c.output).join(", ")}` });
    const lines = key => shown.map(c => ({ values: c[key] }));
    if (bode) {
      const top = chart("Magnitude", 170), bottom = chart("Phase", 180);
      charts.replaceChildren(top, bottom);
      // The two share a crosshair.
      const points = [];
      const read = k => {
        points.forEach(point => point(k));
        readout.textContent = k === undefined ? "Point at the plot to read values" : `${show(plots.frequency[k])} rad/s`;
        shown.forEach((c, i) => { values[i].textContent = k === undefined ? "" : `${show(c.magnitude[k])} dB, ${show(c.phase[k])}°`; });
      };
      points.push(drawChart(top, plots.frequency, lines("magnitude"), read, { log: true, xLabel: "", yLabel: "Magnitude (dB)" }),
        drawChart(bottom, plots.frequency, lines("phase"), read, { log: true, xLabel: "Frequency (rad/s)", yLabel: "Phase (°)", steps: [5, 15, 30, 45, 90, 180, 360] }));
    } else {
      const only = chart("Step response", 350);
      charts.replaceChildren(only);
      drawChart(only, plots.time, lines("step"), (k = plots.time.length - 1) => {
        readout.textContent = `T = ${show(plots.time[k])} s`;
        shown.forEach((c, i) => { values[i].textContent = show(c.step[k]); });
      }, { yLabel: "Change for a step of 1", stairs: period > 0 });
    }
  }
  new ResizeObserver(draw).observe(charts);      // also draws it the first time it is on screen
  return html("section", { class: "responses", "aria-label": "Plots of the linear model" },
    html("div", { class: "bar" }, html("span", { class: "tabs", role: "group", "aria-label": "Plot" }, tabs.bode, tabs.step),
      html("label", {}, "From ", input), html("label", {}, "to ", output), timeField),
    html("div", { class: "screen-area" }, legend, charts, readout),
    plots.total > plots.curves.length && html("p", { class: "note" }, `Only the first ${plots.curves.length} of ${plots.total} pairs of an input and an output can be plotted here.`));
}
