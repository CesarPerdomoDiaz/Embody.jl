// Importing a Simulink® model with the file window of the browser. Started by run.jl.
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const load = name => { try { return require(name); } catch { return null; } };
const { chromium } = load("playwright-core") ?? require("playwright");
const [url, file, parameters] = process.argv.slice(2);
const executablePath = process.env.BROWSER_PATH;
const browser = await chromium.launch(executablePath ? { executablePath } : process.env.CI ? { channel: "chrome" } : {});
const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
const errors = [];
page.on("pageerror", error => errors.push(error.message));
// A test cannot use the file window of the system, so take the way for browsers without it.
await page.addInitScript(() => { delete window.showOpenFilePicker; delete Window.prototype.showOpenFilePicker; });
await page.goto(url);
await page.waitForSelector(".library-item");
await page.waitForTimeout(500);

const state = () => page.evaluate(async () => {
  const { app, isDirty } = await import("./model.js");
  return { name: app.root.name, blocks: app.root.blocks.length, variables: app.root.variables, path: app.path, selection: [...app.selection], dirty: isDirty() };
});

// Cancel leaves the model as it is.
await page.setInputFiles("#file-input", file);
await page.waitForSelector("#dialog .import", { timeout: 60000 });
await page.click("text=Cancel");
assert.equal((await state()).name, "untitled");

await page.setInputFiles("#file-input", file);
await page.waitForSelector("#dialog .import");
if (process.env.PICTURE_IMPORT) await page.screenshot({ path: process.env.PICTURE_IMPORT + "-values.png" });
assert.deepEqual(await page.$$eval("#dialog label", labels => labels.map(label => label.textContent)), ["DEN", "K", "MODE"]);

// The values of a script. One of them depends on a variable that has to be typed first.
const values = () => page.$$eval("#dialog .field input", inputs => inputs.map(input => input.value));
await page.setInputFiles("#parameter-file", parameters);
await page.waitForFunction(() => /1 of 3 values are from params.m/.test(document.querySelector("#dialog .summary").textContent));
assert.deepEqual(await values(), ["", "1.5", ""]);
assert.match(await page.textContent("#dialog .field:has(#value-DEN) .remark"), /line 2.*`MODE`/);
if (process.env.PICTURE_IMPORT) await page.screenshot({ path: process.env.PICTURE_IMPORT + "-file.png" });
await page.fill("#value-MODE", "1");
await page.setInputFiles("#parameter-file", parameters);
await page.waitForFunction(() => /2 of 3 values/.test(document.querySelector("#dialog .summary").textContent));
assert.deepEqual(await values(), ["[2.0, 1.0]", "1.5", "1"]);
// A value from an earlier reading does not stay when the script no longer gives it.
await page.fill("#value-MODE", "2");
await page.setInputFiles("#parameter-file", parameters);
await page.waitForFunction(() => /1 of 3 values/.test(document.querySelector("#dialog .summary").textContent));
assert.deepEqual(await values(), ["", "1.5", "2"]);
console.log("  ✓ a MATLAB script gives the values of variables");

await page.click("#dialog .primary");
await page.waitForFunction(() => /Still without a value: DEN/.test(document.querySelector("#dialog .complaint").textContent));
await page.fill("#value-DEN", "eye(2)");
await page.click("#dialog .primary");
await page.waitForFunction(() => /`DEN`.*`eye`/.test(document.querySelector("#dialog .complaint").textContent));
await page.fill("#value-DEN", "[2 1]");
await page.click("#dialog .primary");
await page.waitForSelector("#import-report:not([hidden])");
assert.equal(await page.evaluate(() => document.querySelector("#dialog").open), false);
const imported = await state();
assert.equal(imported.name, "winch");
assert.ok(imported.dirty);
assert.deepEqual(imported.variables, { DEN: [2, 1], K: 1.5, MODE: 2 });
console.log("  ✓ a Simulink model opens once its variables have values");

const report = await page.textContent("#import-report");
assert.match(report, /7 blocks converted/);
assert.match(report, /wind field.*not supported/);
assert.match(report, /last.*not connected/);
await page.click("#import-report >> text=the air/wind field");
const chosen = await state();
assert.deepEqual([chosen.path, chosen.selection], [["the_air"], ["wind_field"]]);
await page.click("#import-report >> text=last");
assert.deepEqual((await state()).selection, ["last"]);
await page.waitForTimeout(1500);
if (process.env.PICTURE_IMPORT) await page.screenshot({ path: process.env.PICTURE_IMPORT + "-report.png" });
await page.click("#import-report .close");
assert.ok(await page.isHidden("#import-report"));
console.log("  ✓ and the report leads to the blocks that were not converted");

// A variable gets another name in formulas, too, but not one that means something else there.
const formula = () => page.evaluate(async () => {
  const { app } = await import("./model.js");
  return [app.root.blocks.find(block => block.name === "friction").expression, Object.keys(app.root.variables).sort().join()];
});
await page.keyboard.press("Escape");
await page.evaluate(async () => { const { app } = await import("./model.js"); app.selection.clear(); app.onChange(); });
assert.deepEqual(await formula(), ["K * u + exp(MODE)", "DEN,K,MODE"]);
const rename = async (from, to) => { await page.fill(`[data-key="var-name-${from}"]`, to); await page.keyboard.press("Enter"); };
await rename("K", "u");
await page.waitForSelector("text=already means something else in the formula of friction");
assert.deepEqual(await formula(), ["K * u + exp(MODE)", "DEN,K,MODE"]);
await rename("K", "RATIO");
assert.deepEqual(await formula(), ["RATIO * u + exp(MODE)", "DEN,MODE,RATIO"]);
await page.waitForTimeout(1000);                       // for the check of the new model
assert.deepEqual(await page.evaluate(async () => (await import("./model.js")).app.problems.map(problem => problem.message)), []);
console.log("  ✓ a renamed variable is renamed in formulas");

assert.deepEqual(errors, []);
await browser.close();
