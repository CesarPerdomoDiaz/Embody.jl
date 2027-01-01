// Changing settings in the panel on the right, with a real keyboard. Started by run.jl.
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const load = name => { try { return require(name); } catch { return null; } };
const { chromium } = load("playwright-core") ?? require("playwright");
const executablePath = process.env.BROWSER_PATH;
const browser = await chromium.launch(executablePath ? { executablePath } : process.env.CI ? { channel: "chrome" } : {});
const page = await browser.newPage({ viewport: { width: 1400, height: 900 } });
page.setDefaultTimeout(10000);
const errors = [];
page.on("pageerror", error => errors.push(error.message));
await page.goto(process.argv[2]);
await page.locator('.library-item[title^="Adds or subtracts"]').click();

const signs = page.locator('[data-key="set-signs"]'), hint = page.getByText("Press Enter to apply");
const inputs = () => page.evaluate(async () => { const { findBlock, portsOf } = await import("./model.js"); return portsOf(findBlock("sum")).inputs.length; });
// Julia tells which ports the block has, so they come a moment later.
async function haveInputs(count) {
  for (let tries = 0; tries < 100 && await inputs() !== count; tries++) await page.waitForTimeout(50);
  assert.equal(await inputs(), count);
}

async function check(name, action) {
  await action();
  assert.deepEqual(errors, [], name);
  console.log("  ✓ " + name);
}

await check("a value being typed waits for Enter, and the panel says so", async () => {
  assert.equal(await hint.count(), 0);
  await signs.click();
  await page.keyboard.press("End");
  await page.keyboard.type("+");
  assert.equal(await hint.count(), 1);
  assert.equal(await inputs(), 2);
});

await check("Enter gives a sum its third input", async () => {
  await page.keyboard.press("Enter");
  await haveInputs(3);
  assert.equal(await hint.count(), 0);
});

await check("leaving the box applies the value too", async () => {
  await signs.fill("++++");
  await page.keyboard.press("Tab");
  await haveInputs(4);
  assert.equal(await hint.count(), 0);
});

await check("Escape takes back what was typed", async () => {
  await signs.fill("+");
  assert.equal(await hint.count(), 1);
  await page.keyboard.press("Escape");
  assert.equal(await signs.inputValue(), "++++");
  assert.equal(await hint.count(), 0);
  assert.equal(await inputs(), 4);
});

await check("a wrong value is refused with a reason", async () => {
  await page.locator('[data-key="name"]').fill("1 2");
  await page.keyboard.press("Enter");
  assert.equal(await hint.count(), 0);
  assert.equal(await page.getByText("use letters, digits and _").count(), 1);
});

await check("the ripple of a filter is shown only for the types that use it", async () => {
  await page.locator('.library-item[title^="Smooths a signal, removing"]').click();
  const kind = page.locator('[data-key="set-kind"]'), ripple = page.locator('[data-key="set-ripple"]');
  await kind.waitFor();
  assert.equal(await ripple.count(), 0);
  await kind.selectOption("chebyshev");
  await ripple.waitFor();
  await ripple.fill("0.5");
  await page.keyboard.press("Enter");
  await kind.selectOption("bessel");
  await ripple.waitFor({ state: "detached" });
});

await check("and so does the dialog, which keeps the value", async () => {
  await page.evaluate(async () => {
    const [{ openDialog }, { app, findBlock }] = await Promise.all([import("./dialog.js"), import("./model.js")]);
    openDialog(findBlock([...app.selection][0]));
  });
  const kind = page.locator("#dialog-kind"), ripple = page.locator("#dialog-ripple");
  assert.equal(await ripple.isVisible(), false);
  await kind.selectOption("chebyshev");
  assert.equal(await ripple.isVisible(), true);
  assert.equal(await ripple.inputValue(), "0.5");
  if (process.env.PICTURE_FILTER) await page.screenshot({ path: process.env.PICTURE_FILTER });
  await page.locator("#dialog button.primary").click();
  await page.locator('[data-key="set-ripple"]').waitFor();
});

const LONG = "0.1615 / 6.2 * u - 0.0208 * u - 3.178 * sign(u) + 0.1615 / 6.2 * u^2";
const whole = locator => locator.evaluate(async node => {
  for (let k = 0; k < 3; k++) await new Promise(requestAnimationFrame);       // some browsers need a moment for it
  return node.scrollHeight <= node.clientHeight && node.scrollWidth <= node.clientWidth;
});
const formula = page.locator('[data-key="set-expression"]'), height = async locator => (await locator.boundingBox()).height;
const expression = () => page.evaluate(async () => { const { app, findBlock } = await import("./model.js"); return findBlock([...app.selection][0]).expression; });

// Julia checks a new value first.
async function haveExpression(wanted) {
  for (let tries = 0; tries < 100 && await expression() !== wanted; tries++) await page.waitForTimeout(50);
  assert.equal(await expression(), wanted);
}

await check("a long formula is shown on several lines", async () => {
  await page.locator('.library-item[title^="Computes a formula"]').click();
  await formula.waitFor();
  const before = await height(formula);
  await formula.fill(LONG);
  assert.ok(await height(formula) > before + 10);
  assert.ok(await whole(formula));
  await formula.press("Enter");
  await haveExpression(LONG);
  assert.equal(await formula.inputValue(), LONG);        // no new line
  assert.ok(await whole(formula));
});

await check("keys typed in a formula do not change the diagram", async () => {
  await formula.click();
  await page.keyboard.press("Control+End");
  await page.keyboard.type(" f/?");
  await page.keyboard.press("Backspace");
  assert.equal(await formula.inputValue(), LONG + " f/");
  await page.keyboard.press("Escape");
  assert.equal(await formula.inputValue(), LONG);
  assert.equal(await expression(), LONG);
});

await check("lines of a pasted formula are joined", async () => {
  await formula.fill("u +\n1");
  assert.equal(await formula.inputValue(), "u + 1");
  await formula.press("Escape");
});

await check("the dialog shows the whole formula too, and Enter closes it", async () => {
  await page.evaluate(async () => {
    const [{ openDialog }, { app, findBlock }] = await Promise.all([import("./dialog.js"), import("./model.js")]);
    openDialog(findBlock([...app.selection][0]));
  });
  const box = page.locator("#dialog-expression");
  assert.ok(await whole(box));
  await box.fill(LONG + " + 1");
  await box.press("Enter");
  await page.locator("dialog[open]").waitFor({ state: "detached" });
  await haveExpression(LONG + " + 1");
});

await check("the left edge of the panel changes its width", async () => {
  const panel = page.locator("#inspector"), edge = page.locator("#inspector-edge"), width = async () => (await panel.boundingBox()).width;
  const usual = await width(), tall = await height(formula);
  const { x, y, width: thickness } = await edge.boundingBox();
  await page.mouse.move(x + thickness / 2, y + 300);
  await page.mouse.down();
  await page.mouse.move(x - 100, y + 300);
  await page.mouse.move(x + thickness / 2 - 250, y + 300);
  await page.mouse.up();
  await page.mouse.move(x - 400, y + 300);
  assert.equal(await width(), usual + 250);
  assert.ok(await whole(formula));
  assert.ok(await height(formula) < tall);
  if (process.env.PICTURE_PANEL) await page.screenshot({ path: process.env.PICTURE_PANEL });
  await edge.press("ArrowRight");
  assert.equal(await width(), usual + 230);
  await page.locator("#toggle-inspector").click();
  assert.equal(await edge.isVisible(), false);
  await page.locator("#toggle-inspector").click();
  assert.equal(await width(), usual + 230);
  await edge.dblclick();
  assert.equal(await width(), usual);
});
await browser.close();
