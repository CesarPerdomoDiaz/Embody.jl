const SVG = "http://www.w3.org/2000/svg";

function fill(node, attributes, children) {
  for (const [key, value] of Object.entries(attributes || {})) {
    if (key.startsWith("on")) node.addEventListener(key.slice(2), value);
    else if (value === true) node.setAttribute(key, "");
    else if (value !== false && value != null) node.setAttribute(key, value);
  }
  node.append(...children.flat().filter(child => child != null && child !== false));
  return node;
}

// Children are nodes or plain text, so names from a model file can never become HTML.
export const html = (tag, attributes, ...children) => fill(document.createElement(tag), attributes, children);
export const svg = (tag, attributes, ...children) => fill(document.createElementNS(SVG, tag), attributes, children);
// A text box that becomes taller when its text needs more lines. Like in other text boxes, Enter applies the text.
const GROWS = CSS.supports("field-sizing", "content");      // the browser does it, as style.css asks
function tallBox(value, attributes) {
  const node = html("textarea", { rows: 1, ...attributes });
  node.value = value;
  const fit = () => { node.style.height = "auto"; node.style.height = `${node.scrollHeight + 2}px`; };
  node.addEventListener("input", () => {
    if (/[\r\n]/.test(node.value)) {           // pasted
      const at = node.selectionStart;
      node.value = node.value.replace(/[\r\n]/g, " ");
      node.setSelectionRange(at, at);
    }
    if (!GROWS) fit();
  });
  node.addEventListener("keydown", event => {
    if (event.key !== "Enter" || event.isComposing) return;
    event.preventDefault();
    node.dispatchEvent(new Event("change", { bubbles: true }));
    node.form?.requestSubmit();
  });
  if (!GROWS) {
    node.addEventListener("blur", fit);
    let width = 0;
    new ResizeObserver(() => { if (node.clientWidth !== width) { width = node.clientWidth; requestAnimationFrame(fit); } }).observe(node);
  }
  return node;
}

// A text box, or a list when there are options to choose from. With `tall`, all of a long text is shown.
export const control = (value, options, attributes, tall = false) => !options?.length ? tall ? tallBox(value, attributes) : html("input", { value, ...attributes })
  : html("select", attributes, [...new Set([...options, value])].map(o => html("option", { value: o, selected: o === value }, o)));
export const byId = id => document.getElementById(id);

let hideTimer;
export function toast(message, seconds = 3.5) {
  const node = byId("toast");
  node.textContent = message;
  node.classList.add("shown");
  clearTimeout(hideTimer);
  hideTimer = setTimeout(() => node.classList.remove("shown"), seconds * 1000);
}
