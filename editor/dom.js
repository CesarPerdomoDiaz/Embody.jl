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
// A text box, or a list when there are options to choose from.
export const control = (value, options, attributes) => !options?.length ? html("input", { value, ...attributes })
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
