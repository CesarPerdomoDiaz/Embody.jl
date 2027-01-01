// Setting values as people type them, and as model files store them.

export const NAME = /^[\p{L}_][\p{L}\p{N}_]*$/u;
const SPECIAL = ["inf", "-inf", "nan"];   // JSON has no infinity, so it travels as text

function parseOne(text) {
  const lower = text.toLowerCase();
  if (SPECIAL.includes(lower)) return lower;
  const value = text === "" ? NaN : Number(text);
  if (!Number.isFinite(value)) throw new Error(`"${text}" is not a number`);
  return value;
}

// "2", "[1, 2, 3]" or, for a matrix, "[1, 2; 3, 4]".
function parseNumber(text) {
  if (!text.startsWith("[")) return parseOne(text);
  if (!text.includes("]")) throw new Error("a closing ] is missing");
  if (!text.endsWith("]")) throw new Error("only calculations can follow a ]");
  const rows = text.slice(1, -1).split(";").map(row => row.trim().split(/[\s,]+/).filter(Boolean).map(parseOne));
  if (rows.some(row => row.length === 0)) throw new Error("a row is empty");
  if (rows.some(row => row.length !== rows[0].length)) throw new Error("rows must have equal length");
  return rows.length === 1 ? rows[0] : rows;
}

function parseSize(text) {
  if (text === "scalar" || text === "[]") return [];
  const sizes = text.replace(/^\[|\]$/g, "").trim().split(/\s*[x×,]\s*|\s+/).map(Number);
  if (sizes.length > 2 || sizes.some(n => !Number.isInteger(n) || n < 1)) throw new Error('write a size as 3, or [3, 3]');
  return sizes;
}

function parseParts(text) {
  if (/^\d+$/.test(text)) return Number(text);
  try {
    const list = JSON.parse(text);
    if (Array.isArray(list)) return list;
  } catch { /* explained below */ }
  throw new Error("write a count such as 3, or sizes such as [[3], []]");
}

// "mass = 5, K = Kp, A = [1, 2]"
function parseVariables(text) {
  const result = {};
  for (const part of text.split(/,(?![^[]*\])/).filter(part => part.trim())) {
    const [, name, value] = part.match(/^([^=]*)=(.*)$/s) ?? [];
    if (!NAME.test(name?.trim() ?? "") || !value.trim()) throw new Error("write names and values such as mass = 5, K = Kp");
    result[name.trim()] = parseValue(value, "number");
  }
  return result;
}

export const placeholder = setting => setting.kind === "size" ? (setting.default === null ? "automatic" : "scalar") : "";

// Returns undefined for a blank, meaning "use the default".
export function parseValue(text, kind) {
  text = text.trim();
  if (text === "") return undefined;
  if (["text", "choice", "function"].includes(kind)) return text;
  if (kind === "size") return parseSize(text);
  if (kind === "parts") return parseParts(text);
  if (kind === "variables") return parseVariables(text);
  if (NAME.test(text) && !SPECIAL.includes(text.toLowerCase())) return { param: text };
  try {
    return parseNumber(text);
  } catch (error) {
    // Anything with a name or an operator in it is an expression, which Julia reads.
    if (/[\p{L}*/+^()]/u.test(text.replace(/\d[eE][-+]?\d/g, "")) || /[\d.\s]-|\]\s*['-]/.test(text) && text.split("[").length === text.split("]").length) return { expr: text };
    throw error;
  }
}

export function formatValue(value, kind) {
  if (value == null) return "";
  if (kind === "variables") return Object.entries(value).map(([name, v]) => `${name} = ${formatValue(v)}`).join(", ");
  if (Array.isArray(value)) {
    if (kind === "parts") return JSON.stringify(value);
    if (kind === "size") return value.length === 0 ? "" : value.length === 1 ? String(value[0]) : `[${value.join(", ")}]`;
    const matrix = Array.isArray(value[0]);
    return "[" + (matrix ? value.map(row => row.join(", ")).join("; ") : value.join(", ")) + "]";
  }
  if (typeof value === "object") return value.param ?? value.expr ?? "?";
  return String(value);
}

// Formulas, matrices and lists of variables can need several lines.
export const canBeLong = setting => ["number", "variables"].includes(setting.kind) || setting.name === "expression";
