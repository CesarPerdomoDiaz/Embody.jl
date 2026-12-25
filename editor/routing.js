// Right-angled wires. Each wire tries a set of simple shapes and takes the one
// that is shortest and straightest, and crosses the fewest blocks.

const STUB = 15;

const inside = (a, b, low, high) => Math.max(a, b) > low && Math.min(a, b) < high;

// Space to keep above and below a block, more on the side that has its name.
const above = box => box.nameAbove ? 20 : 4, below = box => box.nameAbove ? 4 : 20;

const crosses = (p, q, box) => inside(p.x, q.x, box.x - 4, box.x + box.w + 4) && inside(p.y, q.y, box.y - above(box), box.y + box.h + below(box));

function simplify(points) {
  const result = [];
  for (const p of points) {
    const a = result.at(-1), b = result.at(-2);
    if (a && a.x === p.x && a.y === p.y) continue;
    if (b && ((a.x === b.x && a.x === p.x) || (a.y === b.y && a.y === p.y))) result.pop();
    result.push(p);
  }
  return result;
}

export const segments = points => points.slice(1).map((q, k) => [points[k], q]);

// Whether two straight pieces lie on top of each other for some distance.
function overlap([a, b], [c, d]) {
  if (a.x === b.x && c.x === d.x && a.x === c.x) return inside(a.y, b.y, Math.min(c.y, d.y), Math.max(c.y, d.y));
  if (a.y === b.y && c.y === d.y && a.y === c.y) return inside(a.x, b.x, Math.min(c.x, d.x), Math.max(c.x, d.x));
  return false;
}

// Whether going from a port to `p` leaves in the direction the port faces.
const leaves = (port, p) => (p.x - port.x) * port.dx + (p.y - port.y) * port.dy > 0;

// Outputs face left or right; inputs can also face up or down.
export function route(from, to, boxes, others) {
  const start = { x: from.x + STUB * from.dx, y: from.y }, end = { x: to.x + STUB * to.dx, y: to.y + STUB * to.dy };
  const snap = v => Math.round(v / 5) * 5;
  const xs = new Set([start.x, end.x, snap((from.x + to.x) / 2)]), ys = new Set([snap((from.y + to.y) / 2)]);
  for (const b of boxes) {
    xs.add(b.x - 15).add(b.x + b.w + 15);
    // Two lanes on each side, so that wires going the same way need not overlap.
    const top = b.y - (b.nameAbove ? 25 : 15), bottom = b.y + b.h + (b.nameAbove ? 15 : 25);
    ys.add(top).add(top - 10).add(bottom).add(bottom + 10);
  }
  const shapes = [];
  if (to.dy === 0) {
    for (const x of xs) shapes.push([from, { x, y: from.y }, { x, y: to.y }, to]);
    for (const y of ys) shapes.push([from, start, { x: start.x, y }, { x: end.x, y }, end, to]);
  } else {
    shapes.push([from, { x: to.x, y: from.y }, to]);
    for (const x of xs) shapes.push([from, { x, y: from.y }, { x, y: end.y }, end, to]);
    for (const y of ys) shapes.push([from, start, { x: start.x, y }, { x: to.x, y }, to]);
  }

  let best, bestCost = Infinity;
  for (const shape of shapes) {
    if (!leaves(from, shape[1]) || !leaves(to, shape.at(-2))) continue;
    const points = simplify(shape);
    let cost = points.length * 25;
    for (const [p, q] of segments(points)) {
      cost += Math.abs(p.x - q.x) + Math.abs(p.y - q.y);
      if (cost >= bestCost) break;
      for (const box of boxes) if (crosses(p, q, box) && !atItsPort(p, q, box, from, to)) cost += 1000;
      for (const other of others) if (overlap([p, q], other)) cost += 300;
    }
    if (cost < bestCost) { best = points; bestCost = cost; }
  }
  return best ?? simplify([from, start, { x: start.x, y: end.y }, end, to]);
}

// The first and last pieces start on the edge of their own block, which is not a crossing.
function atItsPort(p, q, box, from, to) {
  const onEdge = port => port.x >= box.x && port.x <= box.x + box.w && port.y >= box.y && port.y <= box.y + box.h;
  return (p === from && onEdge(from) && leaves(from, q)) || (q === to && onEdge(to) && leaves(to, p));
}

// Points where wires from one output part ways: three or more directions meet.
export function branchPoints(paths) {
  const pieces = paths.flatMap(segments), found = new Map();
  for (const { x, y } of paths.flatMap(points => points.slice(1, -1))) {
    const directions = new Set();
    for (const [a, b] of pieces) {
      if (a.y === b.y && a.y === y && Math.min(a.x, b.x) <= x && Math.max(a.x, b.x) >= x) {
        if (Math.min(a.x, b.x) < x) directions.add("left");
        if (Math.max(a.x, b.x) > x) directions.add("right");
      }
      if (a.x === b.x && a.x === x && Math.min(a.y, b.y) <= y && Math.max(a.y, b.y) >= y) {
        if (Math.min(a.y, b.y) < y) directions.add("up");
        if (Math.max(a.y, b.y) > y) directions.add("down");
      }
    }
    if (directions.size > 2) found.set(`${x},${y}`, { x, y });
  }
  return [...found.values()];
}
