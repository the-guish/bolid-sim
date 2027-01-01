// Draws a stage on a 2D canvas: flat shapes seen from far away (no
// perspective), the furthest first.

import { add, cross, dot, rotate } from './maths.mjs';

const SIDES = 28; // of a cylinder
const LIGHT = [0.35, -0.55, 0.76];

// A shape's faces in its own frame: their corners, in order around them, and
// which way they look.
function faces(shape) {
  if (shape.box) {
    const [x, y, z] = shape.box;
    const face = (n, a, b) => ({ n, corners: [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([i, j]) => add(add([n[0] * x, n[1] * y, n[2] * z], a, i), b, j)) });
    return [1, -1].flatMap((s) => [
      face([s, 0, 0], [0, y, 0], [0, 0, z]),
      face([0, s, 0], [x, 0, 0], [0, 0, z]),
      face([0, 0, s], [x, 0, 0], [0, y, 0]),
    ]);
  }
  const [r, h] = shape.cylinder;
  const at = (i, z) => [r * Math.cos((2 * Math.PI * i) / SIDES), r * Math.sin((2 * Math.PI * i) / SIDES), z];
  const round = Array.from({ length: SIDES }, (_, i) => i);
  return [
    ...round.map((i) => {
      const n = at(i + 0.5, 0);
      return { n: [n[0] / r, n[1] / r, 0], corners: [at(i, -h), at(i + 1, -h), at(i + 1, h), at(i, h)], side: true };
    }),
    { n: [0, 0, 1], corners: round.map((i) => at(i, h)), end: true },
    { n: [0, 0, -1], corners: round.map((i) => at(i, -h)), end: true },
  ];
}

// A #rrggbb colour, darkened.
const shade = (colour, by) => `rgb(${[1, 3, 5].map((i) => Math.round(parseInt(colour.slice(i, i + 2), 16) * by)).join(' ')})`;

export class Picture {
  constructor(canvas) {
    this.canvas = canvas;
    this.pen = canvas.getContext('2d');
    this.made = new WeakMap(); // each shape's faces, made once
  }

  // The eye's axes from a view's yaw and pitch: right, up, and towards the eye.
  look({ yaw, pitch, centre, width }) {
    const [a, b] = [(yaw * Math.PI) / 180, (pitch * Math.PI) / 180];
    this.eye = [Math.cos(a) * Math.cos(b), Math.sin(a) * Math.cos(b), Math.sin(b)];
    this.right = [-Math.sin(a), Math.cos(a), 0];
    this.up = cross(this.eye, this.right);
    this.centre = centre;
    const { clientWidth: w, clientHeight: h } = this.canvas;
    this.zoom = Math.min(w / width, h / (width * 0.62)); // what is shown is 0.62 as tall as it is wide
  }

  // Where a point of the world falls on the canvas.
  place(p) {
    const d = add(p, this.centre, -1);
    return [this.canvas.clientWidth / 2 + this.zoom * dot(d, this.right), this.canvas.clientHeight / 2 - this.zoom * dot(d, this.up)];
  }

  // How near the eye a thing is. A wheel goes before or after its car's body
  // by the side it is on; the cabin, just after it.
  near({ p, beside }) {
    if (!beside) return dot(p, this.eye);
    return dot(beside.body.p, this.eye) + 1e-6 + 5 * beside.side * dot(rotate(beside.body.q, [0, 1, 0]), this.eye);
  }

  draw(stage, { trails, lines, grid, loads }, view) {
    const { canvas, pen } = this;
    const dense = window.devicePixelRatio || 1;
    const [w, h] = [Math.round(canvas.clientWidth * dense), Math.round(canvas.clientHeight * dense)];
    if (canvas.width !== w || canvas.height !== h) [canvas.width, canvas.height] = [w, h];
    this.look(view);
    const style = getComputedStyle(canvas);
    this.colour = (name) => style.getPropertyValue(`--${name}`).trim();
    pen.setTransform(dense, 0, 0, dense, 0, 0);
    pen.clearRect(0, 0, canvas.clientWidth, canvas.clientHeight);
    pen.lineJoin = 'round';
    if (grid) this.grid(grid, view);
    const order = [...stage.things].sort((a, b) => a.layer - b.layer || this.near(a) - this.near(b));
    const first = order.findIndex((t) => t.layer > 0);
    order.forEach((thing, i) => {
      if (i === first) this.paths(trails, lines); // over what is still, under what moves
      if (thing.shape.ball) this.ball(thing);
      else this.solid(thing);
    });
    for (const { p, load } of loads) {
      const from = add(p, [0, 0, 1.4]);
      this.line([from, add(from, [0, 0, load / 6000])], 'load', [], 9); // 6000 N to the metre
      this.line([add(from, [-0.15, 0, 0]), add(from, [0.15, 0, 0])], 'line', []);
    }
  }

  // The ground's squares around what is looked at.
  grid(size, { centre, width }) {
    const [x, y] = centre.map((n) => Math.round(n / size));
    const n = Math.ceil(width / size);
    for (let i = -n; i <= n; i++) {
      this.line([[(x + i) * size, (y - n) * size, 0], [(x + i) * size, (y + n) * size, 0]], 'grid', [], 1);
      this.line([[(x - n) * size, (y + i) * size, 0], [(x + n) * size, (y + i) * size, 0]], 'grid', [], 1);
    }
  }

  paths(trails, lines) {
    for (const line of lines) this.line(line, 'line', [6, 5]);
    for (const trail of trails) this.line(trail, 'trail', []);
  }

  line(points, colour, dashes, width = 2) {
    const { pen } = this;
    pen.beginPath();
    for (const p of points) pen.lineTo(...this.place(p));
    pen.setLineDash(dashes);
    pen.strokeStyle = this.colour(colour);
    pen.lineWidth = width;
    pen.stroke();
    pen.setLineDash([]);
  }

  solid({ shape, p, q, colour, marked }) {
    const { pen } = this;
    if (!this.made.has(shape)) this.made.set(shape, faces(shape));
    for (const { n, corners, side, end } of this.made.get(shape)) {
      const facing = rotate(q, n);
      if (dot(facing, this.eye) <= 1e-9) continue;
      pen.beginPath();
      for (const c of corners) pen.lineTo(...this.place(add(p, rotate(q, c))));
      pen.closePath();
      pen.fillStyle = shade(this.colour(colour), 1 - 0.3 * (1 - Math.max(0, dot(facing, LIGHT))));
      pen.fill();
      // A round side's faces get no edges, only a line of their own shade to
      // close the seams between them.
      if (side) pen.strokeStyle = pen.fillStyle;
      else pen.strokeStyle = this.colour('edge');
      pen.lineWidth = side ? 0.5 : 1;
      pen.stroke();
      // A line across an end, or two if it is `marked`, shows it turning.
      for (const i of end ? [0, marked ? SIDES / 4 : 0] : []) {
        this.line([corners[i], corners[i + SIDES / 2]].map((c) => add(p, rotate(q, c))), 'edge', []);
      }
    }
  }

  ball({ shape, p, q, colour }) {
    const { pen } = this;
    const r = shape.ball;
    const [x, y] = this.place(p);
    pen.beginPath();
    pen.arc(x, y, r * this.zoom, 0, 2 * Math.PI);
    pen.fillStyle = this.colour(colour);
    pen.fill();
    pen.strokeStyle = this.colour('edge');
    pen.lineWidth = 1;
    pen.stroke();
    // Two rings around it, on the side seen, show it rolling.
    for (const [a, b] of [[[1, 0, 0], [0, 0, 1]], [[0, 1, 0], [0, 0, 1]]]) {
      pen.beginPath();
      let drawn = false;
      for (let i = 0; i <= 48; i++) {
        const t = (i / 48) * 2 * Math.PI;
        const d = rotate(q, add([0, 0, 0], a, r * Math.cos(t)).map((n, k) => n + b[k] * r * Math.sin(t)));
        const seen = dot(d, this.eye) >= 0;
        if (seen) pen[drawn ? 'lineTo' : 'moveTo'](...this.place(add(p, d)));
        drawn = seen;
      }
      pen.stroke();
    }
  }
}
