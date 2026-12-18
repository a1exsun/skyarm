// Probe page logic without a DOM: the plan, the belt clock and the log rows. No window or server.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { entry, geometry, KEYS, LANE, laneX, PX_PER_M, plan, STAGE } from "./probe.js";

// Same seed, same stations: the observer redraws exactly what Skydive saw.
assert.deepEqual(plan(7), plan(7));
assert.notDeepEqual(plan(7), plan(8));
const stations = plan(12345);
assert.deepEqual(
  stations.map((s) => s.id),
  ["click", "double", "right", "drag", "line", "scroll", "type", "keys", "moving", "read"],
);
assert.deepEqual(
  stations[0].tasks.map((t) => t.size),
  [40, 20, 10, 5],
);
for (const t of stations[0].tasks) {
  assert.ok(t.tx >= t.size && t.tx <= STAGE.w - t.size && t.ty >= t.size && t.ty <= STAGE.h - t.size);
}
const scroll = stations[5].tasks[0];
assert.ok(scroll.index >= 180 && scroll.items.length === 300 && scroll.guide.includes(scroll.items[scroll.index]));
for (const r of stations[9].tasks[0].rows) assert.match(r.text, /^SA[0-9]{8}$/);

// Esc twice stops Skydive: nothing on the page may ask for it.
assert.ok(!KEYS.includes("Escape"));
const source = readFileSync(new URL("./probe.js", import.meta.url), "utf8");
const html = readFileSync(new URL("./probe.html", import.meta.url), "utf8");
const guides = stations.flatMap((s) => s.tasks.map((t) => t.guide)).join(" ");
for (const text of [guides, html]) assert.doesNotMatch(text, /Esc|退出键/i);
assert.match(source, /contextmenu"\) e\.preventDefault\(\)/);

// Belt speeds at the J02 feed_top image scale (1280 px over 2 * 1.4 m * tan 22.5 deg).
assert.ok(Math.abs(PX_PER_M - 689.8) < 0.1);
const move = { ...stations[8].tasks[1], t0: 1000 };
assert.equal(move.speed, 0.3);
assert.equal(laneX(move, 1000), LANE.x + move.x0);
const later = laneX(move, 3000);
const travelled = (later - LANE.x - move.x0 + LANE.w) % LANE.w;
assert.ok(Math.abs(travelled - ((2 * 0.3 * PX_PER_M) % LANE.w)) < 1e-6);
assert.ok(laneX(move, 1e7) >= LANE.x && laneX(move, 1e7) < LANE.x + LANE.w);
assert.equal(geometry(move, 3000).tx, Math.round(later * 10) / 10);

// A log row: raw event fields, stage coordinates and the geometry of the task it belongs to.
const click = {
  type: "click",
  timeStamp: 2000.04,
  isTrusted: true,
  clientX: 412.26,
  clientY: 330,
  button: 0,
  buttons: 0,
  detail: 1,
  target: { id: "", dataset: {} },
};
const task = stations[0].tasks[2];
const row = entry(click, 2001.27, {
  origin: { left: 100, top: 200 },
  task,
  where: { station: "click", task: task.id },
});
assert.deepEqual(row, {
  t: 2001.3,
  ts: 2000,
  type: "click",
  trusted: true,
  station: "click",
  task: "click-10",
  cx: 412.3,
  cy: 330,
  x: 312.3,
  y: 130,
  button: 0,
  buttons: 0,
  detail: 1,
  tx: task.tx,
  ty: task.ty,
  size: 10,
});
const key = entry(
  {
    type: "keydown",
    timeStamp: 5,
    isTrusted: false,
    key: "Tab",
    code: "Tab",
    repeat: false,
    target: { id: "keys", value: "x" },
  },
  6,
  { origin: { left: 0, top: 0 }, task: stations[7].tasks[1], where: { station: "keys", task: "key-Tab" } },
);
assert.equal(key.trusted, false);
assert.equal(key.key, "Tab");
// The expected key travels as "want"; "key" is always the key actually pressed.
const wrong = { type: "keydown", timeStamp: 7, isTrusted: true, key: "Escape", code: "Escape", target: null };
const pressed = entry(wrong, 8, { origin: {}, task: stations[7].tasks[1], where: {} });
assert.equal(pressed.key, "Escape");
assert.equal(pressed.want, "Tab");
assert.equal(key.want, "Tab");
assert.equal(key.value, "x");
assert.equal(key.id, "keys");
assert.equal(
  entry({ type: "click", timeStamp: 0, target: { dataset: { item: "SA1" } } }, 0, { origin: {}, where: {} }).value,
  "SA1",
);
const moved = entry({ type: "click", timeStamp: 3000, clientX: 0, clientY: 0, target: null }, 3000, {
  origin: { left: 0, top: 0 },
  task: move,
  where: {},
});
assert.equal(moved.speed, 0.3);
assert.equal(moved.tx, Math.round(later * 10) / 10);
console.log("probe page logic ok");
