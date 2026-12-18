// Synthetic RGB, server receipts and DOM only. No window or station.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { setImmediate as tick } from "node:timers/promises";

const html = readFileSync(new URL("./j02.html", import.meta.url), "utf8");
const session = "a".repeat(32);
let ms = 10,
  poll,
  count = 0;
const nodes = new Map();
const get = (id) => nodes.get(id);
const context = {
  clearRect() {},
  putImageData() {},
  beginPath() {},
  moveTo() {},
  lineTo() {},
  arc() {},
  closePath() {},
  stroke() {},
  fillText() {},
};
function element(id) {
  return {
    id,
    disabled: true,
    replaceChildren(...rows) {
      this.rows = rows;
    },
    setAttribute(k, v) {
      this[k] = v;
    },
    getContext() {
      return context;
    },
    getBoundingClientRect() {
      return { left: 30, top: 40, width: 640, height: 400 };
    },
  };
}
Object.assign(globalThis, {
  document: {
    querySelector: () => ({ content: session }),
    getElementById: get,
    createElement: element,
    visibilityState: "visible",
  },
  performance: { now: () => ms },
  setInterval(fn, period) {
    assert.equal(period, 500);
    poll = fn;
  },
  innerWidth: 1440,
  innerHeight: 900,
  scrollX: 0,
  scrollY: 10,
  devicePixelRatio: 2,
  visualViewport: { offsetLeft: 0, offsetTop: 0, width: 1440, height: 900, scale: 1 },
  ImageData: class {
    constructor(w, h) {
      this.data = new Uint8ClampedArray(w * h * 4);
    }
  },
});
const click = (id) =>
  get(id).onclick({ currentTarget: get(id), clientX: 190, clientY: 340, timeStamp: ms, button: 0, detail: 1 });
const code = {
  text: '<script>send("A")</script>',
  format: "QR",
  corners: [
    [50, 20],
    [80, 20],
    [80, 60],
    [50, 60],
  ],
};
function ready() {
  return {
    session,
    source: "unverified",
    step: 1001,
    frame: 1,
    ack: 1,
    phase: "ready",
    fresh: false,
    intent_open: true,
    intent_frame: 1,
    renew_frame: 0,
    grip_frame: 0,
    enabled: ["select", "confirm", "route", "execute", "refresh", "estop"],
    terminal: null,
    recent: [],
    receipt: { status: "stopped", center: 0, target: 0, speed: 0, velocity: 0, bounds: [-0.03, 0.03, -0.03, 0.03] },
    rules: "示例公开表：SA00000001 → A",
    wide: { shot: 1, camera: "feed_top", geometry_step: 1000, t: 2.002, codes: [] },
    narrow: { shot: 2, camera: "scan_0_0", geometry_step: 1000, t: 2.002, codes: [code] },
  };
}
let state, commands, images, respond, offline;
async function start(s = ready()) {
  for (const match of html.matchAll(/ id="([^"]+)"/g)) nodes.set(match[1], element(match[1]));
  state = s;
  commands = [];
  images = [];
  offline = false;
  respond = async (cmd) => ({
    frame: cmd.frame,
    request_ack: cmd.ack,
    id: cmd.id,
    ack: ++state.ack,
    result: cmd.action === "execute" ? "queued" : "done",
    reason: "test",
  });
  globalThis.fetch = async (path, opt) => {
    assert.equal(opt.headers["X-Nero-Session"], session);
    assert.equal(opt.mode, "same-origin");
    assert.equal(opt.redirect, "error");
    if (offline) throw new Error("offline");
    if (path === "/state") {
      assert.ok(JSON.parse(opt.headers["X-Nero-Poll"]).seq > 0);
      return { status: 200, json: () => structuredClone(state) };
    }
    if (path === "/review") {
      const cmd = JSON.parse(opt.body);
      commands.push(cmd);
      return { status: 200, json: () => respond(cmd) };
    }
    images.push(path);
    const header = {
      "Content-Type": "application/octet-stream",
      "Cache-Control": "no-store",
      "X-Nero-Preview": `${path} 1280x800`,
      "Content-Length": "3072000",
    };
    return { status: 200, headers: { get: (k) => header[k] }, arrayBuffer: () => new ArrayBuffer(3072000) };
  };
  await import(`./j02.js?case=${++count}`);
  await tick();
}
await start({
  ...ready(),
  frame: 0,
  intent_frame: 0,
  intent_open: false,
  wide: null,
  narrow: null,
  phase: "waiting",
  enabled: [],
});
assert.deepEqual(images, []);
await click("rgb");
assert.equal(commands.length, 0);
state = ready();
await poll();
assert.deepEqual(images, ["/1/rgb", "/2/rgb"]);
assert.match(get("codes").rows[0].textContent, /框 1 · #2 QR.*<script>/);
assert.equal(commands.length, 0);
for (const id of ["confirm", "execute", "A", "B", "C", "D", "Q"]) assert.equal(get(id)["aria-disabled"], "true");
await click("rgb");
await click("confirm");
assert.equal(get("execute")["aria-disabled"], "true");
for (const lane of "ABCDQ") {
  assert.equal(get(lane)["aria-disabled"], "false");
  assert.equal(get(lane)["aria-pressed"], "false");
}
await click("D");
assert.equal(get("D")["aria-pressed"], "true");
await click("execute");
assert.deepEqual(
  commands.map((c) => c.lane),
  [null, null, "D", "D"],
);
for (const [i, c] of commands.entries()) {
  assert.deepEqual(c.point, [320, 600]);
  assert.equal(c.session, session);
  assert.equal(c.ack, i + 1);
  assert.equal(c.previous, commands[i - 1]?.id ?? null);
  assert.equal(c.click.seq, i + 1);
  assert.equal(c.click.visible_frame, c.frame);
  assert.deepEqual(c.click.scroll, [0, 10]);
}
assert.match(get("reply").textContent, /已受理/);
assert.match(get("result").textContent, /待核/);
await click("execute");
assert.equal(commands.length, 4);
state.terminal = { id: commands.at(-1).id, status: "failed", reason: "refused", actual_lane: "Q", verified: false };
await poll();
assert.match(get("result").textContent, /未确认隔离/);
assert.equal(get("stop")["aria-disabled"], "true");
offline = true;
await poll();
assert.match(get("result").textContent, /未确认隔离/);

for (const change of [{ id: "old" }, { request_ack: 0 }, { frame: 2 }, { result: "rejected" }, { result: "queued" }]) {
  await start({ ...ready(), narrow: null });
  assert.deepEqual(images, ["/1/rgb"]);
  assert.match(get("narrowInfo").textContent, /未采集/);
  const normal = respond;
  respond = async (c) => ({ ...(await normal(c)), ...change });
  await click("rgb");
  assert.equal(get("confirm")["aria-disabled"], "true");
}
await start();
await click("rgb");
await click("confirm");
await click("Q");
state.frame = 3;
state.renew_frame = 3;
state.intent_open = false;
state.phase = "index";
state.wide.shot = 3;
state.wide.geometry_step = 1010;
state.wide.t = 2.022;
state.step = 1011;
state.narrow = { ...state.narrow, shot: 4, geometry_step: 1010, t: 2.022 };
await poll();
assert.equal(get("execute")["aria-disabled"], "true");
assert.equal(get("Q")["aria-pressed"], "false");
assert.match(get("groups").textContent, /意向 #1 · 换位前 #3/);
await start();
await click("rgb");
offline = true;
await poll();
offline = false;
await poll();
assert.equal(get("confirm")["aria-disabled"], "true");
ms += 180000;
await poll();
assert.match(get("guide").textContent, /过期/);
await click("rgb");
assert.equal(commands.length, 1);
await start();
state.narrow.geometry_step += 10;
await poll();
assert.match(get("phase").textContent, /锁定/);
assert.equal(get("confirm")["aria-disabled"], "true");

await start();
let release;
const normal = respond;
respond = (c) =>
  c.action === "select"
    ? new Promise((resolve) => {
        release = () => resolve(normal(c));
      })
    : normal(c);
const pending = click("rgb");
await tick();
await click("stop");
release();
await pending;
assert.deepEqual(
  commands.map((c) => c.action),
  ["select", "estop"],
);
assert.equal(get("confirm")["aria-disabled"], "true");
state.terminal = { id: commands[1].id, status: "estop", reason: "interrupted" };
await poll();
assert.match(get("result").textContent, /安全停已确认/);

for (const matched of [false, true]) {
  await start();
  for (const id of ["rgb", "confirm", "Q", "execute"]) await click(id);
  assert.match(get("result").textContent, /待核/);
  state.terminal = {
    id: matched ? commands.at(-1).id : "other",
    status: "verified",
    reason: "checked",
    actual_lane: "Q",
    verified: true,
  };
  await poll();
  assert.match(get("result").textContent, matched ? /已独立核实隔离/ : /待核/);
}
await start();
await click("rgb");
await click("confirm");
await click("C");
state.ack++;
await poll();
await click("execute");
assert.equal(commands.length, 3);
state.enabled = ["estop"];
await poll();
await click("rgb");
assert.equal(commands.length, 3);
state.rules = "changed";
await poll();
assert.match(get("phase").textContent, /锁定/);

await start();
for (const id of ["rgb", "confirm", "D", "execute"]) await click(id);
assert.match(get("result").textContent, /请求 D · 落道待核/);
state.terminal = { id: commands.at(-1).id, status: "verified", reason: "checked", actual_lane: "Q", verified: true };
await poll();
assert.match(get("result").textContent, /错道 · 请求 D · 实际 Q（已隔离）/);
assert.equal(commands.at(-1).lane, "D");
assert.equal(commands.length, 4);

await start();
for (const id of ["rgb", "confirm", "D", "execute"]) {
  for (let i = 0; i < 15; i++) {
    ms += 1000;
    state.step += 500;
    await poll();
  }
  await click(id);
}
assert.equal(commands.length, 4);
assert.equal(commands.at(-1).frame, 1);
await start();
state.step = 91000;
await poll();
await click("rgb");
assert.equal(commands.length, 0);
await start({ ...ready(), intent_open: false, enabled: ["estop"] });
await click("rgb");
assert.equal(commands.length, 0);
state = ready();
await poll();
await click("rgb");
assert.equal(commands.length, 1);

// Execute clicked while the station has not yet re-enabled it is queued, never dropped, then sent with its click data.
await start();
await click("rgb");
await click("confirm");
// The execute key opens as soon as the route reply lands, before any refresh.
let hold;
const gate = new Promise((r) => (hold = r));
const fetchState = globalThis.fetch;
globalThis.fetch = async (path, opt) => {
  if (path === "/state") await gate;
  return fetchState(path, opt);
};
const routed = click("B");
await tick();
assert.equal(get("execute")["aria-disabled"], "false");
hold();
globalThis.fetch = fetchState;
await routed;
state.enabled = ["estop"];
state.intent_open = false;
await poll();
assert.equal(get("execute")["aria-disabled"], "false");
await click("execute");
assert.equal(commands.length, 3);
assert.match(get("reply").textContent, /已排队/);
state.enabled = ready().enabled;
state.intent_open = true;
await poll();
await tick();
assert.equal(commands.length, 4);
assert.equal(commands.at(-1).action, "execute");
assert.equal(commands.at(-1).lane, "B");
assert.equal(commands.at(-1).click.target, "execute");
// A blocked click that cannot be queued says so instead of vanishing.
await start({ ...ready(), intent_open: false, enabled: ["estop"] });
get("rgb").onclick({ currentTarget: get("rgb"), clientX: 1, clientY: 1, timeStamp: ms, button: 0, detail: 1 });
await tick();
assert.match(get("reply").textContent, /未受理/);
// A click before the first frame is drawn is refused visibly and can be repeated once the frame shows.
await start({
  ...ready(),
  frame: 0,
  intent_frame: 0,
  intent_open: false,
  wide: null,
  narrow: null,
  phase: "waiting",
  enabled: [],
});
await click("rgb");
assert.equal(commands.length, 0);
assert.match(get("reply").textContent, /画面尚未显示.*重新点选/);
await click("confirm");
assert.equal(commands.length, 0);
assert.match(get("reply").textContent, /未受理/);
state = ready();
await poll();
assert.match(get("guide").textContent, /意向剩余 \d+ s/);
await click("rgb");
assert.equal(commands.length, 1);
assert.equal(commands[0].action, "select");
