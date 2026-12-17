// Synthetic DOM and HTTP responses only. No browser, sensor or network access.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { setImmediate as tick } from "node:timers/promises";

const html = readFileSync(new URL("./nero.html", import.meta.url), "utf8");
const elements = new Map();
function element() {
  return {
    disabled: true,
    replaceChildren(...children) {
      this.children = children;
    },
    getBoundingClientRect() {
      return { left: 10, top: 20, width: 640, height: 400 };
    },
    getContext() {
      return {
        clearRect() {},
        putImageData(image) {
          rendered.push([...image.data.slice(0, 4)]);
        },
        save() {},
        translate() {},
        rotate() {},
        strokeRect() {},
        restore() {},
        beginPath() {},
        arc() {},
        stroke() {},
      };
    },
  };
}
for (const match of html.matchAll(/ id="([^"]+)"/g)) elements.set(match[1], element());
const get = (id) => elements.get(id);
assert.equal(html.match(/<fieldset disabled>([\s\S]*?)<\/fieldset>/)[1].match(/<button /g).length, 8);
const session = "a".repeat(32);
globalThis.document = { querySelector: () => ({ content: session }), createElement: element, getElementById: get };
const rendered = [];
globalThis.ImageData = class {
  constructor(width, height) {
    this.data = new Uint8ClampedArray(width * height * 4);
  }
};
function response(path, overrides = {}, offset = 0) {
  const rgb = path.endsWith("/rgb");
  const size = 1280 * 800 * (rgb ? 3 : 1);
  const headers = {
    "Content-Type": "application/octet-stream",
    "Content-Length": String(size),
    "Cache-Control": "no-store",
    "X-Nero-Preview": `${path} 1280x800`,
    ...overrides,
  };
  return {
    ok: true,
    status: 200,
    headers: { get: (key) => headers[key] },
    arrayBuffer: async () => {
      const bytes = new Uint8Array(size + offset);
      bytes.set([1, 2, 3]);
      return bytes.buffer;
    },
  };
}
let poll;
globalThis.setInterval = (fn) => {
  poll = fn;
};
let command;
const o = {
  session,
  frame: 1,
  t_sim: 1,
  geometry_t: 0.998,
  curtain: 231,
  focal: 965.68,
  points: [],
  ack: 2,
  gate: "stopped",
  recent: [],
  fresh: true,
  confirmed: false,
};
globalThis.fetch = async (path, options) => {
  assert.equal(options.headers["X-Nero-Session"], session);
  if (path === "/review") {
    command = JSON.parse(options.body);
    assert.equal(command.ack, o.ack);
    o.ack++;
    o.selection = { point: command.point, xyz: [0, 0, 0.1], reasons: ["arrival_unconfirmed"], reviewable: false };
    return { ok: true, json: () => ({ id: command.id, frame: o.frame, request_ack: command.ack }) };
  }
  if (path === "/state") return { ok: true, json: () => structuredClone(o) };
  assert.match(path, /^\/1\/(rgb|depth)$/);
  assert.equal(options.headers.Accept, "application/octet-stream");
  assert.equal(options.mode, "same-origin");
  assert.equal(options.redirect, "error");
  assert.equal(options.cache, "no-store");
  return response(path);
};
await import("./nero.js");
await tick();
assert.deepEqual(rendered, [
  [1, 2, 3, 255],
  [1, 1, 1, 255],
]);
assert.equal(get("confirm").disabled, true);
get("rgb").onclick({ currentTarget: get("rgb"), clientX: 330, clientY: 220 });
await tick();
assert.deepEqual(command.point, [640, 400]);
assert.equal(command.session, session);
assert.equal(command.action, "select");
assert.equal(command.frame, 1);
assert.match(get("reason").textContent, /arrival_unconfirmed/);
assert.equal(get("confirm").disabled, true);
o.ack++;
o.selection = { ...o.selection, reasons: [], reviewable: true, single: { matched: false, reasons: ["grip_size"] } };
await poll();
assert.match(get("reason").textContent, /grip_size/);
assert.equal(get("confirm").disabled, false);
o.session = "b".repeat(32);
await poll();
assert.equal(get("confirm").disabled, true);
assert.match(get("link").textContent, /失联/);

// A displayed but aged frame can express intent. A queued move cannot block the stop click.
o.session = session;
o.live = { enabled: ["estop", "pick_place", "refresh"], pending: null, stopped: false, phase: "idle" };
o.fresh = false;
o.confirmed = true;
await poll();
assert.equal(get("pick").disabled, false);
assert.equal(get("stop").disabled, false);
assert.match(get("link").textContent, /历史画面/);
const sent = [];
let release;
const waiting = new Promise((resolve) => {
  release = resolve;
});
globalThis.fetch = async (path, options) => {
  if (path === "/state") return { ok: true, json: () => structuredClone(o) };
  assert.equal(path, "/review");
  const cmd = JSON.parse(options.body);
  sent.push(cmd);
  if (cmd.action === "pick_place") await waiting;
  return { ok: true, json: () => ({ id: cmd.id, frame: cmd.frame, request_ack: cmd.ack, result: "queued" }) };
};
const pendingMove = get("pick").onclick();
await get("stop").onclick();
assert.deepEqual(
  sent.map((x) => x.action),
  ["pick_place", "estop"],
);
assert.deepEqual(sent[0].point, [640, 400]);
assert.equal(sent[1].point, null);
o.live = { enabled: [], pending: null, stopped: true, phase: "idle" };
o.ack++;
o.recent = [{ id: sent[0].id, seq: 10, action: "pick_place", result: "dropped", reason: "interrupted" }];
release();
await pendingMove;
assert.equal(get("pick").disabled, true);
assert.match(get("phase").textContent, /锁定/);
assert.match(get("log").children[0].textContent, /dropped interrupted/);

o.live = {
  enabled: ["estop"],
  pending: null,
  stopped: false,
  phase: "idle",
  arrival: "lost",
  motion: { id: sent[0].id, ended: true, review: "review_only" },
};
o.ack++;
o.recent = [{ id: sent[0].id, seq: 11, action: "pick_place", result: "done", reason: "reviewed" }];
await poll();
assert.match(get("trajectory").textContent, /动作已结束/);
assert.match(get("review").textContent, /lost · 仅可复看/);
assert.match(get("authority").textContent, /再次动作未授权/);
assert.match(get("physical").textContent, /未独立判定/);
assert.match(get("source").textContent, /实操来源未证实/);
for (const id of ["confirm", "refresh", "pick"]) assert.equal(get(id).disabled, true);
assert.equal(get("stop").disabled, false);
o.live.motion.review = "manual";
o.live.arrival = "jump";
o.ack++;
await poll();
assert.match(get("review").textContent, /jump · 需人工复核/);

// Fixed diagnostics never echo exception text, tokens or server responses.
o.frame++;
for (const [stage, overrides, offset] of [
  ["rgb-fetch"],
  ["depth-fetch"],
  ["rgb-headers", { "Content-Type": "image/png" }],
  ["rgb-headers", { "Cache-Control": "public" }],
  ["depth-headers", { "X-Nero-Preview": "/1/depth 1280x800" }],
  ["depth-headers", { "X-Nero-Preview": "/2/depth 800x1280" }],
  ["depth-headers", { "Content-Length": "100" }],
  ["depth-bytes", {}, -1],
  ["rgb-bytes", {}, 1],
]) {
  const before = rendered.length;
  globalThis.fetch = async (path) => {
    if (path === "/state") return { ok: true, json: () => structuredClone(o) };
    const name = path.split("/").at(-1);
    if (stage === `${name}-fetch`) throw new Error(session);
    return stage.startsWith(name) ? response(path, overrides, offset) : response(path);
  };
  await poll();
  assert.equal(get("link").textContent, `失联 · 禁止确认 · ${stage}`);
  assert.equal(rendered.length, before);
  assert.equal(get("pick").disabled, true);
}
o.frame--;
await poll();
assert.equal(get("link").textContent, "失联 · 禁止确认 · state");
