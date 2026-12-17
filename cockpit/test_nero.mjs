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

// A new root has no observation or control permissions until the paired previews arrive.
function waitingState() {
  return {
    session,
    source: "unverified",
    step: 0,
    frame: 0,
    waiting: true,
    terminal: null,
    live: { enabled: [], stopped: false },
  };
}
let page = waitingState();
const requests = [];
let disconnected = false;
globalThis.fetch = async (path, options) => {
  requests.push(path);
  if (disconnected) throw new Error("offline");
  assert.equal(options.headers["X-Nero-Session"], session);
  if (path === "/state") return { ok: true, json: () => structuredClone(page) };
  return response(path);
};
await import("./nero.js?interactive");
await tick();
assert.deepEqual(requests, ["/state"]);
assert.match(get("outcome").textContent, /进料/);
assert.equal(get("blank").hidden, false);
page.step = 250;
await poll();
assert.match(get("clock").textContent, /心跳 #2 · 积分 250 步 · 0.500 s/);
assert.match(get("source").textContent, /实操来源未证实/);
get("rgb").onclick({ currentTarget: get("rgb"), clientX: 330, clientY: 220 });
await get("stop").onclick();
assert.deepEqual(requests, ["/state", "/state"]);
page = {
  ...o,
  ...page,
  waiting: false,
  step: 501,
  frame: 1,
  selection: null,
  confirmed: false,
  recent: [],
  fresh: true,
  live: { enabled: ["estop"], stopped: false, phase: "idle" },
};
await poll();
assert.deepEqual(requests.slice(-2), ["/1/rgb", "/1/depth"]);
assert.match(get("next").textContent, /等待工位/);
assert.equal(get("stop").disabled, false);
page.live.enabled.push("select");
await poll();
assert.match(get("next").textContent, /点击/);
assert.equal(get("refresh").disabled, true);
assert.equal(get("pick").disabled, true);
assert.equal(get("point").textContent, "未选点");
assert.match(get("clock").textContent, /步数未变/);
const clock = globalThis.performance;
globalThis.performance = { now: () => clock.now() + 2100 };
get("rgb").onclick({ currentTarget: get("rgb"), clientX: 330, clientY: 220 });
assert.match(get("link").textContent, /失联/);
assert.equal(requests.includes("/review"), false);
globalThis.performance = clock;
page.live.pending = sent[0].id;
page.live.enabled = ["estop"];
page.live.phase = "checking";
await poll();
assert.match(get("phase").textContent, /执行前复拍/);
page.live.phase = "moving";
page.live.motion = { id: sent[0].id, ended: false, review: "not_requested" };
await poll();
assert.match(get("phase").textContent, /执行中/);
page.live.motion.review = "sampling";
await poll();
assert.match(get("phase").textContent, /放回后采样/);
page.live.motion = { ...page.live.motion, ended: true, review: "review_only" };
page.live.arrival = "lost";
page.live.pending = null;
page.live.stopped = true;
page.live.enabled = ["select", "pick_place", "estop"];
page.recent = [{ id: sent[0].id, seq: 12, action: "pick_place", result: "done", reason: "reviewed" }];
page.terminal = "reviewed";
page.frame++;
// A final frame can be unavailable even when its receipt was delivered.
const liveFetch = globalThis.fetch;
globalThis.fetch = async (path, opts) => {
  if (path !== "/state") throw new Error("missing image");
  return liveFetch(path, opts);
};
await poll();
assert.match(get("link").textContent, /失联/);
assert.match(get("status").textContent, /done · reviewed/);
assert.match(get("review").textContent, /lost · 仅可复看/);
globalThis.fetch = liveFetch;
await poll();
assert.match(get("review").textContent, /lost · 仅可复看/);
assert.match(get("outcome").textContent, /已终止.*仅可复看/);
for (const key of ["stop", "confirm", "refresh", "pick", "clear"]) assert.equal(get(key).disabled, true);
await get("stop").onclick();
await get("pick").onclick();
assert.equal(requests.includes("/review"), false);
disconnected = true;
await poll();
assert.match(get("link").textContent, /失联/);
assert.match(get("outcome").textContent, /reviewed/);
assert.match(get("status").textContent, /done · reviewed/);
disconnected = false;
page.terminal = null;
await poll();
assert.match(get("outcome").textContent, /reviewed/);
assert.equal(get("pick").disabled, true);
for (const reason of ["signal_lost", "timeout", "no_selection", "interrupted", "clock_lag", "review_rejected"]) {
  page = { ...waitingState(), terminal: reason };
  requests.length = 0;
  await import(`./nero.js?${reason}`);
  await tick();
  assert.deepEqual(requests, ["/state"]);
  assert.ok(get("outcome").textContent.includes(reason));
  assert.equal(get("stop").disabled, true);
}

// Mapping is negotiated only by the dedicated gateway. Do not alter frozen requests.
assert.equal("click" in command, false);
document.querySelector = (selector) => ({ content: selector.includes("nero-mapping") ? "1" : session });
document.visibilityState = "visible";
Object.assign(globalThis, {
  innerWidth: 1280,
  innerHeight: 800,
  scrollX: 0,
  scrollY: 40,
  devicePixelRatio: 2,
  visualViewport: { offsetLeft: 0, offsetTop: 0, width: 1280, height: 800, scale: 1 },
});
page = {
  ...o,
  source: "unverified",
  step: 1406,
  waiting: false,
  terminal: null,
  t_sim: 2.811999999999912,
  frame: 1,
  ack: 10,
  selection: null,
  confirmed: false,
  recent: [],
  fresh: true,
  live: { enabled: ["select", "estop"], stopped: false, phase: "idle" },
};
const polls = [];
const attempts = [];
let failure = false;
globalThis.fetch = async (path, options) => {
  assert.equal(options.headers["X-Nero-Session"], session);
  if (path === "/state") {
    polls.push(JSON.parse(options.headers["X-Nero-Poll"]));
    if (failure) throw new Error("lost");
    return { ok: true, json: () => structuredClone(page) };
  }
  if (path === "/review") {
    const cmd = JSON.parse(options.body);
    attempts.push(cmd);
    assert.ok(options.body.length <= 1024);
    return {
      ok: true,
      json: () => ({ id: cmd.id, frame: cmd.frame, request_ack: cmd.ack, result: "rejected", reason: "interlock" }),
    };
  }
  return response(path);
};
await import("./nero.js?diagnostics");
await tick();
assert.equal(polls.length, 1);
assert.equal(polls[0].previous, null);
assert.match(get("frame").textContent, /2\.812 s/);
assert.doesNotMatch(get("status").textContent, /已确认/);
function edge(id, timeStamp) {
  const target = get(id);
  target.id = id;
  return { currentTarget: target, clientX: 170, clientY: 320, button: 0, detail: 1, timeStamp };
}
await get("depth").onclick(edge("depth", 10.5));
assert.deepEqual(attempts[0].point, [320, 600]);
assert.deepEqual(attempts[0].click, {
  seq: 1,
  target: "depth",
  client: [170, 320],
  rect: [10, 20, 640, 400],
  viewport: [1280, 800],
  visual: [0, 0, 1280, 800, 1],
  scroll: [0, 40],
  dpr: 2,
  at_ms: 10.5,
  visible_frame: 1,
});
assert.equal(polls[1].previous.stage, "ok");
assert.ok(polls[1].previous.drawn_ms >= polls[1].previous.returned_ms);
assert.equal(page.selection, null);
page.live.enabled = ["estop", "confirm", "clear", "refresh", "pick_place"];
page.selection = { point: [320, 600], xyz: [0, 0, 0.1], reasons: [], reviewable: true };
await poll();
for (const id of ["confirm", "clear", "refresh", "pick", "stop"]) {
  await get(id).onclick(edge(id, 10 + attempts.length));
  const request = attempts.at(-1);
  assert.equal(request.click.target, id);
  assert.equal(request.click.seq, attempts.length);
  assert.deepEqual(request.point, id === "pick" ? [320, 600] : null);
}
assert.equal(new Set(attempts.map((a) => a.id)).size, attempts.length);
document.visibilityState = "hidden";
failure = true;
await poll();
assert.equal(polls.at(-1).visible, false);
assert.match(get("link").textContent, /失联/);
await get("stop").onclick(edge("stop", 20));
assert.equal(attempts.at(-1).click.visible_frame, 0);
assert.equal(polls.at(-1).previous.stage, "state");
assert.equal(polls.at(-1).previous.returned_ms, null);
await get("stop").onclick();
assert.equal(attempts.at(-1).action, "estop");
assert.equal(attempts.at(-1).click, null);
