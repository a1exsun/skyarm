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
        drawImage() {},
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
globalThis.createImageBitmap = async () => ({ close() {} });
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
  return { ok: true, blob: () => null };
};
await import("./nero.js");
await tick();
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
