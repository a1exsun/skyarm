// Layout check of the NERO desk page in headless Chrome, against a stub server (no simulation).
// usage: node cockpit/desk_layout.mjs [OUT_DIR]   (Chrome at the macOS default path, or CHROME=...)
// At 1280x720, the second Mac's Safari viewport 1324x760, 1920x1080 and 2560x1600: no document or element overflows, every
// button sits inside the viewport, both wrist cameras sit beside the overview at 280 px wide or more, and a click on
// the scaled overview posts the image pixel under it. Writes one screenshot per size.
import { spawn } from "node:child_process";
import { readFileSync, writeFileSync } from "node:fs";
import { createServer } from "node:http";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { deflateSync } from "node:zlib";

const here = dirname(fileURLToPath(import.meta.url));
const out = process.argv[2] ?? "/tmp";
const chrome = process.env.CHROME ?? "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome";
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function png(width, height, rgb) {
  const crc = (buf) => {
    let c = ~0;
    for (const b of buf) {
      c ^= b;
      for (let k = 0; k < 8; k++) c = (c >>> 1) ^ (0xedb88320 & -(c & 1));
    }
    return ~c >>> 0;
  };
  const chunk = (type, data) => {
    const body = Buffer.concat([Buffer.from(type), data]);
    const head = Buffer.alloc(4);
    head.writeUInt32BE(data.length);
    const tail = Buffer.alloc(4);
    tail.writeUInt32BE(crc(body));
    return Buffer.concat([head, body, tail]);
  };
  const ihdr = Buffer.alloc(13);
  ihdr.writeUInt32BE(width, 0);
  ihdr.writeUInt32BE(height, 4);
  ihdr.set([8, 2, 0, 0, 0], 8);
  const row = Buffer.concat([Buffer.from([0]), Buffer.alloc(width * 3, Buffer.from(rgb))]);
  const raw = Buffer.concat(Array.from({ length: height }, () => row));
  return Buffer.concat([
    Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]),
    chunk("IHDR", ihdr),
    chunk("IDAT", deflateSync(raw)),
    chunk("IEND", Buffer.alloc(0)),
  ]);
}

const views = {
  overview: png(1280, 800, [70, 80, 90]),
  left_wrist: png(640, 400, [50, 70, 90]),
  right_wrist: png(640, 400, [90, 70, 50]),
  label: png(640, 400, [60, 60, 60]),
};
const rules = readFileSync(join(here, "../evaluation/nero_routes_v2.txt"), "utf8");
const state = {
  arm: "left",
  arms: Object.fromEntries(
    ["left", "right"].map((s) => [
      s,
      {
        tool_mm: [-120, s === "left" ? 200 : -200, 250],
        yaw_deg: -15,
        tilt_deg: 60,
        gap_mm: 100,
        finger_n: [5, 5.1],
        moving: false,
      },
    ]),
  ),
  belt: "stop",
  message: "refused: outside right arm reach",
  history: ["left arm selected", "belt run", "belt stop", "left arm moving", "refused: outside right arm reach"],
  t: 12.3,
  shot: 1,
  item: 2000,
  rules,
  steps: [1, 5, 20, 50],
  turns: [5, 15, 45],
};
const posts = [];
const server = createServer((req, res) => {
  const path = req.url.split("?")[0];
  if (req.method === "POST") {
    let body = "";
    req.on("data", (d) => {
      body += d;
    });
    req.on("end", () => {
      posts.push(JSON.parse(body));
      res.end(JSON.stringify({ reply: "sent" }));
    });
    return;
  }
  const files = { "/": ["desk.html", "text/html"], "/desk.js": ["desk.js", "text/javascript"] };
  if (files[path]) {
    res.setHeader("Content-Type", files[path][1]);
    return res.end(readFileSync(join(here, files[path][0])));
  }
  if (path === "/state.json") return res.end(JSON.stringify(state));
  if (path.startsWith("/view/")) {
    res.setHeader("Content-Type", "image/png");
    return res.end(views[path.slice(6)]);
  }
  res.statusCode = 404;
  res.end();
});
await new Promise((r) => server.listen(0, "127.0.0.1", r));
const url = `http://127.0.0.1:${server.address().port}/`;

const browser = spawn(
  chrome,
  [
    "--headless=new",
    "--remote-debugging-port=9334",
    "--user-data-dir=/tmp/desk-layout-chrome",
    "--hide-scrollbars",
    "about:blank",
  ],
  { stdio: "ignore" },
);
await sleep(2000);
const tabs = await (await fetch("http://127.0.0.1:9334/json")).json();
const ws = new WebSocket(tabs.find((t) => t.type === "page").webSocketDebuggerUrl);
await new Promise((r) => {
  ws.onopen = r;
});
let id = 0;
const pending = new Map();
ws.onmessage = (e) => {
  const m = JSON.parse(e.data);
  if (m.id && pending.has(m.id)) pending.get(m.id)(m.result);
};
const send = (method, params = {}) =>
  new Promise((r) => {
    pending.set(++id, r);
    ws.send(JSON.stringify({ id, method, params }));
  });
const evaluate = async (expression) =>
  (await send("Runtime.evaluate", { expression, returnByValue: true })).result.value;

const failures = [];
for (const [width, height] of [
  [1280, 720],
  [1324, 760],
  [1920, 1080],
  [2560, 1600],
]) {
  await send("Emulation.setDeviceMetricsOverride", { width, height, deviceScaleFactor: 1, mobile: false });
  await send("Page.navigate", { url });
  await sleep(2000);
  const report = await evaluate(`(() => {
    const doc = document.documentElement;
    const over = [];
    for (const e of document.querySelectorAll("body *")) {
      if (e.tagName === "IMG" || e.tagName === "SCRIPT") continue;
      if (e.scrollWidth > e.clientWidth + 1 || e.scrollHeight > e.clientHeight + 1) over.push(e.tagName + "#" + e.id + "." + e.className);
    }
    const outside = [...document.querySelectorAll("button")].filter((b) => {
      const r = b.getBoundingClientRect();
      return r.width < 20 || r.height < 20 || r.left < 0 || r.top < 0 || r.right > innerWidth || r.bottom > innerHeight;
    }).map((b) => b.textContent);
    const img = document.getElementById("overview").getBoundingClientRect();
    // Drawn size of an image under object-fit: contain.
    const drawn = (id) => {
      const e = document.getElementById(id);
      const r = e.getBoundingClientRect();
      const k = Math.min(r.width / e.naturalWidth, r.height / e.naturalHeight);
      return { left: r.left, top: r.top, w: e.naturalWidth * k, h: e.naturalHeight * k };
    };
    const wrists = ["left_wrist", "right_wrist"].map(drawn);
    return { doc: [doc.scrollWidth, doc.scrollHeight, innerWidth, innerHeight], over, outside, img: [img.left, img.top, img.width, img.height], wrists };
  })()`);
  const [sw, sh, iw, ih] = report.doc;
  if (sw > iw || sh > ih) failures.push(`${width}x${height}: document ${sw}x${sh} overflows ${iw}x${ih}`);
  if (report.over.length) failures.push(`${width}x${height}: overflowing ${report.over.join(", ")}`);
  if (report.outside.length) failures.push(`${width}x${height}: buttons outside or tiny: ${report.outside.join(", ")}`);
  for (const w of report.wrists) {
    const beside = w.left >= report.img[0] + report.img[2] && w.top < report.img[1] + report.img[3];
    if (w.w < 280 || !beside)
      failures.push(`${width}x${height}: wrist camera ${JSON.stringify(w)} small or not beside the overview`);
  }
  // Image pixels drawn at object-fit: contain, computed here independently of the page.
  const [left, top, w, h] = report.img;
  const scale = Math.min(w / 1280, h / 800);
  const ox = left + (w - 1280 * scale) / 2;
  const oy = top + (h - 800 * scale) / 2;
  for (const [u, v] of [
    [100, 100],
    [640, 400],
    [1200, 700],
  ]) {
    posts.length = 0;
    // Mouse events land on whole CSS pixels: expect the image pixel under that exact point.
    const x = Math.round(ox + (u + 0.5) * scale);
    const y = Math.round(oy + (v + 0.5) * scale);
    const want = [Math.floor((x - ox) / scale), Math.floor((y - oy) / scale)];
    for (const type of ["mousePressed", "mouseReleased"])
      await send("Input.dispatchMouseEvent", { type, x, y, button: "left", clickCount: 1 });
    await sleep(300);
    const got = posts.find((p) => p.op === "point")?.value;
    if (!got || got[0] !== want[0] || got[1] !== want[1] || Math.abs(got[0] - u) > 1 / scale + 1)
      failures.push(`${width}x${height}: click at ${x},${y} (pixel ${want}) posted ${got}`);
  }
  const shot = await send("Page.captureScreenshot", { format: "png" });
  writeFileSync(join(out, `desk_${width}x${height}.png`), Buffer.from(shot.data, "base64"));
}
browser.kill();
server.close();
if (failures.length) {
  console.error(failures.join("\n"));
  process.exit(1);
}
console.log("desk layout ok at 1280x720, 1324x760, 1920x1080, 2560x1600");
process.exit(0);
