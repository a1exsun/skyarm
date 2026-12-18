// Static sizing budget for the fixed development table, without a browser or font rasterizer.
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { readFileSync } from "node:fs";

const read = (path) => readFileSync(new URL(path, import.meta.url), "utf8");
const css = read("j02_compact.css");
const html = read("j02.html");
const js = read("j02.js");
const rules = read("../evaluation/nero_routes.txt");
assert.equal(
  createHash("sha256").update(rules).digest("hex"),
  "94a48df244d9a583f89ebb591eb19089c01b0a897c902d0133b83f11d7041e41",
);
const codes = rules.match(/^SA[0-9]{8} [ABCD]$/gm);
assert.equal(new Set(codes).size, 8);
assert.ok(rules.includes("只有实际送至 Q 才算隔离"));
assert.ok(rules.includes("安全停机"));
assert.match(js, /el\("rules"\).textContent = rules/);
assert.match(html, /href="\/j01.css"/);
assert.equal(html.match(/width="1280" height="800"/g).length, 2);
assert.match(js, /Math.floor\(\(\(e.clientX - b.left\) \* 1280\) \/ b.width\)/);
assert.match(js, /Math.floor\(\(\(e.clientY - b.top\) \* 800\) \/ b.height\)/);
assert.doesNotMatch(css, /max-height|overflow:|line-clamp|transform:|zoom:|display: none|visibility:|#[ABCDQ]\b|url\(/);
assert.deepEqual(
  [...css.matchAll(/content: "([^"]+)"/g)].map((m) => m[1]),
  ["指定出口", "实际接收以落道核验为准"],
);
for (const style of [
  "44fr 26fr 30fr",
  "32px auto 1fr",
  "repeat(5, minmax(0, 1fr))",
  "15px / 19px",
  "14px / 17px",
  "min-height: 42px",
  "height: auto",
  "aspect-ratio: 8 / 5",
  "calc(160vh - 774.4px)",
  "white-space: pre-wrap",
])
  assert.ok(css.includes(style), style);
const canvas = css.match(/canvas \{([^}]+)\}/)[1];
assert.doesNotMatch(canvas, /padding|border|object-fit/);

// Allow 10 CSS px per ASCII character and 15 per full-width glyph.
const width = (text) => Array.from(text).reduce((n, c) => n + (c.codePointAt(0) < 128 ? 10 : 15), 0);
for (const [w, h] of [
  [1200, 800],
  [1200, 772],
  [1200, 720],
  [1280, 720],
  [1366, 768],
  [1440, 900],
]) {
  const usable = w - 24 - 16;
  const left = usable * 0.44 - 20,
    middle = usable * 0.26 - 20,
    right = usable * 0.3 - 20;
  // The second blind set shows table v2 plus one history row of up to two codes, the tallest table this page gets.
  const tallest = [
    rules,
    `${read("../evaluation/nero_routes_v2.txt")}\n同批此前公开读数（每件一行）\nSA00000000 · SA00000001`,
  ];
  const lines = Math.max(
    ...tallest.map((t) =>
      t
        .trimEnd()
        .split("\n")
        .reduce((sum, row) => sum + Math.ceil(width(row) / left), 0),
    ),
  );
  const unused = rules
    .trimEnd()
    .split("\n")
    .reduce((sum, row) => sum + Math.ceil(width(row) / left), 0);
  assert.ok(unused <= lines);
  for (const code of codes) assert.ok(width(code) < left);
  const rulesHeight = 32 + 17 * lines + 8;
  const button = (middle - 4 * 6) / 5;
  assert.ok(button >= 48);
  const controls = 16 + 20 + 3 * 42 + 3 * 12 + 26 + 10 + 40 + 8 + 20;
  for (const i of [1, 2]) assert.ok(width(`框 ${i} · #2 QRCode · "SA00000000"`) < right);
  // Two reads, four receipts of up to two lines each, plus version, frame IDs and command reply.
  const receipts = 32 + 48 + 8 + 16 + 20 + 20 + 40 + 6 + 8 * 19;
  const desk = Math.max(rulesHeight, controls, receipts);
  const imageWidth = Math.min((w - 24 - 8) / 2 - 20, Math.max(352, 1.6 * h - 774.4));
  const imageHeight = (imageWidth * 800) / 1280;
  const total = 50 + 32 + 40 + imageHeight + 8 + desk + 8;
  assert.ok(total <= h, `${w}x${h}: ${total}px`);
  for (const text of [
    "拒绝或失败 · continuity_lost · 未确认隔离",
    "终止 · completed · 实际落道待核",
    "错道 · 请求 D · 实际 Q（已隔离）",
  ]) {
    assert.ok(
      width("失联或观测不一致 · 已锁定") + width("光幕停带 · 中心 X -300.0 mm · 目标 -300 mm") + width(text) + 12 <
        w - 24,
    );
  }
}
