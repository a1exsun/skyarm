// Headless browser run of one parcel through the cockpit page, clicking only what an operator can click.
// Needs a running station (cockpit/station.py --source script); this script starts no simulator.
//   node cockpit/e2e.mjs http://127.0.0.1:8790/ [out_dir] [items]
// Browser: PLAYWRIGHT_BROWSERS_PATH (keep it inside the project, e.g. cockpit/out/browsers) or CHROME_PATH.
import { mkdirSync, writeFileSync } from "node:fs";
import { chromium } from "playwright-core";

const url = process.argv[2] || "http://127.0.0.1:8790/";
const out = process.argv[3] || "cockpit/out/e2e";
const items = Number(process.argv[4] || 1);
mkdirSync(out, { recursive: true });
const log = [];
const note = (x) => {
  log.push({ t: Date.now(), ...x });
  console.log(JSON.stringify(x));
};

const browser = await chromium.launch({ headless: true, executablePath: process.env.CHROME_PATH || undefined });
const page = await browser.newPage({ viewport: { width: 1600, height: 900 } });
let shot = 0;
const snap = async (tag) => {
  const f = `${out}/${String(shot++).padStart(2, "0")}_${tag}.png`;
  const height = await page.evaluate(() => document.documentElement.scrollHeight);
  if (height > 900) throw new Error(`page exceeds viewport: ${height}`);
  await page.screenshot({ path: f, fullPage: true });
  note({ shot: f });
};

// Click a button and wait for the final receipt of exactly that click (the page records its cmd_id), so a receipt
// left over from an earlier click or item can never be taken as the answer.
async function press(name, timeout = 180000) {
  const before = await page.getAttribute("#receipts", "data-last");
  await page.getByRole("button", { name, exact: true }).click();
  await page.waitForFunction((b) => document.getElementById("receipts").dataset.last !== b, before);
  const id = await page.getAttribute("#receipts", "data-last");
  const t0 = Date.now();
  for (;;) {
    const r = await page.evaluate((x) => {
      const li = document.querySelector(`#receipts li[data-cmd="${x}"]`);
      return li ? li.textContent : "";
    }, id);
    if (/失败|拒收|作废/.test(r)) throw new Error(r);
    if (/完成/.test(r)) return r;
    if (Date.now() - t0 > timeout) throw new Error(`timeout waiting for ${name}: ${r}`);
    await page.waitForTimeout(200);
  }
}

// Same pixel rule as baseline.find_parcel, on the image the page shows (pixels only).
const findParcel = () =>
  page.evaluate(() => {
    const img = document.getElementById("top");
    const c = document.createElement("canvas");
    c.width = img.naturalWidth;
    c.height = img.naturalHeight;
    const g = c.getContext("2d");
    g.drawImage(img, 0, 0);
    const { data, width, height } = g.getImageData(0, 0, c.width, c.height);
    // belt lane between the guides, as baseline.LANE (fixed camera mounting, not truth)
    const [x0, y0, x1] = [Math.floor(0.31 * width), Math.floor(0.25 * height), Math.floor(0.69 * width)];
    const rows = [];
    for (let y = y0; y < height; y++) {
      let n = 0;
      for (let x = x0; x < x1; x++) {
        const i = (y * width + x) * 4;
        if (data[i] > 105 && data[i] - data[i + 1] > 18 && data[i + 1] - data[i + 2] > 20 && data[i + 2] > 45) n++;
      }
      if (n > 20) rows.push(y);
    }
    if (!rows.length) return null;
    let end = 0;
    while (end + 1 < rows.length && rows[end + 1] - rows[end] <= 3) end++;
    let sx = 0;
    let sy = 0;
    let n = 0;
    for (let y = rows[0]; y <= rows[end]; y++) {
      for (let x = x0; x < x1; x++) {
        const i = (y * width + x) * 4;
        if (data[i] > 105 && data[i] - data[i + 1] > 18 && data[i + 1] - data[i + 2] > 20 && data[i + 2] > 45) {
          sx += x;
          sy += y;
          n++;
        }
      }
    }
    return n > 300 ? { u: sx / n / (width - 1), v: sy / n / (height - 1) + 0.031 } : null;
  });

await page.goto(url);
await page.waitForSelector("#top[data-frame]");
const challenge = page.getByRole("heading", { level: 1, name: /^挑战码 [a-f0-9]{32}$/ });
await challenge.waitFor({ state: "visible" });
const token = await challenge.textContent();
if (await page.locator("header #challenge").count()) throw new Error("challenge folded into status bar");
if (!(await page.locator('html[lang="zh-CN"][translate="no"] meta[name="google"][content="notranslate"]').count())) {
  throw new Error("translation opt-out missing");
}
await snap("loaded");
if (await page.isVisible("#start")) note({ start: await press("启动进料") });
for (let k = 0; k < items; k++) {
  await page.waitForFunction((n) => document.getElementById("item").textContent === `第 ${n} 件`, k + 1, {
    timeout: 180000,
  });
  await page.waitForTimeout(500);
  const item = await page.textContent("#item");
  note({ item });
  await snap(`item${k + 1}_ready`);
  const p = await findParcel();
  if (!p) throw new Error("no parcel in the top view");
  const box = await page.locator("#top").boundingBox();
  await page.mouse.click(box.x + p.u * box.width, box.y + p.v * box.height);
  note({ pick: await press("在选点吸取") });
  await page.getByRole("heading", { level: 3, name: /^#\d+ [a-f0-9]{8} pick done$/ }).waitFor();
  await snap(`item${k + 1}_picked`);
  note({ scan: await press("扫码 0°") });
  await page.waitForFunction(() => document.querySelectorAll("#scans li").length >= 2 || null, null, {
    timeout: 30000,
  });
  const scans = await page.$$eval("#scans li", (xs) => xs.map((x) => x.textContent));
  const table = Object.fromEntries(
    await page.$$eval("#routes tr", (rs) => rs.map((r) => [...r.cells].map((c) => c.textContent))),
  );
  // every non-empty read must agree (statuses other than ok carry their raw texts too, e.g. conflict)
  const reads = scans.filter((s) => !s.includes("未读出")).map((s) => s.slice(s.indexOf("：") + 1).split(" | "));
  const texts = new Set(reads.flat());
  const code = texts.size === 1 && scans.every((s) => / (ok|none)：/.test(s)) ? [...texts][0] : null;
  const prior = await page.locator("#prior > *").allTextContents();
  const outlet = code && !prior.includes(code) && table[code] ? table[code].replace("隔离 ", "") : "Q";
  note({ scans, code, prior, outlet });
  await snap(`item${k + 1}_scanned`);
  note({ place: await press(outlet === "Q" ? "隔离 Q" : outlet) });
  await snap(`item${k + 1}_placed`);
  note({ home: await press("左臂归位") });
  note({ done: await press("完成本件") });
  await snap(`item${k + 1}_done`);
}
if (process.env.EXPECT_HISTORY === "1") {
  await page.waitForSelector("main.history", { timeout: 15000 });
  if (await page.locator("button").count()) throw new Error("controls exposed after closure");
  if ((await challenge.textContent()) !== token) throw new Error("challenge changed");
  await page.getByRole("heading", { level: 3, name: /^#\d+ [a-f0-9]{8} item_done done$/ }).waitFor();
  await snap("history");
}
writeFileSync(`${out}/e2e_log.json`, JSON.stringify(log, null, 1));
await browser.close();
