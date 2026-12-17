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
const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } });
let shot = 0;
const snap = async (tag) => {
  const f = `${out}/${String(shot++).padStart(2, "0")}_${tag}.png`;
  await page.screenshot({ path: f, fullPage: true });
  note({ shot: f });
};

// The newest receipt text for a skill, as shown in the 指令状态 list.
const lastReceipt = (skill) =>
  page.evaluate((s) => {
    const li = [...document.querySelectorAll("#receipts li")].find((x) => x.textContent.startsWith(`${s} ·`));
    return li ? li.textContent : "";
  }, skill);

async function waitReceipt(skill, timeout = 180000) {
  const t0 = Date.now();
  for (;;) {
    const r = await lastReceipt(skill);
    if (/完成|失败|拒收|作废/.test(r)) return r;
    if (Date.now() - t0 > timeout) throw new Error(`timeout waiting for ${skill}: ${r}`);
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
    const rows = [];
    for (let y = 0; y < height; y++) {
      let n = 0;
      for (let x = 0; x < width; x++) {
        const i = (y * width + x) * 4;
        if (data[i] > 200 && data[i + 1] > 190 && data[i + 2] > 120 && data[i + 2] < 240) n++;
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
      for (let x = 0; x < width; x++) {
        const i = (y * width + x) * 4;
        if (data[i] > 200 && data[i + 1] > 190 && data[i + 2] > 120 && data[i + 2] < 240) {
          sx += x;
          sy += y;
          n++;
        }
      }
    }
    return n > 300 ? { u: sx / n / (width - 1), v: sy / n / (height - 1) } : null;
  });

await page.goto(url);
await snap("loaded");
for (let k = 0; k < items; k++) {
  await page.waitForFunction(() => /第 \d+ 件/.test(document.getElementById("item").textContent), null, {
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
  await page.getByRole("button", { name: "在选点吸取" }).click();
  note({ pick: await waitReceipt("pick") });
  await snap(`item${k + 1}_picked`);
  await page.getByRole("button", { name: "去底部扫码位" }).click();
  note({ scan: await waitReceipt("scan") });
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
  const outlet = code && table[code] ? table[code].replace("隔离 ", "") : "Q";
  note({ scans, code, outlet });
  await snap(`item${k + 1}_scanned`);
  await page.getByRole("button", { name: outlet === "Q" ? "隔离 Q" : outlet, exact: true }).click();
  note({ place: await waitReceipt("place") });
  await snap(`item${k + 1}_placed`);
  await page.getByRole("button", { name: "左臂归位" }).click();
  note({ home: await waitReceipt("home") });
  await page.getByRole("button", { name: "完成本件" }).click();
  note({ done: await waitReceipt("item_done") });
  await snap(`item${k + 1}_done`);
}
writeFileSync(`${out}/e2e_log.json`, JSON.stringify(log, null, 1));
await browser.close();
