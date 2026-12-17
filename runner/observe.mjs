// Read-only load client. No user profile, actions, or saved page contents.
import { createHash } from "node:crypto";
import process from "node:process";
import { chromium } from "../cockpit/node_modules/playwright-core/index.mjs";

const port = Number(process.argv[2]);
if (!Number.isInteger(port) || port < 1024 || port > 65535) throw Error("invalid port");
const origin = `http://127.0.0.1:${port}`;
const paths = new Set(["/", "/app.css", "/app.js", "/reply.js", "/api/state?view=closeup"]);
const browser = await chromium.launch({
  headless: true,
  executablePath: "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
  timeout: 10000,
});
try {
  const context = await browser.newContext({ acceptDownloads: false, serviceWorkers: "block" });
  let denied = false;
  await context.route("**/*", (route) => {
    const req = route.request();
    const url = new URL(req.url());
    const path = url.pathname + url.search;
    if (
      req.method() === "GET" &&
      url.origin === origin &&
      (paths.has(path) || /^\/api\/frame\?id=\d+&cam=(top|closeup)$/.test(path))
    )
      return route.continue();
    denied = true;
    return route.abort();
  });
  const page = await context.newPage();
  await page.goto(origin, { timeout: 10000 });
  const begin = performance.now();
  let last = 0;
  let first;
  let changed = begin;
  while (performance.now() - begin < 630000) {
    const sample = await page.evaluate(() => {
      const top = document.getElementById("top");
      const aux = document.getElementById("aux");
      const frame = Number(top.dataset.frame);
      return {
        frame,
        challenge: document.getElementById("challenge").textContent,
        live:
          document.getElementById("link").textContent === "已连接" &&
          top.complete &&
          top.naturalWidth > 0 &&
          aux.complete &&
          aux.naturalWidth > 0,
      };
    });
    const now = performance.now();
    if (denied || now - changed > 3000) throw Error("blocked request or stale display");
    if (sample.live && sample.frame > last) {
      last = sample.frame;
      changed = now;
      const token = /^挑战码 ([0-9a-f]{32})$/.exec(sample.challenge)?.[1];
      if (!token) throw Error("missing session");
      const session = createHash("sha256").update(token).digest("hex");
      console.log(JSON.stringify({ ms: now - begin, frame: last, session }));
      first ??= now;
      if (now - first >= 601000) break;
    }
    await page.waitForTimeout(400);
  }
} finally {
  await browser.close();
}
