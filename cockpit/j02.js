// J02: the frozen intent pair never grants permission to move.
const el = (id) => document.getElementById(id);
const session = document.querySelector('meta[name="nero-session"]').content;
const headers = { "X-Nero-Session": session };
const lanes = ["A", "B", "C", "D", "Q"];
const targets = { rgb: "select", confirm: "confirm", refresh: "refresh", execute: "execute", stop: "estop" };
for (const lane of lanes) targets[lane] = "route";
const phases = new Map(
  Object.entries({
    waiting: "等待进料",
    feed: "进料中",
    ready: "停带复核",
    recheck: "复拍核验中",
    renew: "静止复拍核验",
    index: "接收带换位",
    moving: "执行中",
    rejected: "工位拒绝",
    stopped: "已锁停",
    done: "动作结束 · 待核",
  }),
);
let shown, last, pair, chain, terminal, rules;
let pending = null,
  stopped = false,
  committed = false,
  polling = false;
let revision = 0,
  sequence = 0,
  received = 0,
  previous = null;
const now = () => Math.round(performance.now());
const integer = (n) => Number.isSafeInteger(n) && n >= 0;
function requireValid(ok) {
  if (!ok) throw new Error("invalid public observation");
}
async function request(path, opts = {}) {
  const r = await fetch(path, {
    headers,
    mode: "same-origin",
    redirect: "error",
    cache: "no-store",
    signal: AbortSignal.timeout(1600),
    ...opts,
  });
  requireValid(r.status === 200);
  return r;
}
function validShot(shot, step) {
  requireValid(
    integer(shot.shot) &&
      shot.shot > 0 &&
      integer(shot.geometry_step) &&
      shot.geometry_step % 10 === 0 &&
      shot.geometry_step < step &&
      Number.isFinite(shot.t) &&
      Math.abs(shot.t - (shot.geometry_step + 1) * 0.002) < 1e-8 &&
      Array.isArray(shot.codes),
  );
  for (const c of shot.codes) {
    requireValid(
      typeof c.text === "string" &&
        typeof c.format === "string" &&
        Array.isArray(c.corners) &&
        c.corners.length === 4 &&
        c.corners.every(
          (p) =>
            Array.isArray(p) &&
            p.length === 2 &&
            p.every(Number.isFinite) &&
            p[0] >= 0 &&
            p[0] < 1280 &&
            p[1] >= 0 &&
            p[1] < 800,
        ),
    );
  }
}
function validate(s) {
  requireValid(
    /^[a-f0-9]{32}$/.test(session) &&
      s.session === session &&
      s.source === "unverified" &&
      integer(s.step) &&
      integer(s.frame) &&
      integer(s.ack) &&
      typeof s.intent_open === "boolean" &&
      integer(s.intent_frame) &&
      integer(s.renew_frame) &&
      integer(s.grip_frame) &&
      (!last || ["intent_frame", "renew_frame", "grip_frame"].every((k) => !last[k] || last[k] === s[k])) &&
      (!s.renew_frame || (s.intent_frame > 0 && s.renew_frame === s.intent_frame + 2)) &&
      (!s.grip_frame || (s.renew_frame > 0 && s.grip_frame === s.renew_frame + 2)) &&
      s.frame === (s.grip_frame || s.renew_frame || s.intent_frame) &&
      typeof s.phase === "string" &&
      Array.isArray(s.enabled) &&
      typeof s.rules === "string" &&
      Array.isArray(s.recent) &&
      (!last || (s.step >= last.step && s.frame >= last.frame && s.ack >= last.ack)) &&
      (rules === undefined || s.rules === rules) &&
      (!terminal || JSON.stringify(terminal) === JSON.stringify(s.terminal)),
  );
  if (s.terminal !== null) requireValid(typeof s.terminal.status === "string" && typeof s.terminal.reason === "string");
  if (!s.frame) {
    requireValid(!s.wide && !s.narrow);
    return;
  }
  validShot(s.wide, s.step);
  requireValid(s.frame === s.wide.shot && s.wide.camera === "feed_top");
  if (s.narrow !== null) {
    validShot(s.narrow, s.step);
    requireValid(
      /^scan_[01]_[012]$/.test(s.narrow.camera) &&
        s.narrow.shot === s.frame + 1 &&
        s.narrow.geometry_step === s.wide.geometry_step,
    );
  }
  if (last?.frame === s.frame)
    requireValid(
      JSON.stringify([s.wide, s.narrow, s.receipt]) === JSON.stringify([last.wide, last.narrow, last.receipt]),
    );
  else if (last?.frame)
    requireValid(s.frame > (last.narrow?.shot ?? last.frame) && s.wide.geometry_step > last.wide.geometry_step);
}
function stoppedBelt(r) {
  return (
    r?.status === "stopped" &&
    r.speed === 0 &&
    [0, -0.3].includes(r.target) &&
    Number.isFinite(r.velocity) &&
    Math.abs(r.velocity) <= 0.01 &&
    Number.isFinite(r.center) &&
    Math.abs(r.center - r.target) <= 0.02 &&
    Array.isArray(r.bounds) &&
    r.bounds.length === 4 &&
    r.bounds.every(Number.isFinite) &&
    r.bounds[0] < r.bounds[1] &&
    r.bounds[2] < r.bounds[3] &&
    Math.abs((r.bounds[0] + r.bounds[1]) / 2 - r.center) < 1e-7
  );
}
async function pixels(shot) {
  const path = `/${shot.shot}/rgb`,
    mime = "application/octet-stream";
  const r = await request(path, { headers: { ...headers, Accept: mime } });
  requireValid(
    r.headers.get("Content-Type") === mime &&
      r.headers.get("Cache-Control") === "no-store" &&
      r.headers.get("X-Nero-Preview") === `${path} 1280x800` &&
      r.headers.get("Content-Length") === "3072000",
  );
  const bytes = new Uint8Array(await r.arrayBuffer());
  requireValid(bytes.length === 3072000);
  const image = new ImageData(1280, 800);
  for (let i = 0, j = 0; i < bytes.length; i += 3, j += 4) {
    image.data[j] = bytes[i];
    image.data[j + 1] = bytes[i + 1];
    image.data[j + 2] = bytes[i + 2];
    image.data[j + 3] = 255;
  }
  return image;
}
function line(text) {
  const li = document.createElement("li");
  li.textContent = text;
  return li;
}
function draw(id, shot, image, rows) {
  if (!shot) return;
  const g = el(id).getContext("2d");
  g.putImageData(image, 0, 0);
  g.lineWidth = 4;
  g.strokeStyle = "#ffc851";
  g.fillStyle = "#ffc851";
  g.font = "bold 30px system-ui";
  for (const code of shot.codes) {
    const [x, y] = code.corners[0];
    g.beginPath();
    g.moveTo(x, y);
    for (const p of code.corners.slice(1)) g.lineTo(...p);
    g.closePath();
    g.stroke();
    const index = rows.length + 1;
    g.fillText(String(index), Math.min(x, 1220), Math.max(32, y - 6));
    rows.push(line(`框 ${index} · #${shot.shot} ${code.format} · ${JSON.stringify(code.text)}`));
  }
  if (id === "rgb" && chain) {
    g.beginPath();
    g.strokeStyle = "#69ffe3";
    g.arc(...chain.point, 12, 0, Math.PI * 2);
    g.stroke();
  }
}
function clear() {
  shown = pair = chain = null;
  for (const id of ["rgb", "narrow"]) el(id).getContext("2d").clearRect(0, 0, 1280, 800);
  el("codes").replaceChildren();
  el("wideInfo").textContent = el("narrowInfo").textContent = "无同步画面";
  el("gate").textContent = "停带未确认";
}
function intentOpen() {
  return (
    shown?.frame &&
    shown.intent_open === true &&
    shown.intent_frame === shown.frame &&
    performance.now() < expires &&
    (shown.step - shown.wide.geometry_step) * 2 + performance.now() - received < 180000
  );
}
function can(action) {
  if (terminal || stopped || !last?.enabled.includes(action)) return false;
  if (action === "estop") return true;
  if (
    pending ||
    committed ||
    !shown?.frame ||
    shown !== last ||
    performance.now() - received >= 2000 ||
    shown.phase !== "ready"
  )
    return false;
  if (action === "refresh") return false;
  if (!intentOpen() || !stoppedBelt(shown.receipt)) return false;
  if (action === "select") return true;
  if (!chain || chain.frame !== shown.frame || chain.ack !== shown.ack) return false;
  if (action === "confirm") return chain.action === "select";
  if (action === "route") return chain.action === "confirm" || chain.action === "route";
  return action === "execute" && chain.action === "route" && lanes.includes(chain.lane);
}
// A finished route waits for the next state before execute is allowed. Keep execute clickable then and queue it.
// Buttons are only aria-disabled: a disabled button would swallow the click without any trace.
function awaiting() {
  return chain?.action === "route" && lanes.includes(chain.lane) && !pending && !committed && !terminal && !stopped;
}
let queued = null;
function controls() {
  for (const [id, action] of Object.entries(targets))
    if (id !== "rgb")
      el(id).setAttribute("aria-disabled", String(!(can(action) || (action === "execute" && awaiting()))));
  for (const lane of lanes) el(lane).setAttribute("aria-pressed", String(chain?.lane === lane));
  el("point").textContent = chain ? `原图 (${chain.point.join(", ")})` : "尚未选点";
  el("execute").textContent = chain?.lane ? `请求复拍并送往 ${chain.lane}` : "请求复拍并执行";
  el("guide").textContent = guide();
}
function guide() {
  if (terminal) return "已终止，仅供核对";
  if (stopped) return "安全停已请求，请核对回执";
  if (pending) return "等待请求回执";
  if (committed) return "意向已提交，等待复核与执行回执";
  if (!shown?.frame || shown !== last) return "画面加载中，看到画面后再点";
  if (!intentOpen()) return "意向已过期或锁定，不可执行";
  return `${next()} · 意向剩余 ${left()} s`;
}
function left() {
  const used = (shown.step - shown.wide.geometry_step) * 2 + performance.now() - received;
  return Math.max(0, Math.floor(Math.min(expires - performance.now(), 180000 - used) / 1000));
}
function next() {
  if (!stoppedBelt(shown.receipt)) return "停带不满足要求";
  if (can("execute")) return "核对所选接收带后再执行";
  if (can("route")) return "请显式选择接收带";
  if (can("confirm")) return "请核对原点";
  return can("select") ? "意向图仅供选点 · 无运动许可" : "工位未授权";
}
let executionId = null;
let requestedLane = null;
let expires = 0;
let generation = 0;
function outcome(t) {
  if (!t) return requestedLane ? `请求 ${requestedLane} · 落道待核` : "落道待核";
  if (t.status === "estop") return "安全停已确认";
  if (t.status === "rejected" || t.status === "failed") return `拒绝或失败 · ${t.reason} · 未确认隔离`;
  if (
    t.status === "verified" &&
    t.verified === true &&
    executionId &&
    t.id === executionId &&
    lanes.includes(t.actual_lane)
  ) {
    if (t.actual_lane !== requestedLane) {
      const actual = t.actual_lane === "Q" ? "Q（已隔离）" : t.actual_lane;
      return `错道 · 请求 ${requestedLane} · 实际 ${actual}`;
    }
    return t.actual_lane === "Q" ? "已独立核实隔离至 Q" : `已核实实际接收带 ${t.actual_lane}`;
  }
  return `终止 · ${t.reason} · 实际落道待核`;
}
function update(s) {
  const rows = [];
  if (s.frame) {
    draw("rgb", s.wide, pair.wide, rows);
    draw("narrow", s.narrow, pair.narrow, rows);
    el("wideInfo").textContent = `#${s.frame} · ${s.wide.t.toFixed(3)} s · 几何步 ${s.wide.geometry_step}`;
    el("narrowInfo").textContent = s.narrow
      ? `${s.narrow.camera} #${s.narrow.shot} · ${s.narrow.t.toFixed(3)} s`
      : "未采集窄场图";
    el("codes").replaceChildren(...(rows.length ? rows : [line("没有解码框，覆盖情况待核")]));
    el("gate").textContent = stoppedBelt(s.receipt)
      ? `光幕停带 · 中心 X ${(s.receipt.center * 1000).toFixed(1)} mm · 目标 ${s.receipt.target * 1000} mm`
      : "停带未确认";
  }
  el("rules").textContent = rules || "未发布";
  el("clock").textContent = `心跳 #${previous?.seq + 1 || 1} · 步 ${s.step} · ${(s.step * 0.002).toFixed(3)} s`;
  el("phase").textContent = terminal ? "会话终止" : (phases.get(s.phase) ?? "状态待核");
  el("groups").textContent =
    `意向 #${s.intent_frame || "—"} · 换位前 #${s.renew_frame || "—"} · 抓取前 #${s.grip_frame || "—"}`;
  el("version").textContent = `版本 ${s.ack}`;
  el("history").replaceChildren(
    ...s.recent.slice(0, 8).map((r) => line(`#${r.frame} · ${r.id.slice(-8)} ${r.action} ${r.result} ${r.reason}`)),
  );
  shown = s;
  controls();
  if (queued && (can("execute") || !awaiting() || performance.now() - queued.at > 3000)) {
    const q = queued;
    queued = null;
    if (can("execute")) submit(q.id, q.e);
    else el("reply").textContent = `排队的执行未受理 · ${guide()}`;
  }
}
function lost() {
  generation++;
  clear();
  el("phase").textContent = "失联或观测不一致 · 已锁定";
  el("clock").textContent = "心跳未确认";
  if (!terminal) el("reply").textContent = "连接异常，回执待核";
  controls();
}
let again = false;
async function poll(planned) {
  if (polling) {
    again ||= planned === undefined; // only a submit's refresh is retried, timer ticks stay dropped
    return;
  }
  planned ??= now();
  polling = true;
  const version = revision;
  const timing = { seq: (previous?.seq ?? 0) + 1, returned_ms: null, drawn_ms: null, stage: "ok" };
  const start = performance.now();
  let stage = "state";
  try {
    const sample = {
      seq: timing.seq,
      planned_ms: planned,
      start_ms: now(),
      visible: document.visibilityState === "visible",
      previous,
    };
    const s = await (
      await request("/state", { headers: { ...headers, "X-Nero-Poll": JSON.stringify(sample) } })
    ).json();
    timing.returned_ms = now();
    validate(s);
    if (version !== revision) {
      timing.stage = "superseded";
      return;
    }
    terminal = s.terminal;
    rules = s.rules;
    if (s.intent_frame && !last?.intent_frame) expires = start + 180000;
    last = s;
    el("result").textContent = outcome(terminal);
    if (terminal || chain?.ack !== s.ack || chain?.frame !== s.frame) chain = null;
    if (!s.frame || shown?.frame !== s.frame) {
      clear();
      controls();
      if (s.frame) {
        stage = "rgb-fetch";
        const wide = await pixels(s.wide);
        const narrow = s.narrow ? await pixels(s.narrow) : null;
        if (version !== revision) {
          timing.stage = "superseded";
          return;
        }
        pair = { wide, narrow };
      }
    }
    stage = "draw";
    requireValid(performance.now() - start < 2000);
    received = start;
    update(s);
    timing.drawn_ms = now();
  } catch {
    timing.stage = stage;
    lost();
  } finally {
    previous = { ...timing, end_ms: now() };
    polling = false;
    if (again) {
      again = false;
      poll();
    }
  }
}
function pick(e) {
  const { clientX, clientY, timeStamp, button, detail } = e;
  return { clientX, clientY, timeStamp, button, detail };
}
function clickData(e, b) {
  if (e?.button !== 0 || !(e.detail > 0) || !globalThis.visualViewport) return null;
  const v = visualViewport;
  return {
    seq: sequence,
    target: e.currentTarget.id,
    client: [e.clientX, e.clientY],
    rect: [b.left, b.top, b.width, b.height],
    viewport: [innerWidth, innerHeight],
    visual: [v.offsetLeft, v.offsetTop, v.width, v.height, v.scale],
    scroll: [scrollX, scrollY],
    dpr: devicePixelRatio,
    at_ms: e.timeStamp,
    visible_frame: shown?.frame ?? 0,
  };
}
async function submit(id, e) {
  const action = targets[id];
  if (!can(action)) {
    if (action === "execute" && awaiting() && !queued) {
      const t = e?.currentTarget;
      queued = { id, e: e && { ...pick(e), currentTarget: t }, at: performance.now() };
      el("reply").textContent = "执行已排队 · 画面刷新后自动提交";
    } else
      el("reply").textContent =
        !shown?.frame || shown !== last
          ? "画面尚未显示，本次点击未受理，看到画面后请重新点选"
          : `本次点击未受理 · ${guide()} · 条件满足后可重点`;
    controls();
    return;
  }
  const { frame, ack } = last;
  const origin = generation;
  const b = el(id).getBoundingClientRect();
  const linked = ["confirm", "route", "execute"].includes(action);
  const point =
    action === "select"
      ? [Math.floor(((e.clientX - b.left) * 1280) / b.width), Math.floor(((e.clientY - b.top) * 800) / b.height)]
      : linked
        ? chain.point
        : null;
  if (point && (!point.every(integer) || point[0] >= 1280 || point[1] >= 800)) return;
  const lane = action === "route" ? id : action === "execute" ? chain.lane : null;
  const key = crypto.randomUUID().replaceAll("-", "");
  const command = {
    session,
    frame,
    ack,
    id: key,
    action,
    point,
    lane,
    previous: linked ? chain.id : null,
    click: null,
  };
  sequence++;
  try {
    command.click = clickData(e, b);
  } catch {
    command.click = null;
  }
  if (JSON.stringify(command).length > 1024) command.click = null;
  if (action === "estop") stopped = true;
  if (action === "execute") {
    committed = true;
    executionId = key;
    requestedLane = lane;
  }
  revision++;
  pending = key;
  chain = null;
  controls();
  el("reply").textContent = `#${key.slice(-8)} · 等待回执`;
  try {
    const r = await (
      await request("/review", {
        method: "POST",
        headers: { ...headers, "Content-Type": "application/json" },
        body: JSON.stringify(command),
      })
    ).json();
    if (pending !== key || terminal || origin !== generation) return;
    requireValid(
      r.id === key &&
        r.frame === frame &&
        r.request_ack === ack &&
        integer(r.ack) &&
        r.ack >= ack &&
        ["done", "queued", "rejected", "failed", "dropped"].includes(r.result) &&
        typeof r.reason === "string",
    );
    if (action === "execute" && !["queued", "done"].includes(r.result)) executionId = null;
    const label = new Map([
      ["queued", "已受理，执行待核"],
      ["rejected", "请求被拒绝"],
      ["failed", "操作失败"],
      ["dropped", "请求中断"],
      ["done", "指令已结束"],
    ]);
    el("reply").textContent = `#${key.slice(-8)} · ${label.get(r.result)} · ${r.reason}`;
    if (
      r.result === "done" &&
      r.ack > ack &&
      ["select", "confirm", "route"].includes(action) &&
      origin === generation &&
      shown?.frame === frame
    ) {
      chain = { frame, ack: r.ack, id: key, point, lane, action };
    }
  } catch {
    if (pending === key) {
      lost();
      el("reply").textContent = "请求结果未知，须核对回执";
    }
  } finally {
    if (pending === key) {
      pending = null;
      revision++;
      controls(); // enable a queueable execute now; the refresh below can lag behind the simulation
      await poll();
    }
  }
}
for (const id of Object.keys(targets)) el(id).onclick = (e) => submit(id, e);
poll();
let due = now() + 500;
setInterval(() => {
  const tick = now();
  if (shown && !terminal && tick - received >= 2000) lost();
  controls();
  const planned = Math.min(due, tick);
  due = tick + 500;
  return poll(planned);
}, 500);
