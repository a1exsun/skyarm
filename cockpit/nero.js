const el = (id) => document.getElementById(id);
const session = document.querySelector('meta[name="nero-session"]').content;
const mapping = document.querySelector('meta[name="nero-mapping"]')?.content === "1";
let sequence = 0;
let previousPoll = null;
const nowMs = () => Math.round(performance.now());
const headers = { "X-Nero-Session": session };
let current;
let images;
let busy = false;
let pending = false;
let stopping = false;
let lastLive;
let revision = 0;
let latestFrame = 0;
let lastStep = -1;
let heartbeat = 0;
let receivedAt = 0;
let terminal = null;
const endings = new Map(
  Object.entries({
    reviewed: "放回后仅可复看",
    signal_lost: "心跳失联",
    interrupted: "安全停或执行中断",
    timeout: "操作超时",
    ready_timeout: "等待连接超时",
    no_selection: "未选点，等待超时",
    takeover: "会话被接管",
    eof: "控制通道关闭",
    clock_lag: "仿真时钟滞后",
    review_rejected: "复核拒绝，需人工核对",
    unreachable: "路径不可达",
    interlock: "联锁拒绝",
    empty_or_lost: "未夹持或失持",
    tracking: "跟踪异常",
    stale: "请求已过期",
    execution: "执行异常",
    undelivered: "回执未送达",
    source_changed: "工位版本已变化",
    event_limit: "会话事件已达上限",
  }),
);

function station(o) {
  if (
    o.source !== "unverified" ||
    !Array.isArray(o.live?.enabled) ||
    !Number.isSafeInteger(o.step) ||
    o.step < 0 ||
    o.step < lastStep ||
    o.waiting !== (o.frame === 0) ||
    (o.terminal !== null && (typeof o.terminal !== "string" || !o.terminal)) ||
    (terminal && o.terminal !== terminal)
  )
    throw new Error("invalid station");
  const unchanged = lastStep === o.step;
  lastStep = o.step;
  terminal = o.terminal;
  el("station").hidden = false;
  el("clock").textContent = `心跳 #${++heartbeat} · 积分 ${lastStep} 步 · ${(lastStep * 0.002).toFixed(3)} s`;
  if (unchanged && !terminal) el("clock").textContent += " · 步数未变";
  el("source").textContent = "交互仿真 · 实操来源未证实";
  el("outcome").textContent = terminal
    ? `已终止 · ${endings.get(terminal) ?? "请核对工位记录"} (${terminal})`
    : o.live.stopped
      ? "已锁停"
      : o.waiting
        ? "进料 · 等待首帧"
        : "本次会话";
  if (terminal || o.waiting) {
    lastLive = null;
    el("stop").disabled = true;
  }
  if (o.waiting) {
    disableSelection();
    el("unused").hidden = true;
    el("frame").textContent = "尚无触发图";
    el("link").textContent = terminal ? "会话已结束" : o.live.stopped ? "已锁停" : "已收到工位心跳";
    el("blank").textContent = terminal || o.live.stopped ? "未取得首帧" : "正在进料，等待停带与双图";
    el("next").textContent = "无有效画面，禁止操作";
    el("status").textContent = terminal ? "仅供核对终态" : "尚无操作回执";
  }
}

function enabled(o, key) {
  if (terminal || o.waiting) return false;
  if (!o.live) return o.fresh && ["select", "confirm", "clear"].includes(key);
  return o.live.enabled.includes(key) && (key === "estop" || (!o.live.stopped && !o.live.motion && !o.live.pending));
}

function guidance(o) {
  if (terminal) return "会话已结束，仅供核对";
  if (!o.live) return o.fresh ? "点击彩色图或轴深图选点" : "帧已过期，禁止确认";
  if (o.live.stopped) return "工位已锁停，禁止继续";
  if (o.live.motion) return "本次动作已锁定，不可再次抓取";
  if (o.live.pending) return "等待工位回执，禁止重复提交";
  if (enabled(o, "pick_place")) return "可请求抓放，执行前将原点复拍核验";
  if (enabled(o, "confirm")) return "核对选点后确认复看";
  if (enabled(o, "select")) return o.selection ? "此点未获抓放授权，请重新选点" : "点击彩色图或轴深图选点";
  return "等待工位开放选点";
}
const mm = (x) => (1000 * x).toFixed(3);

async function request(path, options = {}) {
  const r = await fetch(path, {
    cache: "no-store",
    mode: "same-origin",
    redirect: "error",
    headers,
    signal: AbortSignal.timeout(1600),
    ...options,
  });
  if (!r.ok) throw new Error("unavailable");
  return r;
}

function draw(o) {
  el("blank").hidden = true;
  el("next").textContent = guidance(o);
  const p = o.selection?.pose ?? o.pose ?? { reasons: [] };
  const marked = o.selection?.point;
  for (const name of ["rgb", "depth"]) {
    const g = el(name).getContext("2d");
    g.putImageData(images[name], 0, 0);
    if (p.height) {
      const scale = o.focal / (1.4 - p.height);
      g.save();
      g.translate(639.5 + scale * p.x, 399.5 - scale * p.y);
      g.rotate((-p.yaw * Math.PI) / 180);
      g.lineWidth = 3;
      g.strokeStyle = p.reasons.length ? "#ffb343" : "#49ddf7";
      g.strokeRect((-scale * p.length) / 2, (-scale * p.width) / 2, scale * p.length, scale * p.width);
      g.restore();
    }
    if (marked) {
      g.beginPath();
      g.arc(...marked, 10, 0, Math.PI * 2);
      g.strokeStyle = "#ff5c54";
      g.lineWidth = 4;
      g.stroke();
    }
  }
  el("frame").textContent = `#${o.frame} · ${o.t_sim === null ? "存档，无原始时钟" : `${o.t_sim.toFixed(3)} s`}`;
  el("link").textContent = o.fresh ? "已连接" : "帧已过期 · 重新采集";
  el("cal").textContent =
    `feed_top 1280 × 800 · 焦距 ${o.focal.toFixed(3)} px · 主点 (639.5, 399.5) · 高 1.4 m · 右 +X，上 +Y`;
  el("digest").textContent = `${o.sha256} / ${session}`;
  el("gate").textContent = {
    archive: "离线观测 · 无停带记录",
    stopped: "光幕报停带 · 待核选点",
    blocked: "光幕未确认停带",
  }[o.gate];
  if (o.archived && o.t_sim !== null) el("gate").textContent = `存档 · ${el("gate").textContent}`;
  if (o.selection?.reviewable && o.gate === "stopped")
    el("gate").textContent = o.archived ? "存档 · 光幕与选点一致" : "光幕与选点一致";
  if (o.curtain) el("gate").textContent += ` · ${o.curtain} 列 · 几何 ${o.geometry_t.toFixed(3)} s`;
  el("points").replaceChildren(
    ...o.points.map((pt) => {
      const b = document.createElement("button");
      b.type = "button";
      b.textContent = `存档点 (${pt.join(", ")})`;
      b.onclick = () => send("select", pt);
      return b;
    }),
  );
  el("pose").textContent = p.height
    ? `中心 (${mm(p.x)}, ${mm(p.y)}) mm · ${mm(p.length)} × ${mm(p.width)} × ${mm(p.height)} mm · 长轴 ${p.yaw.toFixed(2)}°（模 ${p.period}°） · 边距 ${mm(p.edge_m)} mm · 顶面覆盖 ${(p.top_fill * 100).toFixed(2)}%`
    : "无定位";
  el("point").textContent = marked
    ? `像素 ${marked.join(", ")} · XYZ (${o.selection.xyz.map(mm).join(", ")}) mm`
    : "未选点";
  const reasons = o.selection?.reasons ?? p.reasons;
  el("reason").textContent = reasons.length
    ? reasons.join(" · ")
    : marked && !o.selection.reviewable
      ? "点位或光幕未核准"
      : "单帧估计，未校正定位误差";
  const review = o.selection?.single;
  if (review)
    el("reason").textContent += review.matched
      ? " · 单爪视觉复核一致，未授权夹取"
      : ` · 单爪拒绝 ${review.reasons.join(" / ")}`;
  drawControls(o);
}

function drawControls(o) {
  const marked = o.selection?.point;
  el("status").textContent = o.confirmed ? "已确认复看 · 未发机械指令" : `状态版本 ${o.ack}`;
  el("log").replaceChildren(
    ...o.recent.map((r) => {
      const li = document.createElement("li");
      li.textContent = `#${r.seq} ${r.id.slice(-8)} ${r.action} ${r.result} ${r.reason}`;
      return li;
    }),
  );
  el("confirm").disabled = !o.fresh || !o.selection?.reviewable || o.confirmed;
  el("clear").disabled = !o.fresh || !marked;
  if (o.live) {
    lastLive = terminal ? null : o;
    el("live").hidden = false;
    el("unused").hidden = true;
    if (o.waiting === undefined)
      el("source").textContent = o.source === "script" ? "脚本请求 · 实操来源未证实" : "仿真 · 实操来源未证实";
    el("stop").hidden = false;
    const can = (key) => enabled(o, key);
    el("stop").disabled = !can("estop");
    el("refresh").disabled = !can("refresh");
    el("pick").disabled = !can("pick_place");
    el("confirm").disabled = !can("confirm");
    el("clear").disabled = !can("clear") || !marked;
    el("link").textContent = o.live.stopped ? "已锁停" : o.fresh ? "已连接" : "历史画面 · 执行前须复拍";
    const m = o.live.motion;
    el("trajectory").textContent = m ? (m.ended ? "动作已结束" : "动作结束未确认") : "尚未执行";
    el("physical").textContent = "抓取物理结果未独立判定";
    el("authority").textContent = m ? "再次动作未授权 · 禁止再抓和走带" : "";
    const reviewState = {
      sampling: "正在采样",
      review_only: "仅可复看",
      manual: "需人工复核",
      not_requested: "未请求独立复拍",
    };
    el("review").textContent =
      `原回执 ${o.live.arrival ?? "未知"}${m ? ` · ${reviewState[m.review] ?? "未确认"}` : ""}`;
    const phase = {
      idle: o.confirmed ? "复看已确认" : marked ? "已收到选点" : can("select") ? "等待选点" : "等待操作权限",
      queued: "已排队",
      checking: "正在核对新帧和光幕",
      ready: "正在检查路径",
      moving: "执行中",
      verified: "等待工位回执",
      reselect: "复核未通过，请重新选点",
    };
    const receipt = o.recent.find(
      (r) => ["done", "failed", "dropped"].includes(r.result) && ["pick_place", "refresh", "estop"].includes(r.action),
    );
    el("phase").textContent = o.live.stopped
      ? "停止已锁定 · 请核对回执"
      : !o.live.pending && receipt?.result === "failed"
        ? `请求失败 · ${receipt.reason}`
        : phase[o.live.phase];
    const check = o.live.check;
    if (check && !check.passed) {
      const reasons = [...check.reasons, ...(check.single?.reasons ?? [])];
      el("reason").textContent =
        `#${check.frame} 复核拒绝 · ${reasons.join(" / ") || "连续性或光幕未确认"} · 请重新选点`;
    }
    if (m) {
      if (!o.fresh) el("link").textContent = "历史画面 · 已锁定";
      if (!o.live.stopped) el("phase").textContent = o.live.pending ? "等待工位回执" : "本次操作已锁定";
      if (check && !check.passed) el("reason").textContent = "复核未通过 · 禁止再次动作";
      el("status").textContent = `动作 #${m.id.slice(-8)} · 请核对回执`;
    }
    if (o.live.pending && !o.live.stopped) {
      el("phase").textContent =
        m?.review === "sampling"
          ? "放回后采样复看"
          : o.live.phase === "checking"
            ? m
              ? "放回复拍核验中"
              : "执行前复拍核验中"
            : (phase[o.live.phase] ?? "等待工位回执");
    }
    if (o.live.pending) el("status").textContent = `#${o.live.pending.slice(-8)} · 等待实际回执`;
    if (terminal) {
      el("link").textContent = "会话已结束";
      el("phase").textContent = "已终止 · 禁止继续操作";
      el("status").textContent = receipt
        ? `${receipt.action} · ${receipt.result} · ${receipt.reason}`
        : "无机械终态回执";
      if (check && !check.passed) el("reason").textContent = "复核未通过，需人工核对";
    }
  }
}

function preview(bytes, channels) {
  const image = new ImageData(1280, 800);
  const out = image.data;
  for (let i = 0, j = 0; i < bytes.length; i += channels, j += 4) {
    out[j] = bytes[i];
    out[j + 1] = bytes[channels === 3 ? i + 1 : i];
    out[j + 2] = bytes[i + channels - 1];
    out[j + 3] = 255;
  }
  return image;
}

async function refresh(planned = nowMs()) {
  if (busy || pending || stopping) return;
  const version = revision;
  busy = true;
  let stage = "state";
  const timing = { seq: (previousPoll?.seq ?? 0) + 1, returned_ms: null, drawn_ms: null, stage: "ok" };
  const stateHeaders = { ...headers };
  if (mapping)
    stateHeaders["X-Nero-Poll"] = JSON.stringify({
      seq: timing.seq,
      planned_ms: planned,
      start_ms: nowMs(),
      visible: document.visibilityState === "visible",
      previous: previousPoll,
    });
  try {
    const o = await (await request("/state", { headers: stateHeaders })).json();
    timing.returned_ms = nowMs();
    if (o.session !== session || !Number.isSafeInteger(o.frame) || o.frame < latestFrame) throw new Error("session");
    if (o.waiting !== undefined || o.terminal !== undefined || lastStep >= 0) station(o);
    else if (o.frame < 1) throw new Error("missing frame");
    receivedAt = performance.now();
    if (o.waiting) {
      timing.drawn_ms = nowMs();
      return;
    }
    // Terminal evidence must survive a failed or interrupted last image transfer.
    if (terminal && current?.frame !== o.frame) drawControls(o);
    if (current?.frame !== o.frame) {
      latestFrame = o.frame;
      if (o.live && !terminal) {
        lastLive = o;
        el("stop").hidden = false;
        el("stop").disabled = !enabled(o, "estop");
      }
      disableSelection();
      el("link").textContent = "正在核对双图";
      const frame = {};
      for (const name of ["rgb", "depth"]) {
        stage = `${name}-fetch`;
        const mime = "application/octet-stream";
        const channels = name === "rgb" ? 3 : 1;
        const size = 1280 * 800 * channels;
        const response = await request(`/${o.frame}/${name}`, {
          headers: { ...headers, Accept: mime },
        });
        stage = `${name}-headers`;
        if (
          response.status !== 200 ||
          response.headers.get("X-Nero-Preview") !== `/${o.frame}/${name} 1280x800` ||
          response.headers.get("Content-Type") !== mime ||
          response.headers.get("Content-Length") !== String(size) ||
          response.headers.get("Cache-Control") !== "no-store"
        )
          throw new Error("invalid preview");
        stage = `${name}-bytes`;
        const bytes = new Uint8Array(await response.arrayBuffer());
        if (bytes.length !== size) throw new Error("invalid length");
        stage = `${name}-pixels`;
        frame[name] = preview(bytes, channels);
      }
      if (!terminal && (pending || version !== revision)) {
        timing.stage = "superseded";
        return;
      }
      if (o.live && !terminal && performance.now() - receivedAt >= 2000) throw new Error("stale");
      images = frame;
    }
    stage = "draw";
    if (terminal || (!pending && version === revision)) {
      if (
        current?.frame !== o.frame ||
        current?.ack !== o.ack ||
        current?.fresh !== o.fresh ||
        current?.terminal !== o.terminal ||
        JSON.stringify(current?.live) !== JSON.stringify(o.live) ||
        current?.recent[0]?.seq !== o.recent[0]?.seq
      )
        draw(o);
      current = o;
      timing.drawn_ms = nowMs();
    } else timing.stage = "superseded";
  } catch {
    timing.stage = stage;
    offline();
    el("link").textContent += ` · ${stage}`;
  } finally {
    previousPoll = { ...timing, end_ms: nowMs() };
    busy = false;
  }
}
function disableSelection() {
  current = null;
  el("blank").hidden = false;
  el("blank").textContent = "画面不可用";
  for (const id of ["point", "pose", "gate", "reason", "cal", "digest", "frame"]) el(id).textContent = "";
  el("points").replaceChildren();
  el("confirm").disabled = el("clear").disabled = true;
  for (const name of ["rgb", "depth"]) el(name).getContext("2d").clearRect(0, 0, 1280, 800);
  el("pick").disabled = el("refresh").disabled = true;
}
function offline() {
  disableSelection();
  el("link").textContent = "失联 · 禁止确认";
  el("next").textContent = terminal ? "终态已保留，画面不可用" : "失联，禁止确认或抓放";
  if (!terminal) {
    el("outcome").textContent = "工位状态未知";
    el("phase").textContent = "等待重新核对";
    el("status").textContent = "回执未知，等待复核";
    el("trajectory").textContent = "当前动作状态未知";
  }
}
function clickData(e, rect, seq) {
  if (e?.button !== 0 || !(e.detail > 0) || !visualViewport) return null;
  const { left, top, width, height } = rect;
  const v = visualViewport;
  return {
    seq,
    target: e.currentTarget.id,
    client: [e.clientX, e.clientY],
    rect: [left, top, width, height],
    viewport: [innerWidth, innerHeight],
    visual: [v.offsetLeft, v.offsetTop, v.width, v.height, v.scale],
    scroll: [scrollX, scrollY],
    dpr: devicePixelRatio,
    at_ms: e.timeStamp,
    visible_frame: current?.frame ?? 0,
  };
}
async function send(action, point = null, e, rect) {
  const emergency = action === "estop";
  const shown = emergency ? lastLive : current;
  if (!shown || stopping || (!emergency && pending)) return;
  if (!enabled(shown, action)) return;
  if (!emergency && shown.live && performance.now() - receivedAt >= 2000) return offline();
  if (emergency) stopping = true;
  else pending = true;
  revision++;
  const { frame, ack } = shown;
  const id = crypto.randomUUID().replaceAll("-", "");
  try {
    const command = { session, frame, ack, id, action, point };
    if (mapping) {
      // Never delay a stop or manufacture coordinates for a non-pointer activation.
      sequence++;
      try {
        command.click = clickData(e, rect ?? e?.currentTarget.getBoundingClientRect(), sequence);
        if (JSON.stringify(command).length > 1024) command.click = null;
      } catch {
        command.click = null;
      }
    }
    const r = await (
      await request("/review", {
        method: "POST",
        headers: { ...headers, "Content-Type": "application/json" },
        body: JSON.stringify(command),
      })
    ).json();
    if (r.id !== id || r.frame !== frame || r.request_ack !== ack) throw new Error("stale");
  } catch {
    offline();
  } finally {
    if (emergency) stopping = false;
    else pending = false;
    await refresh();
  }
}
for (const name of ["rgb", "depth"]) {
  el(name).onclick = (e) => {
    const b = e.currentTarget.getBoundingClientRect();
    return send(
      "select",
      [Math.floor(((e.clientX - b.left) * 1280) / b.width), Math.floor(((e.clientY - b.top) * 800) / b.height)],
      e,
      b,
    );
  };
}
el("stop").onclick = (e) => send("estop", null, e);
el("refresh").onclick = (e) => send("refresh", null, e);
el("pick").onclick = (e) => send("pick_place", current?.selection?.point, e);
el("confirm").onclick = (e) => send("confirm", null, e);
el("clear").onclick = (e) => send("clear", null, e);
refresh();
let due = nowMs() + 500;
setInterval(() => {
  if ((current?.live || lastStep >= 0) && !terminal && performance.now() - receivedAt >= 2000) offline();
  const tick = nowMs();
  const planned = Math.min(due, tick);
  due = tick + 500;
  return refresh(planned);
}, 500);
