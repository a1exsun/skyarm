const el = (id) => document.getElementById(id);
const session = document.querySelector('meta[name="nero-session"]').content;
const headers = { "X-Nero-Session": session };
let current;
let images;
let busy = false;
let pending = false;
let stopping = false;
let lastLive;
let revision = 0;
let latestFrame = 0;
const mm = (x) => (1000 * x).toFixed(3);

async function request(path, options = {}) {
  const r = await fetch(path, { headers, signal: AbortSignal.timeout(1600), ...options });
  if (!r.ok) throw new Error("unavailable");
  return r;
}

function draw(o) {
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
  el("frame").textContent = `#${o.frame} · ${o.t_sim === null ? "存档，无原始时钟" : `${o.t_sim} s`}`;
  el("link").textContent = o.fresh ? "已连接" : "帧已过期 · 重新采集";
  el("cal").textContent =
    `feed_top 1280 × 800 · 焦距 ${o.focal.toFixed(3)} px · 主点 (639.5, 399.5) · 高 1.4 m · 右 +X，上 +Y`;
  el("digest").textContent = `${o.sha256} / ${session}`;
  el("gate").textContent = {
    archive: "离线观测 · 无停带记录",
    stopped: "已收到停止状态 · 待核光幕",
    blocked: "停带未确认",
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
  el("status").textContent = o.confirmed ? "已确认复看 · 未发机械指令" : `复看版本 ${o.ack}`;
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
    lastLive = o;
    el("live").hidden = false;
    el("unused").hidden = true;
    el("source").textContent = o.source === "script" ? "脚本请求 · 实操来源未证实" : "仿真 · 实操来源未证实";
    el("stop").hidden = false;
    const enabled = (key) => o.live.enabled.includes(key);
    el("stop").disabled = !enabled("estop");
    el("refresh").disabled = !enabled("refresh");
    el("pick").disabled = !enabled("pick_place");
    el("confirm").disabled = !enabled("confirm");
    el("clear").disabled = !enabled("clear") || !marked;
    el("link").textContent = o.fresh ? "已连接" : "历史画面 · 执行前须复拍";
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
      idle: "等待选点",
      queued: "已排队",
      checking: "正在核对新帧和光幕",
      ready: "正在检查路径",
      moving: "执行中",
      verified: "等待工位回执",
      reselect: "复核未通过，请重新选点",
    };
    const terminal = o.recent.find(
      (r) => ["done", "failed", "dropped"].includes(r.result) && ["pick_place", "refresh", "estop"].includes(r.action),
    );
    el("phase").textContent = o.live.stopped
      ? "停止已锁定 · 请核对回执"
      : !o.live.pending && terminal?.result === "failed"
        ? "操作失败，请重新取像并选点"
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
    if (o.live.pending) el("status").textContent = `#${o.live.pending.slice(-8)} · 等待实际回执`;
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

async function refresh() {
  if (busy || pending || stopping) return;
  const version = revision;
  busy = true;
  let stage = "state";
  try {
    const o = await (await request("/state")).json();
    if (o.session !== session || !Number.isSafeInteger(o.frame) || o.frame < 1 || o.frame < latestFrame)
      throw new Error("session");
    if (current?.frame !== o.frame) {
      latestFrame = o.frame;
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
          cache: "no-store",
          mode: "same-origin",
          redirect: "error",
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
      if (pending || version !== revision) return;
      images = frame;
    }
    stage = "draw";
    if (!pending && version === revision) {
      if (
        current?.frame !== o.frame ||
        current?.ack !== o.ack ||
        current?.fresh !== o.fresh ||
        current?.live?.phase !== o.live?.phase ||
        current?.recent[0]?.seq !== o.recent[0]?.seq
      )
        draw(o);
      current = o;
    }
  } catch {
    offline();
    el("link").textContent += ` · ${stage}`;
  } finally {
    busy = false;
  }
}
function disableSelection() {
  current = null;
  el("confirm").disabled = el("clear").disabled = true;
  for (const name of ["rgb", "depth"]) el(name).getContext("2d").clearRect(0, 0, 1280, 800);
  el("pick").disabled = el("refresh").disabled = true;
}
function offline() {
  disableSelection();
  el("link").textContent = "失联 · 禁止确认";
  el("status").textContent = "回执未知，等待复核";
}
async function send(action, point = null) {
  const emergency = action === "estop";
  const shown = emergency ? lastLive : current;
  if (!shown || stopping || (!emergency && pending)) return;
  if (shown.live ? !shown.live.enabled.includes(action) : !shown.fresh) return;
  if (emergency) stopping = true;
  else pending = true;
  revision++;
  const { frame, ack } = shown;
  const id = crypto.randomUUID().replaceAll("-", "");
  try {
    const r = await (
      await request("/review", {
        method: "POST",
        headers: { ...headers, "Content-Type": "application/json" },
        body: JSON.stringify({ session, frame, ack, id, action, point }),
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
    send("select", [
      Math.floor(((e.clientX - b.left) * 1280) / b.width),
      Math.floor(((e.clientY - b.top) * 800) / b.height),
    ]);
  };
}
el("stop").onclick = () => send("estop");
el("refresh").onclick = () => send("refresh");
el("pick").onclick = () => send("pick_place", current?.selection?.point);
el("confirm").onclick = () => send("confirm");
el("clear").onclick = () => send("clear");
refresh();
setInterval(refresh, 500);
