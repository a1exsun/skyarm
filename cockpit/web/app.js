// Cockpit client: polls the whitelisted state, shows frames, sends commands. It never judges a choice:
// every outlet is always offered and the gateway decides only on physical or timing grounds.
import { localReply } from "./reply.js";

const SESSION = document.querySelector('meta[name="cockpit-session"]').content;
const $ = (id) => document.getElementById(id);
const OUTLET_NAME = { A: "A", B: "B", C: "C", D: "D", Q: "隔离 Q" };
const STATUS_NAME = {
  rejected: "拒收",
  queued: "排队",
  running: "执行中",
  done: "完成",
  failed: "失败",
  dropped: "作废",
};
const state = { obs: null, frame: 0, pick: null, urls: {}, fails: 0 };

async function api(path, opts = {}) {
  const headers = { "X-Cockpit-Session": SESSION, ...(opts.headers || {}) };
  return fetch(path, { ...opts, headers, cache: "no-store" });
}

function text(el, value) {
  el.textContent = value;
}

function setImg(id, blob) {
  const url = URL.createObjectURL(blob);
  $(id).src = url;
  if (state.urls[id]) URL.revokeObjectURL(state.urls[id]);
  state.urls[id] = url;
}

async function loadFrame(fid, cam, id) {
  const r = await api(`/api/frame?id=${fid}&cam=${cam}`);
  if (r.ok) setImg(id, await r.blob());
  return r.ok;
}

const terminal = (r) => ["done", "failed", "rejected", "dropped"].includes(r.status);

function receiptRow(r) {
  const li = document.createElement("li");
  li.className = r.status;
  li.dataset.cmd = r.cmd_id;
  const id = document.createElement("h3");
  id.textContent = `#${r.seq} ${r.cmd_id.slice(-8)} ${r.skill} ${r.status}`;
  id.setAttribute("aria-label", id.textContent);
  const detail = document.createElement("span");
  detail.textContent = `${STATUS_NAME[r.status]} ${r.reason}`;
  li.append(id, detail);
  return li;
}

function readOnly({ source, history, ax_reply }) {
  const bar = document.querySelector(".bar");
  const title = document.createElement("strong");
  title.textContent = `SkyArm 合成分拣台 · 本件已结束 · 只读 · 来源 ${source}`;
  bar.replaceChildren(title);
  const main = document.querySelector("main");
  main.className = "history";
  main.replaceChildren();
  function section(name) {
    const box = document.createElement("section");
    box.className = "box";
    const h = document.createElement("h2");
    h.textContent = name;
    const list = document.createElement("ul");
    box.append(h, list);
    main.append(box);
    return list;
  }
  const commands = section("已发指令");
  const receipts = section("终态回执");
  const reads = section("扫码原文与结束记录");
  for (const r of history) {
    if (r.kind === "receipt") {
      if (terminal(r)) receipts.append(receiptRow(r));
      continue;
    }
    const li = document.createElement("li");
    if (r.kind === "command") {
      li.textContent = `#${r.seq} ${String(r.cmd_id).slice(-8)} ${r.skill} ${JSON.stringify(r.args)}`;
      commands.append(li);
    } else {
      li.textContent =
        r.kind === "decode"
          ? `#${r.frame_id} ${r.camera} ${r.status}：${r.texts.join(" | ") || "（未读出）"}`
          : `${r.kind === "estop" ? "急停" : "本件结束"} · ${r.reason}`;
      reads.append(li);
    }
  }
  for (const url of Object.values(state.urls)) URL.revokeObjectURL(url);
  state.obs = null;
  if (ax_reply === true && source === "unverified" && location.hash === "#single") localReply(document, sessionStorage);
}

function render(o) {
  text($("clock"), o.t_sim.toFixed(1));
  text($("item"), o.item_open ? `第 ${o.item_seq} 件` : "等待来件");
  text($("item-t"), o.item_t.toFixed(1));
  text($("belt"), { run: "运行", stopping: "减速", stopped: "停止" }[o.belt.state] || o.belt.state);
  text($("lag"), o.lag_ms.toFixed(0));
  text($("source"), o.source);

  text($("queue"), `${o.busy ? "忙" : "空闲"} · 排队 ${o.queue.length}`);
  $("start").hidden = !o.standby;
  if (o.standby) text($("item"), "待命");
  const es = $("estop-state");
  text(es, o.estop ? "急停中" : "运行");
  es.classList.toggle("alarm", o.estop);
  const ALARM = { drop_left: "左臂掉件", drop_right: "右臂掉件", vacuum_low: "真空不足" };
  text($("alarms"), o.alarms.length ? o.alarms.map((a) => ALARM[a] || a).join("、") : "无报警");
  $("alarms").classList.toggle("alarm", o.alarms.length > 0);
  const p = o.proximity;
  text(
    $("prox"),
    `一段 ${p.eye_z1 ? "有件" : "空"} · 二段 ${p.eye_z2 ? "有件" : "空"} · 止挡 ${p.eye_stop ? "有件" : "空"}`,
  );
  text($("vac"), o.vacuum_kpa.map((x) => x.toFixed(0)).join(" / "));
  text($("finger"), `${o.finger_opening_mm.toFixed(0)} mm`);
  text($("force"), `${o.grip_force_n.toFixed(0)} N`);
  const forks = o.support;
  $("support-title").hidden = !forks.enabled;
  $("support").hidden = !forks.enabled;
  if (forks.enabled) {
    const stages = {
      idle: "待命",
      waiting: "待命",
      loaded: "预载",
      transfer: "接管",
      venting: "泄压",
      regrasp: "复吸",
      resealed: "复吸确认",
      clear: "已退叉",
      recovered: "复吸已退叉",
      failed: "失败",
    };
    const [x, y, z, a, b] = forks.position_mm;
    text(
      $("support"),
      `${stages[forks.stage]} · 载荷 ${forks.loads_n.join(" / ")} N · XYZ ${x}/${y}/${z} mm · 外展 ${a}/${b} mm`,
    );
  }
  const armName = { idle: "空闲", moving: "运动", estop: "急停" };
  text($("arms"), `左 ${armName[o.arms.left] || o.arms.left} · 右 ${armName[o.arms.right] || o.arms.right}`);
  const prior = $("prior");
  const current = new Set(o.scans.flatMap((s) => s.texts));
  const matches = o.prior_codes.filter((code) => current.has(code));
  const priorKey = JSON.stringify([o.item_seq, o.prior_codes, matches]);
  if (prior.dataset.key !== priorKey) {
    prior.dataset.key = priorKey;
    text($("repeat"), matches.length ? "与前件同码" : "");
    const codes = [...matches, ...o.prior_codes.filter((code) => !current.has(code))];
    prior.replaceChildren();
    for (const code of codes) {
      const entry = document.createElement(current.has(code) ? "strong" : "span");
      text(entry, code);
      prior.append(entry, " ");
    }
    if (!codes.length) text(prior, "无");
    prior.parentElement.scrollTop = 0;
  }
  const scans = $("scans");
  scans.replaceChildren(
    ...o.scans.map((s) => {
      const li = document.createElement("li");
      const raw = s.texts.length ? s.texts.join(" | ") : "（未读出）";
      li.textContent = `#${s.frame_id} ${s.camera} ${s.status}：${raw}`;
      return li;
    }),
  );
  if (!o.scans.length)
    scans.replaceChildren(Object.assign(document.createElement("li"), { textContent: "本件尚无扫码帧" }));
  const tb = $("routes");
  if (tb.dataset.n !== String(Object.keys(o.routes.table).length)) {
    tb.dataset.n = String(Object.keys(o.routes.table).length);
    tb.replaceChildren(
      ...Object.entries(o.routes.table).map(([code, outlet]) => {
        const tr = document.createElement("tr");
        for (const v of [code, OUTLET_NAME[outlet] || outlet]) {
          const td = document.createElement("td");
          td.textContent = v;
          tr.append(td);
        }
        return tr;
      }),
    );
  }
  const latest = o.receipts[0];
  text($("pending"), latest && !terminal(latest) ? `${latest.skill} · ${STATUS_NAME[latest.status]}` : "");
  const rows = o.receipts.filter(terminal).slice(0, 6);
  const key = rows.map((r) => r.seq).join(",");
  if ($("receipts").dataset.rows !== key) {
    $("receipts").dataset.rows = key;
    $("receipts").replaceChildren(...rows.map(receiptRow));
  }
}

async function poll() {
  try {
    const r = await api(`/api/state?view=${$("view").value}`);
    if (r.status === 410) {
      readOnly(await r.json());
      return;
    }
    if (r.status === 403 && (await r.json()).error === "bad_session") {
      if (location.hash === "#single") {
        document.body.textContent = "本次合成工位会话已结束";
        return;
      }
      location.reload();
      return;
    }
    if (!r.ok) throw new Error(String(r.status));
    const o = await r.json();
    if (o.item_seq !== state.obs?.item_seq || o.estop || !o.frame_id) {
      state.pick = null;
      state.frame = 0;
      $("marker").hidden = true;
      text($("pick-label"), "未选点");
    }
    state.obs = o;
    state.fails = 0;
    text($("link"), "已连接");
    $("link").classList.remove("alarm");
    render(o);
    if (o.frame_id && o.frame_id !== state.frame) {
      const ok = await loadFrame(o.frame_id, "top", "top");
      await loadFrame(o.frame_id, $("view").value, "aux");
      if (ok) {
        state.frame = o.frame_id;
        $("top").dataset.frame = String(o.frame_id);
      }
    }
  } catch {
    state.fails += 1;
    text($("link"), "连接中断");
    $("link").classList.add("alarm");
  }
  setTimeout(poll, 150);
}

function placePoint(ev) {
  const img = $("top");
  const box = img.getBoundingClientRect();
  const u = Math.min(1, Math.max(0, (ev.clientX - box.left) / box.width));
  const v = Math.min(1, Math.max(0, (ev.clientY - box.top) / box.height));
  state.pick = { u, v };
  const m = $("marker");
  m.hidden = false;
  m.style.left = `${u * 100}%`;
  m.style.top = `${v * 100}%`;
  text($("pick-label"), `已选点 (${(u * 640).toFixed(0)}, ${(v * 480).toFixed(0)})`);
}

function argsFor(btn) {
  const s = btn.dataset.skill;
  const radio = (name) => document.querySelector(`input[name="${name}"]:checked`).value;
  if (s === "pick" || s === "pick_aligned") {
    if (!state.pick) return null;
    if (s === "pick_aligned") return { cam: "top", u: state.pick.u, v: state.pick.v };
    return { cam: "top", u: state.pick.u, v: state.pick.v, yaw_deg: Number($("yaw").value) };
  }
  if (s === "place") return { arm: radio("place-arm"), outlet: btn.dataset.outlet };
  if (s === "home") return { arm: btn.dataset.arm };
  if (s === "grip") return { opening_mm: Number(btn.dataset.opening) };
  if (s === "rotate") return { deg: Number(btn.dataset.deg) };
  if (s === "scan") return { yaw_deg: Number(btn.dataset.yaw) };
  if (s === "jog") {
    const [dx, dy, dz] = btn.dataset.d.split(",").map(Number);
    return { arm: radio("jog-arm"), dx_mm: dx, dy_mm: dy, dz_mm: dz };
  }
  return {};
}

async function send(btn) {
  const o = state.obs;
  const args = argsFor(btn);
  if (!o || args === null) {
    text($("pick-label"), "请先在顶视画面上选点");
    return;
  }
  const cmd = {
    v: 1,
    session: SESSION,
    cmd_id: `c-${crypto.randomUUID()}`,
    item_seq: o.item_seq,
    frame_id: state.frame,
    skill: btn.dataset.skill,
    args,
    client_ms: Date.now(),
  };
  $("receipts").dataset.last = cmd.cmd_id; // lets a test follow exactly this click
  btn.classList.add("sent");
  setTimeout(() => btn.classList.remove("sent"), 300);
  await api("/api/cmd", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(cmd),
  });
}

// A running gateway may still serve the previous session template.
const challenge = document.querySelector("h1#challenge") || document.createElement("h1");
challenge.textContent = `挑战码 ${SESSION}`;
challenge.setAttribute("aria-label", challenge.textContent);
if (!challenge.isConnected) {
  $("challenge").remove();
  challenge.id = "challenge";
  document.querySelector(".bar").before(challenge);
}
$("top").addEventListener("click", placePoint);
for (const b of document.querySelectorAll("button[data-skill]")) b.addEventListener("click", () => send(b));
poll();
