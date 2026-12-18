// NERO desk panel: shows what the station reports and sends one click per atomic command. No logic of its own.
const el = (id) => document.getElementById(id);
let step = 5;
let overviewShot = 0;
const VIEWS = ["overview", "left_wrist", "right_wrist", "label"];
const shown = Object.fromEntries(VIEWS.map((name) => [name, 0]));
const bad = (text) => /^(refused|stopped)/.test(text);
const NAMES = { left: "左臂", right: "右臂" };

async function send(op, value, extra = {}) {
  const r = await fetch("/op", { method: "POST", body: JSON.stringify({ op, value, ...extra }), cache: "no-store" });
  const reply = await r.json();
  if (reply.reply !== "sent") line(el("message"), reply.reply);
}

function line(node, text) {
  node.textContent = text;
  node.className = bad(text) ? "bad" : "ok";
}

function make(holder, values, label, onClick) {
  for (const v of values) {
    const b = document.createElement("button");
    b.type = "button";
    b.textContent = label(v);
    b.addEventListener("click", () => onClick(v, b));
    holder.append(b);
  }
}

// The overview pixel under a click on an image scaled with object-fit: contain (letterboxing excluded).
export function pixelOf(img, clientX, clientY) {
  const box = img.getBoundingClientRect();
  const scale = Math.min(box.width / img.naturalWidth, box.height / img.naturalHeight);
  const left = box.left + (box.width - img.naturalWidth * scale) / 2;
  const top = box.top + (box.height - img.naturalHeight * scale) / 2;
  const u = Math.floor((clientX - left) / scale);
  const v = Math.floor((clientY - top) / scale);
  return u >= 0 && v >= 0 && u < img.naturalWidth && v < img.naturalHeight ? [u, v] : null;
}

function rules(text) {
  const box = el("rules");
  const list = document.createElement("ul");
  for (const row of text.split("\n")) {
    if (/^SA\d{8} [A-Z]$/.test(row)) {
      const li = document.createElement("li");
      li.textContent = row.replace(" ", " → ");
      list.append(li);
    } else if (row.trim()) {
      if (list.childElementCount && !list.isConnected) box.append(list);
      const p = document.createElement("p");
      p.textContent = row;
      box.append(p);
    }
  }
  if (!list.isConnected) box.append(list);
}

let built = false;
function build(s) {
  make(el("steps"), s.steps, String, (v, b) => {
    step = v;
    for (const other of el("steps").children) other.setAttribute("aria-pressed", String(other === b));
  });
  for (const b of el("steps").children) b.setAttribute("aria-pressed", String(Number(b.textContent) === step));
  make(
    el("turns-left"),
    s.turns,
    (v) => `+${v}°`,
    (v) => send("turn", v),
  );
  make(
    el("turns-right"),
    s.turns,
    (v) => `-${v}°`,
    (v) => send("turn", -v),
  );
  rules(s.rules);
  built = true;
}

function show(s) {
  if (!built) build(s);
  line(el("message"), s.message);
  el("history").replaceChildren(
    ...s.history
      .slice(-5)
      .reverse()
      .map((text) => {
        const li = document.createElement("li");
        line(li, text);
        return li;
      }),
  );
  el("arms").replaceChildren(
    ...["left", "right"].map((side) => {
      const a = s.arms[side];
      const p = document.createElement("p");
      const [x, y, z] = a.tool_mm;
      p.textContent =
        `${side === s.arm ? "▶" : "　"}${NAMES[side]}${a.moving ? "（移动中）" : ""}  x ${x} y ${y} z ${z} mm · ` +
        `偏航 ${a.yaw_deg}° 倾角 ${a.tilt_deg}° · 开口 ${a.gap_mm} mm · 两指压力 ${a.finger_n[0]} / ${a.finger_n[1]} N`;
      return p;
    }),
    Object.assign(document.createElement("p"), { textContent: `传送带：${s.belt === "run" ? "运行" : "停止"}` }),
  );
  for (const b of document.querySelectorAll('[data-op="arm"]'))
    b.setAttribute("aria-pressed", String(b.dataset.value === s.arm));
  for (const name of VIEWS) {
    if (s.shot !== shown[name]) {
      const img = new Image();
      img.onload = () => {
        el(name).src = img.src;
        if (name === "overview") overviewShot = s.shot;
      };
      img.src = `/view/${name}?shot=${s.shot}`;
      shown[name] = s.shot;
    }
  }
}

async function poll() {
  try {
    const r = await fetch("/state.json", { cache: "no-store" });
    if (r.ok) show(await r.json());
  } catch {
    line(el("message"), "stopped: 工位未连接");
  }
  setTimeout(poll, 300);
}

for (const b of document.querySelectorAll("[data-op]")) {
  b.addEventListener("click", () => send(b.dataset.op, b.dataset.value ?? null));
}
for (const b of document.querySelectorAll("[data-jog]")) {
  const [axis, sign] = b.dataset.jog.split(",");
  b.addEventListener("click", () => send("jog", [axis, Number(sign) * step]));
}
el("overview").addEventListener("click", (e) => {
  const at = pixelOf(el("overview"), e.clientX, e.clientY);
  if (at) send("point", at, { shot: overviewShot });
});
poll();
