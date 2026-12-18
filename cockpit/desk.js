// NERO desk panel: shows what the station reports and sends one click per atomic command. No logic of its own.
const el = (id) => document.getElementById(id);
let step = 5;
const shown = { overview: 0, label: 0 };
let overviewShot = 0;

async function send(op, value, extra = {}) {
  const r = await fetch("/op", { method: "POST", body: JSON.stringify({ op, value, ...extra }), cache: "no-store" });
  const reply = await r.json();
  if (reply.reply !== "sent") el("message").textContent = reply.reply;
}

function cell(text) {
  const td = document.createElement("td");
  td.textContent = text;
  return td;
}

function buttons(holder, values, make) {
  for (const v of values) {
    const b = document.createElement("button");
    b.type = "button";
    make(b, v);
    holder.append(b);
  }
}

let built = false;
function build(s) {
  buttons(el("steps"), s.steps, (b, v) => {
    b.textContent = String(v);
    b.setAttribute("aria-pressed", String(v === step));
    b.addEventListener("click", () => {
      step = v;
      for (const other of el("steps").children) other.setAttribute("aria-pressed", String(other === b));
    });
  });
  buttons(
    el("turns"),
    s.turns.flatMap((t) => [t, -t]),
    (b, v) => {
      b.textContent = `${v > 0 ? "+" : ""}${v}°`;
      b.addEventListener("click", () => send("turn", v));
    },
  );
  for (const [lane, r] of Object.entries(s.lanes)) {
    const tr = document.createElement("tr");
    tr.append(cell(lane), cell(`${r.x[0]} … ${r.x[1]}`), cell(`${r.y[0]} … ${r.y[1]}`));
    el("lanes").append(tr);
  }
  el("rules").textContent = s.rules;
  built = true;
}

function show(s) {
  if (!built) build(s);
  el("message").textContent = s.message;
  el("belt").textContent = s.belt === "run" ? "运行" : "停止";
  el("arms").replaceChildren(
    ...["left", "right"].map((side) => {
      const a = s.arms[side];
      const tr = document.createElement("tr");
      tr.append(
        cell(`${side === "left" ? "左" : "右"}${side === s.arm ? " ◀" : ""}${a.moving ? " 移动中" : ""}`),
        ...a.tool_mm.map(String).map(cell),
        cell(a.yaw_deg),
        cell(a.tilt_deg),
        cell(a.gap_mm),
        cell(a.force_n),
      );
      return tr;
    }),
  );
  for (const b of document.querySelectorAll('[data-op="arm"]'))
    b.setAttribute("aria-pressed", String(b.dataset.value === s.arm));
  for (const name of ["overview", "label"]) {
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
    el("message").textContent = "工位未连接";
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
  const box = el("overview").getBoundingClientRect();
  const u = Math.floor(((e.clientX - box.left) * 1280) / box.width);
  const v = Math.floor(((e.clientY - box.top) * 800) / box.height);
  send("point", [u, v], { shot: overviewShot });
});
poll();
