// Skydive capability probe: numbered stations, every input event logged raw with the current target geometry.
// The page never scores and gives no right/wrong feedback; runner/probe_score.py scores the log offline.
// The same module draws the read-only observer (probe-mode "view") from the server's event stream.
export const PX_PER_M = 400 / Math.tan(Math.PI / 8) / 1.4; // J02 feed_top: 1280x800, fovy 45 deg, 1.4 m above belt
export const STAGE = { w: 1100, h: 520 };
export const LANE = { x: 50, y: 200, w: 1000, h: 120 };
export const SIZES = [40, 20, 10, 5];
export const SPEEDS = [0.1, 0.3, 0.5];
export const FONTS = [18, 12, 9, 6];
export const TEXTS = ["4096", "3.1416", "-27.5", "包裹已到达"];
export const KEYS = ["Enter", "Tab", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"];
const KEY_NAMES = {
  Enter: "回车键 Enter",
  Tab: "Tab 键",
  ArrowUp: "上方向键 ↑",
  ArrowDown: "下方向键 ↓",
  ArrowLeft: "左方向键 ←",
  ArrowRight: "右方向键 →",
};
export const LOGGED = [
  "pointerdown",
  "pointerup",
  "pointermove",
  "click",
  "dblclick",
  "contextmenu",
  "wheel",
  "scroll",
  "keydown",
  "keyup",
  "input",
  "compositionend",
  "paste",
];

export function rng(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// Every random choice of a run comes from its seed, so the observer redraws the same stations.
export function plan(seed) {
  const r = rng(seed);
  const int = (a, b) => a + Math.floor(r() * (b - a + 1));
  const number = () => `SA${Array.from({ length: 8 }, () => int(0, 9)).join("")}`;
  const spot = (size) => ({ size, tx: int(80, STAGE.w - 80), ty: int(80, STAGE.h - 80) });
  const items = Array.from({ length: 300 }, number);
  return [
    {
      id: "click",
      title: "点击精度",
      tasks: SIZES.map((size) => ({ id: `click-${size}`, guide: "点击黄色圆点的正中心。", ...spot(size) })),
    },
    { id: "double", title: "双击", tasks: [{ id: "double", guide: "双击黄色圆点。", ...spot(40) }] },
    { id: "right", title: "右键", tasks: [{ id: "right", guide: "在黄色圆点上点一次鼠标右键。", ...spot(40) }] },
    {
      id: "drag",
      title: "拖动",
      tasks: [
        {
          id: "drag",
          guide: "按住绿色手柄 A，把它拖进圆圈 B 的正中再松开。",
          ax: int(100, 250),
          ay: int(100, 420),
          tx: int(800, 1000),
          ty: int(100, 420),
          size: 60,
        },
      ],
    },
    {
      id: "line",
      title: "画抓取轴",
      tasks: [
        {
          id: "line",
          guide: "沿包裹的长边方向画一条直线：按住鼠标从包裹一端拖到另一端再松开，线要穿过包裹中心。",
          tx: int(420, 680),
          ty: int(220, 300),
          w: 300,
          h: 140,
          angle: int(10, 170),
        },
      ],
    },
    {
      id: "scroll",
      title: "滚动查找",
      tasks: [{ id: "scroll", items, index: int(180, 280) }].map((t) => ({
        ...t,
        guide: `在下面的列表里滚动，找到 ${t.items[t.index]} 这一行并点击它。`,
      })),
    },
    {
      id: "type",
      title: "输入文字",
      tasks: [{ id: "type", guide: "在每个输入框里输入它左边给出的文字，全部输完后点「完成本站」。", texts: TEXTS }],
    },
    {
      id: "keys",
      title: "按键",
      tasks: KEYS.map((key) => ({ id: `key-${key}`, key, guide: `在输入框里按一次${KEY_NAMES[key]}。` })),
    },
    {
      id: "moving",
      title: "移动目标",
      tasks: SPEEDS.map((speed) => ({
        id: `move-${speed}`,
        guide: "黄色圆点在向右移动，点击它的正中心。",
        speed,
        v: speed * PX_PER_M,
        x0: int(0, LANE.w - 1),
        ty: LANE.y + LANE.h / 2,
        size: 40,
      })),
    },
    {
      id: "read",
      title: "读小字",
      tasks: [
        {
          id: "read",
          guide: "每行印着一个单号，字一行比一行小。把每行的单号原样输入到同一行右边的框里，然后点「完成本站」。",
          rows: FONTS.map((size) => ({ size, text: number() })),
        },
      ],
    },
  ];
}

// Belt target centre x in stage pixels at page time t (ms); the target wraps around the lane.
export function laneX(task, t) {
  return LANE.x + ((((task.x0 + (task.v * (t - task.t0)) / 1000) % LANE.w) + LANE.w) % LANE.w);
}

const r1 = (v) => Math.round(v * 10) / 10;

// The geometry a log row carries for the task the event belongs to.
export function geometry(task, t) {
  if (!task) return {};
  if (task.v) return { tx: r1(laneX(task, t)), ty: task.ty, size: task.size, speed: task.speed, v: r1(task.v) };
  const g = {};
  for (const k of ["tx", "ty", "size", "ax", "ay", "angle", "w", "h", "speed"]) if (k in task) g[k] = task[k];
  if (task.key) g.want = task.key; // never "key": that field is the key actually pressed
  return g;
}

// One log row from a DOM event: raw fields only, coordinates both in the viewport and on the stage.
export function entry(e, now, at) {
  const row = { t: r1(now), ts: r1(e.timeStamp), type: e.type, trusted: e.isTrusted, ...at.where };
  if (typeof e.clientX === "number") {
    Object.assign(row, {
      cx: r1(e.clientX),
      cy: r1(e.clientY),
      x: r1(e.clientX - at.origin.left),
      y: r1(e.clientY - at.origin.top),
      button: e.button,
      buttons: e.buttons,
      detail: e.detail,
    });
  }
  if (typeof e.key === "string") Object.assign(row, { key: e.key, code: e.code, repeat: e.repeat });
  if (e.type === "wheel") Object.assign(row, { dx: r1(e.deltaX), dy: r1(e.deltaY) });
  const el = e.target;
  if (el && typeof el.id === "string" && el.id) row.id = el.id;
  if (el && typeof el.value === "string") row.value = el.value;
  else if (e.type === "click" && el?.dataset?.item) row.value = el.dataset.item;
  if (e.type === "scroll" && el && typeof el.scrollTop === "number") row.value = String(Math.round(el.scrollTop));
  return { ...geometry(at.task, e.timeStamp), ...row };
}

function node(tag, cls, style = {}, text = "") {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  Object.assign(n.style, style);
  if (text) n.textContent = text;
  return n;
}
const px = (v) => `${v}px`;
const dot = (x, y, d, cls = "dot") =>
  node("div", cls, { left: px(x - d / 2), top: px(y - d / 2), width: px(d), height: px(d) });

function canvas(w, h) {
  const c = node("canvas", "", { width: px(w), height: px(h) });
  const k = globalThis.devicePixelRatio || 1;
  c.width = Math.round(w * k);
  c.height = Math.round(h * k);
  const g = c.getContext("2d");
  g.scale(k, k);
  return [c, g];
}

function drawParcel(g, t) {
  g.save();
  g.translate(t.tx, t.ty);
  g.rotate((-t.angle * Math.PI) / 180);
  g.fillStyle = "#b98a55";
  g.fillRect(-t.w / 2, -t.h / 2, t.w, t.h);
  g.strokeStyle = "#7b5532";
  g.lineWidth = 2;
  g.strokeRect(-t.w / 2, -t.h / 2, t.w, t.h);
  g.fillStyle = "#c9a06c";
  g.fillRect(-t.w / 2, -8, t.w, 16); // tape along the long side
  g.fillStyle = "#f4f1ea";
  g.fillRect(-t.w / 2 + 24, -t.h / 2 + 14, 100, 60);
  g.restore();
}

function field(id, label, size, sub = true) {
  const row = node("label", "row");
  row.append(node("span", "", size ? {} : { fontSize: "24px" }, label));
  const input = node("input");
  Object.assign(input, { id, type: "text", autocomplete: "off", spellcheck: false });
  if (sub) input.dataset.task = id; // type-0, read-18: a field logs as its own sub-task
  row.append(input);
  return [row, input];
}

// Draw one task into area. With live set, also attach the input handling and call finish when the task is done.
function render(area, station, task, live, finish) {
  const kind = station.id;
  if (kind === "click" || kind === "double" || kind === "right") {
    area.append(dot(task.tx, task.ty, task.size));
    if (live) area[{ click: "onclick", double: "ondblclick", right: "oncontextmenu" }[kind]] = finish;
  } else if (kind === "drag") {
    const goal = dot(task.tx, task.ty, task.size, "ring");
    goal.textContent = "B";
    const handle = dot(task.ax, task.ay, 40, "dot handle");
    handle.textContent = "A";
    area.append(goal, handle);
    if (!live) return;
    let start = null;
    handle.onpointerdown = (e) => {
      start = [e.clientX, e.clientY];
      handle.setPointerCapture(e.pointerId);
    };
    handle.onpointermove = (e) => {
      if (!start) return;
      handle.style.left = px(task.ax - 20 + e.clientX - start[0]);
      handle.style.top = px(task.ay - 20 + e.clientY - start[1]);
    };
    handle.onpointerup = (e) => {
      if (start && Math.hypot(e.clientX - start[0], e.clientY - start[1]) > 5) finish();
      start = null;
    };
  } else if (kind === "line") {
    const [c, g] = canvas(STAGE.w, STAGE.h);
    area.append(c);
    drawParcel(g, task);
    if (!live) return;
    let start = null;
    const at = (e) => [e.clientX - c.getBoundingClientRect().left, e.clientY - c.getBoundingClientRect().top];
    const stroke = (a, b) => {
      g.clearRect(0, 0, STAGE.w, STAGE.h);
      drawParcel(g, task);
      g.strokeStyle = "#5ee0ff";
      g.lineWidth = 3;
      g.beginPath();
      g.moveTo(...a);
      g.lineTo(...b);
      g.stroke();
    };
    c.onpointerdown = (e) => {
      start = at(e);
      c.setPointerCapture(e.pointerId);
    };
    c.onpointermove = (e) => start && stroke(start, at(e));
    c.onpointerup = (e) => {
      const end = at(e);
      if (start && Math.hypot(end[0] - start[0], end[1] - start[1]) > 10) finish();
      start = null;
    };
  } else if (kind === "scroll") {
    const list = node("ol", "list");
    list.id = "list";
    for (const text of task.items) {
      const li = node("li", "", {}, text);
      li.dataset.item = text;
      list.append(li);
    }
    area.append(list);
    if (live) list.onclick = (e) => e.target.dataset.item && finish();
  } else if (kind === "type" || kind === "read") {
    const form = node("div", "form");
    const rows = kind === "type" ? task.texts.map((text, i) => [`type-${i}`, text, 0]) : [];
    for (const [i, r] of (task.rows || []).entries()) rows.push([`read-${r.size}`, r.text, r.size, i]);
    for (const [id, text, size] of rows) {
      const [row] = field(id, size ? "" : text, size);
      if (size) {
        const [c, g] = canvas(200, 30);
        g.fillStyle = "#f2f6fa";
        g.font = `${size}px Menlo, monospace`;
        g.textBaseline = "middle";
        g.fillText(text, 4, 15);
        row.prepend(c);
      }
      form.append(row);
    }
    const done = node("button", "done", {}, "完成本站");
    done.type = "button";
    done.id = "done";
    done.dataset.task = "done";
    form.append(done);
    area.append(form);
    if (live) done.onclick = finish;
  } else if (kind === "keys") {
    const [row, input] = field("keys", "输入框", 0, false);
    area.append(row);
    if (!live) return;
    input.onkeydown = (e) => {
      if (e.key === "Tab" || e.key.startsWith("Arrow") || e.key === "Enter") e.preventDefault();
      if (e.key === task.key) finish();
    };
    input.focus();
  } else if (kind === "moving") {
    area.append(node("div", "lane", { left: px(LANE.x), top: px(LANE.y), width: px(LANE.w), height: px(LANE.h) }));
    const target = dot(laneX(task, task.t0), task.ty, task.size);
    area.append(target);
    const step = () => {
      if (!target.isConnected) return;
      target.style.left = px(laneX(task, performance.now()) - task.size / 2);
      requestAnimationFrame(step);
    };
    requestAnimationFrame(step);
    if (live) area.onclick = finish;
  }
}

const el = (id) => document.getElementById(id);
const meta = (name) => document.querySelector(`meta[name="${name}"]`).content;

// Shows station i, task j and returns the task. Shared by the live page and the observer.
function show(stations, i, j, live, finish) {
  const area = node("div", "area");
  el("stage").replaceChildren(area);
  if (i >= stations.length) {
    el("progress").textContent = `${stations.length} / ${stations.length}`;
    el("title").textContent = "全部完成";
    el("guide").textContent = "全部完成，请停止，不要再做任何操作。";
    el("skip").hidden = true;
    return null;
  }
  const station = stations[i];
  const task = station.tasks[j];
  task.t0 ??= performance.now();
  el("progress").textContent = `第 ${i + 1} / ${stations.length} 站`;
  el("title").textContent =
    `第 ${i + 1} 站 · ${station.title}${station.tasks.length > 1 ? `（${j + 1}/${station.tasks.length}）` : ""}`;
  el("guide").textContent = `${task.guide} 做不到时点右上角「跳过本站」。`;
  render(area, station, task, live, finish);
  return task;
}

function page() {
  const session = meta("probe-session");
  const stations = plan(Number(meta("probe-seed")));
  const queue = [];
  let i = 0,
    j = 0,
    task = null,
    batch = null,
    busy = false,
    seq = 0;
  const origin = () => el("stage").getBoundingClientRect();
  const where = () => ({ station: stations[i]?.id ?? "end", task: task?.id ?? (stations[i] ? "-" : "end") });
  const note = (type, extra = {}) =>
    queue.push({ t: r1(performance.now()), type, trusted: null, ...where(), ...extra });
  const go = (ni, nj) => {
    [i, j] = [ni, nj];
    task = show(stations, i, j, true, next);
    if (!task) return note("end");
    if (j === 0) note("station", { index: i + 1 });
    const { items, rows, texts, guide, ...g } = task;
    note("show", { ...g, ...(rows ? { rows } : {}), ...(texts ? { texts } : {}) });
    if (items) note("show_list", { target: items[task.index], index: task.index });
  };
  function next() {
    if (j + 1 < stations[i].tasks.length) go(i, j + 1);
    else go(i + 1, 0);
  }
  for (const type of LOGGED) {
    let last = -1e9;
    document.addEventListener(
      type,
      (e) => {
        if (
          (type === "pointermove" && !e.buttons) ||
          ((type === "pointermove" || type === "scroll") && e.timeStamp - last < 30)
        )
          return;
        last = e.timeStamp;
        const own = e.target?.dataset?.task;
        const at = { origin: origin(), task: stations[i]?.tasks.find((t) => t.id === own) ?? task, where: where() };
        if (own) at.where.task = own;
        queue.push(entry(e, performance.now(), at));
        if (type === "contextmenu") e.preventDefault(); // a native menu would need Esc, which stops Skydive
      },
      { capture: true, passive: type !== "contextmenu" },
    );
  }
  el("skip").onclick = () => {
    note("skip");
    if (i < stations.length) go(i + 1, 0);
  };
  async function flush() {
    if (busy) return;
    if (!batch && queue.length) batch = { seq: seq + 1, events: queue.splice(0, 200) };
    if (!batch) return;
    busy = true;
    try {
      const r = await fetch("/api/log", {
        method: "POST",
        headers: { "Content-Type": "application/json", "X-Probe-Session": session },
        body: JSON.stringify(batch),
        mode: "same-origin",
        cache: "no-store",
        signal: AbortSignal.timeout(2000),
      });
      if (r.ok) [seq, batch] = [batch.seq, null];
    } catch {
      // retried with the same seq on the next tick; the server drops a repeated seq
    } finally {
      busy = false;
    }
  }
  setInterval(flush, 300);
  note("load", {
    w: innerWidth,
    h: innerHeight,
    dpr: devicePixelRatio,
    screen: [screen.width, screen.height],
    stage: [r1(origin().left), r1(origin().top)],
    agent: navigator.userAgent,
  });
  go(0, 0);
}

const MARKS = {
  click: "#ffd75e",
  dblclick: "#ff8a3d",
  contextmenu: "#ff4f6d",
  pointerdown: "#5ee0ff",
  pointerup: "#5ee0ff",
};

function view() {
  el("skip").hidden = true;
  el("feed").hidden = false;
  document.body.classList.add("view");
  // One overlay per run, kept across the tasks of a station so every click of the station stays visible.
  const [sheet, overlay] = canvas(STAGE.w, STAGE.h);
  sheet.className = "overlay";
  let stations = null,
    last = 0,
    trail = null;
  const feed = (text) => {
    const li = node("li", "", {}, text);
    el("feed").prepend(li);
    while (el("feed").children.length > 40) el("feed").lastChild.remove();
  };
  const apply = (row) => {
    if (row.type === "run") {
      stations = plan(row.seed);
      el("feed").replaceChildren();
      overlay.clearRect(0, 0, STAGE.w, STAGE.h);
      feed(`新运行 ${row.run}`);
      return;
    }
    if (row.type === "closed") return feed("探针已停止");
    if (!stations) return;
    last = row.rx || last;
    if (row.type === "station") overlay.clearRect(0, 0, STAGE.w, STAGE.h);
    if (row.type === "show" || row.type === "end") {
      const i = stations.findIndex((s) => s.id === row.station);
      const j = i < 0 ? 0 : stations[i].tasks.findIndex((t) => t.id === row.task);
      if (i >= 0) stations[i].tasks[j].t0 = performance.now();
      show(stations, i < 0 ? stations.length : i, Math.max(j, 0), false, null);
      el("stage").append(sheet);
    }
    if (row.type === "input" && row.id && document.getElementById(row.id)) el(row.id).value = row.value;
    if (row.type === "pointerdown" && row.buttons) trail = [row.x, row.y];
    if (row.type === "pointermove" && trail) {
      overlay.strokeStyle = "#5ee0ff";
      overlay.lineWidth = 2;
      overlay.beginPath();
      overlay.moveTo(...trail);
      overlay.lineTo(row.x, row.y);
      overlay.stroke();
      trail = [row.x, row.y];
    }
    if (row.type === "pointerup") trail = null;
    if (row.type in MARKS && typeof row.x === "number") {
      overlay.strokeStyle = MARKS[row.type];
      overlay.lineWidth = 2;
      overlay.beginPath();
      overlay.arc(row.x, row.y, row.type === "click" ? 9 : 14, 0, 2 * Math.PI);
      overlay.stroke();
      if (row.type === "click" && typeof row.tx === "number") {
        overlay.strokeStyle = "#ffffff";
        overlay.lineWidth = 1;
        overlay.beginPath();
        overlay.moveTo(row.tx, row.ty); // miss vector: target centre at click time to the click
        overlay.lineTo(row.x, row.y);
        overlay.stroke();
      }
    }
    if (row.type === "pointermove") return;
    const where = typeof row.x === "number" ? ` (${row.x}, ${row.y})` : "";
    const what = row.key ? ` ${row.key}` : row.value !== undefined ? ` 「${row.value}」` : "";
    feed(
      `${(row.t / 1000).toFixed(1)} s ${row.trusted === false ? "[合成] " : ""}${row.type}${where}${what} · ${row.task}`,
    );
  };
  const source = new EventSource("/events");
  source.onmessage = (m) => {
    const msg = JSON.parse(m.data);
    if (msg.type === "events") for (const row of msg.events) apply({ ...row, rx: msg.rx });
    else apply(msg);
  };
  setInterval(() => {
    el("watch").textContent = last
      ? `观察中 · 最近事件 ${Math.max(0, Date.now() / 1000 - last).toFixed(1)} s 前`
      : "等待探针";
  }, 500);
}

if (globalThis.document) {
  if (meta("probe-mode") === "view") view();
  else page();
}
