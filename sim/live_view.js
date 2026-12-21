// Draws the live station from body poses streamed by sim/live_view.py. MuJoCo is z-up, quaternions are w x y z.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";

const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(window.devicePixelRatio);
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
document.body.prepend(renderer.domElement);

const world = new THREE.Scene();
world.background = new THREE.Color(0xdfe6ec);
world.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture;
world.environmentIntensity = 0.8;
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(-1.5, -2.5, 4);
sun.castShadow = true;
sun.shadow.mapSize.set(4096, 4096);
sun.shadow.bias = -0.0003;
Object.assign(sun.shadow.camera, { left: -3, right: 3, top: 3, bottom: -3, near: 0.1, far: 12 });
world.add(sun);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.ShadowMaterial({ opacity: 0.18 }));
floor.receiveShadow = true;
const grid = new THREE.GridHelper(12, 48, 0x9aa5b1, 0xc3ccd5);
grid.rotation.x = Math.PI / 2;
world.add(floor, grid);

// Default: upstream of the arms and above the belt, clear of the rack posts. #cam=x,y,z,tx,ty,tz overrides it.
const view = (location.hash.match(/cam=([-\d.,]+)/)?.[1] ?? "-2.2,-1.05,1.35,-0.6,0,0.1").split(",").map(Number);
const camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.01, 100);
camera.up.set(0, 0, 1);
camera.position.set(view[0], view[1], view[2]);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(view[3], view[4], view[5]);
controls.update();
window.addEventListener("resize", () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

const LANES = { A: 0xe4572e, B: 0x29a19c, C: 0x4472ca, D: 0xf2a541, Q: 0x8e5ad6 };
const blobs = new Map();
let bodies = [];
let softs = [];
let item = null;

function color(g) {
  if (g.name === "feed_belt") return 0x3b4a5c;
  if (g.name.startsWith("receive_")) return LANES[g.name.slice(8)] ?? 0x777777;
  if (g.name.startsWith("reflect_")) return 0xf5f7fa;
  if (/^(post|crossbeam)/.test(g.name)) return 0x8a8f98;
  return new THREE.Color().setRGB(g.rgba[0], g.rgba[1], g.rgba[2], THREE.SRGBColorSpace); // stock MJCF colours
}

async function blob(id) {
  if (!blobs.has(id))
    blobs.set(
      id,
      fetch(`/blob/${id}`).then((r) => r.arrayBuffer()),
    );
  return blobs.get(id);
}

async function shape(g) {
  const [a, b, c] = g.size;
  if (g.type === 2) return new THREE.SphereGeometry(a, 24, 16);
  if (g.type === 3) return new THREE.CapsuleGeometry(a, 2 * b, 8, 16).rotateX(Math.PI / 2);
  if (g.type === 4) return new THREE.SphereGeometry(1, 24, 16).scale(a, b, c);
  if (g.type === 5) return new THREE.CylinderGeometry(a, a, 2 * b, 32).rotateX(Math.PI / 2);
  if (g.type === 6) return new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
  if (g.type !== 7) return null;
  const buf = await blob(g.mesh);
  const [nv, hasUv] = new Uint32Array(buf, 0, 2);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(buf, 8, nv * 3), 3));
  geo.setAttribute("normal", new THREE.BufferAttribute(new Float32Array(buf, 8 + nv * 12, nv * 3), 3));
  if (hasUv) geo.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(buf, 8 + nv * 24, nv * 2), 2));
  return geo;
}

async function material(g) {
  if (g.tex === null) return new THREE.MeshStandardMaterial({ color: color(g), roughness: 0.45, metalness: 0.05 });
  const buf = await blob(g.tex);
  const [w, h] = new Uint32Array(buf, 0, 2);
  const map = new THREE.DataTexture(new Uint8Array(buf, 8, w * h * 4), w, h, THREE.RGBAFormat);
  map.colorSpace = THREE.SRGBColorSpace;
  map.needsUpdate = true;
  return new THREE.MeshStandardMaterial({ map, roughness: 0.9 });
}

async function load() {
  const { head, geoms, soft } = await (await fetch("/scene.json")).json();
  if (!head) {
    for (const group of [...bodies, ...softs]) if (group) world.remove(group);
    bodies = softs = [];
    item = null;
    return;
  }
  const next = [];
  for (const g of geoms) {
    if (!next[g.b]) next[g.b] = new THREE.Group();
    const geo = await shape(g);
    if (!geo) continue;
    const mesh = new THREE.Mesh(geo, await material(g));
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.position.fromArray(g.pos);
    mesh.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]);
    next[g.b].add(mesh);
  }
  // Bag skins and the labels glued to them: no rigid body, vertices arrive with every frame.
  const skins = [];
  for (const p of soft) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute(
      "position",
      new THREE.BufferAttribute(new Float32Array(p.n * 3), 3).setUsage(THREE.DynamicDrawUsage),
    );
    geo.setIndex(p.faces);
    if (p.uv) geo.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(p.uv), 2));
    const mat = await material(p);
    mat.side = THREE.DoubleSide;
    const mesh = new THREE.Mesh(geo, mat);
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.frustumCulled = false;
    skins.push(mesh);
  }
  for (const group of [...bodies, ...softs]) if (group) world.remove(group);
  bodies = next;
  softs = skins;
  for (const group of [...bodies, ...softs]) if (group) world.add(group);
  const bottom = new THREE.Box3().setFromObject(bodies[0] ?? world).min.z;
  floor.position.z = grid.position.z = Number.isFinite(bottom) ? bottom : 0;
  item = head.item;
}

const left = document.getElementById("left");
const right = document.getElementById("right");
let loading = null;

const RECEIPTS = { delivered: "成功", reposition: "需重新定位", quarantine: "隔离" };

function outcome(r) {
  const lanes = `期望 ${r.expected ?? "-"} 选道 ${r.lane ?? "-"} 实到 ${r.landed ?? "-"}`;
  if (r.receipt) {
    const why = r.why && r.why !== "ok" ? `（${r.why}）` : "";
    return `${r.shape} ${r.size} ${r.facing}/${r.spot} ${lanes} ${RECEIPTS[r.receipt] ?? r.receipt}${why}`;
  }
  if (r.correct !== undefined) return `${lanes} ${r.correct ? "正确" : "错误"}`;
  return `${lanes} ${r.error ? `错误 ${r.error[1]}` : "未评分"}`;
}

function board(s) {
  const rows = s.last.map((r) => `#${r.item} ${r.source} ${outcome(r)}`);
  return [
    `件数 ${s.items}（已评分 ${s.graded}）  第 ${s.batch} 批 ${s.in_batch}/6`,
    `正常正确 ${s.normal_correct}/${s.normal} ${s.rate === null ? "-" : `${s.rate}%`}`,
    `异常隔离 ${s.isolated}/${s.anomalies}`,
    `误投 ${s.misdelivered}   碰撞 ${s.collisions}`,
    `Skydive 用时 ${s.skydive_seconds} s`,
    Object.entries(s.receipts)
      .map(([k, n]) => `${RECEIPTS[k] ?? k} ${n}`)
      .join("  "),
    "",
    ...rows,
  ].join("\n");
}

function apply(f) {
  if (f.item !== undefined && f.item !== item && !loading) {
    loading = load().finally(() => {
      loading = null;
    });
  }
  if (f.xpos && f.item === item) {
    bodies.forEach((group, b) => {
      if (!group) return;
      group.position.fromArray(f.xpos, 3 * b);
      group.quaternion.set(f.xquat[4 * b + 1], f.xquat[4 * b + 2], f.xquat[4 * b + 3], f.xquat[4 * b]);
    });
    (f.soft ?? []).forEach((verts, i) => {
      const geo = softs[i]?.geometry;
      if (!geo || verts.length !== geo.attributes.position.array.length) return;
      geo.attributes.position.array.set(verts);
      geo.attributes.position.needsUpdate = true;
      geo.computeVertexNormals();
      geo.computeBoundingSphere();
    });
  }
  const ev = Object.entries(f.ev ?? {}).map(([k, v]) => `${k} ${typeof v === "string" ? v : JSON.stringify(v)}`);
  const last = f.result ? `上一件 #${f.result.item}: ${outcome(f.result)}` : "";
  replayed(f.replay);
  const rp = f.replay
    ? [
        `回放 seed ${f.replay.seed}  期望 ${f.replay.expected ?? "-"} 实到 ${f.replay.landed ?? "-"} ${f.replay.correct ? "正确" : "错误"}`,
      ]
    : [];
  left.textContent = [
    ...rp,
    `件号 ${f.item ?? "-"}  ${f.link}`,
    `t ${(f.t ?? 0).toFixed(2)} s  延迟 ${f.lag ?? "-"} ms`,
    ...ev,
    last,
  ].join("\n");
  if (f.stale) {
    const warn = document.createElement("span");
    warn.className = "warn";
    warn.textContent = `\n工位提交 ${f.commit.slice(0, 7)} 与本机不同`;
    left.append(warn);
  }
  right.textContent = board(f.score);
}

// 回放: the server plays a sealed item's frames; the bar only sends controls and shows the state it streams back.
const $ = (id) => document.getElementById(id);
const bar = $("bar");
let rounds = [];
let state = null;
let dragging = false;
const send = (q) => fetch(`/control?${new URLSearchParams(q)}`);
const lane = (it) =>
  `${it.seed} ${it.expected ?? "-"}→${it.landed ?? "-"} ${it.correct ? "✓" : "✗"} ${it.commands ?? "-"}令`;

function fillRuns(r, pick) {
  $("run").replaceChildren(...rounds[r].items.map((it) => new Option(lane(it), it.run)));
  if (pick) $("run").value = pick;
}

async function loadRounds() {
  rounds = await (await fetch("/rounds.json")).json();
  $("round").replaceChildren(...rounds.map((r, i) => new Option(`${r.name}（${r.items.length} 件）`, i)));
}

async function openReplay() {
  await loadRounds();
  if (!rounds.length) return;
  fillRuns(0);
  send({ run: $("run").value, speed: $("speed").value });
}

function replayed(r) {
  state = r ?? null;
  bar.classList.toggle("live", !r);
  $("mode").textContent = r ? "回放（点此回实时）" : "实时（点此回放）";
  if (!r) return;
  $("play").textContent = r.playing ? "⏸" : "▶";
  $("seek").max = r.end;
  if (!dragging) $("seek").value = r.at;
  $("clock").textContent = `${r.at.toFixed(1)} / ${r.end.toFixed(1)} s`;
  if ($("run").value !== r.run) {
    const i = rounds.findIndex((g) => g.items.some((it) => it.run === r.run));
    if (i >= 0) {
      $("round").value = i;
      fillRuns(i, r.run);
    }
  }
}

function step(d) {
  const flat = rounds.flatMap((g) => g.items.map((it) => it.run));
  const i = flat.indexOf(state?.run) + d;
  if (i >= 0 && i < flat.length) send({ run: flat[i], speed: $("speed").value });
}

$("mode").onclick = () => (state ? send({ mode: "live" }) : openReplay());
$("round").onchange = () => {
  fillRuns(+$("round").value);
  send({ run: $("run").value, speed: $("speed").value });
};
$("run").onchange = () => send({ run: $("run").value, speed: $("speed").value });
$("play").onclick = () => send({ play: state?.playing ? 0 : 1 });
$("back").onclick = () => send({ skip: -10 });
$("fwd").onclick = () => send({ skip: 10 });
$("prev").onclick = () => step(-1);
$("next").onclick = () => step(1);
$("speed").onchange = () => send({ speed: $("speed").value });
$("seek").oninput = () => (dragging = true);
$("seek").onchange = () => send({ seek: $("seek").value }).finally(() => (dragging = false));
loadRounds();

new EventSource("/events").onmessage = (e) => apply(JSON.parse(e.data));

renderer.setAnimationLoop(() => renderer.render(world, camera));
