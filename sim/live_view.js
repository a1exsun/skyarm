// Draws the live station from body poses streamed by sim/live_view.py. MuJoCo is z-up, quaternions are w x y z.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(window.devicePixelRatio);
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.prepend(renderer.domElement);

const world = new THREE.Scene();
world.background = new THREE.Color(0xdfe6ec);
world.add(new THREE.HemisphereLight(0xffffff, 0x8a8f98, 2.2));
const sun = new THREE.DirectionalLight(0xffffff, 2.0);
sun.position.set(-2, -3, 5);
world.add(sun);
const grid = new THREE.GridHelper(8, 32, 0x9aa5b1, 0xc3ccd5);
grid.rotation.x = Math.PI / 2;
world.add(grid);

const camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.01, 100);
camera.up.set(0, 0, 1);
camera.position.set(-0.9, -1.45, 2.35);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(-0.85, 0, 0.75);
controls.update();
window.addEventListener("resize", () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

const LANES = { A: 0xe4572e, B: 0x29a19c, C: 0x4472ca, D: 0xf2a541, Q: 0x8e5ad6 };
const blobs = new Map();
let bodies = [];
let item = null;

function color(g) {
  if (g.name === "feed_belt") return 0x3b4a5c;
  if (g.name.startsWith("receive_")) return LANES[g.name.slice(8)] ?? 0x777777;
  if (g.name.startsWith("reflect_")) return 0xf5f7fa;
  if (/^(post|crossbeam)/.test(g.name)) return 0x8a8f98;
  if (g.body.startsWith("feed_") && g.tex === null) return 0xc49a6c; // cardboard parcels
  return new THREE.Color(g.rgba[0], g.rgba[1], g.rgba[2]);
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
  const [nv, nf, hasUv] = new Uint32Array(buf, 0, 3);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(buf, 12, nv * 3), 3));
  geo.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, 12 + nv * 12, nf * 3), 1));
  if (hasUv)
    geo.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(buf, 12 + nv * 12 + nf * 12, nv * 2), 2));
  geo.computeVertexNormals();
  return geo;
}

async function material(g) {
  if (g.tex === null) return new THREE.MeshStandardMaterial({ color: color(g), roughness: 0.7, metalness: 0.05 });
  const buf = await blob(g.tex);
  const [w, h] = new Uint32Array(buf, 0, 2);
  const map = new THREE.DataTexture(new Uint8Array(buf, 8, w * h * 4), w, h, THREE.RGBAFormat);
  map.colorSpace = THREE.SRGBColorSpace;
  map.needsUpdate = true;
  return new THREE.MeshStandardMaterial({ map, roughness: 0.9 });
}

async function load() {
  const { head, geoms } = await (await fetch("/scene.json")).json();
  if (!head) return;
  const next = [];
  for (const g of geoms) {
    if (!next[g.b]) next[g.b] = new THREE.Group();
    const geo = await shape(g);
    if (!geo) continue;
    const mesh = new THREE.Mesh(geo, await material(g));
    mesh.position.fromArray(g.pos);
    mesh.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]);
    next[g.b].add(mesh);
  }
  for (const group of bodies) if (group) world.remove(group);
  bodies = next;
  for (const group of bodies) if (group) world.add(group);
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
  }
  const ev = Object.entries(f.ev ?? {}).map(([k, v]) => `${k} ${JSON.stringify(v)}`);
  const last = f.result ? `上一件 #${f.result.item}: ${outcome(f.result)}` : "";
  left.textContent = [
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

new EventSource("/events").onmessage = (e) => apply(JSON.parse(e.data));

renderer.setAnimationLoop(() => renderer.render(world, camera));
