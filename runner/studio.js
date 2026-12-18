const $ = (id) => document.getElementById(id);
const titles = ["进料广角", "中心窄场", "中心 · 负 Y", "中心 · 正 Y", "上游窄场", "上游 · 负 Y", "上游 · 正 Y"];
const phases = {
  feed: "进料",
  brake: "制动",
  wait: "等待选点",
  check: "复拍",
  index: "接收带换位",
  lock: "抓前复核",
  approach: "靠近",
  near: "对准",
  close: "合爪",
  raise: "提升",
  hold: "保持",
  transfer: "转运",
  lower: "下降",
  release: "松爪",
  settle: "落稳",
  leave: "撤指",
  retreat: "回撤",
  convey: "输送",
  stop: "停稳",
};

const fmt = (t) => (t / 500).toFixed(2).padStart(5, "0");
async function get(path, method = "json") {
  const res = await fetch(path);
  if (!res.ok) throw Error(path);
  return res[method]();
}
function fail(e) {
  $("error").hidden = false;
  $("error").textContent = "画面加载失败，请刷新页面。";
  console.error(e);
}
const single = location.pathname === "/single";
const path = single ? "" : location.pathname === "/" ? "/mix41" : location.pathname;
const productNames = { L: "长盒", E: "薄封", B: "大箱", T: "邮筒" };
const colors = { L: 0xff8b2f, E: 0xffd87d, B: 0xb97943, T: 0x43b6cf };

function setup(scene, end) {
  const q = (selector) => document.querySelector(selector);
  for (const a of $("cases").children) if (a.pathname === (path || "/single")) a.setAttribute("aria-current", "page");
  for (const key of [".summary", ".originals", "footer"]) q(key).hidden = false;
  $("compare").onchange = (e) => {
    location.pathname = e.target.value;
  };
  if (single) return;
  const { seed, items, checks, sent, lane, loads } = scene;
  const boxes = Object.values(items);
  const extra = seed >= 51;
  if (extra) {
    $("compare").value = path;
    $("compare").classList.add("active");
    $("compare").scrollIntoView({ block: "nearest", inline: "nearest" });
  }
  const reasons = {
    unpaired: "对射不一致",
    oversize: "超出单爪范围",
    profile: "截面变化",
    moving: "到位未确认",
    thin: "厚度不足",
    spacing: "间距不足",
    "early brake": "提前制动 · 未接触",
  };
  const stopped = seed === 44 ? "追撞后仍在运动" : reasons[scene.outcome];
  q(".summary b").textContent = boxes.length === 1 ? "NERO / 单件对照" : "NERO / 四件同带";
  q(".code").textContent = sent
    ? checks[0].associated[0]
    : boxes.length === 1
      ? productNames[boxes[0].key]
      : seed === 43 || extra
        ? "投影间隙 3 mm"
        : "横筒 Ø60 × 420 mm";
  q(".result").textContent = sent
    ? `首件到 ${lane} 道 · 送出 ${scene.distance.toFixed(0)} mm${boxes.length > 1 ? " · 余 3 件" : ""}`
    : `${stopped} · 未抓取`;
  q(".result").classList.toggle("refused", !sent);
  q(".legend").textContent = "选下方包裹跟随";
  $("seek").max = end;
  q(".duration").textContent = `${fmt(end)} s`;
  $("chapters").replaceChildren();
  function jump(container, label, key, t) {
    const b = document.createElement("button");
    b.type = "button";
    b.dataset[key] = t;
    b.textContent = label;
    container.append(b);
  }
  for (const key of !end
    ? []
    : sent
      ? ["feed", "index", "close", "transfer", "release", "convey"]
      : ["feed", "brake"]) {
    if (seed === 44 && key === "brake") jump($("chapters"), "追撞", "t", 1221);
    jump($("chapters"), key === "index" ? "换道" : phases[key], "t", scene.phases[key][0]);
  }
  if (!sent && end) jump($("chapters"), "末帧", "t", end);
  const strip = q(".originals");
  strip.replaceChildren();
  const steps = Object.keys(scene.shots);
  for (const [i, t] of steps.entries()) jump(strip, `${(i ? "复拍 " : "初拍 ") + fmt(t)} s`, "shot", i);
  const note = document.createElement("span");
  note.textContent = steps.length
    ? "点击初拍或复拍查看原图。其他镜头与时刻按同场位姿重建。"
    : "未触发读码。七路画面均由同场位姿重建。";
  strip.append(note);
  const edge = "初态薄封前缘与光束相切，双侧读数不一致。仅记录初态，未驱动进料带。";
  const cases = {
    43: "薄封与大箱间距 3 mm，光幕判定间距不足。",
    44: "第 1,221 步后盒追撞横筒，累计接触 11 步。停带后横筒仍在运动，末 0.1 秒平均进料方向速度 119.2 mm/s。",
    45: "与 04 同初态，提前 1.58 秒制动，筒盒最小间距 133.2 mm，邮筒未到抓取区。",
    52: edge,
    55: edge,
    53: "400 × 290 × 140 mm 大箱超出单爪夹取范围，本策略没有执行双臂对夹。",
    54: "纵向邮筒各高度的光幕测量宽度不同，平面夹取策略拒抓。",
    56: "薄封在大箱后。末次光幕把两件合并成约 640 mm 的连续截面，中心偏离目标。",
    57: "薄封与大箱并排，光幕截面变化，广角图也未能确认归属。",
    58: "薄封向上游平移 2.5 mm 后可以进站，未触发 35 mm 高度光束。",
    59: "薄封在前，整体平移 2.5 mm。末次光幕合并两件，测得约 640 mm 连续截面。",
  };
  const summary = sent
    ? `长盒抬升 ${boxes[0].rise.toFixed(1)} mm，接收带初触后有 ${loads[lane].lost} 步失载，末段独立承重 ${loads[lane].solo} 步。未验证下游交付。`
    : cases[seed];
  q("footer").textContent =
    `传感器策略开发试验 · 未使用 Skydive。${summary}${boxes.length === 4 ? " 薄封为刚体，邮筒无标签。" : ""}`;
  $("queue").hidden = false;
  for (const [i, item] of boxes.entries()) {
    const button = document.createElement("button"),
      c = document.createElement("canvas"),
      label = document.createElement("b"),
      meta = document.createElement("small");
    button.type = "button";
    button.dataset.parcel = item.body;
    button.title = `跟随${productNames[item.key]}`;
    button.setAttribute("aria-pressed", "false");
    c.width = 112;
    c.height = 80;
    const g = c.getContext("2d");
    const rgb = colors[item.key];
    g.fillStyle = `#${rgb.toString(16).padStart(6, "0")}`;
    if (item.key === "T") {
      g.translate(56, 40);
      g.rotate(-0.35);
      g.beginPath();
      g.roundRect(-48, -13, 96, 26, 12);
      g.fill();
      g.fillStyle = "#175569";
      g.beginPath();
      g.ellipse(38, 0, 8, 12, 0, 0, Math.PI * 2);
      g.fill();
    } else {
      const h = item.key === "E" ? 4 : item.key === "B" ? 29 : 19;
      const a = item.key === "L" ? 33 : 46;
      g.translate(56, 39 - h / 2);
      function face(coords, opacity) {
        g.globalAlpha = opacity;
        g.beginPath();
        for (const [x, y] of coords) g.lineTo(x, y);
        g.closePath();
        g.fill();
      }
      face(
        [
          [-a, -1],
          [-9, -19],
          [a, -4],
          [9, 15],
        ],
        1,
      );
      face(
        [
          [-a, -1],
          [9, 15],
          [9, 15 + h],
          [-a, h - 1],
        ],
        0.77,
      );
      face(
        [
          [a, -4],
          [9, 15],
          [9, 15 + h],
          [a, h - 4],
        ],
        0.52,
      );
      g.fillStyle = "white";
      face(
        [
          [-13, -3],
          [-1, -8],
          [14, -4],
          [1, 3],
        ],
        0.93,
      );
    }
    label.textContent = `${i + 1}  ${productNames[item.key]} · ${Math.round(item.mass * 1000)} g`;
    meta.textContent = `${item.key === "T" ? "420 × Ø60" : item.mm.join(" × ")} mm`;
    button.append(c, label, meta);
    $("queue").append(button);
  }
}

function scene3d(scene, buffer) {
  const T = window.THREE,
    stage = $("stage"),
    canvas = $("model");
  if (!T || !canvas.getContext("webgl2", { antialias: true, alpha: true })) throw Error("WebGL2");
  const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(1.8, window.devicePixelRatio));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  const world = new T.Scene(),
    cam = new T.PerspectiveCamera(36, 1, 0.008, 40);
  cam.up.set(0, 0, 1);
  world.fog = new T.FogExp2(0x182331, 0.087);
  const bodies = scene.frames[0][2].map(() => new T.Group());
  world.add(...bodies);
  world.add(new T.HemisphereLight(0xe9f5ff, 0xc3daff, 1.55));
  const sun = new T.DirectionalLight(0xfff4e2, 2.5);
  sun.position.set(-2, 2, 5);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1536, 1536);
  Object.assign(sun.shadow.camera, { left: -2, right: 2, bottom: -2, top: 2, near: 0.1, far: 12 });
  sun.shadow.normalBias = 0.0015;
  sun.shadow.bias = -0.00015;
  world.add(sun);
  const fill = new T.DirectionalLight(0x8fcfff, 1.55);
  fill.position.set(3, -2, 2);
  world.add(fill);
  const meshes = scene.meshes.map(([offset, n, k]) => {
    const g = new T.BufferGeometry();
    g.setAttribute("position", new T.BufferAttribute(new Float32Array(buffer, offset, n * 3), 3));
    g.setIndex(new T.BufferAttribute(new Uint32Array(buffer, offset + n * 12, k * 3), 1));
    g.computeVertexNormals();
    return g;
  });
  function solid(parent, g, p, color, shine = 12) {
    const part = new T.Mesh(g, new T.MeshPhongMaterial({ color, shininess: shine, specular: 0x242c36 }));
    part.position.fromArray(p);
    part.castShadow = true;
    part.receiveShadow = true;
    parent.add(part);
    return part;
  }
  function box(parent, p, dims, color) {
    return solid(parent, new T.BoxGeometry(...dims), p, color);
  }
  function orient(obj, q) {
    obj.quaternion.set(q[1], q[2], q[3], q[0]).normalize();
  }
  function laneLetter(parent, x, y, letter, active) {
    const tex = document.createElement("canvas");
    tex.width = tex.height = 128;
    const c = tex.getContext("2d");
    c.fillStyle = active ? "#5de9c8" : "#576a80";
    c.fillRect(0, 0, 128, 128);
    c.fillStyle = active ? "#062f33" : "#fff";
    c.font = "bold 90px sans-serif";
    c.textAlign = "center";
    c.fillText(letter, 64, 98);
    const map = new T.CanvasTexture(tex);
    map.colorSpace = T.SRGBColorSpace;
    const plane = new T.Mesh(new T.PlaneGeometry(0.147, 0.147), new T.MeshBasicMaterial({ map }));
    plane.position.set(x, y, 0.002);
    plane.rotation.z = -Math.PI / 2;
    parent.add(plane);
  }
  for (const { body, mesh, name, pos, quat, size } of scene.parts) {
    const b = bodies[body],
      i = mesh % 12;
    if (mesh >= 0) {
      const color = [0, 2, 6, 8, 10, 11].includes(i) ? 0x303f51 : [3, 7].includes(i) ? 0x17baa6 : 0xe5ecf1;
      orient(solid(b, meshes[i], pos, color, 46), quat);
      continue;
    }
    const cargo = scene.items?.[name];
    if (cargo) {
      if (cargo.key === "T") {
        const tube = new T.CylinderGeometry(size[0], size[0], 2 * size[1], 48);
        tube.rotateX(Math.PI / 2);
        orient(solid(b, tube, pos, colors.T), quat);
      } else {
        orient(
          box(
            b,
            pos,
            size.map((s) => s * 2),
            colors[cargo.key],
          ),
          quat,
        );
        const paper = box(b, [0, 0, size[2] + 0.0001], [0.055, 0.055, 0.00012], 0xffffff);
        paper.material.map = new T.TextureLoader().load(`/paper${cargo.print_id}.png`, () => paint());
      }
      continue;
    }
    const lane = name.startsWith("receive_"),
      feed = name === "feed_belt",
      selected = name === `receive_${single ? "B" : scene.lane}`;
    const color =
      body === 2
        ? 0xff8b16
        : selected
          ? 0x247e79
          : feed
            ? 0x495b73
            : lane
              ? 0x38495f
              : name.startsWith("reflect")
                ? 0x9db5cd
                : 0x233346;
    const obj = box(
      b,
      pos,
      size.map((s) => s * 2),
      color,
    );
    orient(obj, quat);
    if (body === 2) {
      box(b, [0, 0, 0.0302], [0.046, 0.046, 0.0003], 0xfff4dc);
    }
    if (lane || feed) {
      const length = feed ? 2.45 : size[0] * 2,
        x = feed ? 0.09 - length / 2 : pos[0],
        y = pos[1];
      for (const sign of [-1, 1]) {
        box(b, [x, y + sign * (size[1] - 0.008), 0.001], [length, 0.012, 0.002], selected ? 0x67ffcc : 0x8198b0);
      }
      for (let j = 0; j < length - 0.05; j += 0.1) {
        box(
          b,
          [x + length / 2 - j - 0.045, y, 0.0002],
          [0.002, size[1] * 1.85, 0.0003],
          selected ? 0x36948b : 0x526378,
        ).castShadow = false;
      }
      if (lane) laneLetter(b, 1.145, y, name.at(-1), selected);
    }
  }
  const grid = new T.GridHelper(18, 90, 0x3f5971, 0x2a3b50);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -0.299;
  world.add(grid);
  const floor = box(world, [0, 0, -0.32], [18, 18, 0.04], 0x172334);
  floor.castShadow = false;
  // J02 fixed downward optical axes. Intersect the selected frustum with the belt plane.
  // The wide and centre sensors share one optical centre in the archived model.
  const field = new T.Group();
  world.add(field);
  const housings = [];
  const frusta = scene.cameras.map((_, i) => {
    const rig = new T.Group();
    const x = i < 4 ? 0 : -0.3,
      y = [0, 0, -0.18, 0.18, 0, -0.18, 0.18][i],
      z = 1.4;
    rig.position.set(x, y, z);
    field.add(rig);
    const h = z * Math.tan(((i === 0 ? 45 : 11.5) * Math.PI) / 360),
      w = h * 1.6;
    const points = [
      [-w, -h],
      [w, -h],
      [w, h],
      [-w, h],
    ].map(([a, b]) => new T.Vector3(a, b, 0.002 - z));
    const origin = new T.Vector3();
    const rays = points.flatMap((p, j) => [origin, p, p, points[(j + 1) % 4]]);
    rig.add(
      new T.LineSegments(
        new T.BufferGeometry().setFromPoints(rays),
        new T.LineBasicMaterial({ color: 0x63ffd5, opacity: 0.85, transparent: true }),
      ),
    );
    const cone = new T.BufferGeometry().setFromPoints(points.flatMap((p, j) => [origin, p, points[(j + 1) % 4]]));
    rig.add(
      new T.Mesh(
        cone,
        new T.MeshBasicMaterial({
          color: 0x43eeca,
          opacity: 0.055,
          transparent: true,
          side: T.DoubleSide,
          depthWrite: false,
        }),
      ),
    );
    const housing = new T.Group();
    rig.add(housing);
    housings.push(housing);
    box(housing, [0, 0, 0.026], [0.11, 0.085, 0.055], 0x4ce6c4).castShadow = false;
    const lens = solid(housing, new T.CylinderGeometry(0.028, 0.028, 0.034, 24), [0, 0, -0.012], 0x112336);
    lens.rotation.x = Math.PI / 2;
    lens.castShadow = false;
    rig.visible = i === (single ? 1 : 0);
    return rig;
  });
  $("field").onclick = () => {
    field.visible = !field.visible;
    $("field").setAttribute("aria-pressed", String(field.visible));
    paint();
  };
  const wide = single ? [-2.68, 0.56, 3.04] : [-1.81, 0.82, 3.69];
  let follow = 2;
  let mode = "wide",
    az = wide[0],
    el = wide[1],
    r = wide[2],
    drag;
  const target = new T.Vector3();
  function paint() {
    const w = stage.clientWidth,
      h = stage.clientHeight;
    const factor = Math.max(1, (1.36 * h) / w);
    for (const item of housings) item.visible = el < 1.32;
    if (mode === "follow") target.copy(bodies[follow].position);
    else if (!single) target.set(-0.34, 0.07, mode === "top" ? 0 : 0.24);
    else if (mode === "top") target.set(0.22, 0.3, 0);
    else target.set(0.12, 0.025, field.visible ? 0.51 : 0.36);
    const rr = r * factor;
    cam.position.set(rr * Math.cos(az) * Math.cos(el), rr * Math.sin(az) * Math.cos(el), rr * Math.sin(el)).add(target);
    cam.lookAt(target);
    renderer.render(world, cam);
  }
  function resize() {
    cam.aspect = stage.clientWidth / stage.clientHeight;
    cam.updateProjectionMatrix();
    renderer.setSize(stage.clientWidth, stage.clientHeight, false);
    paint();
  }
  new ResizeObserver(resize).observe(stage);
  resize();
  for (const btn of $("angles").children)
    btn.onclick = () => {
      mode = btn.dataset.view;
      for (const b of $("angles").children) b.setAttribute("aria-pressed", String(b === btn));
      [az, el, r] =
        mode === "wide"
          ? wide
          : mode === "top"
            ? [single ? -Math.PI : -Math.PI / 2, 1.57, 4.17]
            : [
                -2.25,
                0.63,
                single
                  ? 0.63
                  : Math.max(0.56, Math.max(...Object.values(scene.items).find((x) => x.body === follow).mm) * 0.00255),
              ];
      for (const entry of $("queue").children)
        entry.setAttribute("aria-pressed", String(mode === "follow" && Number(entry.dataset.parcel) === follow));
      paint();
    };
  for (const entry of $("queue").children)
    entry.onclick = () => {
      follow = Number(entry.dataset.parcel);
      $("angles").lastElementChild.click();
    };
  canvas.onpointerdown = (e) => {
    canvas.setPointerCapture(e.pointerId);
    drag = [e.clientX, e.clientY, az, el];
  };
  canvas.onpointermove = (e) => {
    if (!drag) return;
    az = drag[2] - (e.clientX - drag[0]) * 0.009;
    el = Math.max(0.08, Math.min(1.57, drag[3] + (e.clientY - drag[1]) * 0.008));
    paint();
  };
  canvas.onlostpointercapture = () => {
    drag = null;
  };
  canvas.onwheel = (e) => {
    e.preventDefault();
    r = Math.min(6, Math.max(0.24, r * Math.exp(e.deltaY * 0.0015)));
    paint();
  };
  function draw(values) {
    values.forEach((row, i) => {
      bodies[i].position.fromArray(row);
      orient(bodies[i], row.slice(3));
    });
    paint();
  }
  draw.select = (index) => {
    frusta.forEach((f, i) => {
      f.visible = i === index;
    });
    paint();
  };
  return draw;
}
async function start() {
  const [scene, runs, buffer] = await Promise.all([
    get(`${path}/scene.json`),
    single ? get("/data") : [],
    get("/links.bin", "arrayBuffer"),
  ]);
  const run = runs.find((d) => d.offlineSupport === "B" && d.steps === 24111);
  if ((single && run?.shots.length !== 3) || scene.cameras.length !== 7) throw Error("archive unavailable");
  const end = scene.frames.at(-1)[0];
  setup(scene, end);
  const originals = single ? [2050, 10560, 13560] : Object.keys(scene.shots).map(Number);
  const raw = single
    ? await Promise.all(
        run.shots.map((s) =>
          Promise.all(
            s.pair.map(async (p) => {
              const img = new Image();
              img.src = `data:image/png;base64,${p.image}`;
              await img.decode();
              return img;
            }),
          ),
        ),
      )
    : await Promise.all(
        originals.map(async (t) => {
          const row = [];
          for (const i of scene.shots[t]) {
            const img = new Image();
            img.src = `${path}/shot${t}-${i}.png`;
            await img.decode();
            row[i] = img;
          }
          return row;
        }),
      );
  const width = single ? 800 : 640,
    height = single ? 500 : 400;
  let draw;
  try {
    draw = scene3d(scene, buffer);
  } catch (err) {
    console.warn(err);
    $("model").hidden = true;
    $("angles").hidden = true;
    $("field").hidden = true;
    $("fallback").hidden = false;
    for (const btn of $("queue").children) {
      btn.disabled = true;
      btn.title = "当前固定视角";
    }
    document.querySelector(".legend").hidden = true;
    $("tip").textContent = "固定视角 · 启用 WebGL 2 可旋转";
  }
  let index = single ? 1 : 0,
    cursor = single ? 15600 : (originals[0] ?? 0),
    playing = false,
    startTime,
    base,
    frame,
    loaded,
    raf,
    loading = false;
  const cameras = titles.map((label, i) => {
    const b = document.createElement("button"),
      c = document.createElement("canvas"),
      s = document.createElement("span"),
      num = document.createElement("b");
    b.type = "button";
    b.className = "cam";
    c.width = 400;
    c.height = 250;
    num.textContent = `0${i + 1}`;
    s.append(num, label);
    b.append(c, s);
    b.title = scene.cameras[i];
    b.onclick = () => {
      index = i;
      draw?.select(index);
      display();
    };
    $("cameras").append(b);
    return c;
  });
  function copy(canvas, i, shot) {
    const ctx = canvas.getContext("2d");
    if (raw[shot]?.[i]) ctx.drawImage(raw[shot][i], 0, 0, canvas.width, canvas.height);
    else
      ctx.drawImage(
        loaded.img,
        (i % 4) * width,
        Math.floor(i / 4) * height,
        width,
        height,
        0,
        0,
        canvas.width,
        canvas.height,
      );
  }
  function display() {
    if (!loaded) return;
    const shot = originals.indexOf(loaded.t);
    for (const [i, c] of cameras.entries()) {
      c.parentNode.setAttribute("aria-pressed", String(i === index));
      copy(c, i, shot);
    }
    if (!draw) copy($("fallback"), 7, shot);
    copy($("mainCam"), index, shot);
    $("name").textContent = titles[index];
    const source = raw[shot]?.[index] ? "采集原图" : "位姿重建";
    $("type").textContent = source;
    $("lensId").textContent = `${scene.cameras[index]}  /  ${index === 0 ? "45°" : "11.5°"}`;
    $("stamp").textContent = `${fmt(loaded.t)} s`;
    $("sync").textContent = `同步帧 ${fmt(loaded.t)} s`;
    $("detail").textContent = `${titles[index]} · ${source} · ${fmt(loaded.t)} s`;
    if ($("dialog").open) copy($("zoom"), index, shot);
  }
  const frames = scene.frames;
  const cache = new Map();
  function mosaic(key) {
    if (!cache.has(key)) {
      const img = new Image();
      img.src = `${path}/cam${key}.jpg`;
      cache.set(
        key,
        img
          .decode()
          .then(() => img)
          .catch(() => null),
      );
      if (cache.size > 5) cache.delete(cache.keys().next().value);
    }
    return cache.get(key);
  }
  function render(t) {
    let low = 0,
      high = frames.length;
    while (low + 1 < high) {
      const mid = (low + high) >> 1;
      if (frames[mid][0] <= t) low = mid;
      else high = mid;
    }
    const row = frames[low];
    if (frame === row) return;
    frame = row;
    const [tick, key, values] = frame;
    loading = true;
    function present(img) {
      if (frame !== row) return;
      loading = false;
      if (!img) {
        pause();
        fail(Error("missing mosaic"));
        return;
      }
      $("seek").value = tick;
      $("time").textContent = fmt(tick);
      $("phase").textContent =
        phases[Object.keys(scene.phases).find((k) => scene.phases[k][0] <= tick && scene.phases[k][1] > tick)] ??
        (tick === end ? "未抓取" : "静置观察");
      if (scene.clearance?.contact_steps.includes(tick)) $("phase").textContent = "筒盒接触";
      if (draw) draw(values);
      if (loaded?.t !== key) {
        loaded = { t: key, img };
        display();
      }
    }
    if (loaded?.t === key) present(loaded.img);
    else mosaic(key).then(present);
    if (playing) {
      for (const ahead of [2, 4]) {
        const next = frames[low + ahead];
        if (next) mosaic(next[1]);
      }
    }
  }
  function pause() {
    cancelAnimationFrame(raf);
    playing = false;
    $("play").textContent = cursor >= end ? "↺ 重播" : "▶ 播放";
  }
  function loop(now) {
    if (!playing) return;
    // Finish a coherent camera/pose pair before advancing, even at 4x on a slower decoder.
    if (loading) {
      raf = requestAnimationFrame(loop);
      return;
    }
    cursor = Math.min(end, base + (Math.max(0, now - startTime) * Number($("speed").value)) / 2);
    render(cursor);
    if (cursor >= end) pause();
    else raf = requestAnimationFrame(loop);
  }
  function seek(t) {
    cursor = base = t;
    startTime = performance.now();
    render(t);
  }
  $("play").disabled = end === 0;
  if (!end) {
    $("play").textContent = "仅初态";
    $("seek").disabled = true;
    $("speed").disabled = true;
  }

  $("play").onclick = () => {
    if (playing) {
      pause();
      return;
    }
    playing = true;
    $("play").textContent = "Ⅱ 暂停";
    seek(cursor >= end ? 0 : cursor);
    raf = requestAnimationFrame(loop);
  };
  $("speed").onchange = () => seek(cursor);
  $("seek").oninput = (e) => {
    seek(Number(e.target.value));
    pause();
  };
  for (const btn of document.querySelectorAll("[data-t]"))
    btn.onclick = () => {
      seek(Number(btn.dataset.t));
      pause();
    };
  for (const btn of document.querySelectorAll("[data-shot]"))
    btn.onclick = () => {
      index = raw[Number(btn.dataset.shot)].length - 1;
      draw?.select(index);
      seek(originals[Number(btn.dataset.shot)]);
      pause();
      display();
    };
  $("expand").onclick = $("photo").onclick = () => {
    $("dialog").showModal();
    display();
  };
  $("close").onclick = () => $("dialog").close();
  seek(cursor);
}
start().catch(fail);
