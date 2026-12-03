(() => {
  const get = id => document.getElementById(id);
  const data = window.THUMB_EJECT;
  const canvas = get("view");
  let renderer;
  try {
    if (!data) throw new Error("缺少机构模型数据。");
    renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  } catch (error) {
    const message = get("error");
    message.textContent = data ? "无法初始化 WebGL。可使用同目录 STEP 文件查看模型。" : error.message;
    message.hidden = false;
    return;
  }

  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.outputEncoding = THREE.sRGBEncoding;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xecf1ec);
  const camera = new THREE.PerspectiveCamera(34, 1, 1, 900);
  camera.up.set(0, 0, 1);
  const controls = new THREE.OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.minDistance = 35;
  controls.maxDistance = 500;
  controls.maxPolarAngle = Math.PI * 0.88;

  scene.add(new THREE.HemisphereLight(0xfbfffc, 0xb0bbc4, 1));
  const keyLight = new THREE.DirectionalLight(0xfffbec, 0.82);
  keyLight.position.set(115, 75, 180);
  scene.add(keyLight);
  const edgeLight = new THREE.DirectionalLight(0xe0f0ff, 0.42);
  edgeLight.position.set(-110, -40, 100);
  scene.add(edgeLight);
  const grid = new THREE.GridHelper(310, 31, 0xc4d3c9, 0xd5dfd5);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(0, 48, -9.8);
  scene.add(grid);

  const decode = base64 => Uint8Array.from(atob(base64), char => char.charCodeAt(0)).buffer;
  const meshes = {};
  const roles = {};
  for (const [name, part] of Object.entries(data.parts)) {
    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(decode(part.pos)), 3));
    geom.setIndex(new THREE.BufferAttribute(new Uint32Array(decode(part.idx)), 1));
    geom.computeVertexNormals();
    const metal = part.role === "metal" || name === "uk_plug" || name === "steel_target";
    const material = new THREE.MeshStandardMaterial({
      color: part.color, metalness: metal ? 0.5 : 0.07, roughness: metal ? 0.34 : 0.63,
    });
    const mesh = new THREE.Mesh(geom, material);
    mesh.userData.role = part.role;
    meshes[name] = mesh;
    (roles[part.role] ||= []).push(mesh);
    scene.add(mesh);
  }

  const mechanismSide = data.side ?? 1;
  // Compress the pitch with the actual change in bolt position.
  class SpringPath extends THREE.Curve {
    constructor(offset) {
      super();
      this.front = data.springFront + mechanismSide * offset;
    }

    getPoint(t, target = new THREE.Vector3()) {
      const angle = t * Math.PI * 16;
      return target.set(Math.cos(angle) * 1.08,
        THREE.MathUtils.lerp(this.front + mechanismSide * 0.11,
          data.springRear - mechanismSide * 0.11, t),
        data.springZ + Math.sin(angle) * 1.08);
    }
  }

  const spring = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshStandardMaterial({
    color: 0x9aaab1, metalness: 0.53, roughness: 0.33,
  }));
  scene.add(spring);

  const stageButtons = [...document.querySelectorAll("[data-state]")];
  const statusText = [
    "锁舌扣在 UKey 尾部上方。把手指放到侧面凹槽里，往上推。",
    "UKey 顶部露出约 13 mm，可以捏住拿走，也可以直接按回。",
    "把 USB-A 公头朝下放入，再按 UKey 到底。滑块会随它下降，锁舌随即复位。",
  ];
  const stageNames = ["已锁", "推出", "取出"];
  const actions = ["上推滑块", "取出 UKey", "放回并按下"];
  const keyMeshes = roles.key;
  const lift = get("lift");
  const reducedMotion = matchMedia("(prefers-reduced-motion: reduce)");
  let current = 0;
  let progress = 0;
  let tween = null;
  let previousBolt = NaN;
  let framing = 0;
  const powerButton = get("power-side");
  const mountButton = get("quick-mount");
  let mountProgress = 0;
  let mountTween = null;
  let view = "mechanism";
  let lastWidth = 0;
  let lastHeight = 0;

  function pose(value) {
    progress = value;
    const nextFraming = Math.max(0, value - data.travel) / data.pickup;
    if (nextFraming !== framing) {
      const offset = camera.position.clone().sub(controls.target);
      offset.multiplyScalar((1 + nextFraming * 0.19) / (1 + framing * 0.19));
      controls.target.z += (nextFraming - framing) * 25;
      camera.position.copy(controls.target).add(offset);
      framing = nextFraming;
    }
    const travel = Math.min(value, data.travel);
    const bolt = THREE.MathUtils.clamp(travel - data.deadTravel, 0, data.boltTravel);
    for (const mesh of roles.sled) mesh.position.z = travel;
    for (const mesh of keyMeshes) mesh.position.z = value;
    meshes.bolt.position.y = mechanismSide * bolt;
    if (bolt !== previousBolt) {
      spring.geometry.dispose();
      spring.geometry = new THREE.TubeGeometry(new SpringPath(bolt), 100, 0.11, 5, false);
      previousBolt = bolt;
    }
    lift.value = travel;
    get("lift-value").textContent = travel.toFixed(1) + " mm";
  }

  function showStatus(state, label = stageNames[state], text = statusText[state]) {
    const partial = !["已锁", "推出", "取出"].includes(label);
    stageButtons.forEach((button, index) =>
      button.setAttribute("aria-pressed", !partial && index === state));
    get("stage-label").textContent = label;
    get("status").textContent = text;
    get("action-label").textContent = actions[state];
    get("action-arrow").textContent = state === 2 ? "↓" : "↑";
  }

  function cameraView() {
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    const narrow = width / Math.max(1, height) < 0.95;
    let target;
    let offset;
    if (view === "mount") {
      target = new THREE.Vector3(0, 4, 53);
      offset = new THREE.Vector3(-155, -155, 66).multiplyScalar(narrow ? 1.3 : 1);
    } else if (view === "power") {
      target = new THREE.Vector3(0, 27, 48);
      offset = new THREE.Vector3(66, 223, 55).multiplyScalar(narrow ? 1.13 : 1);
    } else if (view === "closeup") {
      target = new THREE.Vector3(0, mechanismSide > 0 ? 71 : -15, 89);
      offset = new THREE.Vector3(64, mechanismSide * 105, 56).multiplyScalar(narrow ? 1.2 : 1);
    } else {
      target = new THREE.Vector3(0, mechanismSide > 0 ? 42 : 17, 56);
      offset = new THREE.Vector3(135, mechanismSide * 169, 94).multiplyScalar(narrow ? 1.13 : 1);
    }
    target.z += framing * 25;
    offset.multiplyScalar(1 + framing * 0.19);
    controls.target.copy(target);
    camera.position.copy(target).add(offset);
    controls.update();
  }

  function go(state) {
    current = state;
    const target = [0, data.travel, data.travel + data.pickup][state];
    if (reducedMotion.matches || Math.abs(target - progress) < 0.001) {
      tween = null;
      pose(target);
      showStatus(state);
      return;
    }
    // The UKey seats in the sled before the final downward push.
    const returning = state === 0 && progress > data.travel;
    tween = {
      from: progress, target, state,
      waypoint: returning ? data.travel : target,
      started: performance.now(),
      duration: returning ? 1300 : 640,
    };
    if (returning) showStatus(state, "放回中", "USB-A 朝下入仓，按到底扣上锁舌。");
    else showStatus(state, state === 0 ? "按下中" : "移动中", statusText[state]);
  }

  function tickAnimation(time) {
    if (!tween) return;
    const t = Math.min(1, (time - tween.started) / tween.duration);
    const ease = fraction => (1 - Math.cos(fraction * Math.PI)) / 2;
    const { from, target, waypoint, state } = tween;
    if (waypoint === target) {
      pose(THREE.MathUtils.lerp(from, target, ease(t)));
    } else if (t < 0.55) {
      pose(THREE.MathUtils.lerp(from, waypoint, ease(t / 0.55)));
    } else if (t < 0.65) {
      pose(waypoint);
    } else {
      pose(THREE.MathUtils.lerp(waypoint, target, ease((t - 0.65) / 0.35)));
    }
    if (t === 1) {
      tween = null;
      showStatus(state);
    }
  }

  get("action").addEventListener("click", () => go((current + 1) % 3));
  for (const button of stageButtons) {
    button.addEventListener("click", () => go(Number(button.dataset.state)));
  }
  lift.addEventListener("input", () => {
    tween = null;
    const value = Number(lift.value);
    pose(value);
    current = value === data.travel ? 1 : 0;
    if (value === 0 || value === data.travel) {
      showStatus(current);
    } else if (value - data.deadTravel >= data.boltTravel) {
      showStatus(current, "锁舌已退开", "滑块继续上行，托叉会把 UKey 推到取件位置。");
    } else {
      showStatus(current, "滑块在行程中", "斜面正在把锁舌向外推。");
    }
  });

  const xray = get("xray");
  xray.addEventListener("click", () => {
    const active = xray.getAttribute("aria-pressed") === "true";
    xray.setAttribute("aria-pressed", !active);
    for (const mesh of roles.shell) {
      mesh.material.transparent = !active;
      mesh.material.opacity = active ? 1 : 0.18;
      mesh.material.depthWrite = active;
      mesh.material.needsUpdate = true;
      mesh.renderOrder = active ? 0 : 1;
    }
  });
  const closeupButton = get("closeup");
  function selectView(next) {
    view = view === next && next !== "mount" ? "mechanism" : next;
    closeupButton.setAttribute("aria-pressed", view === "closeup");
    if (powerButton) powerButton.setAttribute("aria-pressed", view === "power");
    cameraView();
  }
  closeupButton.addEventListener("click", () => selectView("closeup"));
  powerButton?.addEventListener("click", () => selectView("power"));

  function poseMount(value) {
    mountProgress = value;
    const offsetZ = data.mount.drop * Math.min(value, 1);
    const offsetY = mechanismSide * data.mount.separation * Math.max(0, value - 1);
    for (const name of data.mount.parts) meshes[name].position.set(0, offsetY, offsetZ);
    spring.position.set(0, offsetY, offsetZ);
    for (const name of data.mount.screws) meshes[name].visible = value === 0;
  }

  function updateMountControls(detached) {
    for (const control of [get("action"), lift, ...stageButtons]) control.disabled = detached;
    mountButton.setAttribute("aria-pressed", detached);
    mountButton.textContent = detached ? "沿槽装回" : "拆开看导轨";
    if (detached) {
      showStatus(0, "收纳仓已拆开", "对准两个槽口推入，下滑 7.5 mm 到底，再拧上两颗螺丝。");
    } else {
      showStatus(0);
    }
  }

  function tickMount(time) {
    if (!mountTween) return;
    const { from, to, start, duration } = mountTween;
    const phase = duration === 0 ? 1 : Math.min(1, (time - start) / duration);
    const stage = Math.min(1, Math.max(0, phase * 2));
    const next = Math.max(0, phase * 2 - 1);
    const ease = t => (1 - Math.cos(t * Math.PI)) / 2;
    const midpoint = 1;
    poseMount(phase < 0.5 ? THREE.MathUtils.lerp(from, midpoint, ease(stage))
      : THREE.MathUtils.lerp(midpoint, to, ease(next)));
    if (phase === 1) {
      mountTween = null;
      mountButton.disabled = false;
      updateMountControls(to > 0);
    }
  }

  mountButton?.addEventListener("click", () => {
    if (!data.mount || mountTween) return;
    const to = mountProgress === 0 ? 2 : 0;
    current = 0;
    tween = null;
    if (mountProgress === 0) {
      pose(0);
      selectView("mount");
    }
    updateMountControls(true);
    mountButton.disabled = true;
    showStatus(0, to > 0 ? "拆出收纳仓" : "插入收纳仓",
      to > 0 ? "取下两颗螺丝，沿槽上提，再向外取下整仓。" : "从侧面推入槽口，沿主框下滑至止挡。");
    mountTween = { from: mountProgress, to, start: performance.now(),
      duration: reducedMotion.matches ? 0 : 940 };
  });

  let pointerStart;
  const pointer = new THREE.Vector2();
  const ray = new THREE.Raycaster();
  canvas.addEventListener("pointerdown", event => {
    pointerStart = event.button === 0 ? [event.clientX, event.clientY] : undefined;
  });
  canvas.addEventListener("pointercancel", () => { pointerStart = undefined; });
  canvas.addEventListener("pointerup", event => {
    const start = pointerStart;
    pointerStart = undefined;
    if (!start || tween || mountTween || mountProgress > 0 || Math.hypot(event.clientX - start[0], event.clientY - start[1]) > 5) return;
    const rect = canvas.getBoundingClientRect();
    pointer.set(2 * (event.clientX - rect.left) / rect.width - 1,
      1 - 2 * (event.clientY - rect.top) / rect.height);
    ray.setFromCamera(pointer, camera);
    const hit = ray.intersectObjects(Object.values(meshes))
      .find(result => !result.object.material.transparent)?.object;
    if (hit?.userData.role === "sled" && current === 0) go(1);
    if (hit?.userData.role === "key" && current > 0) go(0);
  });

  function render(time) {
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (width !== lastWidth || height !== lastHeight) {
      lastWidth = width;
      lastHeight = height;
      camera.aspect = width / Math.max(1, height);
      camera.updateProjectionMatrix();
      renderer.setSize(width, height, false);
    }
    tickAnimation(time);
    tickMount(time);
    controls.update();
    renderer.render(scene, camera);
    requestAnimationFrame(render);
  }

  pose(0);
  showStatus(0);
  cameraView();
  requestAnimationFrame(render);
})();
