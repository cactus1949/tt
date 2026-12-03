(() => {
  const get = id => document.getElementById(id);
  const data = window.MAG_LATCH_INSTALL;
  if (!data?.press?.length) {
    get("error").textContent = "缺少 V3.1 装配数据。";
    get("error").hidden = false;
    for (const control of document.querySelectorAll("button, input")) control.disabled = true;
    return;
  }
  const scrub = get("scrub");
  const play = get("play");
  const focus = get("magnet-focus");
  const xray = get("xray");
  const showDevice = get("show-device");
  const landmarks = [...document.querySelectorAll("[data-position]")];
  const home = [0, 0, 0];
  const names = [...data.parts.map(part => part[0]), ...data.springs.map(part => part[5])];
  const positions = Object.fromEntries(names.map(name => [name, home]));
  const carriage = ["carriage", "adapter", "camPin", "camWasherL", "camWasherR", "camBearingL", "camBearingR"];
  const handle = ["bar", "barInsertL", "barInsertR", "plateL", "plateR", "lockPin", "lockWasherL", "lockWasherR",
    "lockBearing0", "lockBearing1", "lockBearing2", "barScrewL", "barScrewR", "sleeve"];
  const magnetParts = ["housing", "hook", "hookMagnet", "stopMagnet", "pivotPin", "tipPin",
    "pivotBearingL", "pivotBearingR", "pivotWasherL", "pivotWasherR", "lockBearing0",
    "lockBearing1", "lockBearing2", "lockPin"];
  const magnetKeys = new Set(["hookMagnet", "stopMagnet"]);
  const ghostHook = new Set(["hook"]);
  const noHighlights = new Set();
  const phaseText = [
    ["WiFi 已落座", "磁吸接头处于对接位，限位台和跷跷板前鼻的两颗磁铁分开。"],
    ["先退开磁吸头", "压柄下移，斜槽带动蓝滑块沿两根导杆后退。"],
    ["继续下压，顶起托面", "跷跷板转动，前鼻落向限位台，两颗小磁铁靠拢。"],
    ["松手后保持顶起", "两颗小磁铁吸合，配合滚轮和 C 钩保持位置。"],
    ["垂直拿出 WiFi", "托面保持抬起，给设备沿原方向退出留出空间。"],
    ["把 WiFi 插回托面", "设备垂直落到抬起的托面上，轻压顶部解除保持。"],
    ["设备回落", "前鼻抬离限位台，托面回落，磁吸滑块准备复位。"],
    ["磁吸头复位", "主弹簧推动蓝滑块回到对接位置，压柄抬起。"],
  ];
  const views = {
    overall: [[0, 14, 55], [118, -162, 100]],
    device: [[0, 14, 92], [133, -197, 101]],
    magnets: [[0, -18, 15], [-47, -33, 18]],
  };

  const still = data.press[0];
  const bottom = data.press.at(-1);
  const holding = [data.release, data.handleDrop, bottom[2], bottom[3]];
  const mix = (a, b, t) => a + (b - a) * t;
  const blend = (from, to, t) => from.map((value, index) => mix(value, to[index], t));
  function press(depth) {
    const point = (data.press.length - 1) * depth / bottom[1];
    const index = Math.min(data.press.length - 2, Math.floor(point));
    return blend(data.press[index], data.press[index + 1], point - index);
  }

  function sample(value) {
    const segment = Math.min(6, Math.floor(value));
    const raw = value - segment;
    const t = raw * raw * (3 - 2 * raw);
    if (segment === 0) return press(data.handleDrop * t);
    if (segment === 1) return press(mix(data.handleDrop, bottom[1], t));
    if (segment === 2) return blend(bottom, holding, t);
    if (segment === 3) return [...holding.slice(0, 3), mix(holding[3], 105, t)];
    if (segment === 4) return [...holding.slice(0, 3), mix(105, holding[3], t)];
    if (segment === 5) return blend(holding, [data.release, data.handleDrop, 0, 0], t);
    return blend([data.release, data.handleDrop, 0, 0], still, t);
  }

  let position = 0;
  let camera;
  let playing = false;
  let lastTime;
  let stage;
  let shownPhase = -1;

  function render(forceCamera = false) {
    const pose = sample(position);
    const deviceZ = pose[3];
    const zoom = focus.getAttribute("aria-pressed") === "true";
    const frame = zoom ? "magnets" : deviceZ > 30 && showDevice.checked ? "device" : "overall";
    if (frame !== camera || forceCamera) {
      camera = frame;
      stage?.frame(frame);
    }
    const visible = { ...positions };
    if (showDevice.checked && deviceZ < 104.9) visible.device = [0, 0, deviceZ];
    else delete visible.device;
    const stable = Math.round(position);
    const phase = Math.abs(position - stable) < 0.005 && stable < 7 ? stable : Math.min(7, Math.floor(position) + 1);
    if (phase !== shownPhase) {
      get("phase-title").textContent = phaseText[phase][0];
      get("phase-detail").textContent = phaseText[phase][1];
      scrub.setAttribute("aria-valuetext", phaseText[phase][0]);
      shownPhase = phase;
    }
    scrub.value = position;
    for (const button of landmarks) {
      button.setAttribute("aria-pressed", Math.abs(Number(button.dataset.position) - position) < 0.005);
    }
    stage?.show({
      start: visible, end: visible, pose,
      used: zoom ? magnetKeys : noHighlights,
      ghostParts: zoom ? ghostHook : undefined,
      isolate: zoom ? magnetParts : undefined,
      transparent: zoom || xray.checked,
      colorMagnets: true,
    }, 1);
  }

  function setPlaying(active) {
    playing = active;
    lastTime = undefined;
    play.textContent = active ? "暂停" : position === 7 ? "从头重播" : "播放完整循环";
  }

  function seek(value) {
    position = value;
    setPlaying(false);
    render();
  }

  function onFrame(time) {
    if (!playing) return;
    const delta = lastTime === undefined ? 0 : Math.min(time - lastTime, 60);
    lastTime = time;
    position = Math.min(7, position + delta / 1250);
    render();
    if (position === 7) setPlaying(false);
  }

  scrub.addEventListener("input", () => seek(Number(scrub.value)));
  landmarks.forEach(button => button.addEventListener("click", () => seek(Number(button.dataset.position))));
  play.addEventListener("click", () => {
    if (playing) return setPlaying(false);
    if (position === 7) position = 0;
    setPlaying(true);
    render();
  });
  focus.addEventListener("click", () => {
    const active = focus.getAttribute("aria-pressed") !== "true";
    focus.setAttribute("aria-pressed", active);
    focus.textContent = active ? "返回整槽视角" : "看两颗限位磁铁";
    if (active) seek(2);
    else render();
  });
  xray.addEventListener("change", () => render());
  showDevice.addEventListener("change", () => render());
  get("reset").addEventListener("click", () => render(true));

  try {
    stage = window.makeMagLatchStage({ data, canvas: get("canvas"), viewpoints: views,
      groups: { carriage, handle }, onFrame });
  } catch (error) {
    console.error(error);
    get("error").hidden = false;
    get("error").textContent = "三维视图未能启动。";
    play.disabled = true;
    get("reset").disabled = true;
  }
  render();
})();
