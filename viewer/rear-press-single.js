(() => {
  const get = id => document.getElementById(id);
  const data = window.REAR_PRESS_SINGLE;
  if (!data) {
    get("error").hidden = false;
    get("error").textContent = "缺少后部点按装配数据。";
    return;
  }
  const zero = [0, 0, 0];
  const bench = [0, 34, 0];
  const driver = ["rail", "servo", "servoScrews", "servoNuts", "horn", "cam", "hornScrew"];
  const pushrod = ["plunger", "pad", "spring", "tail", "tailScrew"];
  const motionGroup = ["plunger", "pad", "tail", "tailScrew"];
  const camGroup = ["cam", "horn", "hornScrew"];
  const row = (name, spec, count, keys = [], context = [], note = "") =>
    ({ name, spec, count, keys: [keys].flat(), context: [context].flat(), note });
  const body = row("01 单槽测试座", "PETG · 51 × 110.5 × 39 mm · 底板 4 mm", "1 件", "body");
  const rail = row("02 舵机调节梁", "PETG · 51 × 27.4 × 5 mm · 前后 ±1.5 mm", "1 件", "rail");
  const plunger = row("03 防旋顶针杆", "PETG · Ø6 mm 导向段 · 胶囊头", "1 件", "plunger");
  const pad = row("04 TPU 触头", "TPU 95A · 4.5 × 7.1 × 2.45 mm", "1 件", "pad", "plunger");
  const cam = row("05 渐进凸轮", "PETG · 约 13.34 × 14.35 × 5.2 mm · v6 轮廓", "1 件", "cam");
  const tail = row("08 可拆尾帽", "PETG · Ø10.8 × 4.4 mm", "1 件", "tail", "plunger");
  const spring = row("复位压簧", "0.4 × 8 × 10 mm · 线径 × 外径 × 自由长", "1 根", "spring", "plunger");
  const tailScrew = row("尾帽沉头螺丝", "M2 × 8 mm · 90° 沉头", "1 颗", "tailScrew", "tail");
  const servo = row("MG90S 舵机", "180° · 机身 22.8 × 12.1 mm · 安装孔距 27.4 mm", "1 台", "servo", "rail", "按现有舵机实物核对");
  const servoScrews = row("舵机安装螺丝", "M2 × 10 mm 机丝", "2 颗", "servoScrews", "servo");
  const servoNuts = row("舵机安装螺母", "M2 六角螺母", "2 颗", "servoNuts", "rail");
  const horn = row("原装单叶舵盘", "21T，孔径约 Ø4.85 mm · 臂根约 6.2 mm", "1 件", "horn", "cam", "按现有凸轮槽试配后修剪");
  const hornScrew = row("舵盘中心螺丝", "随 MG90S 的原装轴螺丝", "1 颗", "hornScrew", "horn");
  const railInserts = row("梁座热熔螺母", "M3 × 5 × 4.5 mm · 黄铜", "2 颗", "railInserts", "body");
  const railScrews = row("舵机梁固定螺丝", "M3 × 8 mm 盘头或圆柱头", "2 颗", "railScrews", "rail");
  const iron = row("热熔工具", "烙铁配 M3 热熔螺母头", "1 把");
  const pushrodKit = row("已装顶针总成", "03 顶针＋04 触头＋08 尾帽、螺丝和弹簧", "1 组", pushrod);
  const driverKit = row("已装舵机梁总成", "02 梁＋MG90S＋21T 舵盘、05 凸轮和紧固件", "1 组", driver);

  const devices = {
    pro: { name: "WiFi 3 Pro", key: "device", thickness: "18.28", button: "button", height: "22.5" },
    new: { name: "WiFi 3 New", key: "device820", thickness: "16.20", button: "buttonW3", height: "27.0",
      shim: row("06 左侧定位垫片", "PETG · 有效补厚 2.1 mm", "1 件", "shim820", "body") },
    thin: { name: "WiFi 3 薄款", key: "device855", thickness: "14.00", button: "buttonW3", height: "27.0",
      shim: row("07 左侧定位垫片", "PETG · 有效补厚 4.3 mm", "1 件", "shim855", "body") },
  };

  const move = (names, from, to = zero) => ({ names: [names].flat(), from, to });
  const put = (names, at) => move(names, at, at);

  function makeActions(device) {
    const actions = [];
    const add = (title, text, check, view, kit, moves = [], options = {}) =>
      actions.push({ title, text, check, view, kit, moves, ...options });
    const wifi = row(device.name, `${device.thickness} mm 厚度参考件 · 键心距槽底 ${device.height} mm`, "1 台", device.key);
    const button = row("待按的电源键", `键心距槽底 ${device.height} mm · 实物键程需要标定`, "1 处", device.button, device.key);
    const push = { isolate: pushrod };
    const motor = { isolate: driver };

    add("摆好单槽测试座", "左右窄壁夹持机身，带钥匙孔的一侧朝后。", "测试座底面平放，确认导向孔和垫片槽已经去毛边。前端一体小挡唇限制机身前窜。", "overview", [body], [put("body", zero)]);
    add("装舵机梁的两颗热熔螺母", "在测试座后方两个立柱上，从上方压入 M3 铜螺母。", "孔口齐平，避免舵机梁被螺母顶高。", "rear", [body, railInserts, iron], [move("railInserts", [0, 0, 15])]);
    add("把 TPU 触头压进胶囊头", "在台面上把 04 触头压进 03 顶针杆的凹位。", "胶囊上半段朝上，TPU 平整坐实。", "rod", [plunger, pad], [put("plunger", bench), move("pad", [0, 19, 0], bench)], push);
    add("从裸杆尾部套上压簧", "闭口压簧先套在 Ø6 mm 导向段，再装尾帽。", "压簧能沿杆自由移动，两端未夹住。", "rod", [plunger, spring], [move("spring", [0, 59, 0], bench)], push);
    add("装上可拆尾帽", "把 08 尾帽推到顶针杆后端的定位台阶。", "尾帽贴紧台阶，压簧留在头部与尾帽之间。", "rod", [plunger, tail, spring], [move("tail", [0, 54, 0], bench)], push);
    add("锁住尾帽", "从尾端装 M2 × 8 沉头螺丝。", "螺丝头低于凸轮接触面，尾帽转不松。", "rod", [tail, tailScrew], [move("tailScrew", [0, 53, 0], bench)], push);
    add("从后方装顶针总成", "TPU 头先对准钥匙孔再推入，压簧进后壁的圆形沉座。", "手按尾帽，顶针能直线滑动。舵机梁装好前，用手扶住尾帽。", "rear", [body, pushrodKit], [move(pushrod, bench)]);
    add("把 MG90S 从上方装入舵机梁", "在台面上让舵机轴朝下，耳片落在 02 梁顶面。", "花键轴朝试验座的按键偏位一侧。机身腰槽和耳片都贴实。", "motor", [rail, servo], [put("rail", bench), move("servo", [0, 34, 34], bench)], motor);
    add("穿舵机安装螺丝", "两颗 M2 × 10 从上面穿过舵机耳片和调节梁。", "先带住螺丝，确认两边耳片没有歪。", "motor", [servoScrews, servo], [move("servoScrews", [0, 34, 16], bench)], motor);
    add("从下面锁 M2 螺母", "从舵机梁下方拧住两颗 M2 螺母。", "两边均匀拧紧，舵机在梁上没有晃动。", "motorUnder", [servoNuts, servoScrews], [move("servoNuts", [0, 34, -12], bench)], motor);
    add("把单叶舵盘嵌入凸轮", "先在台面试配 21T 单叶舵盘。臂根短到能坐进凸轮宽槽，再将组合件从下方送到舵机轴。", "圆头和宽臂都入槽，凸轮低半径边朝顶针。", "motorUnder", [horn, cam], [
      move("cam", [0, 34, -18], bench), move("horn", [0, 34, -25], bench),
    ], motor);
    add("锁舵盘中心螺丝", "用舵机原装螺丝，从凸轮底部固定舵盘。", "手动检查凸轮不会与舵机壳和舵机梁擦碰。", "motorUnder", [horn, hornScrew], [move("hornScrew", [0, 34, -20], bench)], motor);
    add("把舵机梁整组推入", "从测试座后方沿水平方向把梁推到两个支柱上。", "凸轮在顶针尾帽同一高度，待机角头部退开时，弹簧仍能使顶针回位。", "rear", [body, driverKit], [move(driver, bench)]);
    add("装舵机梁两颗 M3 螺丝", "两颗 M3 × 8 穿过前后方向的长孔。先保留前后微调，定好待机间隙再锁紧。", "梁可在长孔内调 ±1.5 mm。沿远离 WiFi 的方向后移可增大待机间隙。", "rear", [rail, railScrews], [move("railScrews", [0, 0, 20])]);
    if (device.shim) {
      add("装对应厚度的左侧垫片", "垫片定位舌对准左侧导向槽，由上向下滑入。", "厚度以名称的有效补厚为准。实机轻松入槽，正面贴另一侧基准边。", "overview",
        [body, device.shim], [move(device.shim.keys, [0, 0, 38])]);
    } else {
      add("核对 3 Pro 的定位边", "用测试座左右定位边承托 Pro 参考机身。", "实机能从上方放入，电源键朝后朝向 TPU 触头。", "overview", [body, wifi]);
    }
    add("把 WiFi 放入轻量测试座", "从上方把 WiFi 放到底，电源键朝向后方触头，机身前端靠在一体小挡唇上。", "先断电，确认机身可顺畅入槽，轻按时前端能被小挡唇托住，待机触头仍留间隙。", "device",
      [body, wifi, button], [move([device.key, device.button], [0, 0, 98])], { parked: true });
    add("转凸轮，到参考键首次接触", "观察凸轮推动尾帽，TPU 触头沿导向孔直线前移。", "动画停在参考键首次接触。实机从留间隙的待机位小幅加量，以实际触发为准。", "contact",
      [cam, pushrodKit, button], [], { press: "in" });
    add("退回待机，确认触头让开", "让凸轮退回低半径位置，观察弹簧推回顶针。", "实机检查触发后能释放、待机无常压，再用低压舵机测试器或现有控制器试点按。", "contact",
      [cam, spring, button], [], { press: "out" });
    return actions;
  }

  const viewpoints = {
    overview: [[0, 42, 32], [92, -135, 109]],
    rear: [[1, 74, 34], [104, 126, 82]],
    rod: [[3, 113, 34], [54, 54, 27]],
    motor: [[0, 120, 47], [56, 67, 59]],
    motorUnder: [[0, 116, 42], [53, 48, -36]],
    device: [[0, 45, 83], [143, 174, 119]],
    contact: [[4, 64, 35], [57, -45, 26]],
  };
  const selector = get("step-select");
  const choice = get("device-choice");
  const play = get("play");
  const scrub = get("scrub");
  const continuous = get("continuous");
  let actions;
  let stage;
  const panels = window.createAssemblyPartsPanel({
    partsList: get("parts-list"), partCaption: get("part-caption"), getStage: () => stage,
  });
  let position = 0;
  let current = -1;
  let playing = false;
  let until = 0;
  let pastTime = 0;

  function configure() {
    const positions = {};
    actions = makeActions(devices[choice.value]).map(action => {
      const start = { ...positions };
      const used = new Set();
      for (const { names, from, to } of action.moves) {
        for (const name of names) {
          start[name] = from;
          positions[name] = to;
          used.add(name);
        }
      }
      return { ...action, start, end: { ...positions }, used, pose: [0, 0, 0], transparent: !action.isolate };
    });
    const available = new Set(data.parts.map(part => part[0]));
    for (const action of actions) {
      const listed = action.kit.flatMap(row => [...row.keys, ...row.context]);
      for (const part of [...Object.keys(action.end), ...listed]) {
        if (!available.has(part)) throw new Error(`Unknown rear press part: ${part}`);
      }
    }
    scrub.max = actions.length;
    selector.replaceChildren(...actions.map((action, index) => new Option(`${index + 1} · ${action.title}`, index)));
  }

  function mechanicalPose(action, fraction) {
    if (!action.parked && !action.press) return { clip: action, readout: "" };
    const t = fraction * fraction * (3 - 2 * fraction);
    const angle = action.press === "in" ? data.contact * t : action.press === "out" ? data.contact * (1 - t) : 0;
    const sample = Math.floor(angle);
    const offset = data.samples[sample][1] + (data.samples[sample + 1][1] - data.samples[sample][1]) * (angle - sample);
    const start = { ...action.start };
    const end = { ...action.end };
    for (const key of motionGroup) {
      start[key] = end[key] = [0, offset, 0];
    }
    const transforms = Object.fromEntries(camGroup.map(key => [key, { turnZ: [-angle * Math.PI / 180, data.camPivot] }]));
    transforms.spring = { scaleAboutY: [1 + offset / data.springSpan, data.springStart] };
    return {
      clip: { ...action, start, end, transforms },
      readout: action.press
        ? `凸轮 ${angle.toFixed(1)}° · 顶针前移 ${(data.rest - offset).toFixed(2)} mm（CAD 参考）`
        : `待机间隙 ${data.buttonGap.toFixed(2)} mm（CAD 参考）`,
    };
  }

  function seek(target, completed = false) {
    position = Math.max(0, Math.min(actions.length, target));
    const index = Math.min(actions.length - 1, Math.floor(position) - Number(completed && position > 0 && Number.isInteger(position)));
    const action = actions[index];
    if (current !== index) {
      const viewChange = current < 0 || actions[current].view !== action.view;
      current = index;
      selector.value = index;
      get("action-prev").disabled = index === 0;
      get("action-next").disabled = index === actions.length - 1;
      get("model-title").textContent = `动作 ${index + 1}`;
      get("action-title").textContent = action.title;
      get("instruction-title").textContent = action.title;
      get("instruction-text").textContent = action.text;
      get("instruction-check").textContent = action.check;
      get("action-description").textContent = action.text;
      get("action-index").textContent = `${index + 1} / ${actions.length}`;
      scrub.setAttribute("aria-valuetext", action.title);
      panels(action.kit);
      if (viewChange) stage?.frame(action.view);
    }
    scrub.value = position;
    const fraction = Math.min(1, position - index);
    const { clip, readout } = mechanicalPose(action, fraction);
    get("motion-readout").textContent = readout;
    stage?.show(clip, fraction);
  }

  function setPlaying(active) {
    playing = active;
    pastTime = 0;
    play.textContent = active ? "暂停" : position >= actions.length ? "从头重播"
      : continuous.checked ? "连续播放" : position >= current + 1 ? "播放下一动作" : "播放本动作";
  }
  function jump(target) {
    seek(target);
    setPlaying(false);
  }
  function onFrame(time) {
    if (!playing) return;
    const delta = pastTime ? Math.min(60, time - pastTime) : 0;
    pastTime = time;
    const next = Math.min(until, position + delta / 1650);
    seek(next, next === until);
    if (next === until) setPlaying(false);
  }

  selector.addEventListener("change", () => jump(Number(selector.value)));
  scrub.addEventListener("input", () => jump(Number(scrub.value)));
  get("action-prev").addEventListener("click", () => jump(current - 1));
  get("action-next").addEventListener("click", () => jump(current + 1));
  get("reset").addEventListener("click", () => stage?.frame(actions[current].view));
  continuous.addEventListener("change", () => setPlaying(false));
  choice.addEventListener("change", () => {
    const previous = position;
    current = -1;
    configure();
    jump(previous);
  });
  play.addEventListener("click", () => {
    if (playing) return setPlaying(false);
    if (position >= actions.length) seek(0);
    else if (position >= current + 1) seek(position);
    until = continuous.checked ? actions.length : current + 1;
    setPlaying(true);
  });

  configure();
  try {
    stage = window.makeMagLatchStage({
      data: { ...data, pivot: data.camPivot, springs: [] }, canvas: get("canvas"), viewpoints,
      groups: { carriage: [], handle: [] }, onFrame,
    });
  } catch (error) {
    console.error(error);
    get("error").hidden = false;
    get("error").textContent = "三维视图未启动，仍可切换动作查看装配说明和清单。";
    play.disabled = true;
  }
  jump(0);
})();
