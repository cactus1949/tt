window.magLatchActionParts = (() => {
  const pair = key => [key + "L", key + "R"];
  const numbered = (key, count) => Array.from({ length: count }, (_, index) => key + index);
  const row = (name, spec, count, keys = [], note = "") =>
    ({ name, spec, count, keys: [keys].flat(), note });
  const print = (name, key, filename, dimensions, material = "PETG") =>
    row(name, `${material} · ${dimensions} mm`, "1 件", key, filename + ".stl");
  const on = (part, ...context) => ({ ...part, context });
  const insert = (name, count, keys) => row(name, "M3 × 5 × 4.5 mm · 黄铜热熔螺母", count, keys);
  const screw = (name, count, keys) => row(name, "M3 × 8 mm · 90° 内六角沉头", count, keys);
  const longPin = (name, count, keys) => row(name, "Ø3 × 25 mm · 不锈钢圆柱销", count, keys);
  const bearing = (name, count, keys, note) => row(name, "MR63ZZ · Ø3 × Ø6 × 2.5 mm", count, keys, note);
  const washer = (name, thickness, keys, note) => row(name, `${thickness} mm 厚 · 07 打印盘`, "2 片", keys, note);
  const magnet = (name, count, keys, note) => row(name, "Ø6 × 3 mm · 圆片钕磁铁", count, keys, note);

  const housing = print("01 主壳体", "housing", "01_test_housing", "43.1 × 89.0 × 104.0");
  const front = print("02 前板", "front", "02_front_plate", "35.0 × 104.0 × 13.9");
  const carriage = print("03 磁吸滑块", "carriage", "03_mag_carriage", "18.4 × 15.0 × 31.7");
  const left = print("04a 左斜槽板", "plateL", "04a_cam_plate_L", "54.8 × 19.7 × 3.4");
  const right = print("04b 右斜槽板", "plateR", "04b_cam_plate_R", "54.8 × 19.7 × 3.4");
  const bar = print("04c 压柄中横梁", "bar", "04c_press_bar_center", "19.0 × 29.7 × 21.6");
  const hook = print("05 C 钩跷跷板", "hook", "05_seesaw_chook", "23.4 × 39.9 × 8.8");
  const sleeve = print("06 压柄软套", "sleeve", "06_tpu_tab_sleeve", "16.5 × 9.3 × 11.6", "TPU 95A");
  const slider = print("08 侧防脱滑块", "sideSlider", "08_clamp_slider", "73.6 × 21.2 × 9.0");
  const cover = print("09 滑块底盖", "bottom", "09_clamp_bottom_cap", "15.8 × 39.0 × 2.3");
  const frontInserts = numbered("frontInsert", 4);
  const bottomInserts = numbered("bottomInsert", 2);
  const barInserts = pair("barInsert");
  const frontScrews = numbered("frontScrew", 4);
  const bottomScrews = numbered("bottomScrew", 2);
  const barScrews = pair("barScrew");
  const lockBearings = numbered("lockBearing", 3);
  const sideSprings = on(row("侧防脱压簧", "0.4 × 8 × 10 mm · 线径 × 外径 × 自由长", "2 根", numbered("sideSpring", 2)), "sideSlider");
  const mainSpring = on(row("主复位压簧", "0.6 × 6 × 15 mm · 线径 × 外径 × 自由长", "1 根", "mainSpring"), "carriage");
  const adapter = row("竖弯磁吸转接头", "240 W · 竖弯 Type-C 型 · 旧 BOM 同款", "1 个", "adapter");
  const deviceTip = on(row("设备端磁吸子头", "与竖弯转接头配套 · 按实机接口选型", "1 颗", "deviceTip"), "device");
  const device = row("随行 WiFi 实机", "WiFi 3 Pro 或 WiFi 3 · 核对铭牌和接口", "1 台", "device",
    "3D 使用 18.28 mm 厚的 Pro 参考模型");
  const shortPin = row("C 钩尖端短销", "Ø3 × 10 mm · 不锈钢圆柱销", "1 根", "tipPin");
  const camWashers = washer("蓝滑块防蹭垫片", "0.45", pair("camWasher"), "贴着滑块，轴承装在外侧");
  const pivotWashers = washer("跷跷板转轴垫片", "0.70", pair("pivotWasher"), "两片各装在一侧轴承外");
  const lockWashers = washer("三轴承用锁止垫片", "1.40", pair("lockWasher"), "左右各一片");
  const spareWashers = on(washer("双轴承用备选垫片", "2.65", pair("spareLockWasher"), "双轴承装法用，替换 1.40 mm 垫片"), "bar");
  const glue = row("磁铁胶", "401 瞬间胶 · 固定磁铁用", "少量");
  const key = row("内六角扳手", "批头与实物 M3 沉头螺丝配套", "1 把");
  const grease = row("润滑脂", "硅脂 · 导杆或燕尾轨薄涂", "少量");
  const carriageGroup = ["carriage", "adapter", "camPin", ...pair("camBearing"), ...pair("camWasher")];
  const handleGroup = ["bar", ...barInserts, ...pair("plate"), "lockPin", ...lockBearings, ...pair("lockWasher"), ...barScrews];

  const assembledSlider = row("已装侧滑块", "08 滑块＋两根 0.4 × 8 × 10 mm 压簧", "1 组",
    ["sideSlider", ...numbered("sideSpring", 2)]);
  const assembledHook = row("已装 C 钩跷跷板", "05 跷跷板＋Ø3 × 25 mm 转轴，含轴承和垫片", "1 组",
    ["hook", "hookMagnet", "tipPin", "pivotPin", ...pair("pivotBearing"), ...pair("pivotWasher")]);
  const assembledCarriage = row("已装蓝滑块", "03 滑块＋磁吸头＋左右滚轮", "1 组", carriageGroup);
  const assembledHandle = row("压柄架和磁吸滑块总成", "03＋04a／04b／04c，含已装滚轮和钢销", "1 组",
    [...carriageGroup, ...handleGroup]);
  const fixedMagnet = on(magnet("壳体固定磁铁", "1 颗", "stopMagnet", "装入壳体底部限位台"), "housing");
  const movingMagnet = on(magnet("跷跷板前鼻磁铁", "1 颗", "hookMagnet", "先核对相吸极性，再装入 05 前鼻底面"), "hook");
  const heatTool = row("热熔工具", "烙铁配 M3 热熔螺母头", "1 把");
  const wire = row("Type-C 软线", "按竖弯头的接口配套，留出滑块行程", "1 根", [], "后续通电时使用");

  return {
    recognize: [housing],
    frontInserts: [housing, on(insert("前框热熔螺母", "4 颗", frontInserts), "housing"), heatTool],
    bottomInserts: [housing, on(insert("底盖热熔螺母", "2 颗", bottomInserts), "housing"), heatTool],
    stopMagnet: [housing, fixedMagnet, { ...movingMagnet, note: "这里仅用来核对相吸方向" }, glue],
    barInserts: [bar, on(insert("中横梁热熔螺母", "2 颗", barInserts), "bar"), heatTool],
    sideSprings: [slider, sideSprings],
    sideEntry: [housing, assembledSlider, grease],
    bottomCover: [housing, cover],
    bottomScrews: [cover, on(screw("底盖螺丝", "2 颗", bottomScrews), "bottom"), key],
    hookMagnet: [hook, movingMagnet, glue],
    tipPin: [hook, on(shortPin, "hook")],
    pivotBearings: [hook, on(bearing("跷跷板转轴轴承", "2 颗", pair("pivotBearing")), "hook")],
    pivotPin: [hook, on(longPin("跷跷板转轴", "1 根", "pivotPin"), "hook")],
    pivotWashers: [hook, on(pivotWashers, "hook")],
    hookEntry: [housing, assembledHook],
    adapter: [carriage, on(adapter, "carriage")],
    camPin: [carriage, on(longPin("蓝滑块滚轮轴", "1 根", "camPin"), "carriage")],
    camWashers: [carriage, on(camWashers, "carriage")],
    camBearings: [carriage, on(bearing("蓝滑块滚轮", "2 颗", pair("camBearing")), "carriage")],
    lockStack: [bar, on(bearing("锁止滚轮", "3 颗", lockBearings, "默认 3 颗。双轴承装法用 2 颗及 2.65 mm 垫片"), "bar"),
      on(lockWashers, "bar"), spareWashers],
    lockPin: [bar, on(longPin("锁止滚轮轴", "1 根", "lockPin"), "bar")],
    plateL: [left, bar, assembledCarriage],
    plateR: [right, bar, assembledCarriage],
    barScrews: [bar, on(screw("压柄横梁螺丝", "2 颗", barScrews), "bar"), key],
    pressEntry: [housing, assembledHandle, wire],
    rods: [assembledCarriage, on(longPin("两侧导杆", "2 根", "rods"), "carriage"), grease],
    mainSpring: [carriage, mainSpring],
    front: [housing, front],
    frontScrews: [front, on(screw("前板四角螺丝", "4 颗", frontScrews), "front"), key],
    sleeve: [bar, sleeve],
    retract: [sleeve, assembledCarriage],
    lift: [sleeve, assembledHook, fixedMagnet, movingMagnet],
    devicePlace: [device, deviceTip],
    deviceRelease: [device, assembledHook],
    deviceMated: [device, adapter, mainSpring],
  };
})();
