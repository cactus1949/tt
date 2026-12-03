(() => {
  const get = id => document.getElementById(id);
  const chapters = [...get("instructions").querySelectorAll(".instruction")];
  const selector = get("step-select");
  const scrub = get("scrub");
  const play = get("play");
  const continuous = get("continuous");
  const home = [0, 0, 0];
  const benchY = -67;
  const bench = [0, benchY, 0];
  const below = [0, 0, -84];
  const left = [-15, benchY, 0];
  const right = [15, benchY, 0];
  const pair = prefix => [prefix + "L", prefix + "R"];
  const numbered = (prefix, count) => Array.from({ length: count }, (_, index) => prefix + index);
  const hookParts = ["hook", "hookMagnet", "tipPin", "pivotPin",
    ...pair("pivotBearing"), ...pair("pivotWasher")];
  const carriageParts = ["carriage", "adapter", "camPin", ...pair("camWasher"), ...pair("camBearing")];
  const handleParts = ["bar", ...pair("barInsert"), ...pair("plate"), "lockPin",
    ...pair("lockWasher"), ...numbered("lockBearing", 3), ...pair("barScrew")];
  const sideParts = ["sideSlider", ...numbered("sideSpring", 2)];
  const benchParts = [...hookParts, ...carriageParts, ...handleParts];
  const move = (names, from, to = home) => ({ names: [names].flat(), from, to });
  const place = (names, at) => move(names, at, at);

  const sequence = [];
  function shot(chapter, kit, camera, title, description, moves = [], properties = {}) {
    sequence.push({ chapter, kit, camera, title, description, moves, ...properties });
  }

  shot(0, "recognize", "overview", "先认主壳体", "开口最大的一面朝上，压柄从前舱伸出。", [place("housing", home)]);
  shot(1, "frontInserts", "inserts", "压入前框四颗螺母", "黄铜螺母沿前框螺孔压入。", [move(numbered("frontInsert", 4), [0, -16, 0])]);
  shot(1, "bottomInserts", "bottom", "压入底盖两颗螺母", "这两颗从壳体底面装。", [move(numbered("bottomInsert", 2), [0, 0, -16])]);
  shot(1, "stopMagnet", "stop", "放入限位台磁铁", "先标记两颗磁铁的相吸方向。", [move("stopMagnet", [0, 0, 13])]);
  shot(1, "barInserts", "benchBar", "把红框里的两颗螺母装进中横梁", "两颗各从紫色 04c 横梁的一端压入。装完把横梁放一边。", [
    place("bar", bench), move("barInsertL", left, bench), move("barInsertR", right, bench),
  ], { isolate: handleParts });

  shot(2, "sideSprings", "benchSide", "先把两根弹簧套到 08 滑块上", "弹簧套在滑块背面的两个短柱上。", [
    place("sideSlider", [0, 0, -30]), move(numbered("sideSpring", 2), [-16, 0, -30], [0, 0, -30]),
  ], { isolate: sideParts });
  shot(2, "sideEntry", "side", "带着弹簧，从壳体底部推入滑块", "长圆弧坡朝设备入口，滑块沿燕尾轨往上。", [move(sideParts, below)]);
  shot(2, "bottomCover", "bottom", "盖上 09 底盖", "让底盖贴住壳体底面，沉头孔朝外。", [move("bottom", [0, 0, -24])]);
  shot(2, "bottomScrews", "bottom", "固定底盖的两颗螺丝", "锁好后，从设备槽内按滑块试回弹。", [move(numbered("bottomScrew", 2), [0, 0, -20])]);

  shot(3, "hookMagnet", "benchHook", "把第二颗磁铁装进 C 钩前鼻", "磁铁从前鼻底部装入，工作面与窝口齐平。", [
    place("hook", bench), move("hookMagnet", [0, benchY - 5, -13], bench),
  ], { isolate: hookParts });
  shot(3, "tipPin", "benchHook", "穿入钩尖短销", "用 Ø3 × 10 mm 短销，两端露出量相近。", [move("tipPin", right, bench)], { isolate: hookParts });
  shot(3, "pivotBearings", "benchHook", "把两颗轴承装进跷跷板轴窝", "轴承从左右两边装入。", [
    move("pivotBearingL", left, bench), move("pivotBearingR", right, bench),
  ], { isolate: hookParts });
  shot(3, "pivotPin", "benchHook", "穿入跷跷板长转轴", "Ø3 × 25 mm 钢销从一端穿过两颗轴承。", [
    move("pivotPin", [-32, benchY, 0], bench),
  ], { isolate: hookParts });
  shot(3, "pivotWashers", "benchHook", "在轴承外侧套两片垫片", "0.70 mm 垫片在轴承和 U 形轴座之间。", [
    move("pivotWasherL", left, bench), move("pivotWasherR", right, bench),
  ], { isolate: hookParts });
  shot(3, "hookEntry", "frontLow", "把跷跷板总成送进两个 U 形轴座", "两端同时推入。长托臂伸向 WiFi 槽底。", [move(hookParts, bench)]);

  shot(4, "adapter", "benchCarriage", "将竖弯转接头推入蓝滑块", "磁吸面朝小窗口，线端朝下。", [
    place("carriage", bench), move("adapter", [0, benchY - 25, 0], bench),
  ], { isolate: carriageParts });
  shot(4, "camPin", "benchCarriage", "穿蓝滑块滚轮轴", "这根也是 Ø3 × 25 mm 长销。", [move("camPin", [31, benchY, 0], bench)], { isolate: carriageParts });
  shot(4, "camWashers", "benchCarriage", "左右各装一片 0.45 mm 薄垫片", "薄垫片贴住蓝滑块。", [
    move("camWasherL", left, bench), move("camWasherR", right, bench),
  ], { isolate: carriageParts });
  shot(4, "camBearings", "benchCarriage", "最后套上两颗斜槽滚轮", "轴承在 0.45 mm 垫片外面。", [
    move("camBearingL", left, bench), move("camBearingR", right, bench),
  ], { isolate: carriageParts });

  shot(5, "lockStack", "benchBar", "把锁止滚轮和垫片排进 04c 耳叉", "默认三颗轴承，中间一排，两端各一片 1.40 mm 垫片。", [
    move([...pair("lockWasher"), ...numbered("lockBearing", 3)], [0, benchY, -17], bench),
  ], { isolate: handleParts });
  shot(5, "lockPin", "benchBar", "穿入锁止滚轮轴", "从耳叉一侧穿过整排轴承及垫片。", [
    move("lockPin", [32, benchY, 0], bench),
  ], { isolate: handleParts });
  shot(5, "plateL", "benchPress", "合上 04a 左斜槽板", "左板同时接住蓝滑块的滚轮和底部锁止轴。", [
    move("plateL", [-22, benchY, 0], bench),
  ], { isolate: [...carriageParts, ...handleParts] });
  shot(5, "plateR", "benchPress", "合上 04b 右斜槽板", "右板对准另一侧滚轮和锁止轴。沉头孔朝外。", [
    move("plateR", [22, benchY, 0], bench),
  ], { isolate: [...carriageParts, ...handleParts] });
  shot(5, "barScrews", "benchPress", "拧紧横梁左右两颗螺丝", "把两块斜槽板固定在 04c 两端。", [
    move("barScrewL", left, bench), move("barScrewR", right, bench),
  ], { isolate: [...carriageParts, ...handleParts] });

  shot(6, "pressEntry", "front", "把压柄架和蓝滑块整组推入前舱", "同时把转接线往壳体右侧出线窗理顺。", [
    move([...carriageParts, ...handleParts], bench),
  ]);
  shot(6, "rods", "frontUpper", "穿入两根平行导杆", "两根导杆穿过蓝滑块上方的长导套，进壳体后方盲孔。", [move("rods", [0, -32, 0])]);
  shot(6, "mainSpring", "frontUpper", "把主复位弹簧送入中央弹簧窝", "弹簧外端稍后由前板短柱套住。", [move("mainSpring", [0, -23, 0])]);

  shot(7, "front", "front", "对齐压柄、双导杆和底部止退指", "前板沿前后方向平推，止退指进入 U 形轴座前方。", [move("front", [0, -29, 0])]);
  shot(7, "frontScrews", "front", "拧上前板四颗螺丝", "前板贴实后再交叉拧紧。", [move(numbered("frontScrew", 4), [0, -19, 0])]);
  shot(8, "sleeve", "front", "推上 TPU 软套", "从外侧套上压柄芯，直到卡位扣稳。", [move("sleeve", [0, -23, 0])]);
  shot(8, "retract", "test", "空槽试动 · 压下压柄，磁吸头先退开", "先看蓝滑块沿导杆水平退。", [], { mechanism: { retracted: 1 } });
  shot(8, "lift", "test", "继续压到底，跷跷板抬起托面", "观察托面抬起；松手后保持提起，准备放入设备。", [], { mechanism: { lifted: 1 } });

  const data = window.MAG_LATCH_INSTALL;
  const deviceLift = data?.deviceLift ?? 11.55;
  shot(9, "devicePlace", "device", "把 WiFi 垂直放到抬起的托面", "台架保持断电，确认设备端子头不会顶到滑块。", [move("device", [0, 0, 98], [0, 0, deviceLift])]);
  shot(9, "deviceRelease", "test", "轻压设备，解除跷跷板锁止", "本段动画只让托面和设备落下，紫色压柄保持原位。实物能否在此处解锁仍待验证。", [
    move("device", [0, 0, deviceLift]),
  ], { mechanism: { lifted: 0 } });
  shot(9, "deviceMated", "test", "磁吸头沿导杆复位，压柄弹起", "本段单独播放压柄上升和吸头前移。设计中由主簧推滑块，经斜槽带起压柄。", [], { mechanism: { retracted: 0 } });

  function compile(clips) {
    const positions = {};
    let mechanism = { retracted: 0, lifted: 0 };
    return clips.map(clip => {
      const start = { ...positions };
      const used = new Set();
      for (const { names, from, to } of clip.moves) {
        for (const name of names) {
          start[name] = from;
          positions[name] = to;
          used.add(name);
        }
      }
      const end = { ...positions };
      const mechanismEnd = { ...mechanism, ...clip.mechanism };
      const result = { ...clip, start, end, used, mechanismStart: mechanism, mechanismEnd };
      mechanism = mechanismEnd;
      return result;
    });
  }
  const clips = compile(sequence);
  const chapterStarts = chapters.map((_, chapter) => clips.findIndex(clip => clip.chapter === chapter));
  let position = 0;
  let current = -1;
  let lastTime = 0;
  let playing = false;
  let stopAt = 0;
  let stage;

  const partsCatalog = window.magLatchActionParts;
  const showPartList = window.createAssemblyPartsPanel({
    partsList: get("parts-list"), partCaption: get("part-caption"), getStage: () => stage,
  });

  chapters.forEach((section, chapter) => {
    const label = chapter === 0 ? "准备" : `第 ${chapter} 步`;
    selector.add(new Option(`${label} · ${section.dataset.title}`, chapter));
  });
  scrub.max = clips.length;
  scrub.value = 0;

  function seek(target, showCompleted = false) {
    position = Math.min(clips.length, Math.max(0, target));
    const onBoundary = position > 0 && Number.isInteger(position);
    const index = Math.min(clips.length - 1, Math.floor(position) - Number(showCompleted && onBoundary));
    const clip = clips[index];
    const changed = current !== index;
    const cameraChanged = changed && clips[current]?.camera !== clip.camera;
    if (changed) {
      current = index;
      selector.value = clip.chapter;
      get("prev").disabled = clip.chapter === 0;
      get("next").disabled = clip.chapter === chapters.length - 1;
      get("action-prev").disabled = index === 0;
      get("action-next").disabled = index === clips.length - 1;
      chapters.forEach((section, chapter) => { section.hidden = chapter !== clip.chapter; });
      get("model-title").textContent = clip.chapter ? `第 ${clip.chapter} 步` : "准备";
      get("action-title").textContent = clip.title;
      get("action-description").textContent = clip.description;
      get("action-index").textContent = `${index + 1} / ${clips.length}`;
      scrub.setAttribute("aria-valuetext", clip.title);
      showPartList(partsCatalog[clip.kit]);
    }
    scrub.value = position;
    stage?.show(clip, Math.min(1, position - index));
    if (cameraChanged) stage?.frame(clip.camera);
  }

  function setPlaying(active) {
    playing = active;
    lastTime = 0;
    const finished = position >= clips.length;
    const label = current === 0 ? "开始装配"
      : continuous.checked ? "连续播放"
      : position >= current + 1 ? "播放下一动作" : "播放本动作";
    play.textContent = active ? "暂停" : finished ? "从头重播" : label;
  }

  function jump(target) {
    seek(target);
    setPlaying(false);
  }

  selector.addEventListener("change", () => jump(chapterStarts[Number(selector.value)]));
  get("prev").addEventListener("click", () => jump(chapterStarts[clips[current].chapter - 1]));
  get("next").addEventListener("click", () => jump(chapterStarts[clips[current].chapter + 1]));
  get("action-prev").addEventListener("click", () => jump(current - 1));
  get("action-next").addEventListener("click", () => jump(current + 1));
  scrub.addEventListener("input", () => jump(Number(scrub.value)));
  continuous.addEventListener("change", () => setPlaying(false));
  play.addEventListener("click", () => {
    if (playing) return setPlaying(false);
    if (current === 0 || position >= clips.length) seek(1);
    else if (position >= current + 1) seek(position);
    stopAt = continuous.checked ? clips.length : current + 1;
    setPlaying(true);
  });
  get("reset").addEventListener("click", () => stage?.frame(clips[current].camera));

  function onFrame(time) {
    if (!playing) return;
    const delta = lastTime ? Math.min(time - lastTime, 60) : 0;
    lastTime = time;
    const target = Math.min(stopAt, position + delta / 1570);
    seek(target, target === stopAt);
    if (target === stopAt) setPlaying(false);
  }

  const viewpoints = {
    overview: [[0, 18, 51], [129, -162, 104]],
    inserts: [[-1, -19, 52], [78, -151, 61]],
    bottom: [[-13, 13, 4], [71, -90, -62]],
    stop: [[0, -13, 12], [63, -94, 65]],
    benchBar: [[0, benchY - 16, 37], [42, -70, 35]],
    benchSide: [[-16, 30, 10], [-70, -109, 30]],
    side: [[-13, 17, 4], [99, -185, -100]],
    benchHook: [[0, benchY + 2, 17], [50, -77, 49]],
    frontLow: [[0, -15, 25], [74, -105, 51]],
    benchCarriage: [[0, benchY - 10, 65], [49, -65, 35]],
    benchPress: [[0, benchY - 16, 56], [48, -86, 49]],
    front: [[0, -25, 48], [108, -145, 74]],
    frontUpper: [[0, -20, 69], [73, -108, 57]],
    test: [[0, 9, 54], [131, -158, 96]],
    device: [[0, 14, 82], [140, -195, 112]],
  };

  try {
    const available = new Set([...(data?.parts ?? []).map(part => part[0]),
      ...(data?.springs ?? []).map(part => part[5]), ...(data?.references ?? []).map(part => part[0])]);
    const expected = new Set([
      ...sequence.flatMap(shot => shot.moves.flatMap(move => move.names)),
      ...Object.values(partsCatalog).flatMap(rows => rows.flatMap(row => [...row.keys, ...(row.context ?? [])])),
    ]);
    for (const { kit } of sequence) {
      if (!partsCatalog[kit]?.length) throw new Error(`Missing parts list: ${kit}`);
    }
    for (const key of expected) {
      if (!available.has(key)) throw new Error(`Missing part: ${key}`);
    }
    stage = window.makeMagLatchStage({ data, canvas: get("canvas"), viewpoints, onFrame,
      groups: { carriage: carriageParts, handle: [...handleParts, "sleeve"], bench: benchParts, benchY } });
  } catch (error) {
    console.error(error);
    get("error").hidden = false;
    get("error").textContent = "三维视图未能启动，仍可切换步骤阅读说明。";
    get("reset").disabled = true;
  }
  seek(0);
  setPlaying(false);

})();
