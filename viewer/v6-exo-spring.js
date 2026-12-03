/* 25 mm hidden dual-spring adaptive exoskeleton viewer. */
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const T = window.THREE;
  let renderer;
  try {
    renderer = new T.WebGLRenderer({canvas: $('scene'), antialias: true, alpha: true});
  } catch (e) {
    $('fail').hidden = false;
    return;
  }
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.outputEncoding = T.sRGBEncoding;
  renderer.localClippingEnabled = true;

  const scene = new T.Scene();
  const camera = new T.PerspectiveCamera(34, 1, .5, 1600);
  const orbit = new T.OrbitControls(camera, renderer.domElement);
  orbit.minDistance = 20;
  orbit.maxDistance = 900;

  scene.add(new T.HemisphereLight(0xfffcf2, 0xa3b5ac, .9));
  const key = new T.DirectionalLight(0xfff6e5, .85);
  key.position.set(110, 150, 80);
  scene.add(key);
  const fill = new T.DirectionalLight(0xe5f3ff, .5);
  fill.position.set(-110, 70, -90);
  scene.add(fill);

  function mat(color, metalness = 0, roughness = .58) {
    return new T.MeshStandardMaterial({
      color: new T.Color(color).convertSRGBToLinear(),
      metalness, roughness, side: T.DoubleSide
    });
  }
  const mShell = mat(0xc8ccc9), mHolder = mat(0x788f85);
  const mFrame = mat(0x3f4951), mCover = mat(0x4b565f), mPad = mat(0x687680, .05, .48);
  const mDev = mat(0x344c67), mDark = mat(0x23363b), mSteel = mat(0xc6d0ce, .65, .28);
  const mSpring = mat(0xe3b857, .7, .25), mCopper = mat(0xbb764c);

  const dock = new T.Group(), carrier = new T.Group();
  scene.add(dock, carrier);

  function cadMesh(parent, data, material) {
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(data.vertices.flat(), 3));
    g.setIndex(data.indices);
    g.computeVertexNormals();
    const m = new T.Mesh(g, material);
    parent.add(m);
    return m;
  }
  function box(parent, m, x, y, z, w, h, d) {
    const o = new T.Mesh(new T.BoxGeometry(w, h, d), m);
    o.position.set(x, y, z);
    parent.add(o);
    return o;
  }
  function cyl(parent, m, x, y, z, r, h) {
    const o = new T.Mesh(new T.CylinderGeometry(r, r, h, 28), m);
    o.position.set(x, y, z);
    parent.add(o);
    return o;
  }
  function outline(w, h, r) {
    const s = new T.Shape(), x = -w / 2, y = -h / 2;
    s.moveTo(x + r, y); s.lineTo(-x - r, y); s.quadraticCurveTo(-x, y, -x, y + r);
    s.lineTo(-x, -y - r); s.quadraticCurveTo(-x, -y, -x - r, -y);
    s.lineTo(x + r, -y); s.quadraticCurveTo(x, -y, x, -y - r);
    s.lineTo(x, y + r); s.quadraticCurveTo(x, y, x + r, y);
    return s;
  }
  function across(parent, m, shape, x, y, z, thickness) {
    const g = new T.ExtrudeGeometry(shape, {depth: thickness, bevelEnabled: false, curveSegments: 12});
    const part = new T.Mesh(g, m);
    part.position.set(x - thickness / 2, y, z);
    part.rotation.y = Math.PI / 2;
    parent.add(part);
    return part;
  }

  // Dock + plug holder + Type-C male plug
  cadMesh(dock, window.V6_SPRING.body, mShell);
  cadMesh(dock, window.V6_SPRING.holder, mHolder);
  box(dock, mSteel, 0, 27, 0, 2.5, 6, 8.3);

  // Exoskeleton sub-groups for exploded inspection
  const frameGrp = new T.Group(), coverGrp = new T.Group(), padGrp = new T.Group(), springGrp = new T.Group();
  carrier.add(frameGrp, coverGrp, padGrp, springGrp);

  cadMesh(frameGrp, window.V6_SPRING.frame, mFrame);
  cadMesh(coverGrp, window.V6_SPRING.cover, mCover);
  cadMesh(padGrp, window.V6_SPRING.pad, mPad);

  // 2x M3 flush countersunk screw heads on coverGrp
  for (const [sy, sz] of [[14.5, 4.4], [35.5, 4.4]]) {
    cyl(coverGrp, mSteel, -12.46, sz, 25 - sy, 2.9, .15).rotation.z = Math.PI / 2;
  }

  // Bottom Type-C receptacle & internal copper ribbon
  const devFace = 11.15, devBottom = 9.5;
  box(frameGrp, mDark, 0, 3.7, 0, 7.2, 6.4, 12.4);
  const plugX = devFace - 5.82, plugY = devBottom + 50.2;
  box(frameGrp, mDark, plugX, plugY, 29.45, 6.8, 10, 3);
  box(frameGrp, mCopper, plugX, (plugY + 7.95) / 2, 30.15, 3.3, plugY - 7.95, .36);
  box(frameGrp, mCopper, plugX, 7.95, 17.6, 3.3, .36, 24.8);

  // WiFi device (scales along X via local scale.z due to rotation.y = PI/2)
  const device = across(frameGrp, mDev, outline(58.34, 100.12, 10), 0, devBottom + 50.06, -2, 1);

  // Helical coil spring builder (unit length along +X from 0 to 1, radius 2.75 mm -> OD 6.0 mm with wire 0.5 mm)
  function makeHelixMesh() {
    const pts = [], turns = 4.5, segs = 90, r = 2.75;
    for (let i = 0; i <= segs; i++) {
      const u = i / segs, ang = u * turns * Math.PI * 2;
      pts.push(new T.Vector3(u, Math.cos(ang) * r, Math.sin(ang) * r));
    }
    const curve = new T.CatmullRomCurve3(pts);
    return new T.Mesh(new T.TubeGeometry(curve, 96, .28, 8, false), mSpring);
  }
  const springs = [20, 96].map(z => {
    const sp = makeHelixMesh();
    sp.position.set(-11.30, z, 0);
    springGrp.add(sp);
    return sp;
  });

  const grid = new T.GridHelper(320, 32, 0xabb9b1, 0xcdd7cf);
  grid.position.y = -12.6;
  grid.material.transparent = true;
  grid.material.opacity = .45;
  scene.add(grid);

  // Section clipping plane cuts along Z=0 (CAD Y=25 centerline, straight through both springs!)
  const clipZ = new T.Plane(new T.Vector3(0, 0, -1), 0.1);
  const clipX = new T.Plane(new T.Vector3(-1, 0, 0), 0.05);

  const views = {
    explode:  {target: [-10, 58, 0], eye: [-170, 55, 130], scale: 235},
    section:  {target: [-4, 58, 0],  eye: [-55, 25, 195],  scale: 165},
    exterior: {target: [0, 58, 0],   eye: [-185, 55, 110], scale: 240},
    overall:  {target: [0, 76, 0],   eye: [200, 125, 150], scale: 280},
    contact:  {target: [0, 30, 0],   eye: [65, -8, 35],    scale: 60},
  };

  let currentView = 'explode';
  let t = 1, direction = 0, last = 0;
  const floor = 24;

  function applySection() {
    const on = $('cut').checked;
    const dockClip = currentView === 'contact' ? [clipX] : [];
    for (const m of [mShell, mHolder]) { m.clippingPlanes = dockClip; m.needsUpdate = true; }
    const exoClip = on ? [clipZ] : [];
    for (const m of [mFrame, mCover, mPad, mDev]) { m.clippingPlanes = exoClip; m.needsUpdate = true; }
  }

  function setView(name) {
    currentView = name;
    const showDock = name === 'overall' || name === 'contact';
    dock.visible = showDock;
    grid.visible = showDock;
    if (name === 'explode') { $('explode').value = 65; $('cut').checked = false; }
    if (name === 'section') { $('explode').value = 0; $('cut').checked = true; }
    if (name === 'exterior') { $('explode').value = 0; $('cut').checked = false; }
    if (name === 'overall' || name === 'contact') { $('explode').value = 0; $('cut').checked = false; }
    if (name === 'contact') t = .82;
    if (name === 'overall') t = 1;
    applySection();
    const v = views[name], target = new T.Vector3(...v.target);
    if (!showDock) target.y = 58;
    const dir = new T.Vector3(...v.eye).normalize();
    const aspect = renderer.domElement.clientWidth / Math.max(1, renderer.domElement.clientHeight);
    orbit.target.copy(target);
    camera.position.copy(target).addScaledVector(dir, v.scale * Math.max(1, .85 / aspect));
    orbit.update();
    for (const b of document.querySelectorAll('[data-view]')) b.setAttribute('aria-pressed', b.dataset.view === name);
    update();
  }

  function update() {
    const thick = Number($('model').value);
    const delta = 18.28 - thick; // 0 for Pro, 2.08 for WiFi 3, 4.28 for Thin
    const ex = Number($('explode').value) / 100;

    // Device sits flush against +X datum (11.15)
    device.scale.z = thick;
    device.position.x = devFace - thick;

    // Pre-assembled captive module: when pulled away from frame, cover + springs + pad stay together
    // as ONE piece while the springs relax smoothly to the captive stop (7.55 mm)!
    const springLen = 3.27 + delta;
    const relaxedDelta = ex > 0.05 ? Math.max(delta, 4.28 * Math.min(1, ex * 3)) : delta;
    const activeSpringLen = 3.27 + relaxedDelta;
    coverGrp.position.x = -ex * 38;
    padGrp.position.x = -ex * 38 + relaxedDelta;
    for (const sp of springs) {
      sp.position.x = -11.30 - ex * 38;
      sp.scale.x = activeSpringLen - 0.35;
    }

    const showDock = currentView === 'overall' || currentView === 'contact';
    const h = showDock ? (1 - t) * 90 : 0;
    carrier.position.set(0, showDock ? floor + h : 0, 0);

    $('springLen').textContent = springLen.toFixed(2) + ' mm';
    $('padShift').textContent = '+' + delta.toFixed(2) + ' mm';
    $('explodeOut').textContent = Math.round(ex * 100) + '%';
    $('travel').value = Math.round(t * 1000);
    $('progress').textContent = Math.round(t * 100) + '%';

    const labels = {
      explode: ['隐藏双弹簧爆炸图', '橙色浮动压板 + 2 根半剪 Ø6 压簧完全藏在背盖中梁内，拖动“背盖展开”或切换机型观察。'],
      section: ['沿中线剖视双弹簧', '切换左侧“框内机型”，观察两根 Ø6 金属弹簧在 3.27～7.55 mm 间自动压缩顶紧机身。'],
      exterior: ['25 mm 外骨骼外观', '中梁全封闭隐藏弹簧，顶部 0 螺丝，底部 2 颗齐平 M3 沉头螺丝，侧面 45° 电源键倒角。'],
      overall: ['单槽拔插示意', '外槽仍为 32×76.8 mm，兼容 33 mm 节距六槽整机。'],
      contact: ['Type-C 公母口插合', '底部母座由背盖压块 + 2.23 mm 实心顶盖六向锁死。'],
    };
    const [ph, dt] = labels[currentView];
    $('phase').textContent = ph;
    $('detail').textContent = dt;
  }

  function resize() {
    const el = $('stage');
    renderer.setSize(el.clientWidth, el.clientHeight, false);
    camera.aspect = el.clientWidth / el.clientHeight;
    camera.updateProjectionMatrix();
  }

  $('model').onchange = update;
  $('explode').oninput = update;
  $('cut').onchange = () => { applySection(); update(); };
  $('insert').onclick = () => { if (t >= 1) t = 0; direction = 1; last = performance.now(); };
  $('remove').onclick = () => { if (t <= 0) t = 1; direction = -1; last = performance.now(); };
  $('pause').onclick = () => { direction = 0; };
  $('travel').oninput = () => { direction = 0; t = +$('travel').value / 1000; update(); };
  for (const b of document.querySelectorAll('[data-view]')) b.onclick = () => { direction = 0; setView(b.dataset.view); };

  resize();
  setView('explode');
  new ResizeObserver(resize).observe($('stage'));
  function draw(now) {
    if (direction) {
      t = Math.max(0, Math.min(1, t + direction * Math.min((now - last) / 1000, .1) / 4));
      if (t === 0 || t === 1) direction = 0;
      update();
    }
    last = now;
    orbit.update();
    renderer.render(scene, camera);
    requestAnimationFrame(draw);
  }
  requestAnimationFrame(draw);
})();
