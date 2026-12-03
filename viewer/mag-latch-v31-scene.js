window.makeMagLatchStage = function makeStage({ data, canvas, viewpoints, groups, onFrame }) {
  if (!data) throw new Error("Missing assembly meshes");
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.outputEncoding = THREE.sRGBEncoding;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color("#eaf0eb");
  const camera = new THREE.PerspectiveCamera(35, 1, 0.5, 900);
  camera.up.set(0, 0, 1);
  const orbit = new THREE.OrbitControls(camera, canvas);
  orbit.enableDamping = true;
  orbit.minDistance = 22;
  orbit.maxDistance = 450;

  scene.add(new THREE.HemisphereLight(0xffffff, 0xb6c0c4, 0.9));
  const light = new THREE.DirectionalLight(0xfdf4dd, 0.74);
  light.position.set(70, -120, 130);
  scene.add(light);
  const fill = new THREE.DirectionalLight(0xd4edff, 0.40);
  fill.position.set(-110, -80, 90);
  scene.add(fill);

  const parts = new Map();
  function add(geometry, key, label, color, shell = false) {
    const material = new THREE.MeshStandardMaterial({ color, roughness: 0.53 });
    const mesh = new THREE.Mesh(geometry, material);
    parts.set(key, { mesh, shell });
    mesh.userData.label = label;
    scene.add(mesh);
  }

  const decode = text => Uint8Array.from(atob(text), char => char.charCodeAt(0)).buffer;
  for (const [key, label, color, shell, points, indices] of [...data.parts, ...(data.references ?? [])]) {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(decode(points)), 3));
    geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(decode(indices)), 1));
    geometry.computeVertexNormals();
    add(geometry, key, label, color, shell);
  }

  class Helix extends THREE.Curve {
    constructor(origin, axis, span, radius) {
      super();
      this.origin = origin;
      this.axis = axis;
      this.span = span;
      this.radius = radius;
    }
    getPoint(t, target = new THREE.Vector3()) {
      const [x, y, z] = this.origin;
      const angle = t * Math.PI * 16;
      const cosine = this.radius * Math.cos(angle);
      const sine = this.radius * Math.sin(angle);
      if (this.axis === "x") return target.set(x + this.span * t, y + cosine, z + sine);
      if (this.axis === "z") return target.set(x + cosine, y + sine, z + this.span * t);
      return target.set(x + cosine, y + this.span * t, z + sine);
    }
  }
  for (const [origin, axis, span, radius, wire, key, label] of data.springs) {
    const shape = new THREE.TubeGeometry(new Helix(origin, axis, span, radius), 110, wire, 6, false);
    add(shape, key, label, "#6e858d");
  }



  function frame(view) {
    const [target, direction] = viewpoints[view];
    const narrow = canvas.clientWidth / Math.max(1, canvas.clientHeight) < 0.95;
    orbit.target.set(...target);
    camera.position.set(...direction).multiplyScalar(narrow ? 1.28 : 1).add(orbit.target);
    orbit.update();
  }

  const rotateAxis = new THREE.Vector3(1, 0, 0);
  const pivot = new THREE.Vector3(...data.pivot);
  const pivotCorrection = new THREE.Vector3();
  const extraPivot = new THREE.Vector3();
  const correction = new THREE.Vector3();
  const zAxis = new THREE.Vector3(0, 0, 1);
  const mix = THREE.MathUtils.lerp;
  const carriageSet = new Set(groups.carriage);
  const handleSet = new Set(groups.handle);
  const hookRotates = new Set(["hook", "hookMagnet", "tipPin"]);
  const springGeometry = new Map(data.springs.map(([origin, , span, , , key]) => [key, { origin, span }]));
  const deviceClampTravel = 4.78;
  const benchSet = new Set(groups.bench ?? []);
  const benchY = groups.benchY;
  const magnets = { stopMagnet: "#e99a24", hookMagnet: "#e54a59" };
  const previewScene = new THREE.Scene();
  previewScene.background = scene.background;
  previewScene.add(...scene.children.filter(object => object.isLight).map(light => light.clone()));
  const previewModel = new THREE.Group();
  const previewContext = new THREE.Group();
  previewScene.add(previewModel, previewContext);
  const previewCamera = new THREE.PerspectiveCamera(35, 1, 0.04, 900);
  previewCamera.up.copy(camera.up);
  const inspectionTint = new THREE.Color("#a35a04");
  let inspection = new Set();
  let lastPose;
  let previewing = false;

  function framePreview() {
    if (!previewModel.children.length) return;
    const selectedBounds = new THREE.Box3().setFromObject(previewModel);
    const selected = selectedBounds.getBoundingSphere(new THREE.Sphere());
    if (previewContext.children.length) {
      const context = new THREE.Box3().setFromObject(previewContext);
      if (context.getBoundingSphere(new THREE.Sphere()).radius <= selected.radius * 1.55) {
        selectedBounds.union(context);
      }
    }
    const bounds = selectedBounds.getBoundingSphere(new THREE.Sphere());
    const field = Math.atan(Math.tan(THREE.MathUtils.degToRad(previewCamera.fov / 2)) *
      Math.min(1, previewCamera.aspect));
    const distance = Math.max(2, bounds.radius / Math.sin(field) * 1.12);
    previewCamera.position.set(1, -1, 0.73).setLength(distance).add(bounds.center);
    previewCamera.lookAt(bounds.center);
  }

  function inspect(keys, context) {
    inspection = new Set(keys.filter(key => parts.has(key)));
    for (const group of [previewModel, previewContext]) {
      for (const mesh of [...group.children]) {
        mesh.material.dispose();
        group.remove(mesh);
      }
    }
    for (const key of inspection) {
      const original = parts.get(key).mesh;
      const material = original.material.clone();
      material.transparent = false;
      material.depthWrite = true;
      material.opacity = 1;
      material.emissive.set(0x512c05);
      material.emissiveIntensity = 0.25;
      previewModel.add(new THREE.Mesh(original.geometry, material));
    }
    for (const key of context) {
      const original = parts.get(key)?.mesh;
      if (!original) continue;
      const material = original.material.clone();
      material.transparent = true;
      material.depthWrite = false;
      material.opacity = 0.24;
      material.emissive.set(0x000000);
      const mesh = new THREE.Mesh(original.geometry, material);
      mesh.renderOrder = 2;
      previewContext.add(mesh);
    }
    framePreview();
    if (lastPose) show(...lastPose);
  }

  function show(clip, fraction) {
    lastPose = [clip, fraction];
    const ease = fraction * fraction * (3 - 2 * fraction);
    const active = clip.used;
    const testing = clip.camera === "test" || clip.camera === "device";
    const transparent = clip.transparent ?? (!clip.isolate && clip.chapter > 0 && (clip.chapter < 8 || testing));
    const [slide, handle, swing] = clip.pose ?? [
      data.release * mix(clip.mechanismStart.retracted, clip.mechanismEnd.retracted, ease),
      data.handleDrop * mix(clip.mechanismStart.retracted, clip.mechanismEnd.retracted, ease),
      data.swing * mix(clip.mechanismStart.lifted, clip.mechanismEnd.lifted, ease),
    ];
    const rotation = THREE.MathUtils.degToRad(swing);
    pivotCorrection.copy(pivot).applyAxisAngle(rotateAxis, rotation).negate().add(pivot);
    for (const [key, { mesh, shell }] of parts) {
      const start = clip.start[key];
      const end = clip.end[key];
      mesh.visible = !!start && (clip.isolate ? clip.isolate.includes(key)
        : !benchSet.has(key) || start[1] !== benchY || active.has(key));
      if (!mesh.visible) continue;
      mesh.position.set(mix(start[0], end[0], ease), mix(start[1], end[1], ease), mix(start[2], end[2], ease));
      mesh.rotation.set(0, 0, 0);
      mesh.scale.set(1, 1, 1);
      if (carriageSet.has(key)) mesh.position.y -= slide;
      if (handleSet.has(key)) mesh.position.z -= handle;
      if (hookRotates.has(key)) {
        mesh.rotation.x = rotation;
        mesh.position.add(pivotCorrection);
      }
      if (key.startsWith("returnSpring")) {
        const { origin, span } = springGeometry.get(key);
        mesh.scale.z = 1 - handle / span;
        mesh.position.z += origin[2] * (1 - mesh.scale.z);
      }
      if (key === "mainSpring") {
        const { origin, span } = springGeometry.get(key);
        mesh.scale.y = 1 - slide / span;
        mesh.position.y += origin[1] * (1 - mesh.scale.y);
      }
      if ((key === "sideSlider" || key.startsWith("sideSpring")) && clip.start.device) {
        const deviceZ = mix(clip.start.device[2], clip.end.device[2], ease);
        const displacement = deviceClampTravel * THREE.MathUtils.clamp((69 - deviceZ) / 20, 0, 1);
        if (key === "sideSlider") {
          mesh.position.x -= displacement;
        } else {
          const { origin, span } = springGeometry.get(key);
          mesh.scale.x = 1 - displacement / span;
          mesh.position.x += origin[0] * (1 - mesh.scale.x);
        }
      }
      const extra = clip.transforms?.[key];
      if (extra?.turnZ) {
        const [angle, point] = extra.turnZ;
        mesh.rotation.z = angle;
        extraPivot.set(...point);
        correction.copy(extraPivot).applyAxisAngle(zAxis, angle).negate().add(extraPivot);
        mesh.position.add(correction);
      }
      if (extra?.scaleAboutY) {
        const [scale, origin] = extra.scaleAboutY;
        mesh.scale.y = scale;
        mesh.position.y += origin * (1 - scale);
      }
      const material = mesh.material;
      if (clip.colorMagnets && magnets[key]) material.color.set(magnets[key]);
      const ghost = (transparent && shell) || clip.ghostParts?.has(key) === true;
      if (material.transparent !== ghost) {
        material.transparent = ghost;
        material.depthWrite = !ghost;
        material.needsUpdate = true;
      }
      material.opacity = ghost ? (clip.ghostParts?.has(key) || active.has(key) ? 0.52 : 0.23) : 1;
      material.emissive.set(active.has(key) && !shell ? 0x403321 : 0x000000);
      material.emissiveIntensity = 0.19;
      mesh.renderOrder = ghost ? 2 : 0;
    }
    previewing = [...inspection].some(key => !parts.get(key).mesh.visible);
    if (inspection.size && !previewing) {
      for (const [key, { mesh }] of parts) {
        if (!mesh.visible) continue;
        const selected = inspection.has(key);
        const material = mesh.material;
        if (material.transparent === selected) {
          material.transparent = !selected;
          material.needsUpdate = true;
        }
        material.depthWrite = selected;
        material.opacity = selected ? 1 : 0.14;
        mesh.renderOrder = selected ? 0 : 2;
        if (selected) {
          material.emissive.copy(inspectionTint);
          material.emissiveIntensity = 0.58;
        }
      }
    }
  }

  const pointer = new THREE.Vector2();
  const ray = new THREE.Raycaster();
  canvas.addEventListener("pointermove", event => {
    if (event.buttons) return;
    const bounds = canvas.getBoundingClientRect();
    pointer.set(2 * (event.clientX - bounds.left) / bounds.width - 1,
      1 - 2 * (event.clientY - bounds.top) / bounds.height);
    if (previewing) {
      canvas.title = "零件预览";
      return;
    }
    ray.setFromCamera(pointer, camera);
    const targets = [...parts.values()].map(({ mesh }) => mesh).filter(mesh => mesh.visible && !mesh.material.transparent);
    canvas.title = ray.intersectObjects(targets)[0]?.object.userData.label ?? "拖动旋转";
  });

  let width = 0;
  let height = 0;
  function render(time) {
    onFrame(time);
    if (width !== canvas.clientWidth || height !== canvas.clientHeight) {
      width = canvas.clientWidth;
      height = canvas.clientHeight;
      camera.aspect = width / Math.max(1, height);
      camera.updateProjectionMatrix();
      previewCamera.aspect = camera.aspect;
      previewCamera.updateProjectionMatrix();
      framePreview();
      renderer.setSize(width, height, false);
    }
    orbit.update();
    if (previewing) renderer.render(previewScene, previewCamera);
    else renderer.render(scene, camera);
    requestAnimationFrame(render);
  }
  requestAnimationFrame(render);
  return { show, frame, inspect };
};
