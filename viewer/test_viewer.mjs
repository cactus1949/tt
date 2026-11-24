import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import {fileURLToPath} from 'node:url';
import test from 'node:test';

// Executes the actual page, local Three r147 and actual exported buffers.
// Only DOM/canvas/WebGL hosting and scheduling are doubled; this is NOT a
// browser, pixel, shadow-quality or physical/CAD validation test.
const dir = path.dirname(fileURLToPath(import.meta.url));
const html = fs.readFileSync(path.join(dir, 'index.html'), 'utf8');
const inline = [...html.matchAll(/<script\b[^>]*>([\s\S]*?)<\/script>/g)].map(m => m[1]).filter(s => s.trim()).join('\n');
new vm.Script(inline, {filename:'index.html:inline'});

function page({dataFile='data.js', rack, search='', failWebGL=false, reducedMotion=false}={}) {
  const elements = new Map(), viewButtons = [], modeButtons = [];
  let document;
  class Element {
    constructor(tag='div') {
      this.tagName = tag.toUpperCase(); this.children = []; this.style = {}; this.dataset = {};
      this.value = ''; this.checked = false; this.disabled = false; this.hidden = false;
      this.textContent = ''; this.clientWidth = 1000; this.clientHeight = 720; this.listeners = {};
      this.classList = {toggle(){}}; this.ownerDocument = document;
    }
    append(...nodes) { this.children.push(...nodes); }
    appendChild(node) { this.append(node); return node; }
    replaceChildren(...nodes) { this.children = nodes; }
    add(option) { this.append(option); }
    setAttribute(key,value) { this[key] = String(value); }
    getRootNode() { return document; }
    addEventListener(name,handler) { this.listeners[name] = handler; }
    removeEventListener(name) { delete this.listeners[name]; }
    getBoundingClientRect() { return {left:0,top:0,width:1000,height:720}; }
    getContext() { return {clearRect(){},fillText(){},measureText(){return {width:90};}}; }
  }
  document = {
    createElement:tag => new Element(tag), createElementNS:(_,tag) => new Element(tag),
    getElementById:id => { assert.ok(elements.has(id), `Page element ${id} exists`); return elements.get(id); },
    querySelectorAll:selector => selector === '[data-view]' ? viewButtons : selector === '[data-display]' ? modeButtons : [],
    addEventListener(){}, removeEventListener(){}, documentElement:new Element('html'), pointerLockElement:null
  };
  for (const [,tag,attrs] of html.matchAll(/<([a-z][a-z0-9]*)\b([^>]*)>/gi)) {
    const id = attrs.match(/\bid="([^"]+)"/), view = attrs.match(/\bdata-view="([^"]+)"/), mode = attrs.match(/\bdata-display="([^"]+)"/);
    if (!id && !view && !mode) continue;
    const el = new Element(tag);
    el.checked = /\bchecked\b/.test(attrs); el.hidden = /\bhidden\b/.test(attrs);
    el.value = attrs.match(/\bvalue="([^"]*)"/)?.[1] || '';
    if (id) elements.set(id[1],el);
    if (view) { el.dataset.view = view[1]; viewButtons.push(el); }
    if (mode) { el.dataset.display = mode[1]; modeButtons.push(el); }
  }
  for (const [,attrs,body] of html.matchAll(/<select\b([^>]*)>([\s\S]*?)<\/select>/g)) {
    const id = attrs.match(/\bid="([^"]+)"/)?.[1], select = elements.get(id);
    if (!select) continue;
    for (const [,optionAttrs,label] of body.matchAll(/<option\b([^>]*)>([^<]*)<\/option>/g)) {
      const option = new Element('option'); option.value = optionAttrs.match(/\bvalue="([^"]+)"/)?.[1] || label;
      option.textContent = label; select.add(option);
      if (select.children.length === 1 || /\bselected\b/.test(optionAttrs)) select.value = option.value;
    }
  }
  let now = 0, jobId = 0;
  const frames = new Map(), timers = new Map();
  const context = vm.createContext({document, console, URLSearchParams, location:{search},
    performance:{now:() => now}, atob:value => Buffer.from(value,'base64').toString('binary'),
    requestAnimationFrame:fn => { const id = ++jobId; frames.set(id,fn); return id; },
    cancelAnimationFrame:id => frames.delete(id),
    setTimeout:fn => { const id = ++jobId; timers.set(id,fn); return id; }, clearTimeout:id => timers.delete(id),
    ResizeObserver:class { observe(){} }, Option:class extends Element { constructor(text,value) {super('option');this.textContent=text;this.value=value;} }
  });
  context.window = context; context.devicePixelRatio = 1; context.addEventListener = () => {};
  context.matchMedia = () => ({matches:reducedMotion,addEventListener(){}});
  vm.runInContext(fs.readFileSync(path.join(dir,'vendor/three.min.js'),'utf8'),context);
  vm.runInContext(fs.readFileSync(path.join(dir,'vendor/OrbitControls.js'),'utf8'),context);
  context.THREE.WebGLRenderer = class {
    constructor() { if (failWebGL) throw new Error('No test GPU'); this.domElement = new Element('canvas'); this.shadowMap = {}; }
    setPixelRatio(){} setSize(){} render(){}
  };
  if (rack !== undefined) context.RACK = rack;
  else vm.runInContext(fs.readFileSync(path.join(dir,dataFile),'utf8'),context,{filename:dataFile});
  vm.runInContext(inline,context,{filename:'index.html:inline'});
  return {api:context.__rack, context, elements, frames, timers, tick:async () => {
    now += 1000; const batch = [...frames]; frames.clear(); batch.forEach(([,fn]) => fn(now));
    await Promise.resolve(); await Promise.resolve();
  }};
}

if (process.argv.includes('--baseline')) {
  test('TDD baseline: actual legacy page must start with two slots', () => {
    const p = page();
    assert.equal(p.api.getState().dataReady,true);
    assert.equal(p.api.getState().activeCount,2,'Legacy defaults to six slots, not the approved two-slot product');
    assert.equal(p.api.getState().activeWidth,154);
  });
} else {
  test('rejects actual v0.4 geometry without starting simulation', () => {
    const p = page({dataFile:'data-v04.js'});
    assert.equal(p.api.getState().dataReady,false,'v0.4 geometry must not be accepted by the v0.5 product viewer');
    assert.equal(p.elements.get('rackControls').disabled,true);
    assert.equal(p.elements.get('dataNotice').hidden,false);
    assert.match(p.elements.get('dataNotice').textContent,/v0\.5/);
    assert.equal(p.api.getState().animation.running,false);
    assert.equal(p.frames.size,0);
  });
  test('incomplete v0.5 metadata is disabled rather than guessed', () => {
    const p = page({rack:{meta:{version:'0.5'}}});
    assert.equal(p.api.getState().dataReady,false);
    assert.equal(p.elements.get('rackControls').disabled,true);
    assert.equal(p.frames.size,0);
  });
  test('inherited URL view names cannot stop initialization', () => {
    for (const view of ['constructor', 'toString', '__proto__']) {
      const p = page({search:`?view=${view}`});
      assert.equal(p.api.getState().dataReady,true);
      assert.equal(p.api.getState().view,'iso');
      assert.ok(p.frames.size > 0);
    }
  });
  const actual = page();
  // Skip only because the actual export is older, never because the new page failed to initialize.
  const ready = actual.context.RACK?.meta?.version === '0.5';
  test('current export is honestly gated until v0.5 arrives', () => {
    if (!ready) {
      assert.equal(actual.elements.get('rackControls').disabled,true);
      assert.equal(actual.elements.get('dataNotice').hidden,false);
      assert.equal(actual.api.getState().animation.running,false);
    } else {
      assert.equal(actual.api.getState().version,'0.5');
      assert.equal(actual.api.getState().dataReady,true,'A real v0.5 export must initialize rather than silently skip coverage');
    }
  });
  test('malformed real exports show a disabled notice instead of NaN geometry or an uncaught exception', {skip:!ready && 'Awaiting real v0.5 CAD export'}, () => {
    for (const [name, mutate] of [
      ['missing slot coordinate', rack => { rack.meta.slot_cx[0] = null; }],
      ['invalid head slot', rack => { rack.parts.find(p => p.kind === 'head').slot = 6; }],
      ['nonfinite placement', rack => { rack.parts[0].pos[0] = NaN; }],
      ['misaligned indices', rack => { rack.geoms.main_tray_2slot.idx = 'AA=='; }],
      ['out-of-range indices', rack => { const b = Buffer.alloc(12); b.writeUInt32LE(999999999); rack.geoms.main_tray_2slot.idx = b.toString('base64'); }]
    ]) {
      const rack = JSON.parse(JSON.stringify(actual.context.RACK)); mutate(rack);
      const p = page({rack});
      assert.equal(p.api.getState().dataReady,false,name);
      assert.equal(p.elements.get('rackControls').disabled,true,name);
      assert.equal(p.elements.get('dataNotice').hidden,false,name);
      assert.equal(p.frames.size,0,name);
    }
  });
  test('actual v0.5: default, selectors, bounded count, display and ground', {skip:!ready && 'Awaiting real v0.5 CAD export'}, () => {
    const p = page(), {api,elements} = p;
    assert.equal(api.getState().activeCount,2); assert.equal(api.getState().activeWidth,154);
    assert.equal(elements.get('count').value,'2'); assert.equal(elements.get('slot').children.length,2);
    assert.equal(api.getState().displayMode,'product');
    assert.equal(api.getState().labels.filter(l => l.visible).length,2);
    assert.equal(api.getState().ground.nominalZ,-54);
    assert.ok(api.getState().ground.worldY <= -54);
    assert.match(elements.get('dims').textContent,/名义/); assert.match(elements.get('dims').textContent,/含脚垫/);
    for (const [count,width,modules] of [[3,196,2],[4,238,3],[6,322,5],[2,154,1]]) {
      assert.equal(api.setCount(count),true); const s = api.getState();
      assert.equal(s.activeWidth,width); assert.equal(s.visibility.modules.filter(Boolean).length,modules);
      assert.equal(s.labels.filter(l => l.visible).length,count);
    }
    assert.equal(api.setCount(5),false); assert.equal(api.getState().activeCount,2);
    assert.equal(api.setDisplay('structure'),true); assert.equal(api.getState().displayMode,'structure');
    assert.equal(api.setDisplay('unknown'),false); assert.equal(api.getState().activeCount,2);
    api.setDisplay('product'); assert.equal(api.getState().displayMode,'product');
    assert.equal(api.renderer.outputEncoding,p.context.THREE.sRGBEncoding);
    assert.equal(api.renderer.toneMapping,p.context.THREE.ACESFilmicToneMapping);
    assert.equal(api.renderer.shadowMap.enabled,true);
    const realParts = []; api.scene.traverse(node => { if (node.userData.part) realParts.push(node); });
    assert.ok(realParts.length > 0);
    const base = realParts.find(node => node.userData.part.id === 'base_0');
    const cover = realParts.find(node => node.userData.part.id === 'cover_0');
    assert.equal(base.material.color.getHex(p.context.THREE.SRGBColorSpace),0x30383d);
    assert.equal(cover.material.color.getHex(p.context.THREE.SRGBColorSpace),0xd9dfe1);
    assert.equal(base.material.metalness,0); assert.equal(cover.material.metalness,0);
    const feet = realParts.filter(node => /foot/.test(`${node.userData.part.id} ${node.userData.part.geom}`));
    assert.ok(feet.length > 0,'Foot pads must come from real exported parts');
    assert.ok(feet.every(node => node.material.metalness === 0));
    api.scene.updateMatrixWorld(true);
    for (const node of realParts) {
      let visible = true; for (let parent=node; parent; parent=parent.parent) visible &&= parent.visible;
      if (visible) assert.ok(new p.context.THREE.Box3().setFromObject(node).min.y > api.getState().ground.worldY,'Floor stays below real visible parts');
    }
    const grid = api.scene.children.find(node => node instanceof p.context.THREE.GridHelper);
    assert.equal(grid.visible,false);
    p.context.document.querySelectorAll('[data-display]')[1].onclick();
    assert.equal(grid.visible,true); assert.equal(api.getState().activeCount,2);
  });
  test('shadow frustum includes the actual assembled rack rather than a stale tiny camera', {skip:!ready && 'Awaiting real v0.5 CAD export'}, () => {
    const p = page(); p.api.scene.updateMatrixWorld(true);
    const light = p.api.scene.children.find(node => node.isDirectionalLight && node.castShadow);
    light.shadow.updateMatrices(light);
    p.api.scene.traverse(node => {
      if (!node.userData.part || node.userData.part.module !== 0) return;
      const bounds = new p.context.THREE.Box3().setFromObject(node);
      for (const x of [bounds.min.x,bounds.max.x]) for (const y of [bounds.min.y,bounds.max.y]) for (const z of [bounds.min.z,bounds.max.z]) {
        const point = new p.context.THREE.Vector3(x,y,z).project(light.shadow.camera);
        assert.ok(Math.abs(point.x) < 1 && Math.abs(point.y) < 1 && Math.abs(point.z) < 1, node.name);
      }
    });
  });
  test('actual v0.5: URL, clipping, numbering follows base/module and never floor-picks', {skip:!ready && 'Awaiting real v0.5 CAD export'}, () => {
    const p = page({search:'?count=4&explode=0.5&section=2&nocover&nodev&noelec&ghost&arm=70&view=front&display=structure'});
    const s = p.api.getState();
    assert.equal(s.activeCount,4); assert.equal(s.explode,.5); assert.equal(s.section.slot,2);
    assert.equal(s.section.enabled,true); assert.equal(s.section.planes.length,3); assert.equal(s.view,'front');
    assert.equal(s.visibility.cover,false); assert.equal(s.visibility.device,false); assert.equal(s.visibility.electronics,false);
    assert.equal(s.visibility.ghost,true); assert.equal(s.displayMode,'structure');
    // Front-face labels must disappear with the front material removed by CAD Y=90.5 clipping.
    assert.equal(s.labels.filter(l => l.visible).length,0); assert.equal(s.labels[2].text,'03');
    assert.equal(s.labels[2].cadPosition[0],200); // 183 + 7 + module spread 10
    assert.equal(s.labels[2].cadPosition[2],-53.5); // -36 + 5 - 45*0.5
    const floor = p.api.scene.getObjectByName('ground-plane'); assert.ok(floor); assert.equal(floor.userData.part,undefined);
    p.api.reset(); const reset = p.api.getState();
    assert.equal(reset.section.enabled,false); assert.equal(reset.explode,0);
    assert.ok(reset.poses.every(v => v === 0)); assert.equal(reset.labels.filter(l => l.visible).length,4);
    p.api.scene.updateMatrixWorld(true); p.api.camera.updateMatrixWorld(true);
    const ray = new p.context.THREE.Raycaster(); ray.setFromCamera(new p.context.THREE.Vector2(.94,-.94),p.api.camera);
    assert.ok(ray.intersectObject(floor,false).length > 0,'Pointer is deliberately over the presentation floor');
    const canvas = p.api.renderer.domElement;
    canvas.listeners.pointerdown({button:0,clientX:970,clientY:698.4});
    canvas.listeners.pointerup({button:0,clientX:970,clientY:698.4});
    assert.equal(p.elements.get('infoName').textContent,'点击模型上任意零件');
  });
  test('actual v0.5: count switch cancels queued action and breathing work', {skip:!ready && 'Awaiting real v0.5 CAD export'}, async () => {
    const p = page();
    const job = p.elements.get('bWake').onclick(); assert.equal(p.api.getState().animation.running,true);
    await p.tick(); assert.ok(p.api.getState().animation.pending > 0);
    p.api.setCount(3); await job;
    let s = p.api.getState(); assert.equal(s.animation.running,false); assert.equal(s.animation.pending,0);
    assert.ok(s.poses.every(v => v === 0)); assert.ok(s.leds.every(l => l.color === null));
    const charge = p.elements.get('bCharge').onclick(); assert.equal(p.api.getState().leds[0].breathing,true);
    p.api.reset(); await charge;
    s = p.api.getState(); assert.ok(s.leds.every(l => !l.breathing)); assert.equal(p.timers.size,0);
  });
  test('reduced-motion demos reach their final states without continuous breathing work', {skip:!ready && 'Awaiting real v0.5 CAD export'}, async () => {
    const p = page({reducedMotion:true});
    assert.equal(p.api.getState().reducedMotion,true);
    assert.equal(p.api.controls.enableDamping,false);
    for (const id of ['bInsert','bCharge','bWake','bPressAll']) {
      const job = p.elements.get(id).onclick();
      for (let step=0; step<20 && p.api.getState().animation.running; step++) {
        const timers = [...p.timers.values()]; p.timers.clear(); timers.forEach(fn => fn());
        await p.tick();
      }
      assert.equal(p.api.getState().animation.running,false,id);
      await job;
      const state = p.api.getState();
      assert.equal(state.animation.pending,0,id);
      assert.ok(state.poses.every(v => v === 0),id);
      assert.ok(state.lifts.every(v => v === 0),id);
      assert.ok(state.leds.every(v => !v.breathing),id);
      assert.equal(p.timers.size,0,id);
    }
  });
  test('actual v0.5: WebGL failure leaves a readable disabled page', {skip:!ready && 'Awaiting real v0.5 CAD export'}, () => {
    const p = page({failWebGL:true});
    assert.equal(p.elements.get('rackControls').disabled,true); assert.equal(p.elements.get('dataNotice').hidden,false);
    assert.match(p.elements.get('dataNotice').textContent,/WebGL/);
  });
}
