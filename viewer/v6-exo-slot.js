/* Dimensions in mm. Three axes: X thickness, Y up, +Z toward the front panel. */
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const T = window.THREE;
  let renderer;
  try {
    renderer = new T.WebGLRenderer({canvas: $('scene'), antialias: true, alpha: true});
  } catch (error) {
    $('fail').hidden = false;
    return;
  }
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.outputEncoding = T.sRGBEncoding;
  renderer.localClippingEnabled = true;
  const scene = new T.Scene();
  const camera = new T.PerspectiveCamera(34, 1, .5, 1600);
  const orbit = new T.OrbitControls(camera, renderer.domElement);
  orbit.minDistance = 18;
  orbit.maxDistance = 1000;
  const hemisphere = new T.HemisphereLight(0xfffcf2, 0xa3b5ac, .85);
  scene.add(hemisphere);
  const light = new T.DirectionalLight(0xfff6e5, .84);
  light.position.set(90, 160, 65);
  scene.add(light);
  const fill = new T.DirectionalLight(0xe5f3ff, .46);
  fill.position.set(-80, 60, -100);
  scene.add(fill);

  const group = parent => { const g = new T.Group(); parent.add(g); return g; };
  const dock = group(scene), frame = group(scene);
  function mat(color, metalness = 0, roughness = .63) {
    return new T.MeshStandardMaterial({color:new T.Color(color).convertSRGBToLinear(), metalness, roughness, side:T.DoubleSide});
  }
  const shell = mat(0xc3c6c5), inner = mat(0x788f85), rim = mat(0xdaa453);
  const base = mat(0x566a65), dark = mat(0x23363b), green = mat(0x414951);
  const trim = mat(0x424a52), blue = mat(0x344c67), brass = mat(0xe5ae4a,.4,.3);
  const copper = mat(0xbb764c), steel = mat(0xb4bfbc,.5), led = mat(0xbbdcca);
  function mesh(parent, geo, material, x=0,y=0,z=0) {
    const m = new T.Mesh(geo, material); m.position.set(x,y,z); parent.add(m); return m;
  }
  function box(parent,m,x,y,z,w,h,d) {
    return mesh(parent,new T.BoxGeometry(w,h,d),m,x,y,z);
  }
  function cyl(parent,m,x,y,z,r,h) {
    return mesh(parent,new T.CylinderGeometry(r,r,h,28),m,x,y,z);
  }
  const floor=24, mouth=104, plugLength=6;
  function cadMesh(parent,data,material) {
    const g=new T.BufferGeometry();
    g.setAttribute('position',new T.Float32BufferAttribute(data.vertices.flat(),3));
    g.setIndex(data.indices);g.computeVertexNormals();return mesh(parent,g,material);
  }
  cadMesh(dock,window.V6_FIXTURE.body,shell);
  const platform=group(dock);
  cadMesh(platform,window.V6_FIXTURE.holder,inner);
  // KW11-3Z-2 and both mounting fasteners are installation references.
  const swX=1.5, swDepth=-23, op=24.6;
  box(dock,dark,swX,18,swDepth,6.4,10.2,20);
  for(const dz of [-7.2,0,6.8]) box(dock,brass,swX,11.15,swDepth+dz,.8,3.5,.8);
  for(const dz of [-4.75,4.75]){
    cyl(dock,steel,swX,15.8,swDepth+dz,1,12).rotation.z=Math.PI/2;
    cyl(dock,steel,swX-5.65,15.8,swDepth+dz,1.75,1.5).rotation.z=Math.PI/2;
    mesh(dock,new T.CylinderGeometry(2.25,2.25,1.6,6),steel,swX+5.75,15.8,swDepth+dz).rotation.z=Math.PI/2;
  }
  const switchArm=group(dock);
  switchArm.position.set(swX,23.4,-31);
  box(switchArm,steel,0,.175,8,3.6,.35,16);
  const routes=group(scene);
  function clearance(color,x,y,z,w,h,d) {
    const m=mat(color);m.transparent=true;m.opacity=.44;m.depthWrite=false;
    box(routes,m,x,y,z,w,h,d);
  }
  clearance(0xe79642,0,6.9,32.75,32,8.6,5.5);
  clearance(0x438cb5,0,-7,-21,32,10,16);
  function planExtrude(parent,material,shape,bottom,height,x=0,z=0) {
    const g=new T.ExtrudeGeometry(shape,{depth:height,bevelEnabled:false,curveSegments:16});
    const m=mesh(parent,g,material,x,bottom,z); m.rotation.x=-Math.PI/2; return m;
  }
  function hole(shape,w,d,r,z=0,x=0) {
    const pts=outline(w,d,r).getPoints(16);
    shape.holes.push(new T.Path(pts.map(p=>new T.Vector2(p.x+x,p.y-z))));
  }
  function sleeve(parent,material,w,d,wi,di,bottom,height) {
    const shape=outline(w,d,w/2-.01);
    hole(shape,wi,di,wi/2-.01); return planExtrude(parent,material,shape,bottom,height);
  }
  sleeve(platform,steel,2.5,8.3,2.04,7.75,floor,plugLength);
  sleeve(platform,dark,2.04,7.75,1.1,6.75,floor+.2,plugLength-.44);
  function outline(w,h,r) {
    const s=new T.Shape(), x=-w/2, y=-h/2;
    s.moveTo(x+r,y); s.lineTo(-x-r,y); s.quadraticCurveTo(-x,y,-x,y+r);
    s.lineTo(-x,-y-r); s.quadraticCurveTo(-x,-y,-x-r,-y);
    s.lineTo(x+r,-y); s.quadraticCurveTo(x,-y,x,-y-r);
    s.lineTo(x,y+r); s.quadraticCurveTo(x,y,x+r,y);
    return s;
  }
  function across(parent,m,shape,x,y,z,thickness) {
    const g=new T.ExtrudeGeometry(shape,{depth:thickness,bevelEnabled:false,curveSegments:12});
    const part=mesh(parent,g,m,x-thickness/2,y,z); part.rotation.y=Math.PI/2; return part;
  }
  // The open perimeter carrier moves with the device. The +X face is the device datum.
  const face=9.65, devH=100.12, devD=58.34, devBottom=9.5;
  cadMesh(frame,window.V6_FIXTURE.frame,green);
  const coverNames={'18.28':'pro','16.20':'wifi3','14':'thin'};
  const covers=Object.fromEntries(Object.entries(window.V6_FIXTURE.covers)
    .map(([name,data])=>[name,cadMesh(frame,data,trim)]));
  for(const [sy,sz] of [[14.5,4.8],[35.5,4.8]]) {
    cyl(frame,steel,-10.95,sz,25-sy,2.9,.15).rotation.z=Math.PI/2;
  }
  const plugX=face-5.82, plugY=devBottom+50.20;
  box(frame,dark,plugX,plugY,29.45,6.8,10,3);
  box(frame,steel,plugX,plugY,28.1,6.8,2.6,.6);
  // Concept routing inside the carrier (+X wire channel Z=7.15..8.75, clear of -X front guide pin).
  box(frame,copper,plugX,(plugY+7.95)/2,30.15,3.3,plugY-7.95,.36);
  box(frame,copper,plugX,7.95,17.6,3.3,.36,24.8);
  box(frame,copper,plugX/2,7.5,6.2,plugX+1.5,.36,2.8);
  box(frame,dark,0,3.7,0,7.2,6.4,12.4);
  const device=across(frame,blue,outline(devD,devH,10),0,devBottom+devH/2,-2,1);
  const faceStrip=across(frame,dark,outline(2.6,62,1.25),face+.08,65,-7,.15);
  for(const y of [39,89]) box(frame,led,faceStrip.position.x+.21,y,-7,.16,1.3,1.4);
  function setDevice() {
    const thick=Number($('model').value);
    device.scale.z=thick; device.position.x=face-thick;
    const cover=coverNames[$('model').value];
    for(const [name,part] of Object.entries(covers)) part.visible=name===cover;
    $('coverLink').href='../cad/v6-exo-single/cover-'+cover+'.stl';

  }
  setDevice(); $('model').onchange=setDevice;

  // Station coordinates from v6_params: selected slot 3 is our local origin.
  const pitch=33, active=2, slotWorldX=66.3+active*pitch, stationY=25;
  const station=group(scene), neighbours=group(station);
  function rackBox(m,x0,x1,y0,y1,z0,z1) {
    return box(station,m,(x0+x1)/2-slotWorldX,(z0+z1)/2,stationY-(y0+y1)/2,x1-x0,z1-z0,y1-y0);
  }
  const caseMat=mat(0x556560), deck=mat(0x97a99f), neighbourMat=mat(0x697176);
  rackBox(caseMat,0,254,-29,108,-64,0);
  rackBox(deck,0,44.5,-29,108,0,112);
  rackBox(deck,44.5,254,64.74,108,0,112);
  rackBox(caseMat,44.5,254,-29,-25,0,100.8);
  // Existing electrical pushbuttons on a proposed front shelf at Y=-20.5.
  rackBox(deck,44.5,254,-29,-13.6,100.8,104);
  for(let i=0;i<6;i++) {
    const x=(i-active)*pitch, buttonX=x+3.32;
    cyl(station,steel,buttonX,106.9,stationY+20.5,7.75,5.8);
    cyl(station,green,buttonX,111.135,stationY+20.5,6.1,2.67);
    if(i===active) continue;
    const d=dock.clone(true), f=frame.clone(true);
    d.position.x=x; f.position.set(x,floor,0); neighbours.add(d,f);
    f.traverse(part=>{if(part.material===green || part.material===trim)part.material=neighbourMat;});
  }
  // Two nominal finger pads show the fore/aft approach in the central slot.
  const fingertips=group(frame), fingerMat=mat(0xba754e);
  fingerMat.transparent=true; fingerMat.opacity=.50; fingerMat.depthWrite=false;
  for(const side of [-1,1]) mesh(fingertips,new T.SphereGeometry(8,32,20),fingerMat,0,100,side*41);
  function showGrip() {fingertips.visible=currentView==='grip' && $('fingers').checked;}
  $('fingers').onchange=showGrip;
  // Inspect the removable assembly on its own using the same meshes as the print.
  const grid=new T.GridHelper(360,36,0xabb9b1,0xcdd7cf);
  grid.position.y=-64.2; grid.material.transparent=true; grid.material.opacity=.46; scene.add(grid);
  const clip=new T.Plane(new T.Vector3(-1,0,0),.05);
  // Clip only the housing. Preserve the full connector and carrier.
  function setSection() {
    for(const m of [shell,inner,rim,base]) {m.clippingPlanes=$('cut').checked?[clip]:[];m.needsUpdate=true;}
  }
  $('cut').onchange=setSection;
  const views={
    rack:{target:[-3,56,0],eye:[178,150,275],scale:563},
    grip:{target:[0,123,0],eye:[106,82,142],scale:205},
    exterior:{target:[0,58,0],eye:[190,60,102],scale:262},
    overall:{target:[0,81,2],eye:[208,135,152],scale:245},
    mouth:{target:[0,98,0],eye:[94,149,68],scale:138},
    switch:{target:[0,11,-16],eye:[108,22,56],scale:140},
    contact:{target:[0,30,0],eye:[63,-8,33],scale:58},
    adapter:{target:[0,145,25],eye:[48,16,106],scale:135},

  };
  let currentView='overall';
  function setView(name) {
    currentView=name;
    dock.visible=name!=='exterior';
    grid.visible=name!=='exterior';
    showGrip();
    $('fingerControl').hidden=name!=='grip';
    station.visible=name==='rack'||name==='grip';
    routes.visible=name==='switch';
    grid.position.y=station.visible?-64.2:-12.6;
    $('cut').disabled=station.visible||name==='exterior';
    for(const m of [green,trim]) {
      m.clippingPlanes=name==='adapter'?[new T.Plane(new T.Vector3(0,0,-1),30)]:[];m.needsUpdate=true;
    }
    const v=views[name], target=new T.Vector3(...v.target);
    if(name==='exterior')target.y+=frame.position.y;
    const dir=new T.Vector3(...v.eye).normalize();
    const aspect=renderer.domElement.clientWidth/Math.max(1,renderer.domElement.clientHeight);
    const distance=v.scale*(name==='overall'?1.37:1)*Math.max(1,.85/aspect);
    orbit.target.copy(target); camera.position.copy(target).addScaledVector(dir,distance);
    $('cut').checked=(name==='contact'||name==='switch'); setSection(); orbit.update();
    for(const b of document.querySelectorAll('[data-view]')) b.setAttribute('aria-pressed',b.dataset.view===name);
  }
  function resize() {
    const el=$('stage'); renderer.setSize(el.clientWidth,el.clientHeight,false);
    camera.aspect=el.clientWidth/el.clientHeight; camera.updateProjectionMatrix();
  }
  // Path is parameterized for inspection; reserve slider travel for the last millimetre.
  const path=[[0,105],[.21,mouth-floor],[.41,mouth-floor-8],[.64,24],[.71,19],[.78,9],[.84,7],[.87,6],[1,0]];
  function interp(t,points) {
    for(let i=1;i<points.length;i++) {
      const [b,v]=points[i], [a,u]=points[i-1];
      if(t<=b) return u+(v-u)*(t-a)/(b-a);
    }
    return points[points.length-1][1];
  }
  const clamp=(n,a,b)=>Math.max(a,Math.min(b,n));
  let t=Number($('travel').value)/1000, direction=0, last=0;
  function update() {
    const h=interp(t,path), offset=Number($('offset').value);
    const free=interp(t,[[0,4],[.21,3.8],[.41,.8],[.64,.8],[.71,.4],[.78,.4],[.84,.16],[1,.16]]);
    // Funnel, straight walls and final guide pins constrain the successive offsets.
    const dx=clamp(offset,-free,free), dz=clamp(offset*.52,-free,free);
    const shift=floor+h-frame.position.y;
    frame.position.set(dx,floor+h,dz);
    if(currentView==='grip'||currentView==='exterior') {orbit.target.y+=shift;camera.position.y+=shift;}
    const engagement=clamp(plugLength-.5-h,0,plugLength-.5);
    // The nominal arm tip reaches the carrier sole until the straight lever releases.
    switchArm.rotation.x=-Math.asin(clamp((floor+h-23.75)/16,0,Math.sin(Math.PI/10)));
    $('switchState').textContent=floor+h<=op?'达到动作位（模型）':'高于动作位';
    $('travel').value=Math.round(t*1000); $('progress').textContent=Math.round(t*100)+'%';
    $('offsetValue').textContent=offset.toFixed(1)+' mm'; $('compression').textContent=engagement.toFixed(2)+' mm';
    const status=h>mouth-floor?['待放入','从槽口上方竖直放入，可调左右偏移。']:
      h>mouth-floor-8?['槽口导入','四周斜面收窄，限制框底的横向偏移。']:
      h>24?['沿槽下行','导向直壁包住框身，公母口仍有距离。']:
      h>19?['下段收口','第二段斜面将单边间隙收至 0.4 mm。']:
      h>9?['底部对位','下段导向面限制机身摆动，底部导柱先找到孔位。']:
      h>6?['导柱入孔','圆孔与长圆孔配合定位，Type-C 公头仍在母口外。']:
      h>.001?['Type-C 插合','框底母口沿公头轴向下行，侧装夹座保持公头的轴向位置。']:
      ['已坐底','框脚落在两侧托面上，Type-C 公母口完成示意插合。'];
    if(lastDirection<0 && h>.001) {
      status[0]=h>=105?'已取出':engagement>0?'竖直拔出接口':'向上取出';
      status[1]=engagement>0?'捏住框身露出的前后窄边，沿 Type-C 轴线上提。':'接口已分离，沿两侧槽壁向上提。';
    }
    $('phase').textContent=status[0]; $('detail').textContent=status[1];
  }
  let lastDirection=1;
  function play(d) {
    if(d>0 && t>=1) t=0;
    if(d<0 && t<=0) t=1;
    direction=d; lastDirection=d; last=performance.now(); update();
  }
  $('insert').onclick=()=>play(1); $('remove').onclick=()=>play(-1);
  $('pause').onclick=()=>{direction=0;};
  $('travel').oninput=()=>{direction=0;lastDirection=1;t=+$('travel').value/1000;update();};
  $('offset').oninput=update;
  for(const b of document.querySelectorAll('[data-view]')) b.onclick=()=>{
    direction=0;lastDirection=1;
    if(b.dataset.view==='mouth')t=.20;
    if(b.dataset.view==='adapter')t=.51;
    if(b.dataset.view==='contact')t=.78;
    if(b.dataset.view==='switch')t=.991;
    if(['rack','grip'].includes(b.dataset.view))t=1;
    update();setView(b.dataset.view);
  };
  resize();setView(currentView);update();
  new ResizeObserver(resize).observe($('stage'));
  function draw(now) {
    if(direction) {
      t=clamp(t+direction*Math.min((now-last)/1000,.1)/5,0,1);
      if(t===0||t===1)direction=0; update();
    }
    last=now; orbit.update(); renderer.render(scene,camera); requestAnimationFrame(draw);
  }
  requestAnimationFrame(draw);
})();
