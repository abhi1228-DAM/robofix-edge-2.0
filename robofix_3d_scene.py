from pathlib import Path
import streamlit as st
import streamlit.components.v1 as components
from live_mapping import collect_live_mapping
from mapping_display import render_mapping_display

_SCENE_COMPONENT = components.declare_component(
    "robofix_persistent_3d_scene",
    path=str(Path(__file__).parent / "components" / "robofix_visuals" / "robofix_scene"),
)


DASHBOARD_CSS = r"""
<style>
.stApp,
[data-testid="stAppViewContainer"],
[data-testid="stMain"] {
    background:
      radial-gradient(ellipse at 80% 3%, rgba(0,125,255,.12), transparent 34%),
      linear-gradient(145deg, #050a13 0%, #071426 54%, #050a13 100%) !important;
    color: #eaf4ff;
}
[data-testid="stHeader"] { background: rgba(4,10,20,.86); }
.block-container { max-width: 1500px; padding-top: 1.15rem; }
h1,h2,h3 { color: #eef7ff !important; letter-spacing: -.025em; }
[data-testid="stTabs"] { margin-top: 14px; }
[data-testid="stTabs"] button[role="tab"] {
  color: #93abc8; font-weight: 700; padding: 12px 15px;
}
[data-testid="stTabs"] button[role="tab"][aria-selected="true"] {
  color: #74caff; background: rgba(23,89,151,.18);
}
[data-testid="stTabs"] [data-baseweb="tab-highlight"] {
  background: #36adff; height: 3px;
}
.stButton > button, .stDownloadButton > button {
  border: 1px solid rgba(73,171,255,.4); border-radius: 10px;
  background: linear-gradient(110deg,#10558d,#117fc1);
  color: white; font-weight: 700; transition: .2s ease;
}
.stButton > button:hover, .stDownloadButton > button:hover {
  border-color: #8bd5ff; color: white;
  box-shadow: 0 0 20px rgba(30,151,255,.2);
}
[data-testid="stMetric"] {
  padding: 14px 16px; border-radius: 12px;
  border: 1px solid rgba(83,157,224,.2);
  background: linear-gradient(145deg,rgba(17,43,72,.65),rgba(7,20,38,.72));
}
[data-testid="stMetricLabel"] { color: #9bb5d5 !important; }
[data-testid="stMetricValue"] { color: #eaf6ff !important; }
[data-testid="stExpander"] {
  border: 1px solid rgba(83,157,224,.2); border-radius: 12px;
  background: rgba(9,25,46,.55);
}
hr { border-color: rgba(85,158,226,.18); }
</style>
"""

SCENE_HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
*{box-sizing:border-box}
html,body{margin:0;width:100%;height:100%;overflow:hidden;background:#050d19;color:#e8f5ff;font-family:Inter,ui-sans-serif,system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
#shell{position:relative;width:100%;height:570px;overflow:hidden;border:1px solid rgba(78,164,239,.24);border-radius:20px;background:radial-gradient(ellipse at 50% 44%,#102b49 0%,#09192e 48%,#050d19 100%);box-shadow:0 22px 65px rgba(0,0,0,.28),inset 0 1px rgba(255,255,255,.045)}
#scene{position:absolute;inset:0;width:100%;height:100%;display:block}
#topbar{position:absolute;z-index:3;left:25px;right:25px;top:20px;display:flex;justify-content:space-between;align-items:flex-start;gap:12px;pointer-events:none}
.brand{font-size:11px;font-weight:800;letter-spacing:.2em;color:#76caff;text-transform:uppercase}
.heading{font-size:clamp(25px,3.5vw,39px);font-weight:850;letter-spacing:-.055em;margin-top:6px;color:#f4f9ff}
.heading span{color:#48baff;text-shadow:0 0 23px rgba(38,163,255,.35)}
.sub{font-size:12px;line-height:1.5;color:#9db6d3;margin-top:5px}
.pill{border:1px solid rgba(79,172,245,.35);background:rgba(5,19,37,.7);border-radius:9px;padding:9px 12px;font-size:10px;font-weight:750;letter-spacing:.11em;color:#a9d9ff;backdrop-filter:blur(10px);white-space:nowrap}
#modules{position:absolute;z-index:3;right:22px;top:105px;width:220px;display:flex;flex-direction:column;gap:9px;pointer-events:none}
.module{padding:11px 12px;border:1px solid rgba(84,169,236,.25);border-radius:11px;background:rgba(4,17,33,.72);box-shadow:0 9px 24px rgba(0,0,0,.17);backdrop-filter:blur(8px)}
.module b{display:block;font-size:10px;letter-spacing:.09em;color:#d9efff}
.module span{display:block;margin-top:5px;font-size:9px;letter-spacing:.035em;color:#82a7cb;line-height:1.45}.module span+span{font-size:8px;color:#a9c7df}.module .lamp.stale{background:#f0b44d;box-shadow:0 0 9px #f0b44d}.module .lamp.off{background:#70849a;box-shadow:none}
.lamp{display:inline-block;width:6px;height:6px;border-radius:50%;margin-right:6px;background:#49d9bb;box-shadow:0 0 10px #49d9bb}
#bottom{position:absolute;z-index:3;left:22px;right:22px;bottom:16px;display:flex;justify-content:space-between;align-items:end;gap:12px;pointer-events:none}
.note{font-size:9px;line-height:1.55;color:#7394b6;letter-spacing:.11em;text-transform:uppercase}
.hint{font-size:9px;color:#a2c8e8;border:1px solid rgba(87,160,220,.25);background:rgba(4,17,33,.7);border-radius:8px;padding:7px 10px}
#fallback{display:none;position:absolute;inset:100px 20px 55px;align-items:center;justify-content:center;text-align:center;color:#a8c3dc;font-size:13px;padding:20px}
@media(max-width:650px){#shell{height:540px}#modules{top:auto;bottom:65px;right:12px;width:142px}.module{padding:8px}.sub{max-width:280px}.pill{font-size:8px;padding:7px}#bottom{left:13px;right:13px}.note{max-width:190px}}
</style>
</head>
<body>
<div id="shell">
  <canvas id="scene"></canvas>
  <div id="topbar">
    <div>
      <div class="brand">Single-robot diagnostics environment</div>
      <div class="heading">ROBOFIX <span>AI</span></div>
      <div class="sub">Observe. Investigate. Verify. &nbsp;|&nbsp; Single-robot ROS 2 digital twin</div>
    </div>
    <div class="pill" id="connection-pill">CONNECTING TO ROS 2 ODOMETRY</div>
  </div>
  <div id="modules">
    <div class="module"><b><i class="lamp" id="blue-lamp"></i>BLUE VEHICLE</b><span id="blue-state">Waiting for ROS 2 odometry</span><span id="blue-data">No sample received yet</span></div>
    <div class="module"><b>ROS 2 / ODOMETRY</b><span id="connection-detail">Sampling position, quaternion and twist</span></div>
    <div class="module"><b>LIVE LiDAR / 2D SCAN</b><span id="perception-state">Waiting for the current 360-ray LaserScan</span></div>
  </div>
    <div id="fallback">The 3D scene couldn't load. Check that this browser can reach the Three.js CDN, then refresh RoboFix Edge 2.0.</div>
  <div id="bottom">
    <div class="note">LIVE ODOMETRY DIGITAL TWIN<br>One blue robot · measured pose, heading and trajectory</div>
    <div class="hint">DRAG TO ROTATE &nbsp;·&nbsp; SCROLL TO ZOOM</div>
  </div>
</div>
<script type="importmap">
{"imports":{"three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js"}}
</script>
<script type="module">
try {
  const THREE = await import('three');
  const { OrbitControls } = await import('https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/controls/OrbitControls.js');

  const canvas = document.getElementById('scene');
  const host = document.getElementById('shell');
  const scene = new THREE.Scene();
  scene.fog = new THREE.Fog(0x071426, 11, 27);

  const camera = new THREE.PerspectiveCamera(38, host.clientWidth / host.clientHeight, .1, 80);
  camera.position.set(7.4, 5.6, 9.4);

  const renderer = new THREE.WebGLRenderer({canvas, antialias:true, alpha:true});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(host.clientWidth, host.clientHeight, false);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.22;

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 1.0, 0);
  controls.enableDamping = true;
  controls.dampingFactor = .055;
  controls.minDistance = 5.2;
  controls.maxDistance = 15;
  controls.maxPolarAngle = Math.PI * .48;
  // Keep the camera stable between telemetry updates. The user can still orbit manually.
  controls.autoRotate = false;

  scene.add(new THREE.HemisphereLight(0xa8d8ff, 0x101b2c, 2.2));
  const key = new THREE.DirectionalLight(0xd6edff, 3.3);
  key.position.set(5, 9, 6); key.castShadow = true;
  key.shadow.mapSize.set(2048,2048); scene.add(key);
  const blue = new THREE.PointLight(0x168fff, 33, 13); blue.position.set(-4,3,2); scene.add(blue);
  const cyan = new THREE.PointLight(0x25d9ff, 19, 10); cyan.position.set(3,3,-3); scene.add(cyan);

  const mat = (color, metalness=.45, roughness=.34, emissive=0x000000) =>
    new THREE.MeshStandardMaterial({color, metalness, roughness, emissive, emissiveIntensity:.7});
  const navy = mat(0x14283c,.72,.3), bodyBlue = mat(0x17618d,.68,.27), silver = mat(0x9db9ca,.78,.25), dark = mat(0x071321,.65,.36), rubber = mat(0x101a25,.1,.82), cyanMat = mat(0x32c9ff,.32,.22,0x0877b2), glass = new THREE.MeshPhysicalMaterial({color:0x0c3352,metalness:.3,roughness:.1,transparent:true,opacity:.72,clearcoat:1});

  const box = (w,h,d,material,x,y,z,parent=scene, bevel=0) => {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(w,h,d), material);
    mesh.position.set(x,y,z); mesh.castShadow=true; mesh.receiveShadow=true; parent.add(mesh); return mesh;
  };
  const cyl = (r1,r2,h,material,x,y,z,parent=scene,segments=32) => {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r1,r2,h,segments),material);
    mesh.position.set(x,y,z); mesh.castShadow=true; mesh.receiveShadow=true; parent.add(mesh); return mesh;
  };
  const sphere = (r,material,x,y,z,parent=scene) => {
    const mesh = new THREE.Mesh(new THREE.SphereGeometry(r,24,18),material);
    mesh.position.set(x,y,z); mesh.castShadow=true; parent.add(mesh); return mesh;
  };

  // Arena-sized platform: the real Gazebo world is 14 m x 12 m.
  // Odom-to-scene mapping is x=-0.8+x*0.45, z=-1.0+y*0.45.
  const DISPLAY_SCALE = 0.45;
  const sceneX = x => -.8 + x * DISPLAY_SCALE;
  const sceneZ = y => -1.0 + y * DISPLAY_SCALE;
  // Asphalt surface: a small procedural texture avoids external image assets.
  // The decorative grid is deliberately faint so painted safety markings read clearly.
  const asphaltCanvas = document.createElement('canvas');
  asphaltCanvas.width=256; asphaltCanvas.height=256;
  const asphaltCtx=asphaltCanvas.getContext('2d');
  asphaltCtx.fillStyle='#263442'; asphaltCtx.fillRect(0,0,256,256);
  let noiseSeed=271828;
  for(let i=0;i<7200;i++){
    noiseSeed=(noiseSeed*1664525+1013904223)>>>0;
    const px=noiseSeed&255;
    noiseSeed=(noiseSeed*1664525+1013904223)>>>0;
    const py=noiseSeed&255;
    const alpha=.025+((noiseSeed>>>8)&31)/1000;
    asphaltCtx.fillStyle=(noiseSeed&1)?'rgba(220,235,245,'+alpha+')':'rgba(0,0,0,'+alpha+')';
    asphaltCtx.fillRect(px,py,1+(noiseSeed%2),1);
  }
  const asphaltTexture=new THREE.CanvasTexture(asphaltCanvas);
  asphaltTexture.wrapS=asphaltTexture.wrapT=THREE.RepeatWrapping;
  asphaltTexture.repeat.set(18,18);
  asphaltTexture.colorSpace=THREE.SRGBColorSpace;
  const floorMat=new THREE.MeshStandardMaterial({color:0x9caebe,map:asphaltTexture,metalness:.04,roughness:.96});
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(40,40), floorMat);
  floor.rotation.x=-Math.PI/2; floor.position.y=-.03; floor.receiveShadow=true; scene.add(floor);
  const grid = new THREE.GridHelper(30,60,0x17435e,0x10263a); grid.position.y=-.012; scene.add(grid);
  const arenaMat = mat(0x263c50,.7,.48);
  const arenaTexture=asphaltTexture.clone(); arenaTexture.repeat.set(7,6); arenaTexture.needsUpdate=true;
  const arenaTop = new THREE.MeshStandardMaterial({color:0x9aabba,map:arenaTexture,metalness:.08,roughness:.94});
  // Match the 14 m x 12 m SDF arena exactly: x=[-3,11], y=[-4,8].
  box(6.42,.22,5.52,arenaMat,sceneX(4),.08,sceneZ(2));
  box(6.30,.035,5.40,arenaTop,sceneX(4),.205,sceneZ(2));
  const edgeMat = new THREE.MeshStandardMaterial({color:0x137fb4,emissive:0x07517d,emissiveIntensity:1.2,metalness:.6,roughness:.25});
  for (const y of [-4,8]) box(6.18,.022,.025,edgeMat,sceneX(4),.23,sceneZ(y));
  for (const x of [-3,11]) box(.025,.022,5.25,edgeMat,sceneX(x),.23,sceneZ(2));

  // Static arena walls and obstacles are aligned to the exact Gazebo SDF world coordinates.
  const wallMat = mat(0x344d64,.72,.42);
  const obstacleMat = mat(0x8c4d36,.48,.43,0x321006);
  const obstacleAccent = mat(0xd18a42,.55,.34,0x4a2105);
  const wallH = 1.2 * DISPLAY_SCALE;
  box(14*DISPLAY_SCALE,wallH,.2*DISPLAY_SCALE,wallMat,sceneX(3.446),.23+wallH/2,sceneZ(6));
  box(14*DISPLAY_SCALE,wallH,.2*DISPLAY_SCALE,wallMat,sceneX(3.446),.23+wallH/2,sceneZ(-6));
  box(.2*DISPLAY_SCALE,wallH,12*DISPLAY_SCALE,wallMat,sceneX(-3.554),.23+wallH/2,sceneZ(0));
  box(.2*DISPLAY_SCALE,wallH,12*DISPLAY_SCALE,wallMat,sceneX(10.446),.23+wallH/2,sceneZ(0));
  const addObstacle = (x,y,w,d,h,material=obstacleMat,yaw=0) => {
    const item=box(w*DISPLAY_SCALE,h*DISPLAY_SCALE,d*DISPLAY_SCALE,material,
      sceneX(x),.23+h*DISPLAY_SCALE/2,sceneZ(y));
    item.rotation.y=-yaw;
    return item;
  };
  addObstacle(8.75,-1.0,.65,.65,1.3,obstacleAccent);

  // GTA-inspired industrial test-facility dressing. Every item below is visual-only:
  // it does not add collision geometry, sensor returns, or navigation obstacles.
  const paintWhite = new THREE.MeshStandardMaterial({color:0xd5e1e9,roughness:.88,metalness:.02});
  const paintYellow = new THREE.MeshStandardMaterial({color:0xf2b64b,roughness:.88,metalness:.02,emissive:0x5a2d00,emissiveIntensity:.12});
  const paintCyan = new THREE.MeshStandardMaterial({color:0x37bce9,roughness:.72,metalness:.12,emissive:0x073c5b,emissiveIntensity:.2});
  function floorLine(x1,y1,x2,y2,width,material){
    const dx=x2-x1, dy=y2-y1, length=Math.hypot(dx,dy);
    const stripe=box(length*DISPLAY_SCALE,.009,width*DISPLAY_SCALE,material,
      sceneX((x1+x2)/2),.232,sceneZ((y1+y2)/2));
    stripe.rotation.y=-Math.atan2(dy,dx);
    return stripe;
  }
  // Perimeter safety lines and a broken centre guide line.
  floorLine(-2.55,-3.62,10.55,-3.62,.075,paintCyan);
  floorLine(-2.55,7.62,10.55,7.62,.075,paintCyan);
  floorLine(-2.55,-3.62,-2.55,7.62,.075,paintCyan);
  floorLine(10.55,-3.62,10.55,7.62,.075,paintCyan);
  for(let x=-1.8;x<10.1;x+=1.22) floorLine(x,-2.55,x+.62,-2.55,.055,paintYellow);

  // Loading bay 01 and its striped keep-clear approach zone.
  floorLine(7.55,4.05,10.12,4.05,.07,paintWhite);
  floorLine(7.55,4.05,7.55,7.18,.07,paintWhite);
  floorLine(10.12,4.05,10.12,7.18,.07,paintWhite);
  for(let x=7.72;x<=9.92;x+=.31) floorLine(x,4.35,x,5.72,.075,paintYellow);
  // Pedestrian crossing near the inspection side of the facility.
  for(let x=.20;x<=1.55;x+=.22) floorLine(x,4.35,x,5.32,.105,paintWhite);

  // North-wall roller doors and a backlit facility sign.
  const doorMat=mat(0x122b42,.72,.38);
  const doorRib=mat(0x52718b,.65,.42);
  function rollerDoor(worldX){
    box(1.72*DISPLAY_SCALE,.76*DISPLAY_SCALE,.035,doorMat,
      sceneX(worldX),.42,sceneZ(7.78));
    for(let i=0;i<7;i++){
      box(1.64*DISPLAY_SCALE,.012,.018,doorRib,
        sceneX(worldX),.255+i*.046,sceneZ(7.755));
    }
    box(1.82*DISPLAY_SCALE,.035,.055,edgeMat,
      sceneX(worldX),.79,sceneZ(7.75));
    box(.045,.82*DISPLAY_SCALE,.055,silver,
      sceneX(worldX-1.0),.42,sceneZ(7.75));
    box(.045,.82*DISPLAY_SCALE,.055,silver,
      sceneX(worldX+1.0),.42,sceneZ(7.75));
  }
  rollerDoor(-.65); rollerDoor(4.0); rollerDoor(8.25);
  const signCanvas=document.createElement('canvas');
  signCanvas.width=768; signCanvas.height=160;
  const signCtx=signCanvas.getContext('2d');
  signCtx.fillStyle='#06192b'; signCtx.fillRect(0,0,768,160);
  signCtx.strokeStyle='#36b9f2'; signCtx.lineWidth=7; signCtx.strokeRect(5,5,758,150);
  signCtx.fillStyle='#50c8ff'; signCtx.font='bold 42px Arial'; signCtx.fillText('ROBOFIX  /  AUTONOMY TEST FACILITY',28,68);
  signCtx.fillStyle='#c3d8e8'; signCtx.font='bold 23px Arial'; signCtx.fillText('ROS 2  •  SLAM  •  NAV2  •  HUMAN-SUPERVISED ROBOTICS',30,113);
  const signTexture=new THREE.CanvasTexture(signCanvas);
  signTexture.colorSpace=THREE.SRGBColorSpace;
  const signMesh=new THREE.Mesh(new THREE.PlaneGeometry(2.55,.53),
    new THREE.MeshBasicMaterial({map:signTexture,side:THREE.DoubleSide}));
  signMesh.position.set(sceneX(4),.69,sceneZ(7.73)); scene.add(signMesh);

  // Wall ribs and corner beacons add depth without changing the physical world.
  const wallRibMat=mat(0x58738b,.78,.34);
  for(const x of [-2.4,-1.2,0,1.2,2.4,3.6,4.8,6,7.2,8.4,9.6,10.4]){
    box(.035,.46,.035,wallRibMat,sceneX(x),.47,sceneZ(7.88));
  }
  const perimeterBeaconMat = new THREE.MeshStandardMaterial({color:0x42caff,emissive:0x087db9,emissiveIntensity:1.8});
  for(const [x,y] of [[-2.45,-3.3],[10.35,-3.3],[-2.45,7.25],[10.35,7.25]]){
    cyl(.045,.06,.58,dark,sceneX(x),.29,sceneZ(y),scene,20);
    sphere(.105,perimeterBeaconMat,sceneX(x),.62,sceneZ(y),scene);
  }

  // Digital-twin robot geometry follows the single-robot Gazebo SDF:
  // one rectangular chassis, two differential-drive wheels, one rear caster,
  // and the real front-mounted 2D LiDAR. No gripper/manipulator is implied.
  const rover = new THREE.Group(); scene.add(rover);
  rover.position.set(-.8,.23,-1.0);
  rover.scale.setScalar(DISPLAY_SCALE);

  const chassisShell=mat(0x123c63,.72,.30,0x03182c);
  const chassisTop=mat(0x1c6b9c,.68,.27,0x062b48);
  const edgeTrim=mat(0x8db4c9,.78,.25);
  const bumperMat=mat(0x0b1724,.42,.48);
  const wheelHub=mat(0x6d91a9,.82,.25);
  const chassis=box(2.01142,.568726,1.0,chassisShell,-.151427,.175,0,rover);
  box(1.72,.075,.78,chassisTop,-.12,.485,0,rover);
  box(1.85,.035,.86,bumperMat,-.151,.51,0,rover);
  // Front and rear impact rails.
  box(.10,.17,1.08,edgeTrim,.86,.12,0,rover);
  box(.10,.17,1.08,edgeTrim,-1.16,.12,0,rover);
  box(.045,.075,.72,cyanMat,.92,.18,0,rover);
  // Two drive wheels at the SDF wheel-link locations (not four decorative wheels).
  for (const z of [-.625029,.625029]) {
    const wheel=cyl(.30,.30,.12,rubber,.554283,.075,z,rover,48);
    const hub=cyl(.135,.135,.125,wheelHub,.554283,.075,z,rover,36);
    const hubInset=cyl(.065,.065,.13,chassisTop,.554283,.075,z,rover,28);
    for(let i=0;i<8;i++){
      const angle=i*Math.PI/4;
      const stud=sphere(.016,cyanMat,.554283+Math.cos(angle)*.105,.075+Math.sin(angle)*.105,z+(z>0?.064:-.064),rover);
    }
  }
  // Rear passive caster, matching the SDF's spherical caster link.
  sphere(.20,rubber,-.957138,.0,0,rover);
  // Low-profile LiDAR deck; sensor location corresponds to vehicle_blue/lidar_link.
  box(.72,.075,.56,edgeTrim,.30,.50,0,rover);
  cyl(.275,.275,.10,bumperMat,.65,.565,0,rover,48);
  cyl(.235,.235,.105,cyanMat,.65,.64,0,rover,48);
  cyl(.19,.19,.032,chassisShell,.65,.71,0,rover,48);
  const lidarRing = new THREE.Mesh(new THREE.TorusGeometry(.23,.012,8,56),cyanMat);
  lidarRing.rotation.x=Math.PI/2; lidarRing.position.set(.65,.66,0); rover.add(lidarRing);
  // A short status mast is visual-only; all range points below remain real LaserScan data.
  cyl(.035,.045,.22,chassisShell,-.68,.62,0,rover,24);
  sphere(.065,cyanMat,-.68,.75,0,rover);

  // Transparent diagnostic hologram panels.

  // Transparent diagnostic hologram panels.
  function panelTexture(title, rows, accent='#51c7ff'){
    const c=document.createElement('canvas'); c.width=512; c.height=300;
    const g=c.getContext('2d');
    g.fillStyle='rgba(5,17,33,.90)'; g.fillRect(0,0,512,300);
    g.strokeStyle=accent; g.lineWidth=3; g.strokeRect(2,2,508,296);
    g.fillStyle=accent; g.font='bold 23px Arial'; g.fillText(title,24,43);
    g.strokeStyle='rgba(91,176,231,.35)'; g.beginPath();g.moveTo(24,60);g.lineTo(488,60);g.stroke();
    rows.forEach((row,i)=>{
      const y=99+i*43; g.fillStyle='#d9edff';g.font='17px Arial';g.fillText(row,25,y);
      g.fillStyle=accent;g.fillRect(25,y+10,Math.max(45,300-i*48),4);
    });
    return new THREE.CanvasTexture(c);
  }
  function hologram(title, rows, x,y,z, rotationY=0){
    const texture=panelTexture(title,rows);
    const material=new THREE.MeshBasicMaterial({map:texture,transparent:true,opacity:.86,side:THREE.DoubleSide,depthWrite:false});
    const mesh=new THREE.Mesh(new THREE.PlaneGeometry(1.75,1.02),material);
    mesh.position.set(x,y,z);mesh.rotation.y=rotationY;scene.add(mesh);return mesh;
  }
  hologram('ROS 2 / GRAPH',['NODE DISCOVERY','TOPIC INSPECTION','BRIDGE STATUS'],-2.85,2.15,-1.55,.32);
  hologram('GAZEBO / TELEMETRY',['ODOMETRY STREAMS','FREQUENCY CHECK','REAL-TIME FACTOR'],2.70,2.25,-1.40,-.34);
  hologram('ROBOFIX / AI',['INCIDENT EVIDENCE','LOCAL MODEL REVIEW','HUMAN APPROVAL'],2.95,1.05,.05,-.50);

  // Work-cell light bars and floating scan particles.
  const beaconMat = new THREE.MeshStandardMaterial({color:0x31caff,emissive:0x087db9,emissiveIntensity:2});
  for(const [x,z] of [[-2.45,-1.6],[2.15,-1.6],[-2.45,1.55],[2.15,1.55]]){
    cyl(.045,.045,.42,navy,x,.49,z,scene,20);
    sphere(.09,beaconMat,x,.73,z,scene);
  }
  const particleGeometry=new THREE.BufferGeometry();
  const particlePositions=[];
  for(let i=0;i<95;i++) particlePositions.push((Math.random()-.5)*9,Math.random()*3.8,(Math.random()-.5)*7);
  particleGeometry.setAttribute('position',new THREE.Float32BufferAttribute(particlePositions,3));
  const particles=new THREE.Points(particleGeometry,new THREE.PointsMaterial({color:0x5abfff,size:.025,transparent:true,opacity:.52}));scene.add(particles);

  // Live scan returns are rendered from sensor_msgs/LaserScan, never a scripted sweep.
  const scanGroup = new THREE.Group();
  scanGroup.position.set(.65, .72, 0.0);
  rover.add(scanGroup);
  const scanGeometry = new THREE.BufferGeometry();
  const scanMaterial = new THREE.PointsMaterial({color:0x43ddff,size:.045,transparent:true,opacity:.92,depthWrite:false});
  const scanCloud = new THREE.Points(scanGeometry, scanMaterial);
  scanGroup.add(scanCloud);
  function updateLiveLidar(scan){
    if (!scan || scan.status !== 'LIVE' || !Array.isArray(scan.points)) {
      scanCloud.visible = false;
      return;
    }
    const coordinates = [];
    // The rover group already applies DISPLAY_SCALE to its children.
    // Keep LaserScan coordinates in metres here to avoid double-scaling.
    const scale = 1.0;
    for (const point of scan.points) {
      if (!Array.isArray(point) || point.length !== 2 || !point.every(Number.isFinite)) continue;
      coordinates.push(point[0] * scale, .015, point[1] * scale);
    }
    scanGeometry.setAttribute('position', new THREE.Float32BufferAttribute(coordinates, 3));
    scanGeometry.computeBoundingSphere();
    scanCloud.visible = coordinates.length >= 6;
  }
  updateLiveLidar(LIVE_ODOMETRY.lidar || {});

  const clock = new THREE.Clock();
  function resize(){
    const w=host.clientWidth,h=host.clientHeight;
    camera.aspect=w/h;camera.updateProjectionMatrix();renderer.setSize(w,h,false);
  }
  new ResizeObserver(resize).observe(host);
  function updateVehiclePose(robot, state, laneZ){
    if (!state || !['LIVE','STALE'].includes(state.status)) return;
    if (![state.position_x_m,state.position_y_m,state.yaw_rad].every(Number.isFinite)) return;
    const scale = LIVE_ODOMETRY.display_scale || 0.45;
    const targetX = -.8 + state.position_x_m * scale;
    const targetZ = laneZ + state.position_y_m * scale;
    robot.position.x += (targetX - robot.position.x) * .16;
    robot.position.z += (targetZ - robot.position.z) * .16;
    const targetYaw = -state.yaw_rad;
    const yawDelta = Math.atan2(Math.sin(targetYaw - robot.rotation.y), Math.cos(targetYaw - robot.rotation.y));
    robot.rotation.y += yawDelta * .16;
  }

  function setVehicleReadout(key, state){
    const stateEl = document.getElementById(key + '-state');
    const dataEl = document.getElementById(key + '-data');
    const lamp = document.getElementById(key + '-lamp');
    const live = state && state.status === 'LIVE';
    const stale = state && state.status === 'STALE';
    if (lamp) lamp.className = 'lamp' + (live ? '' : stale ? ' stale' : ' off');
    if (!state || (!live && !stale)){
      if (stateEl) stateEl.textContent = 'NO CURRENT ODOMETRY';
      if (dataEl) dataEl.textContent = (state && state.error) ? state.error : 'No valid sample received';
      return;
    }
    const prefix = live ? 'LIVE' : 'STALE · LAST KNOWN';
    if (stateEl) stateEl.textContent = prefix + ' · ' + state.motion_state;
    if (dataEl){
      dataEl.textContent = 'X ' + state.position_x_m.toFixed(3) + ' m · Y ' + state.position_y_m.toFixed(3) + ' m · Vx ' + state.linear_x_mps.toFixed(3) + ' m/s · ωz ' + state.angular_z_radps.toFixed(3) + ' rad/s';
    }
  }

  function updateExplanation(){
    const b = LIVE_ODOMETRY.blue || {};
    const blueLive = b.status === 'LIVE';
    const pill = document.getElementById('connection-pill');
    const summary = document.getElementById('connection-detail');
    const perception = document.getElementById('perception-state');
    const lidar = LIVE_ODOMETRY.lidar || {};
    const note = document.querySelector('#bottom .note');
    if (pill) pill.textContent = blueLive ? 'BLUE ROBOT ODOMETRY LIVE' : 'NO FRESH BLUE ROBOT ODOMETRY';
    if (summary) summary.textContent = 'Blue robot: ' + (b.status || 'UNAVAILABLE');
    if (perception) {
      if (lidar.status === 'LIVE') {
        const nearest = lidar.min_range_m == null ? 'no finite returns' : 'nearest ' + lidar.min_range_m.toFixed(2) + ' m';
        perception.textContent = 'LIVE · ' + lidar.valid_points + '/' + lidar.sample_count + ' returns · ' + nearest;
      } else {
        perception.textContent = 'LiDAR ' + (lidar.status || 'UNAVAILABLE') + ' · ' + (lidar.error || 'No current scan received');
      }
    }
    if (note){
      if (b.status === 'LIVE') {
        note.textContent = 'BLUE ROBOT: ' + b.motion_state + ' — ' + b.motion_explanation + ' Pose and velocity are from the latest nav_msgs/Odometry sample.';
      } else if (b.status === 'STALE') {
        note.textContent = 'BLUE ROBOT: showing the last valid odometry pose; the latest sample could not be collected.';
      } else {
        note.textContent = 'BLUE ROBOT: no valid odometry sample; no motion is inferred.';
      }
    }
  }

  // ROBOFIX_TRAJECTORY_V3: draw the path from measured odometry history.
  const trajectoryLines = {};
  const trajectoryMarkers = {};
  function drawMeasuredTrajectory(key, color, laneZ){
    if (trajectoryLines[key]) {
      scene.remove(trajectoryLines[key]);
      trajectoryLines[key].geometry.dispose();
      trajectoryLines[key].material.dispose();
      delete trajectoryLines[key];
    }
    if (trajectoryMarkers[key]) {
      scene.remove(trajectoryMarkers[key]);
      trajectoryMarkers[key].geometry.dispose();
      trajectoryMarkers[key].material.dispose();
      delete trajectoryMarkers[key];
    }
    const samples = (LIVE_ODOMETRY.trajectories || {})[key] || [];
    if (samples.length < 2) return;
    const scale = LIVE_ODOMETRY.display_scale || DISPLAY_SCALE;
    const points = samples.map(([x,y]) => new THREE.Vector3(-.8 + x*scale, .245, laneZ + y*scale));
    const geometry = new THREE.BufferGeometry().setFromPoints(points);
    const material = new THREE.LineBasicMaterial({color, transparent:true, opacity:.82});
    const line = new THREE.Line(geometry, material);
    scene.add(line);
    trajectoryLines[key] = line;
    const marker = new THREE.Mesh(
      new THREE.SphereGeometry(.045, 12, 10),
      new THREE.MeshBasicMaterial({color})
    );
    marker.position.copy(points[points.length - 1]);
    scene.add(marker);
    trajectoryMarkers[key] = marker;
  }

  // Streamlit sends new ROS snapshots to this same iframe. Keep the renderer,
  // camera, controls, materials and robot instance alive between updates.
  window.updateRoboFixSnapshot = function(snapshot){
    LIVE_ODOMETRY = snapshot || {};
    updateLiveLidar(LIVE_ODOMETRY.lidar || {});
    drawMeasuredTrajectory('blue', 0x39baff, -1.0);
  };
  window.updateRoboFixSnapshot(LIVE_ODOMETRY);

  function animate(){
    requestAnimationFrame(animate);
    const t=clock.getElapsedTime();
    const blueState = LIVE_ODOMETRY.blue || {};
    updateVehiclePose(rover, blueState, -1.0);
    setVehicleReadout('blue', blueState);
    updateExplanation();
    // Robot pose and LiDAR returns are sensor-driven; only ambient particles are decorative.
    particles.rotation.y=t*.008;
    controls.update();renderer.render(scene,camera);
  }
  animate();
  window.addEventListener('resize',resize);
} catch (error) {
  console.error('RoboFix 3D scene failed to initialize:', error);
  document.getElementById('fallback').style.display='flex';
}
</script>
</body>
</html>
"""


def _render_scene_snapshot(snapshot):
    # The custom component keeps one WebGL context alive. New telemetry arrives
    # as component arguments and updates the existing scene instead of reloading
    # the HTML iframe (which used to reset the rover, camera and lighting every 2s).
    _SCENE_COMPONENT(
        snapshot=snapshot,
        key="robofix_persistent_3d_scene_v1",
        default=None,
    )


@st.fragment(run_every="2s")
def _render_live_scene_fragment():
    """Poll one coherent ROS snapshot and update persistent visual components."""
    mapping = collect_live_mapping()
    snapshot = dict(mapping) if isinstance(mapping, dict) else {
        "status": "UNAVAILABLE", "error": "The live ROS snapshot is unavailable."
    }

    # A new monitor session represents a new map/odometry epoch. Do not
    # connect the previous world trajectory to the new one.
    session_id = snapshot.get("session_id")
    if session_id and session_id != st.session_state.get("robofix_snapshot_session"):
        for key in ("robofix_last_blue_odometry", "robofix_last_lidar",
                    "robofix_blue_trajectory_v3", "robofix_live_map_trajectory_v1"):
            st.session_state.pop(key, None)
        st.session_state["robofix_snapshot_session"] = session_id

    # The same ROS snapshot already contains odometry, so do not spawn an
    # additional `ros2 topic echo` subprocess just for the 3D robot.
    odom = snapshot.get("odom")
    snapshot_fresh = snapshot.get("status") == "LIVE"
    odometry_key = "robofix_last_blue_odometry"
    if snapshot_fresh and isinstance(odom, dict) and all(
        isinstance(odom.get(field), (int, float))
        for field in ("x", "y", "yaw", "linear", "angular")
    ):
        linear = float(odom["linear"])
        angular = float(odom["angular"])
        threshold = 0.02
        if abs(linear) < threshold and abs(angular) < threshold:
            motion_state = "STATIONARY"
            explanation = "Measured forward and angular velocities are both close to zero."
        elif abs(angular) >= threshold and abs(linear) < threshold:
            motion_state = "TURNING"
            explanation = "Measured angular velocity indicates rotation with little forward motion."
        elif abs(angular) >= threshold:
            motion_state = "MOVING_AND_TURNING"
            explanation = "Measured forward and angular velocities indicate translation and rotation."
        else:
            motion_state = "MOVING"
            explanation = "Measured forward velocity indicates translation; angular velocity is small."
        blue_state = {
            "status": "LIVE",
            "position_x_m": float(odom["x"]),
            "position_y_m": float(odom["y"]),
            "yaw_rad": float(odom["yaw"]),
            "linear_x_mps": linear,
            "angular_z_radps": angular,
            "motion_state": motion_state,
            "motion_explanation": explanation,
            "classification_threshold": threshold,
        }
        st.session_state[odometry_key] = blue_state
    else:
        previous = st.session_state.get(odometry_key)
        if previous:
            blue_state = dict(previous)
            blue_state["status"] = "STALE"
            blue_state["error"] = "Latest coherent ROS snapshot did not include fresh odometry."
        else:
            blue_state = {"status": "UNAVAILABLE", "error": snapshot.get("error", "No odometry sample received.")}
    snapshot["blue"] = blue_state
    snapshot["display_scale"] = 0.45

    # LiDAR is taken from the same message bundle as the occupancy grid.
    scan = snapshot.get("scan")
    lidar_key = "robofix_last_lidar"
    if snapshot_fresh and isinstance(scan, dict) and isinstance(scan.get("points"), list):
        lidar = {
            "status": "LIVE",
            "frame": scan.get("frame"),
            "points": scan.get("points", []),
            "sample_count": int(scan.get("sample_count", 0)),
            "valid_points": int(scan.get("valid_count", 0)),
            "min_range_m": scan.get("nearest_m"),
        }
        st.session_state[lidar_key] = lidar
    else:
        previous_lidar = st.session_state.get(lidar_key)
        if previous_lidar:
            lidar = dict(previous_lidar)
            lidar["status"] = "STALE"
            lidar["error"] = "Latest coherent ROS snapshot did not include a fresh LiDAR scan."
        else:
            lidar = {"status": "UNAVAILABLE", "error": snapshot.get("error", "No LiDAR sample received.")}
    snapshot["lidar"] = lidar
    snapshot["perception"] = {
        "available": lidar.get("status") == "LIVE",
        "explanation": (
            f"{lidar.get('valid_points', 0)} of {lidar.get('sample_count', 0)} live LaserScan returns."
            if lidar.get("status") == "LIVE" else lidar.get("error", "No current LiDAR scan.")
        ),
    }

    # Keep the measured odometry path in session state while preserving a
    # single robot display coordinate scale that matches the arena geometry.
    snapshot["trajectories"] = {}
    history_key = "robofix_blue_trajectory_v3"
    history = list(st.session_state.get(history_key, []))
    if blue_state.get("status") == "LIVE":
        point = [blue_state["position_x_m"], blue_state["position_y_m"]]
        if not history or (abs(point[0] - history[-1][0]) + abs(point[1] - history[-1][1])) >= 0.002:
            history.append(point)
        history = history[-240:]
        st.session_state[history_key] = history
    snapshot["trajectories"]["blue"] = history

    map_history_key = "robofix_live_map_trajectory_v1"
    map_history = list(st.session_state.get(map_history_key, []))
    robot_map_pose = snapshot.get("robot")
    if snapshot_fresh and isinstance(robot_map_pose, dict):
        point = [float(robot_map_pose["x"]), float(robot_map_pose["y"])]
        if not map_history or (abs(point[0] - map_history[-1][0]) + abs(point[1] - map_history[-1][1])) >= 0.025:
            map_history.append(point)
        map_history = map_history[-500:]
        st.session_state[map_history_key] = map_history

    scene_col, map_col = st.columns([1.12, 1.0], gap="medium")
    with scene_col:
        st.markdown("#### Warehouse V2 digital twin")
        _render_scene_snapshot(snapshot)
    with map_col:
        st.markdown("#### Live perception & mapping")
        render_mapping_display(snapshot, map_history)


def render_robofix_scene():
    st.markdown(DASHBOARD_CSS, unsafe_allow_html=True)
    _render_live_scene_fragment()
