// Build from this directory with Node.js 18+:
// node build.cjs
// Body of createReview(T, media). Dimensions in mm. Y up, motor shaft along +Z.
// Front flange plane is Z = 38 mm; body spans Z = -38 .. +38 mm (76 mm), D-shaft extends +22 mm to Z = 60 mm.
const pi = Math.PI, tau = 2 * pi, parts = [];

const metal = (color, metalness = 0.72, roughness = 0.30) => new T.MeshStandardMaterial({ color, metalness, roughness });
const plastic = color => metal(color, 0.08, 0.46);

const steel = metal('#cfd8e3', 0.92, 0.21);
const iron = metal('#9aa9b8', 0.86, 0.34);
const alloy = metal('#b8c4d2', 0.76, 0.30);
const bright = metal('#e2e8f0', 0.88, 0.22);
const graphite = metal('#232d38', 0.62, 0.38);
const enamel = metal('#2d3c4a', 0.52, 0.36);
const dark = metal('#141c24', 0.36, 0.44);
const black = plastic('#111821');
const tin = metal('#8e9ca9', 0.78, 0.30);
const coreSteel = metal('#506274', 0.84, 0.30);
const gold = metal('#f0b443', 0.74, 0.24);
const copper = metal('#dc651c', 0.86, 0.25);
const brightCu = metal('#f5923d', 0.82, 0.24);
const brass = metal('#d4a052', 0.72, 0.26);
const cutEdge = metal('#f28738', 0.44, 0.38);
const solder = metal('#086b52', 0.20, 0.44);
const ivory = plastic('#eae8de');
const northRed = metal('#dd3f2e', 0.38, 0.32);
const southBlue = metal('#2563cc', 0.42, 0.34);
const ink = plastic('#2c343e');
const accent = metal('#0f766e', 0.48, 0.28);
const green = plastic('#078e65');
const orange = plastic('#f97316');

const X = 42, boardX = -46, boardY = -12, axis = [X, 0, 0], deck = [boardX, boardY, 0], origin = [0, 0, 0];

function attach(parent, child, x = 0, y = 0, z = 0) {
  child.position.set(x, y, z);
  parent.add(child);
  return child;
}
function part(id, name, home, anchor, spread, detail, shell = false) {
  const object = new T.Group();
  object.name = id;
  object.position.set(...home);
  parts.push({ id, name, object, detail, shell, anchor, spread });
  return object;
}
const group = (p, ...xyz) => attach(p, new T.Group(), ...xyz);
const mesh = (p, m, geo, ...xyz) => attach(p, new T.Mesh(geo, m), ...xyz);
const box = (p, m, x, y, z, w, h, d) => mesh(p, m, new T.BoxGeometry(w, h, d), x, y, z);
function post(p, m, x, y, z, r, h, n = 36) {
  return mesh(p, m, new T.CylinderGeometry(r, r, h, n), x, y + h / 2, z);
}
function cylZ(p, m, x, y, z, r, d, n = 36) {
  const o = mesh(p, m, new T.CylinderGeometry(r, r, d, n), x, y, z);
  o.rotation.x = pi / 2;
  return o;
}
function lathe(p, m, profile, x = 0, y = 0, n = 80) {
  const points = profile.map(q => new T.Vector2(...q));
  return mesh(p, m, new T.LatheGeometry(points, n).rotateX(pi / 2), x, y, 0);
}
function ring(p, m, ri, ro, z0, z1, x = 0, y = 0, b = 0, n = 64) {
  const path = [[ri, z0], [ro - b, z0]];
  if (b) path.push([ro, z0 + b], [ro, z1 - b]);
  path.push([ro - b, z1], [ri, z1], [ri, z0]);
  return lathe(p, m, path, x, y, n);
}
function bore(shape, x, y, r) {
  shape.holes.push(new T.Path().absarc(x, y, r, 0, tau, true));
}
function stadiumHole(shape, cx, cy, len, w) {
  const r = w / 2, s = Math.max(0, (len - w) / 2), h = new T.Path();
  h.absarc(cx - s, cy, r, pi / 2, pi * 1.5, false);
  h.absarc(cx + s, cy, r, -pi / 2, pi / 2, false);
  h.closePath();
  shape.holes.push(h);
}
function plate(w, h, c) {
  const x = w / 2, y = h / 2;
  return new T.Shape([
    [-x + c, -y], [x - c, -y], [x, -y + c], [x, y - c],
    [x - c, y], [-x + c, y], [-x, y - c], [-x, -y + c]
  ].map(q => new T.Vector2(...q)));
}
// 270-degree cutaway chamfered square (removes -X, +Y quadrant so cutaway faces default left-front camera)
function cutPlate(w, c, rIn) {
  const h = w / 2, s = new T.Shape();
  s.moveTo(-h, 0);
  s.lineTo(-h, -h + c);
  s.lineTo(-h + c, -h);
  s.lineTo(h - c, -h);
  s.lineTo(h, -h + c);
  s.lineTo(h, h - c);
  s.lineTo(h - c, h);
  s.lineTo(0, h);
  s.lineTo(0, rIn);
  s.absarc(0, 0, rIn, pi / 2, -pi, true);
  s.lineTo(-h, 0);
  s.closePath();
  return s;
}
function extrusion(shape, depth, b = 0) {
  return new T.ExtrudeGeometry(shape, {
    depth: Math.max(0.05, depth - 2 * b),
    curveSegments: 24,
    bevelEnabled: b > 0,
    bevelSize: b,
    bevelThickness: b,
    bevelSegments: 2
  }).translate(0, 0, b);
}
function arcRing(p, m, ri, ro, z0, z1, a = 0, b = tau, bev = 0.14) {
  const sh = new T.Shape();
  sh.absarc(0, 0, ro, a, b, false);
  if (b - a >= tau - 1e-4) {
    sh.closePath();
    if (ri > 0) bore(sh, 0, 0, ri);
  } else {
    sh.lineTo(ri * Math.cos(b), ri * Math.sin(b));
    sh.absarc(0, 0, ri, b, a, true);
    sh.closePath();
  }
  return mesh(p, m, extrusion(sh, z1 - z0, bev), 0, 0, z0);
}
function tube(p, m, points, r, steps = 44) {
  const curve = new T.CatmullRomCurve3(points.map(v => new T.Vector3(...v)));
  return mesh(p, m, new T.TubeGeometry(curve, steps, r, 10, false));
}
function texture(w, h, draw) {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  draw(c.getContext('2d'), w, h);
  const map = new T.CanvasTexture(c);
  map.colorSpace = T.SRGBColorSpace;
  map.anisotropy = 4;
  return Object.assign(plastic('#ffffff'), { map });
}
function text(p, str, x, y, z, w, h, bg = '#222830', fg = '#ededed', flat = true) {
  const m = texture(512, 128, (c, W, H) => {
    c.fillStyle = bg; c.fillRect(0, 0, W, H);
    c.fillStyle = fg; c.font = 'bold 88px Arial'; c.textAlign = 'center';
    c.fillText(str, W / 2, 95, W - 24);
  });
  const label = mesh(p, m, new T.PlaneGeometry(w, h), x, y, z);
  if (flat) label.rotation.x = -pi / 2;
  return label;
}
function screw(p, x, y, z, r = 1.5) {
  post(p, tin, x, y, z, r, 0.72, 24);
  post(p, dark, x, y + 0.72, z, r * 0.52, 0.03, 6);
}
function addBearing(p, zCenter) {
  arcRing(p, steel, 2.8, 4.6, zCenter - 2.2, zCenter + 2.2, 0, tau, 0.12);
  arcRing(p, steel, 7.8, 9.6, zCenter - 2.2, zCenter + 2.2, 0, tau, 0.12);
  arcRing(p, graphite, 4.5, 7.9, zCenter - 1.3, zCenter - 0.7, 0, tau, 0.05);
  const ballGeo = new T.SphereGeometry(1.35, 14, 10);
  for (let i = 0; i < 10; i++) {
    const a = i * tau / 10;
    mesh(p, bright, ballGeo, 6.2 * Math.cos(a), 6.2 * Math.sin(a), zCenter + 0.3);
  }
}

// =========================================================================
// 42EM64 PMSM (10 high-detail sub-assemblies matching 42EM64 lab model)
// =========================================================================

// 01 Front Flange (42 x 42 mm + 4x M3 bolts + Ø25.1x3 pilot boss + 36-tick dial)
const front = part('front', '42×42 安装法兰', axis, [15.5, 15.5, 38], [0, 0, 34],
  'NEMA 17 标准 42 × 42 mm 方形倒角法兰，4 颗 M3 螺钉按 31 × 31 mm 排布，中心 Ø25.1 × 3 mm 定位止口。', true);
{
  const fl = plate(41.2, 41.2, 4.4);
  bore(fl, 0, 0, 8.2);
  for (const x of [-15.5, 15.5]) for (const y of [-15.5, 15.5]) {
    bore(fl, x, y, 1.6);
    ring(front, dark, 1.4, 1.56, 29.1, 37.8, x, y, 0, 24);
    ring(front, steel, 1.55, 2.3, 37.9, 38.1, x, y, 0, 24);
    // Socket head M3 flange bolts
    cylZ(front, iron, x, y, 35.5, 1.35, 6.8, 16);
    cylZ(front, steel, x, y, 39.2, 2.1, 2.2, 20);
    cylZ(front, dark, x, y, 40.2, 1.1, 0.3, 6);
  }
  mesh(front, enamel, extrusion(fl, 9, 0.36), 0, 0, 29);
  ring(front, alloy, 7.6, 12.55, 38, 41, 0, 0, 0.28);
  ring(front, steel, 7.6, 8.3, 40.95, 41.1);
  for (let i = 0; i < 36; i++) {
    const mark = group(front); mark.rotation.z = i * tau / 36;
    box(mark, i === 0 ? accent : steel, 0, 14.5, 38.08, i % 9 === 0 ? 0.62 : 0.25, i % 9 === 0 ? 2.2 : 1.0, 0.10);
  }
}

// 02 Front Ball Bearing
const bearingF = part('bearingF', '前滚珠轴承', axis, [0, 9, 28], [0, 0, 22],
  '支承 Ø5 mm 输出轴前端，外圈定位于前端法兰轴承室。');
addBearing(bearingF, 28.4);

// 03 42EM64 Square Laminated Housing (Full + 90° Cutaway pair) + Real Nameplate
const shell = part('shell', '42EM64 方形机身', axis, [-20.9, 4, 8], [0, 0, -10],
  '表贴式 PMSM（24 V / 4 A / 64 W / 0.15 N·m / 4 对极）。机身长 76 ± 1 mm，轴伸 22 ± 1 mm；切至「90° 剖切」可观察内部气隙与磁瓦。', true);
const shellFull = group(shell), shellCut = group(shell);
{
  const buildHousing = (target, cut) => {
    const mk = (w, c, rIn) => {
      if (cut) return cutPlate(w, c, rIn);
      const s = plate(w, w, c); bore(s, 0, 0, rIn); return s;
    };
    mesh(target, graphite, extrusion(mk(41.2, 5.4, 18.8), 44.5, 0.22), 0, 0, -16.0);
    const ribGeo = extrusion(mk(41.8, 5.5, 19.6), 0.45, 0);
    for (let i = 0; i < 24; i++) {
      mesh(target, i % 6 === 0 ? iron : coreSteel, ribGeo, 0, 0, -14.8 + i * 1.8);
    }
    mesh(target, accent, extrusion(mk(41.8, 4.5, 18.6), 1.0, 0.1), 0, 0, 28.1);
    mesh(target, enamel, extrusion(mk(41.6, 4.5, 18.4), 11.5, 0.25), 0, 0, -27.5);
  };
  buildHousing(shellFull, false);
  buildHousing(shellCut, true);
  // Orange cutaway section highlight rims on -X (Y=0) and +Y (X=0) sliced planes
  box(shellCut, cutEdge, -19.9, 0, 0.5, 2.2, 0.35, 56.5);
  box(shellCut, cutEdge, 0, 19.9, 0.5, 0.35, 2.2, 56.5);

  // Real 42EM64 nameplate on -X and +X (in cutaway, hide -X nameplate so cutaway opens cleanly toward viewer)
  const npMat = texture(512, 240, (nc) => {
    nc.fillStyle = '#101922'; nc.fillRect(0, 0, 512, 240);
    nc.fillStyle = '#0F766E'; nc.fillRect(0, 0, 18, 240);
    nc.fillStyle = '#F4F8FB'; nc.font = 'bold 76px Arial'; nc.fillText('42EM64', 44, 102);
    nc.fillStyle = '#9FB6C8'; nc.font = '600 34px Arial'; nc.fillText('PMSM · 24V 4A 64W', 44, 158);
    nc.fillStyle = '#7791A6'; nc.font = '500 28px Arial'; nc.fillText('4000 rpm · 0.15 N·m · 4P', 44, 206);
  });
  const npGeo = new T.PlaneGeometry(29, 13.6);
  const npLeftF = mesh(shellFull, npMat, npGeo, -21.05, 0, 6.2); npLeftF.rotation.y = -pi / 2;
  const npRightF = mesh(shellFull, npMat, npGeo, 21.05, 0, 6.2); npRightF.rotation.y = pi / 2;
  const npRightC = mesh(shellCut, npMat, npGeo, 21.05, 0, 6.2); npRightC.rotation.y = pi / 2;
}

// 04 12-Slot Stator Core & Copper Windings (Full + 90° Cutaway pair removing -X, +Y quadrant)
const stator = part('stator', '12槽定子与绕组', axis, [-14, 8, 6], [0, 0, -28],
  '12 槽硅钢定子铁芯与铜漆包线集中绕组（教学示意结构）。实板辨识有效电阻 R_eff = 0.317 Ω，有效电感 L_eff ≈ 350 µH，死区压降 V_dead = 0.29 V。');
const statorFull = group(stator), statorCut = group(stator);
{
  const z0 = -13.6, z1 = 24.6;
  arcRing(statorFull, iron, 16.8, 18.8, z0, z1, 0, tau, 0.15);
  arcRing(statorCut, iron, 16.8, 18.8, z0, z1, pi, tau + pi / 2, 0.15);
  for (const u of [pi / 2, pi]) {
    const rim = box(statorCut, cutEdge, 17.8 * Math.cos(u), 17.8 * Math.sin(u), (z0 + z1) / 2, 2.2, 0.32, z1 - z0);
    rim.rotation.z = u;
  }
  // Build one tooth + continuous wound copper wire coils
  const toothProto = new T.Group();
  arcRing(toothProto, steel, 11.8, 12.9, z0, z1, -0.21, 0.21, 0.08);
  arcRing(toothProto, iron, 12.6, 17.0, z0, z1, -0.075, 0.075, 0.08);
  arcRing(toothProto, black, 13.2, 16.5, z0 - 0.4, z1 + 0.4, -0.15, 0.15, 0.06);
  const coilPts = [];
  for (const [y0, zc, base] of [[1.8, 19.6, 0], [-1.8, 19.6, 90], [-1.8, -19.6, 180], [1.8, -19.6, 270]]) {
    for (let k = 0; k <= 5; k++) {
      const a = (base + 90 * k / 5) * pi / 180;
      coilPts.push(new T.Vector3(0, y0 + 1.1 * Math.cos(a), 5.5 + zc + 1.2 * Math.sin(a)));
    }
  }
  const wireGeo = new T.TubeGeometry(new T.CatmullRomCurve3(coilPts, true), 48, 0.34, 7, true);
  for (let i = 0; i < 6; i++) {
    mesh(toothProto, i % 2 ? copper : brightCu, wireGeo, 13.2 + i * 0.56, 0, 0);
  }
  for (let k = 0; k < 12; k++) {
    const a = k * tau / 12;
    const tF = toothProto.clone(); tF.rotation.z = a; statorFull.add(tF);
    // Keep teeth outside (-X, +Y) quadrant (exclude k = 4, 5)
    if (k < 4 || k > 5) {
      const tC = toothProto.clone(); tC.rotation.z = a; statorCut.add(tC);
    }
  }
}

// 05 Ø5 x 22 mm D-Shaft & 8-Pole Surface-Mounted Permanent Magnet Rotor
const shaft = part('shaft', 'Ø5 D型轴与8极转子', axis, [0, 0, 58], [0, 0, 10],
  'Ø5 × 22 mm 带 D 型防滑切平面的输出轴与 4 对极表贴永磁转子（8 块红 N / 蓝 S 弧形磁瓦）。金色零位线与轴尾径向磁铁严格同步旋转。');
const rotor = group(shaft);
{
  // Inner shaft segment
  cylZ(rotor, steel, 0, 0, 5.0, 2.5, 64.0, 36);
  // Front D-flat shaft extension (Z = 37 .. 60 mm)
  const dShape = new T.Shape();
  const rS = 2.5, yFlat = 2.0, angFlat = Math.asin(yFlat / rS);
  dShape.absarc(0, 0, rS, pi - angFlat, tau + angFlat, false);
  dShape.closePath();
  mesh(rotor, bright, extrusion(dShape, 23.0, 0.14), 0, 0, 37.0);
  // Teal stripe on D-flat & gold mechanical zero reference bar on rotor face
  box(rotor, accent, 0, 2.04, 49.0, 2.4, 0.18, 17.5);
  arcRing(rotor, coreSteel, 2.5, 8.8, -13.5, 24.5, 0, tau, 0.25);
  for (let k = 0; k < 8; k++) {
    const a = k * tau / 8;
    arcRing(rotor, k % 2 ? southBlue : northRed, 9.0, 11.2, -13.2, 24.2, a - 0.365, a + 0.365, 0.16);
  }
  arcRing(rotor, gold, 3.8, 10.8, 24.4, 24.8, -0.048, 0.048, 0.04);
}

// 06 Rear Endbell & Rear Bearing
const rearBell = part('rearBell', '后端盖与后轴承', axis, [-18, 7, -23], [0, 0, -46],
  '42 × 42 mm 后端盖与后滚珠轴承，支承转轴尾端伸入编码器腔室。', true);
{
  const rb = plate(41.2, 41.2, 4.4);
  bore(rb, 0, 0, 9.4);
  mesh(rearBell, enamel, extrusion(rb, 4.8, 0.24), 0, 0, -25.4);
  addBearing(rearBell, -23.0);
}

// 07 Shaft-Tail Radial Magnet (Ø6.4 mm)
const magnet = part('magnet', '轴尾径向磁铁', axis, [0, 2, -29], [0, 0, -62],
  'Ø6.4 mm 二极径向充磁小磁铁，随转子同步旋转，供 KTH7823 非接触感应绝对电角度。');
const magnetDisc = group(magnet);
{
  cylZ(magnetDisc, steel, 0, 0, -27.5, 2.5, 1.6, 24);
  arcRing(magnetDisc, northRed, 0, 3.3, -30.1, -28.0, 0, pi, 0.08);
  arcRing(magnetDisc, southBlue, 0, 3.3, -30.1, -28.0, pi, tau, 0.08);
}

// 08 KTH7823-N Magnetic Encoder PCB
const encoder = part('encoder', 'KTH7823 编码板', axis, [0, 0, -32], [0, 0, -76],
  '同芯片双路径磁编码器：上电经 SPI1 读 16-bit 绝对角种子对齐电零位（实测零位 617），运行期交 TIM4 四倍频计 1024 线 ABZ（4096 CPR）。');
{
  arcRing(encoder, solder, 0, 16.6, -33.2, -31.8, 0, tau, 0.06);
  arcRing(encoder, gold, 15.6, 16.2, -31.8, -31.65, 0, tau, 0.02);
  box(encoder, ink, 0, 0, -31.2, 5.2, 5.2, 1.1);
  text(encoder, '7823', 0, 0, -30.62, 4.7, 1.55, '#2c343e', '#eef4ff', false);
  for (const side of [-1, 1]) for (let i = -3; i <= 3; i++) {
    box(encoder, steel, side * 2.8, i * 0.62, -31.45, 0.65, 0.30, 0.34);
  }
  for (let i = 0; i < 10; i++) {
    const a = i * tau / 10;
    if (Math.abs(Math.cos(a) + 1) < 0.25) continue;
    const pad = group(encoder); pad.rotation.z = a;
    box(pad, gold, 0, 13.0, -31.72, 1.4, 2.0, 0.14);
    box(pad, i % 2 ? ink : tin, 0, 9.4, -31.45, 1.8, 1.1, 0.62);
  }
  box(encoder, ivory, -11.6, 0, -34.2, 3.8, 10.2, 2.6);
  for (let j = -3; j <= 3; j++) box(encoder, gold, -11.6, j * 1.2, -34.8, 1.0, 0.6, 1.8);
}

// 09 Square Rear Encoder Cap
const back = part('back', '方形编码器后盖', axis, [-18, 9, -37], [0, 0, -92],
  '42 × 42 mm 黑色方形保护后盖与 4 颗螺钉，封装保护 KTH7823 编码板与轴尾径向磁铁。', true);
{
  const capW = plate(41.6, 41.6, 4.4); bore(capW, 0, 0, 18.4);
  mesh(back, enamel, extrusion(capW, 8.2, 0.28), 0, 0, -36.2);
  mesh(back, graphite, extrusion(plate(41.2, 41.2, 4.4), 2.2, 0.32), 0, 0, -38.4);
  for (const x of [-15, 15]) for (const y of [-15, 15]) {
    cylZ(back, steel, x, y, -38.6, 1.9, 0.7, 20);
    cylZ(back, dark, x, y, -38.98, 0.95, 0.2, 6);
  }
}

// =========================================================================
// Optional Attachments: Handwheel & v2.0 80 mm No-Drill Calibration Rig
// =========================================================================
const wheel = part('wheel', 'Ø40 铝合金手轮', axis, [0, 0, 56], [0, 0, 68],
  'Ø40 mm 铝合金手轮（Ø5 轴孔，估算组合惯量 ≈ 3.5×10⁻⁵ kg·m²；v1.0 实测为裸轴工况）。');
const dial = group(wheel);
{
  ring(dial, alloy, 2.5, 8.0, 43, 58, 0, 0, 0.45);
  ring(dial, steel, 8.0, 20.0, 49, 56, 0, 0, 0.55);
  ring(dial, graphite, 15.5, 18.9, 56, 56.12);
  for (let i = 0; i < 60; i++) {
    const tick = group(dial); tick.rotation.z = i * tau / 60;
    box(tick, bright, 0, 17.4, 56.16, 0.24, i % 5 ? 1.15 : 2.25, 0.08);
  }
  box(dial, accent, 0, 11.5, 56.18, 1.8, 7.0, 0.16);
}

const calFlange = part('calFlange', 'Ø5 刚性钢法兰', axis, [0, 10, 51], [0, 0, 50],
  'v2.0 标定规划件：底盘 Ø22×2 mm（16 mm 对孔）、凸台 Ø10×8 mm、两颗 M3 顶丝互成 90° 锁紧 Ø5 D 轴。');
const calFlangeSpin = group(calFlange);
{
  const th39 = 39 * pi / 180, c39 = Math.cos(th39), s39 = Math.sin(th39);
  const disk = new T.Shape(); disk.absarc(0, 0, 11, 0, tau, false);
  bore(disk, 0, 0, 2.5);
  for (const [bx, by] of [[8 * c39, 8 * s39], [-8 * c39, -8 * s39], [-8 * s39, 8 * c39], [8 * s39, -8 * c39]]) {
    bore(disk, bx, by, 1.55);
  }
  mesh(calFlangeSpin, steel, extrusion(disk, 2, 0.15), 0, 0, 47);
  ring(calFlangeSpin, alloy, 2.5, 5, 49, 57, 0, 0, 0.22);
  for (const rot of [0, -pi / 2]) {
    const holder = group(calFlangeSpin, 0, 0, 53); holder.rotation.z = rot;
    post(holder, dark, 0, 4.8, 0, 1.45, 1.8, 16);
  }
}

const calArm = part('calArm', '80 mm 免打孔摆臂', axis, [44, 0, 58.5], [0, 0, 76],
  'v2.0 标定规划件：20×120×2 mm 铝合金长孔摆臂（0.1 g 秤实称 9.4 g），法兰偏转 39° 用 2 颗对角 M3×10 直接穿双槽锁紧，末端挂孔力臂 L = 80 mm。');
const calArmSpin = group(calArm);
{
  const armShape = new T.Shape();
  armShape.moveTo(-20, -10); armShape.lineTo(80, -10); armShape.absarc(80, 0, 10, -pi / 2, pi / 2, false);
  armShape.lineTo(-20, 10); armShape.absarc(-20, 0, 10, pi / 2, pi * 1.5, false);
  for (const cx of [-20, 30, 80]) bore(armShape, cx, 0, 2.0);
  for (const cx of [-4.8, 15.2, 45.1, 65.1]) stadiumHole(armShape, cx, 5.0, 13.5, 4.0);
  for (const cx of [4.6, 55.5]) stadiumHole(armShape, cx, -5.0, 34.4, 4.0);
  mesh(calArmSpin, bright, extrusion(armShape, 2, 0.18), 0, 0, 57);
  const th39 = 39 * pi / 180, c39 = Math.cos(th39), s39 = Math.sin(th39);
  for (const [bx, by] of [[-8 * c39, 8 * s39], [8 * c39, -8 * s39]]) {
    ring(calArmSpin, steel, 0, 1.48, 46, 59, bx, by, 0, 20);
    ring(calArmSpin, bright, 0, 3.2, 59, 60.3, bx, by, 0.2, 24);
    ring(calArmSpin, tin, 1.5, 2.9, 45.2, 47, bx, by, 0, 6);
  }
  ring(calArmSpin, orange, 2.05, 3.4, 59, 59.5, 80, 0, 0, 24);
  ring(calArmSpin, steel, 0, 1.45, 56.5, 64.5, 80, 0, 0, 20);
  ring(calArmSpin, tin, 1.45, 2.7, 61.5, 63.5, 80, 0, 0, 6);
}

const calWeight = part('calWeight', '50.1 g 标定钩码', axis, [80, -22, 60.5], [0, -18, 96],
  'v2.0 标定规划件：实称 50.1 g 黄铜钩码，垂挂于 L = 80 mm 挂销处并始终沿重力方向（−Y）下垂。');
const calWeightHang = group(calWeight, 80, 0, 60.5);
{
  tube(calWeightHang, steel, [[0, 1.6, 0], [0, -10, 0]], 0.85, 16);
  post(calWeightHang, alloy, 0, -12.5, 0, 2.6, 3, 20);
  post(calWeightHang, brass, 0, -38.5, 0, 11, 26, 40);
  post(calWeightHang, gold, 0, -12.7, 0, 10.6, 0.4, 40);
  const wLabel = text(calWeightHang, '50.1 g', 0, -25.5, 11.15, 12.5, 5.4, '#c69142', '#1c1917', false);
  wLabel.rotation.x = 0;
}

// =========================================================================
// STM32G431 FOC Driver PCB & Harnesses
// =========================================================================
const pcb = part('pcb', 'FOC 驱动板', deck, [-8, 0, 22], [0, -10, 0],
  '估算板框 90 × 52 × 1.6 mm；示意功率级、下桥采样与通信接口分区，不作制板依据。', true);
const feet = part('feet', '铜柱与紧固件', deck, [-41, -4, 22], [0, -24, 0], '四角支撑铜柱（展示用支承）。');
{
  const substrate = plate(90, 52, 2);
  for (const x of [-41, 41]) for (const z of [-22, 22]) {
    bore(substrate, x, z, 1.65);
    post(feet, gold, x, -9, z, 3, 7.4, 6);
    post(feet, tin, x, -1.6, z, 1.4, 1.6);
    post(feet, gold, x, 0, z, 2.96, 0.13);
    screw(feet, x, 0.13, z, 2.27);
  }
  mesh(pcb, solder, extrusion(substrate, 1.6).rotateX(-pi / 2), 0, -1.6, 0);
  const mask = texture(1800, 1040, (c) => {
    c.scale(20, 20); c.translate(45, 26); c.fillStyle = '#05684a'; c.fillRect(-45, -26, 90, 52);
    c.lineWidth = 0.16;
    for (let i = 0; i < 28; i++) {
      const x = -38 + i * 2.54, z = (i * 7 % 15) - 7;
      c.strokeStyle = i % 2 ? '#16845c' : '#03563f';
      c.beginPath(); c.moveTo(x, -21); c.lineTo(x, z); c.lineTo(x + 4, z + 4); c.lineTo(x + 4, 19); c.stroke();
      for (let k = 0; k < 9; k++) {
        const a = x + (k % 3) * 0.5, b = -17 + (k * 5.1 + i * 2.6) % 35;
        c.fillStyle = '#c4bd6c'; c.beginPath(); c.arc(a, b, 0.23, 0, tau); c.fill();
        c.fillStyle = '#123d34'; c.fillRect(a - 0.09, b - 0.09, 0.18, 0.18);
      }
    }
    c.strokeStyle = '#cbe7ce'; c.fillStyle = '#f2f5ea'; c.textAlign = 'center'; c.font = 'bold 1.32px Arial';
    for (const [str, x, z] of [
      ['SWD', -33, -19], ['UART', -24, -19], ['CAN', -15.5, -19], ['SPI', -38, -12], ['ABZ', -38, 9],
      ['PWM', 3, 2], ['GATE', 4, 15], ['DC', 32, -11], ['GND', 33, -4], ['24V', 33, 1],
      ['W', 33, 6], ['V', 33, 11], ['U', 33, 16], ['SIT1050', -14, -8], ['U1', -25, 1]
    ]) c.fillText(str, x, z);
    c.font = 'bold 2.5px Arial'; c.fillText('FOC   /   G431', 16, 23.9);
    for (const [x, z, a, b] of [[-24, 8, 9, 9], [4, 9, 9, 9], [-26, -23, 23, 4], [-43, 0, 3.5, 37], [39, 6, 10, 25]]) {
      c.strokeRect(x - a / 2, z - b / 2, a, b);
    }
    for (const x of [-41, 41]) for (const z of [-22, 22]) {
      c.beginPath(); c.arc(x, z, 3.3, 0, tau); c.stroke(); c.clearRect(x - 2, z - 2, 4, 4);
    }
  });
  mask.alphaTest = 0.5;
  mesh(pcb, mask, new T.PlaneGeometry(89.2, 51.2).rotateX(-pi / 2), 0, 0.02, 0);
}

const controlBoard = part('mcu', 'STM32G431CBU6', deck, [-24, 1, 8], [-4, 10, 0],
  '170 MHz / 10 KB CCMRAM。20 kHz 裸机快环（TRGO2→CCR 峰值 14.51 µs < 23.2 µs），1 kHz 速度与位置串级闭环。');
const power = part('power', '三相功率级与保护', deck, [26, 1.2, 6], [0, 12, 0],
  'FD6288T + 6×BSC0702LS，3×5 mΩ 下桥采样与片内 OPAMP；W 相 COMP1+DAC3（BKF=15）硬件 Break 封波 + 三相软件过流兜底。');
const caps = part('caps', '母线电容与分压', deck, [21, 13, -20], [0, 21, -6],
  '63 V / 100 µF 母线电容；75 kΩ / 3 kΩ 分压比 26.0，实现 18–32 V UVP/OVP 锁存保护。');
const ports = part('ports', '电源与三相端子', deck, [39, 10, 6], [12, 14, 0],
  '24 V 直流输入与 U/V/W 三相功率输出端子。');
const header = part('header', '编码器与调试排针', deck, [-42, 7, -5], [-9, 14, 0],
  '左侧引出 KTH7823 SPI1 + ABZ（PA4 复用 SPI1_CS，禁同时开 DAC1），后侧引出 SWD / USART3 / CAN。');
const can = part('can', 'SIT1050T CAN 收发器', deck, [-14, 1, -13], [-2, 10, -4],
  'SIT1050T 经典 CAN 收发器（500 kbps），板载 120 Ω 终端电阻 R15 焊死；已完成 200 Hz 20 轮定位与三板 100 轮急停实测。');

function chip(p, x, z, w, d, n, sides = 2) {
  box(p, ink, x, 0.69, z, w, 1.25, d);
  for (let j = 0; j < sides; j++) {
    const side = group(p, x, 0, z); side.rotation.y = j * tau / sides;
    for (let i = 0; i < n; i++) box(side, steel, w / 2 + 0.18, 0.28, ((i + 0.5) / n - 0.5) * d, 0.64, 0.4, 0.47 * d / n);
  }
  post(p, tin, x - w * 0.37, 1.32, z - d * 0.36, 0.26, 0.03, 12);
}
chip(controlBoard, -24, 8, 7, 7, 12, 4); text(controlBoard, 'STM32', -24, 1.33, 8, 6.4, 1.7);
chip(power, 4, 9, 5, 8, 10); text(power, 'FD6288', 4, 1.33, 9, 4.7, 1.25);
chip(can, -14, -13, 4, 5, 4);
for (let i = 0; i < 6; i++) chip(power, 26, -7 + i * 5.45, 5.3, 4.6, 4);
for (const z of [-4, 6, 16]) {
  box(power, bright, 14, 0.45, z, 7, 0.82, 3.5);
  box(power, ink, 14, 0.52, z, 4.1, 0.92, 3.55);
  text(power, 'R005', 14, 1, z, 4, 1.4);
}
for (const x of [21, 32]) {
  post(caps, black, x, 0.1, -20, 4.8, 12.7, 48);
  post(caps, tin, x, 1, -20, 4.87, 0.6, 48);
  post(caps, bright, x, 12.8, -20, 4.3, 0.36, 48);
  const score = group(caps, x, 13.18, -20); score.rotation.y = 0.6;
  box(score, tin, 0, 0, 0, 6, 0.04, 0.14); box(score, tin, 0, 0, 0, 0.14, 0.04, 6);
}
for (const x of [-34, -23, -12, -1]) {
  box(pcb, ink, x, 1, 22, 6, 2, 5.8); box(pcb, steel, x, 2.2, 22, 6, 0.4, 5.8);
  post(pcb, black, x, 2.4, 22, 1.78, 1.6);
  text(pcb, x === -1 ? 'RST' : 'K' + (1 + (x + 34) / 11), x, 0.06, 17.6, 4.3, 1.7, '#056345');
}
box(pcb, southBlue, -34, 2.4, -13, 6.2, 4.8, 6.2); screw(pcb, -34, 4.8, -13, 1.75);
for (const x of [-28, -23, -18]) {
  box(pcb, tin, x, 0.25, -6, 2.8, 0.5, 1.7);
  box(pcb, x === -28 ? northRed : green, x, 0.65, -6, 1.8, 0.5, 1.6);
}
const ceramic = plastic('#bc9968');
for (const [x, z, count] of [[-37, -5, 11], [-34, -5, 11], [-14, -5, 12], [-10, -5, 12], [-6, -5, 12], [-2, -5, 12], [20, -9, 15], [9, -8, 5], [15, -9, 4], [2, -23, 9], [6, -23, 9], [10, -23, 5]]) {
  for (let i = 0; i < count; i++) {
    box(pcb, tin, x, 0.31, z + i * 1.95, 2.7, 0.5, 1.08);
    box(pcb, i % 3 ? ceramic : ink, x, 0.39, z + i * 1.95, 1.67, 0.56, 1.12);
  }
}
for (const [x, z] of [[-25, -13], [-5, -16], [10, -12]]) chip(pcb, x, z, 4, 4.5, 4);
const feedbackPins = [-15, -12.46, -9.92, -7.38, -4.84, -2.3, 0.24, 2.78, 5.32];
const canPins = [-16.68, -14.14];
for (const [x, z] of [...Array.from({ length: 14 }, (_, i) => [-42, -15 + 2.54 * i]), ...Array.from({ length: 10 }, (_, i) => [-37 + 2.54 * i, -23])]) {
  box(header, dark, x, 1.3, z, 2.5, 2.5, 2.5);
  box(header, gold, x, 4.5, z, 0.61, 5.6, 0.61);
}
const terminalZ = [-4, 1, 6, 11, 16];
for (const z of terminalZ) {
  box(ports, green, 39.5, 4.7, z, 10.5, 9.4, 4.94);
  box(ports, dark, 44.78, 4, z, 0.12, 3.45, 3.42);
  post(ports, dark, 39, 9.4, z, 1.87, 0.08);
  post(ports, steel, 39, 9.48, z, 1.51, 0.17);
  box(ports, graphite, 39, 9.66, z, 2.75, 0.06, 0.51).rotation.y = 0.45;
}
box(ports, black, 39.6, 5, -12, 10.8, 10, 9);
const jack = group(ports, 45, 5, -12); jack.rotation.y = pi / 2;
ring(jack, ink, 2.8, 4, 0, 0.75); ring(jack, dark, 0, 2.8, 0, 0.1); ring(jack, gold, 0, 1, 0, 0.54);

// Cable harnesses
const phase = part('phase', 'U / V / W 三相线', origin, [13.6, 0, -6], origin, '黄、绿、蓝分别示意 U、V、W 相线连接关系。');
const dc = part('dc', '24 V 直流线', origin, [6, -7, -18], origin, '外部 24 V 限流直流供电输入（电源本体省略）。');
const feedback = part('feedback', 'SPI / ABZ 线束', origin, [-38, -3, -39], origin, '由后盖 KTH7823 引回驱动板排针（同芯片 SPI 启角 + ABZ 测速）。');
const bus = part('bus', 'Classic CAN 500k 总线', origin, [-58.4, 1, -34], origin, '连接至多轴 CAN 500 kbps 主干（支持 0x000 急停与 200 Hz 位置指令）。');
const exit = group(shellFull, -20.8, 0, -22); exit.rotation.y = -pi / 2;
ring(exit, black, 0, 4.3, 0, 1.9, 0, 0, 0.34);
box(back, black, -21, 1, -33, 2, 8, 6);
const terminal = (z) => [boardX + 44.8, boardY + 4, z];
for (const [i, color] of ['#1558d4', '#0eaf62', '#f5b511'].entries()) {
  const z = terminalZ[i + 2], y = -2 + 2 * i;
  tube(phase, plastic(color), [terminal(z), [7, -8, z], [12 + i * 1.5, -5, z - 3], [12 + i * 1.7, y, -12], [17.7, y, -22], [21, y, -22]], 0.91);
}
for (const [i, m] of [black, northRed].entries()) {
  const z = terminalZ[i], x = 5.2 + i * 2.3;
  tube(dc, m, [terminal(z), [x, -8, z], [x + 1, -8, z - 5], [x, -8, -21], [x + 1, -9, -43]], 0.96);
  ring(dc, steel, 0, 0.57, -46, -43, x + 1, -9, 0, 18);
}
for (const [i, z] of feedbackPins.entries()) {
  const x = boardX - 42, d = i - 4;
  box(feedback, black, x, boardY + 6, z, 2.48, 7, 2.48);
  const color = ['#8b5536', '#9847bd', '#2957cb', '#09834b', '#f68921', '#ffd541', '#eeeeec', '#cd2325', '#282c38'][i];
  tube(feedback, plastic(color), [[x, -2.6, z], [x, -0.3, z], [x - 5, 2, z - 3], [-96 - d, 1, -24], [-86, -1, -40 - d], [-38, -3, -39 - d], [2, -2, -38 - d], [15, 0, -33 - d * 0.65], [21, 1, -33 - d * 0.61]], 0.46, 80);
}
for (const [i, pin] of canPins.entries()) {
  const x = boardX + pin, points = [[x, -2.5, -23], [x, 0, -23], [x, 1, -25]];
  box(bus, black, x, boardY + 6, -23, 2.5, 7, 2.5);
  for (let k = 0; k <= 54; k++) {
    const t = k / 54, a = t * 5 * tau + (1 - i) * pi;
    points.push([boardX - 15.41 + 0.63 * Math.cos(a), 1 + Math.sin(a) * 0.63, -27 - 22 * t]);
  }
  tube(bus, i ? ivory : plastic('#1b76c2'), points, 0.56, 110);
}

// Batch repeated meshes in heavy groups using LOCAL transforms (relative to root, avoiding parent double-offset)
function batchGroup(root) {
  root.updateMatrixWorld(true);
  const invRoot = root.matrixWorld.clone().invert();
  const byKey = new Map();
  const children = [];
  root.traverse(o => { if (o.isMesh) children.push(o); });
  if (children.length < 10) return;
  for (const m of children) {
    const k = m.geometry.uuid + '|' + m.material.uuid;
    if (!byKey.has(k)) byKey.set(k, []);
    byKey.get(k).push({ m, localMat: invRoot.clone().multiply(m.matrixWorld) });
  }
  root.clear();
  for (const list of byKey.values()) {
    if (list.length === 1) {
      const one = list[0].m;
      list[0].localMat.decompose(one.position, one.quaternion, one.scale);
      root.add(one);
    } else {
      const inst = new T.InstancedMesh(list[0].m.geometry, list[0].m.material, list.length);
      list.forEach((item, i) => inst.setMatrixAt(i, item.localMat));
      root.add(inst);
    }
  }
}
for (const g of [statorFull, statorCut, shellFull, shellCut, bearingF]) batchGroup(g);

const motor = ['front', 'bearingF', 'shaft', 'wheel', 'stator', 'shell', 'rearBell', 'magnet', 'encoder', 'back'];
const driver = ['pcb', 'feet', 'mcu', 'power', 'caps', 'ports', 'header', 'can'];
const calGroup = ['calFlange', 'calArm', 'calWeight'];
const wires = ['dc', 'phase', 'feedback', 'bus'];

function setRigAngle(deg) {
  const rad = deg * pi / 180;
  for (const o of [rotor, magnetDisc, dial, calFlangeSpin, calArmSpin]) o.rotation.z = rad;
  const hx = 80 * Math.cos(rad), hy = 80 * Math.sin(rad);
  calWeightHang.position.set(hx, hy, 60.5);
  const armPart = parts.find(p => p.id === 'calArm');
  if (armPart) armPart.anchor = [44 * Math.cos(rad), 44 * Math.sin(rad), 58.5];
  const wPart = parts.find(p => p.id === 'calWeight');
  if (wPart) wPart.anchor = [hx, hy - 22, 60.5];
}

const angleControl = {
  label: '机械角', unit: '°', min: 0, max: 360, step: 1, value: 0,
  views: ['assembly', 'motor', 'feedback', 'calibration'],
  set(angle) { setRigAngle(angle); }
};

const views = [
  {
    id: 'assembly', name: '整机台架', title: '单关节 FOC 伺服台架', pose: [-31, 30],
    highlight: (opt, ang) => `20 kHz 快环 14.51 µs · 电流环带宽 604.2 Hz · 电角度 θ_e = ${(ang * 4) % 360}°`,
    description: '左侧为 STM32G431 纯 C FOC 驱动板，右侧为 42EM64 永磁同步电机（升级 D 型轴、前后轴承、12 槽绕组与 90° 实体剖切）。顶部可切「90° 剖切 / 分解」，底部拖动滑块联动转子与磁编。',
    labels: ['mcu', 'power', 'can', 'shell', 'shaft', 'feedback'],
    facts: (opt, angle) => [
      ['主控与快环', 'STM32G431 · 20 kHz (14.51 µs)'],
      ['电流环闭环带宽', '604.2 Hz（相位裕度 83.9°）'],
      ['+1 A 阶跃超调', '3.47%（上升 0.55 ms）'],
      ['速度环 PI / 惯量', 'Kp=0.025 · Ki=0.90 · J=1.68e-5'],
      ['电角度 θ_e（4 对极）', `${(angle * 4) % 360}°（机械角 ${angle}°）`]
    ],
    note: 'v1.0 已完成 24 V 锁轴与裸轴全链路实测（Host 单测 138/138 PASS）。驱动板封装位、线束与内部 12 槽定子为工程教学示意，非生产制板 CAD。'
  },
  {
    id: 'motor', name: '42EM64 剖切拆解', title: '42EM64 电机结构与 90° 实体剖切', pose: [-48, 24], mode: 'explode', parts: motor,
    highlight: () => '实板辨识：R_eff = 0.317 Ω · L_eff ≈ 350 µH · 裸轴阻力 220–250 mA',
    description: '沿 Z 轴展开 42×42 法兰、前轴承、Ø5 D 型轴与 8 极圆弧永磁转子、12 槽铜绕组定子、方形叠片机身、后端盖轴承、轴尾磁铁、KTH7823 编码板与后盖。可切至「90° 剖切」或拖动底部连续分解滑块。',
    labels: ['front', 'bearingF', 'shaft', 'stator', 'shell', 'rearBell', 'magnet', 'encoder', 'back'],
    facts: [
      ['安装法兰 / 孔距', '42 × 42 mm · 4×M3 (31×31)'],
      ['机身长 / D 轴伸出', '76 ± 1 mm / Ø5 × 22 mm'],
      ['实板有效电阻 R_eff', '0.317 Ω（标称 0.23 Ω）'],
      ['实板有效电感 L_eff', '≈ 350 µH（阶跃积分辨识）'],
      ['裸轴齿槽与摩擦', '220–250 mA（J ≈ 1.68×10⁻⁵）']
    ],
    note: '外形尺寸（42×42×76 mm、Ø5×22 mm D 轴）、4 对极、R/L 与 220–250 mA 阻力为实测口径；内部 12 槽定子与滚珠轴承按结构教学建模。'
  },
  {
    id: 'feedback', name: '磁编双反馈', title: 'KTH7823 同芯片双路径测角', pose: [-48, 16], parts: ['encoder', 'magnet', 'back', 'rearBell', 'shaft'], mode: 'explode',
    highlight: () => '上电 SPI1 绝对角对齐电零位 (617) → 运行期 TIM4 四倍频 ABZ (4096 CPR)',
    description: '单一 KTH7823 面向轴尾 Ø6.4 mm 径向二极磁铁：上电读 SPI1 绝对角消除启动盲区，运行期交 TIM4 硬件四倍频计 1024 线 ABZ 差分测速（35.66 Hz 低通）。',
    labels: ['encoder', 'magnet', 'shaft', 'rearBell', 'back'],
    facts: (opt, angle) => [
      ['磁编芯片', 'KTH7823-N（SPI1 + ABZ 同芯片）'],
      ['实测电零位基线', 'BOARD_ENC_ZERO_ABZ = 617'],
      ['增量分辨率 / 分箱', '4096 CPR · 256 箱 (counts>>4)'],
      ['硬件复用红线', 'PA4 复用 SPI1_CS（禁用 DAC1）'],
      ['当前磁极角度', `${angle}°（电角度 ${(angle * 4) % 360}°）`]
    ],
    note: '磁铁气隙与同轴度为示意展示；实测位置环 500 kbps / 200 Hz 下 20 轮往返极差 ≤ 0.008 rad。'
  },
  {
    id: 'driver', name: '功率与保护', title: '三相逆变、采样与硬件封波', pose: [-8, 62], parts: driver,
    highlight: () => 'W 相 COMP1+DAC3 (BKF=15) 硬封波 + 75k/3k (26.0) 18–32 V 锁存',
    description: '左侧为 STM32G431、SPI/ABZ 与 Classic CAN 接口，中部为 FD6288T 栅驱与下桥 5 mΩ 采样，右侧为 6 管三相逆变桥与功率端子。',
    labels: ['mcu', 'power', 'caps', 'can', 'header', 'ports'],
    facts: [
      ['功率级', 'FD6288T + 6 × BSC0702LS'],
      ['电流采样', '3 × 5 mΩ 下桥 + 片内 OPAMP'],
      ['过流保护', 'W 相 COMP1+DAC3 硬封波 (BKF=15)'],
      ['母线分压与锁存', '75 kΩ / 3 kΩ (26.0) · 18–32 V'],
      ['离线验证门禁', 'Host 138/138 PASS · Cppcheck 0 告警']
    ],
    note: '20 kHz 中心对齐 PWM（ARR=4250, DTG=85 ≈ 500 ns MCU 侧）；栅极 Vgs 死区波形与连续带载制动吸能待后续复测。'
  },
  {
    id: 'calibration', name: '力臂标定', title: '80 mm 免打孔力臂标定规划 (v2.0)', pose: [-34, 20],
    parts: ['front', 'shell', 'stator', 'shaft', 'calFlange', 'calArm', 'calWeight'],
    highlight: (opt, ang) => {
      const tauG = 50.1 * 9.80665 * 0.080 * Math.cos(ang * pi / 180);
      return `τ_g(θ) = m·g·L·cos(${ang}°) = ${tauG.toFixed(2)} mN·m（v2.0 规划）`;
    },
    description: 'Ø5 刚性钢法兰偏转 39°，以 2 颗对角 M3×10 穿 20×120 长孔摆臂双槽免打孔锁紧，末端 L = 80 mm 垂挂实称 50.1 g 黄铜钩码。支持切「90° 剖切」同步观察 D 轴转子与重力矩变化。',
    labels: ['shell', 'calFlange', 'calArm', 'calWeight'],
    facts: (opt, angle) => {
      const tauG = 50.1 * 9.80665 * 0.080 * Math.cos(angle * pi / 180);
      return [
        ['标定力臂 L', '80 mm（20×120×2 mm · 实称 9.4 g）'],
        ['钩码实称质量', '50.1 g（0.1 g 电子秤建档）'],
        ['当前重力静力矩', `${tauG.toFixed(2)} mN·m（cos ${angle}°）`],
        ['免打孔锁紧', '法兰转 39° · 2×M3×10 穿双槽'],
        ['当前验证状态', 'v2.0 标定规划 · 待上板实测']
      ];
    },
    note: 'v1.0 已完成 24 V 锁轴与裸轴实测；摆臂 Kt 标定、齿槽摩擦补偿与 20 kHz MIT 阻抗控制属 v2.0 规划待上板实测项。'
  }
];

function onState({ view, mode, explodeRatio = 0, amount }) {
  setRigAngle(Number(amount || 0));

  const cut = mode === 'cutaway';
  shellFull.visible = !cut;
  shellCut.visible = cut;
  statorFull.visible = !cut;
  statorCut.visible = cut;

  if (view.id === 'feedback') {
    back.visible = mode !== 'solid';
  }
  if (view.id === 'calibration') {
    for (const id of calGroup) {
      const p = parts.find(x => x.id === id);
      if (p) p.object.visible = true;
    }
  }

  const exploded = mode === 'explode' && explodeRatio > 0.02;
  for (const p of parts) {
    if (wires.includes(p.id)) p.object.visible = !exploded && !view.parts;
    if (!exploded) continue;
    if (!view.parts && (motor.includes(p.id) || calGroup.includes(p.id))) {
      p.object.position.y = p.home.y + 54 * explodeRatio;
    }
  }
}

return {
  title: 'foc-joint-servo · 单关节伺服台架',
  version: 'v1.0 实测基线',
  unit: 'mm',
  parts,
  views,
  control: angleControl,
  onState,
  options: [
    { name: '裸轴（v1.0 实测）', hidden: ['wheel', 'calFlange', 'calArm', 'calWeight'] },
    { name: '加装手轮', hidden: ['calFlange', 'calArm', 'calWeight'] },
    { name: '力臂标定（v2.0 规划）', hidden: ['wheel'] }
  ]
};
