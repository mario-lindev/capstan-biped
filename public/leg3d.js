/* The CAD leg in real time. site.js feeds it joint angle, motor angle and rope tension from the simulation. */
import * as T from "/vendor/three.js";

const KNEE = -0.220, ANKLE = -0.220, SMALL = 0.010, BIG = 0.080, ROPE_Y = 0.065, ROPE_R = 0.0014;
const PITCH = -0.9;                                  // thigh clamped forward, so the shank swings about straight down
const lean = Math.asin((BIG - SMALL) / -KNEE);

const lin = (r, g, b) => new T.Color().setRGB(r, g, b);          // same linear colours as the Blender materials
const LOOK = {
  link: [[.034, .035, .039], .42, 0], foot: [[.034, .035, .039], .42, 0], drum: [[.80, .155, .016], .42, 0],
  tpu: [[.01, .17, .16], .62, 0], hat: [[.012, .014, .018], .5, 0], stripe: [[.85, .16, .015], .6, 0],
  alu: [[.62, .63, .65], .28, 1], bell: [[.15, .155, .17], .30, 1], steel: [[.6, .6, .61], .18, 1],
  "black steel": [[.13, .13, .145], .28, 1], copper: [[.80, .27, .09], .25, 1], core: [[.30, .30, .31], .45, .9], magnet: [[.6, .6, .62], .2, 1],
};

/* A studio of soft boxes, turned into reflections */
function studio(renderer) {
  const room = new T.Scene(), box = new T.BoxGeometry();
  room.background = lin(.035, .037, .043);
  const add = (size, at, color, power) => {
    const m = new T.Mesh(box, new T.MeshBasicMaterial({ color: lin(...color).multiplyScalar(power), side: T.DoubleSide }));
    m.scale.set(...size); m.position.set(...at); m.lookAt(0, 0, 0); room.add(m);
  };
  add([5, 2.2, .1], [1.5, 2.5, 4.5], [1, .96, .9], 9);           // overhead key
  add([.5, 5, .1], [-5, 1.5, 1], [.62, .78, 1], 12);             // cool strip, left
  add([.45, 5, .1], [5, .5, .8], [1, .82, .62], 14);             // warm strip, right
  add([3, .5, .1], [0, 5, -1.2], [1, .95, .9], 2.5);             // low front fill
  add([6, 1, .1], [0, -5, 2], [.7, .82, 1], 5);                  // back rim
  add([.3, 4, .1], [2.2, 4.6, .6], [1, .97, .93], 13);           // thin strips that run down metal and gloss
  add([.22, 4, .1], [-2.6, 4.2, .4], [.8, .9, 1], 11);
  const map = new T.PMREMGenerator(renderer).fromScene(room, .035).texture;
  return map;
}

/* Twelve-strand braid as a height pattern */
function braid() {
  const c = document.createElement("canvas"); c.width = c.height = 64;
  const g = c.getContext("2d"), img = g.createImageData(64, 64);
  for (let y = 0; y < 64; y++) for (let x = 0; x < 64; x++) {
    const u = x / 64, v = y / 64, a = (u + v) % 1, b = (u - v + 1) % 1, over = (Math.floor(u * 2) + Math.floor(v * 2)) % 2;
    const h = 120 + 120 * Math.abs(Math.sin(Math.PI * 2 * (over ? a : b)));
    img.data.set([h, h, h, 255], (y * 64 + x) * 4);
  }
  g.putImageData(img, 0, 0);
  const t = new T.CanvasTexture(c); t.wrapS = t.wrapT = T.RepeatWrapping; t.anisotropy = 8;
  return t;
}

/* A tube whose centre line can change every frame */
class Rope {
  constructor(count, material, parent) {
    this.n = count; this.sides = 12;
    const v = count * (this.sides + 1), index = [];
    this.pos = new Float32Array(v * 3); this.nor = new Float32Array(v * 3); this.uv = new Float32Array(v * 2);
    for (let i = 0; i < count - 1; i++) for (let j = 0; j < this.sides; j++) {
      const a = i * (this.sides + 1) + j, b = a + this.sides + 1;
      index.push(a, b, a + 1, b, b + 1, a + 1);
    }
    const g = this.geometry = new T.BufferGeometry();
    for (const [name, data, size] of [["position", this.pos, 3], ["normal", this.nor, 3], ["uv", this.uv, 2]]) g.setAttribute(name, new T.BufferAttribute(data, size).setUsage(T.DynamicDrawUsage));
    g.setIndex(index);
    const mesh = new T.Mesh(g, material); mesh.castShadow = mesh.receiveShadow = true; mesh.frustumCulled = false;
    parent.add(mesh);
    this.t = new T.Vector3(); this.u = new T.Vector3(); this.w = new T.Vector3();
  }
  set(points, shift = 0) {
    let length = shift, k = 0, q = 0;
    const { t, u, w, sides } = this;
    for (let i = 0; i < this.n; i++) {
      const p = points[i], a = points[Math.max(0, i - 1)], b = points[Math.min(this.n - 1, i + 1)];
      if (i) length += p.distanceTo(points[i - 1]);
      t.subVectors(b, a).normalize(); u.set(0, 1, 0).addScaledVector(t, -t.y).normalize(); w.crossVectors(t, u);
      for (let j = 0; j <= sides; j++) {
        const s = j / sides * Math.PI * 2, c = Math.cos(s), d = Math.sin(s);
        const x = u.x * c + w.x * d, y = u.y * c + w.y * d, z = u.z * c + w.z * d;
        this.nor[k] = x; this.nor[k + 1] = y; this.nor[k + 2] = z;
        this.pos[k] = p.x + x * ROPE_R; this.pos[k + 1] = p.y + y * ROPE_R; this.pos[k + 2] = p.z + z * ROPE_R; k += 3;
        this.uv[q++] = length / .0052; this.uv[q++] = j / sides * 2;
      }
    }
    for (const name of ["position", "normal", "uv"]) this.geometry.attributes[name].needsUpdate = true;
  }
}

export async function createLeg(canvas, { calm = false, small = false } = {}) {
  const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: true, powerPreference: "high-performance" });
  renderer.toneMapping = T.NeutralToneMapping; renderer.toneMappingExposure = 1.0;
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = T.PCFShadowMap;
  const scene = new T.Scene(), camera = new T.PerspectiveCamera(26, 1, .1, 12);
  camera.up.set(0, 0, 1);
  scene.environment = studio(renderer); scene.environmentIntensity = 1.15;

  const key = new T.SpotLight(0xfff1e0, 26, 0, .34, .7, 2); key.position.set(.9, 1.5, 1.7); key.target.position.set(.1, 0, -.25);
  key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.bias = -.00012; key.shadow.normalBias = .0012; key.shadow.radius = 5;
  key.shadow.camera.near = 1; key.shadow.camera.far = 4;
  const rim = new T.SpotLight(0x9fc2ff, 13, 0, .34, .9, 2); rim.position.set(-1.5, -1.5, .12); rim.target.position.set(.1, 0, .22);
  scene.add(key, key.target, rim, rim.target);

  /* stand and floor */
  const floorZ = -.545, fade = document.createElement("canvas"); fade.width = fade.height = 256;
  const g = fade.getContext("2d"), pool = g.createRadialGradient(128, 128, 8, 128, 128, 128);
  for (const [at, a] of [[0, 1], [.35, .8], [.7, .25], [1, 0]]) pool.addColorStop(at, `rgb(${a * 255},${a * 255},${a * 255})`);
  g.fillStyle = pool; g.fillRect(0, 0, 256, 256);
  const floor = new T.Mesh(new T.CircleGeometry(1.5, 64), new T.MeshStandardMaterial({ color: lin(.022, .023, .026), roughness: .62, transparent: true, alphaMap: new T.CanvasTexture(fade) }));
  floor.position.set(.08, -.05, floorZ); floor.receiveShadow = true; scene.add(floor);
  const w = .0225, slot = .0045, profile = new T.Shape(), corner = [];
  for (let q = 0; q < 4; q++) for (const [x, y] of [[w, -w], [w, -slot], [w - .007, -slot], [w - .011, -.008], [w - .011, .008], [w - .007, slot], [w, slot]]) {
    const c = [1, 0, -1, 0][q], s = [0, 1, 0, -1][q]; corner.push([x * c - y * s, x * s + y * c]);
  }
  corner.forEach(([x, y], i) => i ? profile.lineTo(x, y) : profile.moveTo(x, y));
  const anodised = new T.MeshPhysicalMaterial({ color: lin(.15, .155, .17), roughness: .40, metalness: 1 });
  const alu = new T.MeshPhysicalMaterial({ color: lin(.5, .51, .53), roughness: .34, metalness: 1 }), dark = new T.MeshPhysicalMaterial({ color: lin(.03, .032, .036), roughness: .42, metalness: .6 });
  const solid = (geo, mat, x, y, z, parent = scene) => { const m = new T.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = m.receiveShadow = true; parent.add(m); return m; };
  solid(new T.ExtrudeGeometry(profile, { depth: .64, bevelSize: .0006, bevelThickness: .0006, bevelSegments: 2 }), anodised, 0, -.135, floorZ + .012);
  solid(new T.BoxGeometry(.30, .20, .012), dark, 0, -.11, floorZ + .006);
  solid(new T.CylinderGeometry(.004, .004, .085, 32), alu, 0, -.072, 0);
  solid(new T.CylinderGeometry(.024, .024, .012, 48), dark, 0, -.107, 0);

  /* CAD */
  const draco = new T.DRACOLoader().setDecoderPath("/vendor/draco/"), loader = new T.GLTFLoader().setDRACOLoader(draco), maps = new T.TextureLoader();
  const names = ["thigh", "rotor", "shank", "ankle_rotor", "foot"];
  const tag = small ? "_small" : "";
  const [gltf, shade, relief] = await Promise.all([loader.loadAsync("/model/leg.glb"),
    Promise.all(names.map(n => maps.loadAsync(`/model/part_${n}${tag}.webp`))), Promise.all(names.map(n => maps.loadAsync(`/model/part_${n}_n${tag}.webp`)))]);
  const thigh = new T.Group(), rotor = new T.Group(), shank = new T.Group(), ankleRotor = new T.Group(), foot = new T.Group();
  const groups = { thigh, rotor, shank, ankle_rotor: ankleRotor, foot };
  names.forEach((name, i) => {
    const map = shade[i];
    for (const t of [map, relief[i]]) { t.flipY = false; t.colorSpace = T.NoColorSpace; t.anisotropy = 8; }
    const part = gltf.scene.getObjectByName(`part_${name}`);
    part.position.set(0, 0, 0); part.quaternion.identity(); part.scale.setScalar(1);
    part.traverse(o => {
      if (!o.isMesh) return;
      const label = o.material.name.replace(/\.\d+$/, ""), look = LOOK[label];
      if (look) {
        const [color, roughness, metalness] = look;
        o.material = new T.MeshPhysicalMaterial({ color: lin(...color), roughness, metalness, aoMap: map, normalMap: relief[i], specularIntensity: .8 });
      } else if (label === "led") o.material = new T.MeshBasicMaterial({ color: lin(.1, 2.4, .5) });
      else o.material = dark;
      o.castShadow = o.receiveShadow = true;
    });
    groups[name].add(part);
  });
  scene.add(thigh); thigh.add(rotor, shank); shank.add(ankleRotor, foot);
  thigh.rotation.y = PITCH; rotor.position.set(0, .008, 0); shank.position.set(0, 0, KNEE);
  ankleRotor.position.set(0, .038, -.08); foot.position.set(0, 0, ANKLE);

  /* ropes */
  const pattern = braid(), ropeMat = new T.MeshPhysicalMaterial({ color: lin(.025, .20, .86), roughness: .48, sheen: .5, sheenRoughness: .5, sheenColor: lin(.2, .4, 1), bumpMap: pattern, bumpScale: 1.6 });
  const SPAN = 34, ARC = 44, spans = [0, 1].map(() => new Rope(SPAN + ARC, ropeMat, thigh)), coil = new Rope(110, ropeMat, thigh);
  const ankleSpans = [0, 1].map(() => new Rope(SPAN + ARC, ropeMat, shank)), ankleCoil = new Rope(110, ropeMat, shank);
  const cells = n => Array.from({ length: n }, () => new T.Vector3());
  const lines = [cells(SPAN + ARC), cells(SPAN + ARC)], coilPoints = cells(110), mids = [new T.Vector3(), new T.Vector3()];
  const ends = [0, 1].map(() => solid(new T.CylinderGeometry(.0027, .0027, .011, 24), alu, 0, 0, 0, thigh));
  /* side 0 is the span that tightens when the motor pulls the shank back (-x) */
  const route = (points, k, top, bottom, y, wrap, sag, stop = -1) => {
    const s = k ? 1 : -1, c = Math.cos(lean), n = Math.sin(lean), off = y + (k ? -.0024 : .0024);
    const x1 = s * SMALL * c, z1 = top + SMALL * n, x2 = s * BIG * c, z2 = bottom + BIG * n;
    for (let i = 0; i < SPAN; i++) {
      const u = i / SPAN, bow = 4 * u * (1 - u);
      points[i].set(x1 + (x2 - x1) * u + s * sag * bow, off + sag * .25 * bow, z1 + (z2 - z1) * u - sag * .5 * bow);
    }
    const start = Math.atan2(n, c);
    for (let i = 0; i < ARC; i++) {
      const a = start - i / (ARC - 1) * wrap;
      const z = BIG * Math.sin(a), before = points[SPAN + i - 1];
      if (z < stop) points[SPAN + i].copy(before).setZ(before.z - 1e-6); else points[SPAN + i].set(s * BIG * Math.cos(a), off, bottom + z);
    }
    return points;
  };
  const wind = (z, y) => { coilPoints.forEach((p, i) => { const u = i / 109, a = u * Math.PI * 6 + .4; p.set(SMALL * Math.sin(a), y + .0078 * (u - .5), z + SMALL * Math.cos(a)); }); return coilPoints; };
  const sag = [0, 0], swing = { yaw: .68, pitch: .11, vy: 0, vp: 0 };
  ankleSpans.forEach((r, k) => {                        // the ankle holds still in this test
    const pts = route(cells(SPAN + ARC), k, -.08, ANKLE, -.019, 1.15, 0, -.024); r.set(pts);
  });
  ankleCoil.set(wind(-.08, -.019));

  /* camera: drag to look round, with momentum */
  const target = new T.Vector3(.165, .03, -.215);
  let width = 0, height = 0, distance = 2, down = null;
  canvas.addEventListener("pointerdown", e => { down = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener("pointermove", e => {
    if (!down) return;
    swing.vy = -(e.clientX - down[0]) * .006; swing.vp = e.pointerType === "touch" ? 0 : (e.clientY - down[1]) * .004;
    swing.yaw += swing.vy; swing.pitch += swing.vp; down = [e.clientX, e.clientY];
  });
  for (const end of ["pointerup", "pointercancel"]) canvas.addEventListener(end, () => { down = null; });
  const place = () => {
    if (!down) { swing.yaw += swing.vy; swing.pitch += swing.vp; swing.vy *= .92; swing.vp *= .92; }
    const soft = (v, lo, hi) => v < lo ? lo + (v - lo) * .8 : v > hi ? hi + (v - hi) * .8 : v;     // gives a little at the limits
    swing.yaw = soft(swing.yaw, -.55, 1.45); swing.pitch = soft(swing.pitch, -.12, .75);
    const c = Math.cos(swing.pitch);
    camera.position.set(target.x + distance * Math.sin(swing.yaw) * c, target.y + distance * Math.cos(swing.yaw) * c, target.z + distance * Math.sin(swing.pitch));
    camera.lookAt(target);
  };
  const size = () => {
    const box = canvas.parentElement.getBoundingClientRect();
    if (!box.width || (box.width === width && box.height === height)) return;
    width = box.width; height = box.height;
    renderer.setPixelRatio(ratio); renderer.setSize(width, height, false);
    camera.aspect = width / height;
    const room = width > 1180 ? (width - (width > 1400 ? 800 : 730)) / height : width > 640 ? .9 : width / height * 1.12;        // clear space between the panels
    distance = Math.max(1.62, 1.62 * .88 / room); camera.updateProjectionMatrix();
  };
  const spot = new T.Vector3();
  const best = Math.min(devicePixelRatio, 2);
  let last = "", slow = 0, then = 0, ratio = best, sharp = false;
  const pace = () => {                                 // drop resolution step by step if the graphics card cannot keep up
    const now = performance.now(), took = now - then; then = now;
    if (took > 200) return;
    slow = slow * .95 + took * .05;
    if (slow > 24 && ratio > 1.25) { ratio = Math.max(1.25, ratio - .25); slow = 12; width = 0; }
  };
  return {
    /* q joint angle, motor motor angle (rad); tension of both spans (N) */
    draw(q, motor, tension) {
      size(); place();
      const state = [q, motor, ...tension, swing.yaw, swing.pitch, width, height].map(v => v.toFixed(4)).join();
      if (state === last && sag.every((v, k) => Math.abs(v - (tension[k] < 2 ? .030 : 0)) < 1e-4)) {
        if (!sharp && ratio < best) { renderer.setPixelRatio(best); renderer.setSize(width, height, false); renderer.render(scene, camera); }
        sharp = true;                                  // nothing moves: one full-resolution frame, then rest
        return;
      }
      if (sharp && ratio < best) { renderer.setPixelRatio(ratio); renderer.setSize(width, height, false); }
      sharp = false; last = state; pace();
      const bend = Math.max(-.12, Math.min(1.9, q - PITCH));
      shank.rotation.y = bend; rotor.rotation.y = motor; foot.rotation.y = 0;
      for (let k = 0; k < 2; k++) {
        const want = tension[k] < 2 ? .030 : 0;
        sag[k] += (want - sag[k]) * (calm ? 1 : .22);
        const wrap = 1.75 + (k ? -bend : bend) * -1 + (k ? 0 : .9);
        route(lines[k], k, 0, KNEE, ROPE_Y, Math.max(.2, wrap), sag[k]);
        spans[k].set(lines[k], (k ? 1 : -1) * bend * BIG);
        mids[k].copy(lines[k][13]);
        const last = lines[k][SPAN + ARC - 1], before = lines[k][SPAN + ARC - 2];
        ends[k].position.copy(last); spot.subVectors(last, before).normalize();
        ends[k].quaternion.setFromUnitVectors(new T.Vector3(0, 1, 0), spot);
      }
      coil.set(wind(0, ROPE_Y), bend * BIG);
      renderer.render(scene, camera);
    },
    /* where a span sits on screen, in CSS pixels */
    tag(k) { spot.copy(mids[k]); thigh.localToWorld(spot).project(camera); return [(spot.x + 1) / 2 * width, (1 - spot.y) / 2 * height]; },
    info: () => renderer.info.render,
  };
}
