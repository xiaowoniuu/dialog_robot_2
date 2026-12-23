/* 3D 模型查看器
 *
 * 拖动 = 转视角（OrbitControls），滚轮 = 缩放，右键拖 = 平移，双击 = 回到原点。
 * STEP / IGES / BREP 走 occt-import-js（浏览器里的 OpenCASCADE，B-rep → 三角网格）；
 * STL / OBJ / GLB 走 three.js 自带的 loader。
 *
 * 起点坐标：CAD 里多数零件是 Z 轴朝上，而 three.js 是 Y 轴朝上，
 * 所以默认把模型绕 X 转 -90°（"Z 轴朝上"按钮可切）。
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const $ = (s) => document.querySelector(s);
const canvas = $('#view');
const elHint = $('#hint');
const elMeta = $('#meta');
const elToast = $('#toast');
const elBusy = $('#busy');
const elBusyText = $('#busy-text');
const fileInput = $('#file');

const state = { wire: false, box: false, spin: false, grid: true, zup: true };
let modelName = '';

/* ------------------------------------------------------------------ 场景 */
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.outputColorSpace = THREE.SRGBColorSpace;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xeceef0);

const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1e6);
camera.position.set(220, 170, 260);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.09;
controls.screenSpacePanning = true;
controls.rotateSpeed = 0.9;
controls.zoomSpeed = 0.9;

// CAD 风：三向平行光 + 环境光，不用 tone mapping，颜色更接近零件本色
scene.add(new THREE.HemisphereLight(0xffffff, 0x8d949c, 1.2));
const keyLight = new THREE.DirectionalLight(0xffffff, 1.9);
keyLight.position.set(1, 1.6, 1.1);
scene.add(keyLight);
const fillLight = new THREE.DirectionalLight(0xffffff, 0.7);
fillLight.position.set(-1.2, 0.5, -0.9);
scene.add(fillLight);
const rimLight = new THREE.DirectionalLight(0xffffff, 0.55);
rimLight.position.set(0.2, -1, 0.6);
scene.add(rimLight);

// 两层容器：modelRoot 只负责 Z-up → Y-up 的旋转，holder 只负责把模型挪到原点
const modelRoot = new THREE.Group();
const holder = new THREE.Group();
modelRoot.add(holder);
scene.add(modelRoot);

let grid = null;
let boxHelper = null;
let baseBox = null;   // 归一化后的包围盒（网格 / 包围盒 / 自动旋转都参照它）

/* ------------------------------------------------------------ 小工具函数 */
let toastTimer = 0;
function toast(msg, isErr) {
  elToast.textContent = msg;
  elToast.classList.toggle('err', !!isErr);
  elToast.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => elToast.classList.remove('show'), isErr ? 6000 : 2600);
}

function busy(on, text) {
  elBusy.classList.toggle('hide', !on);
  if (text) elBusyText.textContent = text;
}

function fmtCount(n) {
  return n >= 1e4 ? (n / 1e4).toFixed(1) + ' 万' : String(n);
}

/* ----------------------------------------------------------------- 加载器 */

// index.html 里已用主源加载过一次；这里是备用源，主源被网络掐掉时页面自己补上
const OCCT_FALLBACKS = [
  'https://unpkg.com/occt-import-js@0.0.23/dist/occt-import-js.js',
  'https://cdn.jsdelivr.net/npm/occt-import-js@0.0.23/dist/occt-import-js.js',
];

function loadScript(src) {
  return new Promise((resolve, reject) => {
    const s = document.createElement('script');
    s.src = src;
    s.onload = () => resolve();
    s.onerror = () => reject(new Error('加载失败：' + src));
    document.head.appendChild(s);
  });
}

async function ensureOcctLib() {
  if (typeof window.occtimportjs === 'function') return;
  for (const url of OCCT_FALLBACKS) {
    try {
      await loadScript(url);
      if (typeof window.occtimportjs === 'function') return;
    } catch (_) { /* 换下一个源 */ }
  }
  throw new Error('occt-import-js 加载失败（需要联网，或 --offline + vendor/）');
}

let occtPromise = null;
function getOcct() {
  if (!occtPromise) {
    occtPromise = (async () => {
      await ensureOcctLib();
      return await window.occtimportjs();
    })().catch((err) => {
      occtPromise = null;          // 允许下次重试
      throw err;
    });
  }
  return occtPromise;
}

function makeMaterial(color) {
  return new THREE.MeshStandardMaterial({
    color: color || 0xb9bec6,
    metalness: 0.16,
    roughness: 0.58,
    side: THREE.DoubleSide,
    wireframe: state.wire,
  });
}

/* STEP / IGES / BREP：OpenCASCADE 解析出来的已经是三角网格，逐部件上色 */
async function buildCad(bytes, name) {
  const occt = await getOcct();
  const params = {
    linearUnit: 'millimeter',
    linearDeflectionType: 'bounding_box_ratio',
    linearDeflection: 0.0015,   // 越小越精细、三角面越多
    angularDeflection: 0.45,
  };

  let res;
  if (/\.(step|stp)$/.test(name)) res = occt.ReadStepFile(bytes, params);
  else if (/\.(iges|igs)$/.test(name)) res = occt.ReadIgesFile(bytes, params);
  else res = occt.ReadBrepFile(bytes, params);

  if (!res) throw new Error('解析器没有返回结果（文件损坏或格式不支持）');
  if (res.success === false) throw new Error('解析失败：' + (res.error || '格式/版本不支持'));
  if (!res.meshes || !res.meshes.length) throw new Error('文件里没有可显示的实体');

  const root = new THREE.Group();
  for (const part of res.meshes) {
    const attrs = part.attributes || {};
    const pos = attrs.position && attrs.position.array;
    if (!pos || !pos.length) continue;

    // ★occt-import-js 给的是普通 JS 数组（不是 TypedArray），必须自己转 ——
    //   顶点属性留着普通数组会被当 Float32 用倒是没问题，但索引如果用浮点
    //   buffer 上传，WebGL 的 ELEMENT_ARRAY_BUFFER 只认 uint16/uint32，会直接报错。
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(Float32Array.from(pos), 3));
    if (attrs.normal && attrs.normal.array && attrs.normal.array.length === pos.length) {
      geo.setAttribute('normal', new THREE.BufferAttribute(Float32Array.from(attrs.normal.array), 3));
    } else {
      geo.computeVertexNormals();
    }
    if (part.index && part.index.array && part.index.array.length) {
      geo.setIndex(new THREE.BufferAttribute(Uint32Array.from(part.index.array), 1));
    }
    geo.computeBoundingSphere();

    const c = part.color;
    const color = (c && c.length >= 3) ? new THREE.Color(c[0], c[1], c[2]) : null;
    const mesh = new THREE.Mesh(geo, makeMaterial(color));
    mesh.name = part.name || 'part';
    root.add(mesh);
  }
  if (!root.children.length) throw new Error('文件里没有可显示的三角面');
  return root;
}

async function buildMesh(file) {
  const name = (file.name || '').toLowerCase();

  if (/\.(step|stp|iges|igs|brep)$/.test(name)) {
    const buf = await file.arrayBuffer();
    return buildCad(new Uint8Array(buf), name);
  }

  if (/\.stl$/.test(name)) {
    const geo = new STLLoader().parse(await file.arrayBuffer());
    geo.computeVertexNormals();
    const g = new THREE.Group();
    g.add(new THREE.Mesh(geo, makeMaterial(null)));
    return g;
  }

  if (/\.obj$/.test(name)) {
    const g = new OBJLoader().parse(await file.text());
    g.traverse((o) => { if (o.isMesh) o.material = makeMaterial(null); });
    return g;
  }

  if (/\.(glb|gltf)$/.test(name)) {
    const gltf = await new GLTFLoader().parseAsync(await file.arrayBuffer(), '');
    return gltf.scene;
  }

  throw new Error('不认识的文件类型：' + name);
}

/* --------------------------------------------------------------- 视图操作 */
function clearModel() {
  for (const child of [...holder.children]) {
    child.traverse((o) => {
      if (o.isMesh) {
        o.geometry && o.geometry.dispose();
        if (Array.isArray(o.material)) o.material.forEach((m) => m.dispose());
        else if (o.material) o.material.dispose();
      }
    });
    holder.remove(child);
  }
  holder.position.set(0, 0, 0);
  if (boxHelper) { scene.remove(boxHelper); boxHelper = null; }
  baseBox = null;
  modelName = '';
  elMeta.textContent = '';
}

function applyUp() {
  modelRoot.rotation.x = state.zup ? -Math.PI / 2 : 0;
}

function setGrid(size, y) {
  if (grid) {
    scene.remove(grid);
    grid.geometry.dispose();
    grid.material.dispose();
    grid = null;
  }
  if (!size) return;
  grid = new THREE.GridHelper(size, 20, 0xc2c8cf, 0xdde1e6);
  grid.position.y = y;
  grid.material.transparent = true;
  grid.material.opacity = 0.9;
  grid.visible = state.grid;
  scene.add(grid);
}

/* 把模型居中到原点、按包围球摆好相机 —— 任何单位的模型进来都能一次看到全貌 */
function frameObject() {
  holder.position.set(0, 0, 0);
  applyUp();
  modelRoot.updateMatrixWorld(true);

  let box = new THREE.Box3().setFromObject(holder);
  if (box.isEmpty()) return;

  // 包围盒是世界坐标，而 holder.position 在 modelRoot 的局部系里（父级带 Z-up 旋转），
  // 所以要把中心点换算回局部系再取反，否则一换视角方向模型就被推到画面外。
  const centerLocal = modelRoot.worldToLocal(box.getCenter(new THREE.Vector3()));
  holder.position.copy(centerLocal).negate();
  holder.updateMatrixWorld(true);
  box = new THREE.Box3().setFromObject(holder);

  const size = box.getSize(new THREE.Vector3());
  const radius = Math.max(size.length() * 0.5, 1e-6);

  const fov = (camera.fov * Math.PI) / 180;
  const dist = (radius / Math.sin(fov / 2)) * 1.6;   // 留点边距，模型不至于顶到画布边
  const dir = new THREE.Vector3(0.82, 0.62, 1).normalize();
  camera.position.copy(dir.multiplyScalar(dist));
  camera.near = Math.max(dist * 1e-3, 1e-5);
  camera.far = dist * 200;
  camera.updateProjectionMatrix();

  controls.target.set(0, 0, 0);
  controls.minDistance = radius * 0.02;
  controls.maxDistance = radius * 60;
  controls.update();

  baseBox = box.clone();
  setGrid(Math.max(size.x, size.z, size.y) * 2.4, box.min.y);

  if (boxHelper) scene.remove(boxHelper);
  boxHelper = new THREE.Box3Helper(box.clone(), 0xff6b00);
  boxHelper.visible = state.box;
  scene.add(boxHelper);
}

function fitView() {
  if (!baseBox) return;
  frameObject();
}

function updateMeta(object) {
  let parts = 0;
  let tris = 0;
  object.traverse((o) => {
    if (!o.isMesh || !o.geometry) return;
    parts += 1;
    const g = o.geometry;
    tris += g.index ? g.index.count / 3 : (g.attributes.position ? g.attributes.position.count / 3 : 0);
  });
  elMeta.textContent = `${modelName || '模型'} · ${parts} 个部件 · ${fmtCount(Math.round(tris))} 个三角面`;
}

/* --------------------------------------------------------------- 打开文件 */
async function openFile(file) {
  if (!file) return;
  clearModel();
  busy(true, '正在解析 ' + file.name + ' …');
  elHint.classList.add('hide');

  try {
    const t0 = performance.now();
    const object = await buildMesh(file);
    holder.add(object);
    modelName = file.name;
    frameObject();
    updateMeta(object);
    toast(`${file.name} 载入完成（${((performance.now() - t0) / 1000).toFixed(1)}s）`);
  } catch (err) {
    console.error(err);
    clearModel();
    elHint.classList.remove('hide');
    toast('打开失败：' + (err && err.message ? err.message : err), true);
  } finally {
    busy(false);
  }
}

/* ------------------------------------------------------------------- 交互 */
function toggleWire(on) {
  state.wire = (on === undefined) ? !state.wire : !!on;
  holder.traverse((o) => {
    if (!o.isMesh || !o.material) return;
    const list = Array.isArray(o.material) ? o.material : [o.material];
    list.forEach((m) => { if ('wireframe' in m) m.wireframe = state.wire; });
  });
  syncButtons();
}

function syncButtons() {
  const map = { wire: 'wire', box: 'box', spin: 'spin', grid: 'grid', zup: 'zup' };
  document.querySelectorAll('.dock-btn').forEach((btn) => {
    const act = btn.dataset.act;
    const key = map[act];
    if (!key) return;
    const on = act === 'zup' ? state.zup : state[key];
    btn.classList.toggle('on', !!on);
  });
}

document.querySelector('.dock').addEventListener('click', (e) => {
  const btn = e.target.closest('.dock-btn');
  if (!btn) return;
  switch (btn.dataset.act) {
    case 'home':
      fitView();
      break;
    case 'wire':
      toggleWire();
      break;
    case 'box':
      state.box = !state.box;
      if (boxHelper) boxHelper.visible = state.box;
      syncButtons();
      break;
    case 'spin':
      state.spin = !state.spin;
      controls.autoRotate = state.spin;
      controls.autoRotateSpeed = 1.6;
      syncButtons();
      break;
    case 'grid':
      state.grid = !state.grid;
      if (grid) grid.visible = state.grid;
      syncButtons();
      break;
    case 'zup':
      state.zup = !state.zup;
      frameObject();
      syncButtons();
      break;
  }
});

$('#btn-open').addEventListener('click', () => fileInput.click());
$('#btn-open2').addEventListener('click', () => fileInput.click());
$('#btn-clear').addEventListener('click', () => {
  clearModel();
  setGrid(0);
  elHint.classList.remove('hide');
});

fileInput.addEventListener('change', () => {
  if (fileInput.files && fileInput.files[0]) openFile(fileInput.files[0]);
  fileInput.value = '';
});

// 双击空白处回原点
renderer.domElement.addEventListener('dblclick', fitView);

// 整页拖放
let dragDepth = 0;
window.addEventListener('dragenter', (e) => { e.preventDefault(); dragDepth += 1; document.body.classList.add('drop'); });
window.addEventListener('dragover', (e) => e.preventDefault());
window.addEventListener('dragleave', (e) => {
  e.preventDefault();
  dragDepth = Math.max(0, dragDepth - 1);
  if (!dragDepth) document.body.classList.remove('drop');
});
window.addEventListener('drop', (e) => {
  e.preventDefault();
  dragDepth = 0;
  document.body.classList.remove('drop');
  const file = e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0];
  if (file) openFile(file);
});

// 快捷键
window.addEventListener('keydown', (e) => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const k = e.key.toLowerCase();
  if (k === 'f') { fitView(); }
  else if (k === 'w') { toggleWire(); }
  else if (k === 'b') { state.box = !state.box; if (boxHelper) boxHelper.visible = state.box; syncButtons(); }
});

/* ------------------------------------------------- 由 view3d.py 预载的模型 */
async function loadFromServer() {
  let info = null;
  try {
    const r = await fetch('./__info', { cache: 'no-store' });
    if (r.ok) info = await r.json();
  } catch (_) { /* 直接用文件打开页面时没有这个接口，忽略 */ }
  if (!info || !info.models || !info.models.length) return;

  const m = info.models[0];
  const r = await fetch(m.url);
  if (!r.ok) { toast('预载模型读取失败：' + m.name, true); return; }
  openFile(new File([await r.arrayBuffer()], m.name));
}

/* --------------------------------------------------------------- 主循环 */
function resize() {
  const w = canvas.clientWidth || window.innerWidth;
  const h = canvas.clientHeight || window.innerHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);

const clock = new THREE.Clock();
function animate() {
  requestAnimationFrame(animate);
  const dt = clock.getDelta();
  controls.autoRotate = state.spin;
  controls.update(dt);
  renderer.render(scene, camera);
}

resize();
applyUp();
setGrid(600, 0);
syncButtons();
animate();
loadFromServer();
