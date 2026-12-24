// _projection_node.js — 把 pacer_attitude_viewer.html 里的投影/3D 数学真跑一遍，
// 输出 JSON 供 test_pacer_attitude_viewer.py 断言（issue #59 问题 4）。
//
// 用法：node scripts/_projection_node.js scripts/pacer_attitude_viewer.html '<任务JSON>'
// 任务 JSON：{"attitude": [rollDeg, pitchDeg, yawDeg], "camYawDeg": -30, "camPitchDeg": 22,
//             "probePoints": [[x,y,z], ...]}
//            camYawDeg/camPitchDeg 缺省取页面默认值（st.camYaw / st.camPitch）。
// 输出：一行 JSON：
// {
//   st: {camYawDeg, camPitchDeg, camDist, camF, canvasW, canvasH},
//   motors: [ {name, x, y, depth, k, r} x4 ],           // 电机圆盘中心投影
//   front: {x, y, depth, k},                            // FRONT 箭头尖端投影
//   probe: [ {x, y, depth, k} ... ],                    // probePoints 投影（可选）
//   items: [ {kind, depth, fi|mi, pts?...} ... ],        // collect3DItems() 排序结果（远→近）
//   labels: [ {name, x, y} x4 ],                        // 电机标签锚点（圆盘上方文字位置）
// }
//
// 页面脚本在 new Function（严格模式）里真实执行——替身必须挂 globalThis。
"use strict";
const fs = require("fs");

const pagePath = process.argv[2];
let task = {};
try { task = JSON.parse(process.argv[3] || "{}"); } catch (e) { /* 缺省 */ }
if (!pagePath) {
  console.log(JSON.stringify({ fatal: "缺少页面路径参数" }));
  process.exit(2);
}
const html = fs.readFileSync(pagePath, "utf8");
const m = html.match(/<script>([\s\S]*?)<\/script>/);
if (!m) {
  console.log(JSON.stringify({ fatal: "页面里找不到 <script> 段" }));
  process.exit(2);
}
const SRC = m[1];

function defineGlobal(name, value) {
  Object.defineProperty(globalThis, name, {
    value: value, writable: true, configurable: true, enumerable: true,
  });
}

function makeCtx() {
  const ctx = {};
  const noop = function () { return { width: 10 }; };
  const names = ["clearRect", "beginPath", "arc", "moveTo", "lineTo", "stroke",
    "fill", "fillRect", "fillText", "save", "restore", "translate", "rotate",
    "clip", "closePath", "measureText", "strokeRect", "ellipse", "quadraticCurveTo",
    "bezierCurveTo", "arcTo", "rect", "scale", "setTransform"];
  for (const n of names) ctx[n] = noop;
  const props = ["fillStyle", "strokeStyle", "lineWidth", "font", "textAlign",
    "globalAlpha", "lineJoin", "lineCap", "baseline", "textBaseline"];
  for (const p of props) ctx[p] = "";
  return ctx;
}

const __els = {};
function makeEl(id) {
  return {
    id: id || "", textContent: "", innerHTML: "", className: "", value: "",
    disabled: false, title: "", style: {}, width: 420, height: 360,
    childElementCount: 0, firstChild: null, scrollTop: 0, scrollHeight: 0,
    _children: [],
    addEventListener: function () {},
    appendChild: function (c) { this._children.push(c); this.childElementCount = this._children.length; this.firstChild = this._children[0]; return c; },
    removeChild: function (c) {
      const i = this._children.indexOf(c);
      if (i >= 0) this._children.splice(i, 1);
      this.childElementCount = this._children.length;
      this.firstChild = this._children[0] || null;
      return c;
    },
    getContext: function () { return makeCtx(); },
  };
}
function getEl(id) {
  if (!__els[id]) __els[id] = makeEl(id);
  return __els[id];
}

defineGlobal("document", {
  getElementById: getEl,
  createElement: function () { return makeEl(""); },
  addEventListener: function () {},
});
defineGlobal("window", { addEventListener: function () {}, devicePixelRatio: 1 });
defineGlobal("navigator", {});
const rafCbs = [];
defineGlobal("requestAnimationFrame", function (cb) { rafCbs.push(cb); return rafCbs.length; });
if (!globalThis.performance || typeof globalThis.performance.now !== "function") {
  defineGlobal("performance", { now: function () { return 0; } });
}
defineGlobal("EventSource", function EventSource(url) {
  this.url = url;
  this.onopen = null; this.onerror = null; this.onmessage = null;
  this.close = function () {};
});

let page;
try {
  const fn = new Function(SRC + `
;return { st: st, project: project, rotXYZ: rotXYZ, collect3DItems: collect3DItems,
          MOTOR_NAMES: MOTOR_NAMES, MOTOR_POS_X: MOTOR_POS_X,
          deg2rad: deg2rad, cam: cam };`);
  page = fn();
} catch (e) {
  console.log(JSON.stringify({ fatal: "页面脚本执行失败: " + String((e && e.stack) || e) }));
  process.exit(1);
}

// 姿态：默认 R=P=Y=0；观察角：缺省取页面默认
const att = task.attitude || [0, 0, 0];
page.st.roll = att[0]; page.st.pitch = att[1]; page.st.yaw = att[2];
if (typeof task.camYawDeg === "number") page.st.camYaw = task.camYawDeg * Math.PI / 180;
if (typeof task.camPitchDeg === "number") page.st.camPitch = task.camPitchDeg * Math.PI / 180;

const out = {
  st: {
    camYawDeg: page.st.camYaw * 180 / Math.PI,
    camPitchDeg: page.st.camPitch * 180 / Math.PI,
    camDist: page.cam.dist, camF: page.cam.f,
    canvasW: 420, canvasH: 360,
  },
  motors: [], labels: [], items: [], front: null,
};

for (let i = 0; i < 4; i++) {
  const mp = page.MOTOR_POS_X[i];
  // 与 draw3D/collect3DItems 完全同口径：圆盘中心 y=+0.05
  const p = page.project(page.rotXYZ([mp[0], 0.05, mp[2]],
    page.deg2rad(page.st.roll), page.deg2rad(page.st.pitch), page.deg2rad(page.st.yaw + page.st.yawOffset)));
  out.motors.push({ name: page.MOTOR_NAMES[i], x: p[0], y: p[1], depth: p[3], k: p[2], r: 13 });
  // 标签锚点 = 圆盘上方（draw3D：fillText(name, pr.x, pr.y - r - 4)，r=13 时文字基线在 y-17）
  out.labels.push({ name: page.MOTOR_NAMES[i], x: p[0], y: p[1] - 13 - 4 });
}
const front = page.project(page.rotXYZ([0, 0, -1.55],
  page.deg2rad(page.st.roll), page.deg2rad(page.st.pitch), page.deg2rad(page.st.yaw + page.st.yawOffset)));
out.front = { x: front[0], y: front[1], depth: front[3], k: front[2] };

// 可选：额外投影任意世界坐标点（经姿态旋转），供测试直接核对深度方向
if (Array.isArray(task.probePoints)) {
  out.probe = task.probePoints.map(function (v) {
    const p = page.project(page.rotXYZ(v,
      page.deg2rad(page.st.roll), page.deg2rad(page.st.pitch),
      page.deg2rad(page.st.yaw + page.st.yawOffset)));
    return { x: p[0], y: p[1], depth: p[3], k: p[2] };
  });
}

// collect3DItems：真实页面排序逻辑。JSON 序列化时只保留断言需要的字段。
const items = page.collect3DItems();
for (const it of items) {
  const rec = { kind: it.kind, depth: it.depth };
  if (it.kind === "face") { rec.fi = it.fi; rec.col = it.col; rec.pts = it.pts.map(p => [p[0], p[1], p[3]]); }
  if (it.kind === "motor") { rec.mi = it.mi; rec.name = it.name; rec.r = it.r; rec.cx = it.pr[0]; rec.cy = it.pr[1]; }
  if (it.kind === "front") { rec.x = it.pn[0]; rec.y = it.pn[1]; }
  out.items.push(rec);
}

console.log(JSON.stringify(out));
