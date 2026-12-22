// _page_smoke_node.js —— 用 node 真跑一遍 pacer_attitude_viewer.html 里的 <script>
//
// 目的（c-wind #57 二审阻塞项）：页面脚本运行时报错（如 5075968 里
// `es.onmessage` 未定义、被 try/catch 吞掉，/events 连上了但收不到帧）
// 光靠 Python 单测看不出来。这里给 document / EventSource /
// requestAnimationFrame / navigator / window 做最小替身（挂到 globalThis），
// 把整段 <script> 放进严格模式函数里真实执行，然后：
//   1. 确认脚本自身加载不抛错；
//   2. 确认 connectSSE() 真的把 onmessage 挂上了；
//   3. 把一帧 $PDBG JSON 喂进 onmessage，确认状态栏/姿态/电机面板被更新；
//   4. 跑一拍 frameLoop()（3D/地平线/电机面板/状态栏）不抛错；
//   5. 再喂一帧 ATT，确认电机数据被清成「无电机数据」。
//
// 用法：node scripts/_page_smoke_node.js scripts/pacer_attitude_viewer.html
// 输出：一行 JSON（由 test_pacer_attitude_viewer.py 解析断言），
//       ok=true 时退出码 0。
"use strict";
const fs = require("fs");

const pagePath = process.argv[2];
if (!pagePath) {
  console.log(JSON.stringify({ fatal: "缺少页面路径参数", ok: false }));
  process.exit(2);
}
const html = fs.readFileSync(pagePath, "utf8");
const m = html.match(/<script>([\s\S]*?)<\/script>/);
if (!m) {
  console.log(JSON.stringify({ fatal: "页面里找不到 <script> 段", ok: false }));
  process.exit(2);
}
const SRC = m[1];

/* ---------------- 最小浏览器替身（必须挂在 globalThis 上，
   因为页面脚本是在 new Function 里执行的，只能看到全局量） ---------------- */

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
    id: id || "",
    textContent: "",
    innerHTML: "",
    className: "",
    value: "",
    disabled: false,
    title: "",
    style: {},
    width: 420,
    height: 360,
    childElementCount: 0,
    firstChild: null,
    scrollTop: 0,
    scrollHeight: 0,
    _children: [],
    addEventListener: function (ev, fn) { this["on" + ev] = fn; },
    appendChild: function (c) {
      this._children.push(c);
      this.childElementCount = this._children.length;
      this.firstChild = this._children[0];
      return c;
    },
    removeChild: function (c) {
      const i = this._children.indexOf(c);
      if (i >= 0) this._children.splice(i, 1);
      this.childElementCount = this._children.length;
      this.firstChild = this._children[0] || null;
      return c;
    },
    getContext: function () { return makeCtx(); },
    setPointerCapture: function () {},
  };
}
function getEl(id) {
  if (!__els[id]) __els[id] = makeEl(id);
  return __els[id];
}

// 这些名字在较新的 Node 里可能已经是内建全局量或只读 getter
// （Node 21+ 的 navigator、Node 22+ 的 EventSource 等），直接赋值会抛
// "Cannot set property ... which has only a getter"，所以统一走 defineProperty。
function defineGlobal(name, value) {
  Object.defineProperty(globalThis, name, {
    value: value, writable: true, configurable: true, enumerable: true,
  });
}

defineGlobal("document", {
  getElementById: getEl,
  createElement: function () { return makeEl(""); },
  addEventListener: function () {},
});
defineGlobal("window", {
  addEventListener: function () {},
  devicePixelRatio: 1,
});
defineGlobal("navigator", {});   // 没有 serial：Web Serial 按钮走「不支持」分支
const rafCbs = [];
defineGlobal("requestAnimationFrame", function (cb) {
  rafCbs.push(cb);
  return rafCbs.length;
});
if (!globalThis.performance || typeof globalThis.performance.now !== "function") {
  defineGlobal("performance", { now: function () { return 0; } });
}

let lastES = null;
defineGlobal("EventSource", function EventSource(url) {
  lastES = this;
  this.url = url;
  this.onopen = null;
  this.onerror = null;
  this.onmessage = null;
  this.closed = false;
  this.close = function () { this.closed = true; };
});

/* ---------------- 执行页面脚本（严格模式，真实运行） ---------------- */

const out = { errors: [], checks: {}, dom: {} };
function check(name, cond, extra) {
  out.checks[name] = !!cond;
  if (!cond && extra) (out.notes = out.notes || []).push(name + ": " + extra);
}

let page;
try {
  // 末尾补一行 return，把内部状态与函数暴露出来（脚本本身 "use strict"）
  const fn = new Function(SRC + `
;return { st: st, applyEvent: applyEvent, connectSSE: connectSSE,
          frameLoop: frameLoop, drawStatus: drawStatus };`);
  page = fn();
} catch (e) {
  out.errors.push("脚本加载失败: " + String((e && e.stack) || e));
  out.checks.scriptLoadsClean = false;
}

if (page) {
  try {
    check("scriptLoadsClean", true);
    check("eventSourceCreated", lastES !== null,
      "页面加载后应已调用 connectSSE()");
    check("onmessageSet", lastES && typeof lastES.onmessage === "function",
      lastES ? "onmessage=" + typeof lastES.onmessage : "没有 EventSource 实例");
    check("onopenSet", lastES && typeof lastES.onopen === "function");
    check("onerrorSet", lastES && typeof lastES.onerror === "function");
    // 再调一次 connectSSE()：同样必须重挂上（不许被 try/catch 静默吞掉）
    page.connectSSE();
    check("onmessageSetAfterRecall", lastES && typeof lastES.onmessage === "function");

    // 喂一帧 $PDBG（飞行态、有电机数据、来自「演示」后端）
    lastES.onmessage({ data: JSON.stringify({
      type: "pdbg", seq: 7, tMs: 512, state: 2,
      roll: 3.4, pitch: -5.6, yaw: 270.0,
      out: [0.50, 0.40, 0.30, 0.60], mix: [0.5, 0.5, 0.5, 0.5],
      us: [1500, 1400, 1300, 1600], preview: false,
      stats: { source_name: "演示", hz: 12.5, frames_ok: 7,
               frames_bad_cs: 0, noise_lines: 0 },
    }) });
    check("pdbgApplied", page.st.hasAtt === true && page.st.roll === 3.4
      && page.st.pitch === -5.6 && page.st.yaw === 270.0);
    check("sourceFromBackend", page.st.sourceName === "演示", String(page.st.sourceName));
    check("motorDataPresent", page.st.out !== null && page.st.out[0] === 0.50);

    page.drawStatus();
    page.frameLoop();
    out.dom.rpynum = getEl("rpynum").textContent;
    out.dom.nok = getEl("nok").textContent;
    out.dom.demosel = getEl("demosel").textContent;
    out.dom.badge = getEl("modebadge").textContent;
    out.dom.motorNote = getEl("motorNote").textContent;
    check("statusRpynum", /R=3\.4/.test(String(out.dom.rpynum)), String(out.dom.rpynum));
    check("statusFramesOk", String(out.dom.nok) === "7", String(out.dom.nok));
    check("statusSourceName", String(out.dom.demosel) === "演示", String(out.dom.demosel));
    check("badgeActualOutput", /实际 PWM 输出/.test(String(out.dom.badge)),
      String(out.dom.badge));
    check("frameLoopNoThrow", true);

    // 再喂一帧 ATT（无电机数据）：电机面板应变成「无电机数据」
    lastES.onmessage({ data: JSON.stringify({
      type: "att", roll: 1.0, pitch: 2.0, yaw: 3.0,
      stats: { source_name: "回放", hz: 9, frames_ok: 8,
               frames_bad_cs: 0, noise_lines: 0 },
    }) });
    check("attApplied", page.st.hasAtt === true && page.st.roll === 1.0);
    check("attClearsMotors", page.st.out === null && page.st.preview === null);
    check("attSourceBackend", page.st.sourceName === "回放", String(page.st.sourceName));
    page.frameLoop();
    out.dom.attNote = getEl("motorNote").textContent;
    check("attNoteNoMotorData", /无电机数据/.test(String(out.dom.attNote)),
      String(out.dom.attNote));
  } catch (e) {
    out.errors.push("运行期抛错: " + String((e && e.stack) || e));
    out.checks.noRuntimeException = false;
  }
}

out.ok = out.errors.length === 0 && Object.values(out.checks).every(Boolean);
console.log(JSON.stringify(out));
process.exit(out.ok ? 0 : 1);
