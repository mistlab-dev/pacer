// run_smoke_node24sim.js —— 模拟 Node 24 的全局量语义再跑页面冒烟
//
// c-wind 三审指出的问题：Node 24 把 navigator / EventSource 等定义成
// globalThis 上的只读 getter，`globalThis.navigator = {}` 会直接抛
// "Cannot set property navigator of #<Object> which has only a getter"。
// 本机只装了 Node 20（那里可以随便赋值），所以这里先按 Node 24 的方式把
// 这些内建量装成只读 getter，再加载冒烟脚本——只要冒烟脚本还残留直接赋值，
// 就会在页面脚本执行前就失败。
//
// 用法：node scripts/run_smoke_node24sim.js scripts/pacer_attitude_viewer.html
"use strict";
const path = require("path");

// 按 Node 21+/24 的方式定义只读 getter（configurable 才能被 defineProperty 覆盖）
Object.defineProperty(globalThis, "navigator", {
  get() { return { language: "en-US", platform: "linux" }; },
  configurable: true, enumerable: true,
});
Object.defineProperty(globalThis, "EventSource", {
  get() { return function NativeEventSource() {}; },
  configurable: true, enumerable: true,
});
Object.defineProperty(globalThis, "document", {
  get() { return { getElementById() { return null; } }; },
  configurable: true, enumerable: true,
});

// 冒烟脚本从 argv[2] 取页面路径，这里透传
require(path.join(__dirname, "_page_smoke_node.js"));
