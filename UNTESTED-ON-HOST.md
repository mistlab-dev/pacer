# 未在本机运行测试的说明

按 2026-12-12 任务书要求，本分支的改动**未在本机编译或测试**：

- 未运行 cargo build / cargo test / cargo check / cargo run / rustc / 任何固件交叉编译。
  原因：本机内存有限，编译有 OOM 风险（Tian 2026-12-12 指示禁止在本机编译）。
- 因此不能声称任何测试"通过"。新增的单测只在源码中，是否通过由产品侧
  在其环境运行验证：
  - `cargo test -p pacer-core`（应包含新增的
    `flight::tests::second_landing_resets_timer`、
    `control::tests::closed_loop_landing_timeout_forces_disarm`、
    `control::tests::second_landing_does_not_inherit_timer`）。
- 改动范围（详见 commit）：仅 crates/pacer-core/src/flight.rs 与
  crates/pacer-core/src/control.rs，纯逻辑 + 测试，未动构建配置。

验收要点对照任务书：

1. 第二次降落不会因为上一次的计时立刻停桨
   → begin_landing 清零 land_timer（flight.rs）+ 两个回归测试。
2. 闭环降落（ToF 有效）超过 CFG_LAND_TIMEOUT_SEC（30s）仍未触地时
   强制停桨 → control.rs 闭环分支加超时兜底 + 回归测试。

遥控丢信自动降落已被 Tian 2026-12-12 13:37 明确取消，本分支未实现，
也未包含任何此类测试。
