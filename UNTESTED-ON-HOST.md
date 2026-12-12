# UNTESTED ON HOST

本次提交的编译与测试 **没有** 在本机（Pico 宿主机）运行：

- 未运行 `cargo build` / `cargo test` / `cargo check` / `rustc` / 固件交叉编译（本机 OOM 风险，明确禁止）。
- 仅做了源码级修改与静态自查（grep 对照调用点、逐处 diff 复读）。
- 不声称任何测试通过。

pacer-core 新增单测（remote_fsm.rs，7 个）与 pacer-sim 新场景（remote_freshness）
均只写进了源码，待有条件的主机验证。
