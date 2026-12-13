# UNTESTED-ON-HOST

按任务要求，本机未运行 cargo build / cargo test / cargo check / rustc /
任何固件交叉编译。本分支的全部改动只经过阅读审查（人工核对类型、
签名、借用与逻辑一致性），未经过编译器或测试验证。

- pacer-core / pacer-sim 的单元测试与仿真场景在本机均未执行。
- firmware (thumbv7em-none-eabihf) 的 prod 构建未执行。
- 所有「测试通过」「零警告」之类的结论均不适用于本分支；
  合并前须在可编译环境跑 core 测试 + sim 场景 + prod 构建。
- 涉及真机的项（#28 拍耗时实测、#31 板型、#33 磁力计质量、#32 UIF
  行为、#25/#39 flash 扇区布局）都需要真机验证，仓库内注释已标注。
