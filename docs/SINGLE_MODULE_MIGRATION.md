# 独立导纳包的后续来源

后续导纳改动以本 JTAC 仓库为唯一维护源：数值核心和力处理位于 `src/moon_jtac_controller/src/admittance/`，头文件继续使用 `admittance_controller/...`。

新接入方从统一包纯构建安装 `MoonJtac`，仅链接 `MoonJtac::admittance` 即可使用导纳数值/力处理，不会传递链接完整 JTAC 核心。需要停止、命令历史或导纳运行时再链接 `MoonJtac::execution`，完整控制器使用 `MoonJtac::core`。构建命令见 [BUILDING.md](BUILDING.md)，仅导纳消费者见 [示例](../src/moon_jtac_controller/examples/installed_consumer/admittance_consumer.cpp)。

此前交付的 `moon_admittance_standalone` 保留为历史快照，原 `MoonAdmittance::core` 目标、`SOURCE_MANIFEST.json`、`SHA256SUMS` 和验收记录继续描述那一版。它不是随 JTAC 自动更新的第二份维护源。迁移时将包查找从 `MoonAdmittance` 改为 `MoonJtac`、链接目标从 `MoonAdmittance::core` 改为 `MoonJtac::admittance`，然后按接收侧用例重验；不承诺两次交付的数值源码版本或二进制 ABI 相同。

本次在旧交付目录新增 `CONTINUATION.md` 指向本说明，保留原交付文件及校验清单原样；新文件属于后续交接说明，不列入原始交付哈希。下一次独立导纳分发应从统一源及明确提交生成，并生成新的来源清单和校验值。
