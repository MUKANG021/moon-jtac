# 旧导纳包历史资料

第 12 步已将 `src/admittance_controller` 原子并入 `moon_jtac_controller`，
旧包目录已删除。本目录只保留不参与构建的历史说明：

- `CHANGELOG.rst`：原导纳包变更记录。
- `userdoc.rst`：原串联导纳控制器使用说明。

迁移来源与原始哈希仍记录在 [SOURCE_IMPORT.json](../../SOURCE_IMPORT.json)；
其中的 `destination` 字段反映合包前的导入位置。每个旧包文件的当前处置、
统一包内新路径/目标和兼容要求见
[legacy_file_disposition.tsv](../../../validation/decoupling/step12_premerge/legacy_file_disposition.tsv)，
合包验收见 [step12_merge](../../../validation/decoupling/step12_merge/README.md)。

插件 ID `admittance_controller/AdmittanceController`、C++ namespace 和参数
前缀 `admittance_controller` 保持兼容；包名 `admittance_controller` 不再由
本仓库提供。
