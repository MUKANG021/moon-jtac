# moon_jtac_controller

统一 JTAC 包：纯控制器核心、导纳/执行模块、ROS 封装与可选旧串联插件。算法源码只维护一份。

- [构建、安装与 legacy 开关](../../docs/BUILDING.md)
- [非 ROS 宿主接入与复用边界](../../docs/PORTING.md)
- [配置字段映射](../../docs/configuration_mapping.md)
- [目录与目标关系](../../docs/SOURCE_LAYOUT.md)
- [第十三步审查与验收](../../validation/decoupling/step13_layout/README.md)
- [原整机交接文档归档](../../docs/legacy/jtac_original_handover.md)：保留原文及历史路径，当前运行说明以上述文档为准。
- [解耦执行清单](docs/jtac_ros_decoupling_execution_checklist.md)

从仓库根目录配置纯库：

```bash
cmake -S src/moon_jtac_controller -B .artifacts/pure/build -DJTAC_BUILD_ROS=OFF
cmake --build .artifacts/pure/build -j2
ctest --test-dir .artifacts/pure/build --output-on-failure
```

公共 include 路径与 C++ namespace 保持兼容；纯安装导出 `MoonJtac::core` 等四个目标，ROS 构建保留原插件标识。详见构建文档中的两种安装布局。
