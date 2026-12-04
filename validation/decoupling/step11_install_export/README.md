# 第 11 步：独立构建、安装导出和宿主示例

- 状态：**仓库内独立入口、安装导出、示例和安装消费者完成；真正无 ROS 的
  干净容器验收已完成（见
  [step11_rosfree_container](../step11_rosfree_container/)），单包交付待第
  12 步**。
- 起始提交：`4cf4a50`（第 10 步 ROS 封装收敛）。
- 提交后补丁：纯安装清单曾包含只有 ROS 插件才实现的
  `result_mapping.hpp`，已由 [step11fix_installed_api](../step11fix_installed_api/)
  修复并加入安装接口审计。本目录的 `logs/` 和 `install/` 是提交 `a657d1c`
  修复前的实际产物；当前纯前缀状态以补丁记录为准。

## 一、独立纯 CMake 入口

入口仍为 `standalone/`（复用 `src/` 唯一源码，不复制算法）：

```bash
cmake -S standalone -B build -DCMAKE_BUILD_TYPE=Release \
  -DJTAC_BUILD_TESTS=ON -DJTAC_BUILD_EXAMPLES=ON
cmake --build build -j8
ctest --test-dir build --output-on-failure
cmake --install build --prefix /tmp/MoonJtac
```

选项：

| 选项 | 默认 | 行为 |
|---|---|---|
| `JTAC_BUILD_TESTS` | ON | 构建纯 gtest 目标与性能测量工具 |
| `JTAC_BUILD_EXAMPLES` | ON | 构建 `pure_jtac_demo` |
| `JTAC_BUILD_ROS` | OFF | 本入口不查找 ament/ROS；ON 明确报错，当前 ROS 构建仍用 `colcon`/`tools/verify_ros.sh`，统一根入口留到第 12 步 |
| `JTAC_BUILD_LEGACY_PLUGIN` | OFF | 依赖 ROS；ON 明确报错，不会静默拉入 ROS |

无效组合实测：`-DJTAC_BUILD_LEGACY_PLUGIN=ON` 配置阶段失败；
`-DJTAC_BUILD_TESTS=OFF -DJTAC_BUILD_EXAMPLES=OFF` 只构建纯库并成功安装。

## 二、导出

安装目标：

- `MoonJtac::admittance`
- `MoonJtac::execution`
- `MoonJtac::trajectory`
- `MoonJtac::core`

全部 C++17、静态库 PIC；`MoonJtac::core` 公开包含 `MoonJtac::trajectory`。
`MoonJtacConfig.cmake` 只 `find_dependency(Eigen3 3.3)`，不依赖 ament、ROS、
生成消息或 GTest；生产库与测试辅助库分离，未使用 FetchContent/在线下载。

仅安装纯头：`include/admittance_controller/*.hpp` 与
`include/moon_jtac_controller/**` 中显式列入允许清单的纯头；ROS 适配头
（参数生成、rclcpp、realtime_tools、tf2）不进入独立前缀。
`result_mapping.hpp` 的声明由依赖 `control_msgs` 的 ROS 源实现且只编入 ROS
插件，因此同样不进入纯前缀，继续由 ROS 包提供（详见
[安装接口修复记录](../step11fix_installed_api/README.md)）。
`install_manifest.txt` 记录完整文件列表。

## 三、示例与安装消费者

- `standalone/examples/pure_jtac_demo.cpp`：配置、假运动学
  (`DemoKinematics`)、`AdmittanceRuntimeAdapter`、轨迹验证、目标提交、
  `CycleInput`/`CommandSink` 周期循环、非零速度取消、无停止能力故障、多周期
  停止确认与结果领取/确认。实际运行：

  ```text
  normal outcome=1 reason=0
  cancel outcome=2 reason=1 stop_cycles=8 cancel_velocity=0.14877
  fault outcome=3 reason=1 stop_failure=15
  pure JTAC demo passed
  ```

- `standalone/examples/installed_consumer/`：独立 CMake 工程，只
  `find_package(MoonJtac CONFIG REQUIRED)`：
  - `core_consumer` 链接 `MoonJtac::core`；
  - `admittance_consumer` 仅链接 `MoonJtac::admittance`，调用
    `AdmittanceCore::step`。
  验收脚本把安装树复制到新目录、把消费者源码复制到安装树之外，再用
  `CMAKE_PREFIX_PATH` 配置；两个可执行文件均运行成功。

## 四、验收结果

```bash
bash tools/verify_install.sh .artifacts/step11_installcheck
bash tools/verify_portable.sh .artifacts/step11_portable
bash tools/verify_ros.sh .artifacts/step11_ros
```

| 项目 | 实际结果 |
|---|---|
| 独立入口 ctest | 12/12（11 个 gtest + `pure_jtac_demo`）通过 |
| 纯 gtest 用例 | 240，0 失败 |
| 示例 | 正常成功、非零速度取消（8 个停止周期）、故障停止结果确认 |
| 安装树 | 纯库、纯头、`MoonJtacConfig/Version/Targets` |
| 移动安装目录 | 复制到新前缀后消费者配置/构建/运行成功 |
| 仅导纳消费者 | 链接命令只含 `libjtac_portable_admittance.a`，不含 core |
| 安装树/导出文件 | 无 `/home`、`/opt/ros` 绝对路径；纯头无 ROS include |
| 纯安装公开接口 | 33 个安装头、43 个自由函数声明均在安装库中有定义；`result_mapping.hpp` 不在前缀（修复记录见 `step11fix_installed_api`） |
| compile_commands/.d | 无 ROS/ament/生成消息路径 |
| 消费者动态依赖 | `ldd` 无 ROS/rclcpp/ament |
| 安装前缀 | 无 GTest/GMock |
| ROS 回归 | 608 tests，0 errors/failures/skipped（ROS 构建仍用 colcon） |
| 无 ROS 容器 | Ubuntu 22.04 基础镜像，无 `/opt/ros`、无 ROS/ament 包；纯构建、12/12 ctest、240 个 gtest、示例、安装、移动前缀消费者、最小生产库全部通过 |

`tools/verify_install.sh` 以 `env -i` 清空继承环境后执行，因此构建/测试/
消费者不读取 `/opt/ros` 或继承的 workspace。

真正无 ROS 的环境验收已在官方 Ubuntu 22.04 基础镜像容器中完成：容器没有
`/opt/ros`、没有 ROS/ament 包，只安装编译器、CMake、Eigen、GoogleTest 和
基础系统工具。同一脚本在该容器中完成纯构建、12/12 ctest、240 个 gtest
用例、完整示例、安装、更换前缀后的消费者构建/运行，以及关闭测试和示例的
最小生产库构建。记录与完整日志见
[step11_rosfree_container](../step11_rosfree_container/)。

## 五、边界

- 当前 `JTAC_BUILD_ROS=ON` 明确拒绝；ROS 包仍由 `src/` 下两个 colcon 包
  构建。统一根包、`JTAC_BUILD_ROS=ON` 和 legacy 插件归第 12 步。
- 纯入口从 `src/admittance_controller` 与 `src/moon_jtac_controller` 源码
  装配，未复制算法；第 12 步合并包后仍只维护一份源码。
- 安装消费者工程位于源码树内，但验收时复制到安装树外构建；其 CMake 只
  使用 `MoonJtac_DIR`/`CMAKE_PREFIX_PATH`，不引用源码 include 或库路径。

## 六、产物

- `logs/`：安装验收、portable、ROS、最小构建、无效选项和示例输出日志。
- `install/`：安装清单与导出的 CMake 文件。
- `consumer/`：两个消费者的链接命令与 `ldd` 输出。
- `deps/step11_dependencies.txt`：依赖说明。
