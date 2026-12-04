# 构建、安装与验证

以下命令从仓库根目录执行；输出位置可自行指定。新配置组合使用新的构建、安装目录，避免 CMake 缓存或旧插件安装残留。

## 普通 CMake：无 ROS

生产依赖：C++17、CMake ≥ 3.16、Eigen ≥ 3.3。测试另需 GoogleTest 和系统线程库。依赖由宿主提供，构建不联网下载。

```bash
cmake -S src/moon_jtac_controller -B .artifacts/pure/build \
  -DJTAC_BUILD_ROS=OFF -DJTAC_BUILD_LEGACY_PLUGIN=OFF \
  -DJTAC_BUILD_TESTS=ON -DJTAC_BUILD_EXAMPLES=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PWD/.artifacts/pure/prefix"
cmake --build .artifacts/pure/build -j2
ctest --test-dir .artifacts/pure/build --output-on-failure
.artifacts/pure/build/pure_jtac_demo
cmake --install .artifacts/pure/build
cmake -S src/moon_jtac_controller/examples/installed_consumer \
  -B .artifacts/pure/consumer -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$PWD/.artifacts/pure/prefix"
cmake --build .artifacts/pure/consumer -j2
.artifacts/pure/consumer/core_consumer
.artifacts/pure/consumer/admittance_consumer
```

接收工程使用 `find_package(MoonJtac CONFIG REQUIRED)`，并链接 `MoonJtac::core`；仅需导纳数值模块时链接 `MoonJtac::admittance`。所有目标传递携带所需 include、Eigen 与 C++17 要求，消费者无需访问源码目录。

| 选项 | 统一包默认值 | 含义 |
|---|---|---|
| `JTAC_BUILD_ROS` | ON | OFF 时在查找 ROS/ament 前选择纯构建 |
| `JTAC_BUILD_LEGACY_PLUGIN` | 初次配置时随 ROS 开关 | 仅 ROS 构建可打开；ROS OFF + legacy ON 明确报错 |
| `JTAC_BUILD_TESTS` | ON（纯构建） | 编译和注册纯单元测试；OFF 时不查找 GTest |
| `JTAC_BUILD_EXAMPLES` | ON（纯构建） | 编译并注册完整示例；可独立于单元测试打开 |
| `BUILD_TESTING` | ROS 遵循 ament | ROS 回归开关；纯测试使用上面的 JTAC 专用开关 |

只构建生产库：加 `-DJTAC_BUILD_TESTS=OFF -DJTAC_BUILD_EXAMPLES=OFF`。得到四个纯静态库和纯头，无插件、参数生成或测试依赖。`standalone/` 是兼容的纯入口，默认 ROS/legacy OFF，共用统一包的 `PureBuild.cmake`，不支持 ROS 构建。

完整纯验收脚本：

```bash
bash tools/verify_portable.sh
bash tools/verify_install.sh
```

后者还检查纯头/导出符号、移动安装前缀、源码树外消费者、运行依赖和仅链接导纳的消费者。安装 API 审计包含未定义自由函数的负向探针；实际编译与消费者共同覆盖接口可用性。

## ROS 2 Humble 与 legacy 插件

依赖及环境准备见 [DEPENDENCIES.md](DEPENDENCIES.md)。同名系统 `admittance_controller` 包不可发现，legacy 插件应由本仓库唯一提供。

```bash
bash tools/verify_ros.sh .artifacts/ros-on
JTAC_VERIFY_LEGACY=OFF bash tools/verify_ros.sh .artifacts/ros-off
```

脚本清除继承环境，构建唯一包 `moon_jtac_controller`，执行全部回归并审计原工程依赖。并行运行两个测试环境时使用不同 `ROS_DOMAIN_ID`。

legacy ON 保留 `admittance_controller/AdmittanceController` 及其 C++ 类型；库名为 `libjtac_legacy_admittance_ros.so`。legacy OFF 不生成该库、XML 或旧模式测试；共享 KDL 适配和共享参数生成继续供 JTAC 使用。参数 YAML 在统一包 `config/` 下，名称、内容和生成头路径保持第十二步兼容。

验证插件来源和实际加载库：

```bash
bash tools/check_plugin_origin.sh \
  --workspace-setup .artifacts/ros-on/install/local_setup.bash \
  --class admittance_controller/AdmittanceController \
  --expect-package moon_jtac_controller \
  --expect-library libjtac_legacy_admittance_ros.so \
  --expect-manifest /share/moon_jtac_controller/jtac_legacy_admittance.xml \
  --forbid-package admittance_controller
```

回放：

```bash
bash tools/verify_replay.sh .artifacts/ros-on/build \
  .artifacts/ros-on/install .artifacts/replay
```

当前录制 22 个场景，含原始 19 场景及后续边界场景；比较确定性 `det` 字段。构建版本、会话 ID 和耗时等元数据独立记录。

ROS 消费者查找 `moon_jtac_controller`，使用 ament 导出的 `moon_jtac_controller::...` 目标。旧 `find_package(admittance_controller)`、旧导出目标及旧包 share 查找应迁至统一包。独立纯消费者使用 `MoonJtac` 配置，两种构建产物分别安装。

## 可追溯的源码交付

`python3 tools/export_release_source.py <新的输出目录> --ref <提交号>` 从指定 Git 提交导出源码树、压缩包及逐文件哈希清单。输出不包含未跟踪文件或构建产物，包内 `SOURCE_VERSION` 记录完整提交号；普通 CMake 与 ROS 构建均读取它，并在安装目录 `share/MoonJtac/` 或 `share/moon_jtac_controller/` 中保留版本文件。源码包无需 `.git` 即可标识实际来源。开发工作树继续使用原 Git 版本识别方式。

发布验证还需执行 `python3 tools/check_release_version.py <纯安装前缀> <完整提交号>`，该工具编译安装消费者并比较版本文件与实际 `configuration_code_version()` 返回值，防止只有构建日志有版本、运行库仍为 `unknown`。
