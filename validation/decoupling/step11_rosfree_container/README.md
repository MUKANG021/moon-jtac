# 第 11 步补充验收：真正无 ROS 的干净容器

- 状态：**已完成**。在未安装 ROS 的 Ubuntu 22.04 容器中完成纯构建、测试、
  示例、安装、更换前缀后的消费者构建/运行，以及关闭测试和示例的最小生产
  库构建。
- 提交：`2e65d468098a39c481ad6dda1c8cfd0ab714fce9`
  （`codex/jtac-core-decoupling`，验收时工作区干净）。
- 本记录补齐第 11 步验收要求，不修改任何控制算法。

## 一、环境

使用本机 `podman` 新建的干净容器，基础镜像为官方
`docker.io/library/ubuntu:22.04`：

| 项目 | 值 |
|---|---|
| 容器 ID | `63ff9e95b93e954ff405257ca06b6b71bc7928071d8505dfed6c3ff2be9f41fb` |
| 镜像 ID | `4c738ec33362ed21d54f5e6ca4eadc9f2707fd6516cd7eb5be2a772dfdfaa938` |
| 镜像摘要 | `sha256:b000e69a50ff940390233025e7a337fb8469b509e2334fa4d018ac30f3e18cdb` |
| 操作系统 | Ubuntu 22.04.5 LTS (jammy) |
| 源码挂载 | `/home/swh/lanyue/jtac -> /src`（只读） |
| 输出挂载 | 本记录目录的生成目录 -> `/work` |

容器内 `/opt/ros` 不存在，`dpkg` 包列表中没有 `ros-*`、`ros2`、`ament`、
`rclcpp` 或 `colcon` 包（`logs/environment.log`、`logs/installed_packages.log`）。
显式安装的顶层包只有以下六项（其余为 Ubuntu 基础镜像和它们的系统依赖）：

```text
build-essential=12.9ubuntu3
cmake=3.22.1-1ubuntu1.22.04.2
libeigen3-dev=3.4.0-2ubuntu2
libgtest-dev=1.11.0-3
python3=3.10.6-1~22.04.1
binutils=2.38-4ubuntu2.14
```

工具链：GCC/G++ 11.4.0、CMake 3.22.1、glibc 2.35。网络只用于
`apt-get update/install` 拉取上述系统包；构建、测试和消费者配置不访问网络。

## 二、验收命令与结果

### 1. 纯构建、测试、完整示例、安装和更换前缀后的消费者

```bash
podman exec jtac-rosfree bash -lc 'cd /src && bash tools/verify_install.sh /work/verify_install'
```

`tools/verify_install.sh` 在容器内完成：

- Release 构建 `standalone/`（`JTAC_BUILD_TESTS=ON`、`JTAC_BUILD_EXAMPLES=ON`）；
- 12/12 ctest 通过（11 个 gtest 程序 + `pure_jtac_demo`）；
- 11 个 gtest 程序共 **240 个用例**，全部通过（`logs/gtest_counts.log`）；
- 安装到 `/work/verify_install/prefix`，把安装树复制到
  `/work/verify_install/relocated`，把消费者源码复制到源码树之外，再用
  `CMAKE_PREFIX_PATH` 配置、构建并运行 `core_consumer` 和
  `admittance_consumer`；
- 安装公开接口审计：33 个安装头、43 个自由函数声明全部可链接；注入未实现
  声明的自检按预期失败；
- 安装树无 `/home`、`/opt/ros` 绝对路径，纯头无 ROS include，消费者
  `ldd` 只有 libstdc++/libm/libgcc_s/libc。

完整示例实际输出：

```text
normal outcome=1 reason=0 sink_ok=1
cancel outcome=2 reason=1 stop_cycles=8 cancel_velocity=0.14877 sink_ok=1
fault outcome=3 reason=1 stop_failure=15 sink_ok=1
pure JTAC demo passed
```

消费者链接证据：`admittance_consumer` 只链接
`libjtac_portable_admittance.a`；`core_consumer` 链接四个纯库
（`logs/consumer_link_ldd.log`）。

### 2. 关闭测试和示例的最小生产库构建

```bash
cmake -S /src/standalone -B /work/minimal_build -DCMAKE_BUILD_TYPE=Release \
  -DJTAC_BUILD_TESTS=OFF -DJTAC_BUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF \
  -DCMAKE_INSTALL_PREFIX=/work/minimal_prefix
cmake --build /work/minimal_build -j2
cmake --install /work/minimal_build
```

只构建并安装四个静态库，没有生成任何测试或示例可执行文件：

```text
libjtac_portable_admittance.a
libjtac_portable_execution.a
libjtac_portable_trajectory.a
libjtac_portable_core.a
```

最小安装前缀同样通过安装接口审计（43 个声明 / 33 个头）。缓存选项见
`logs/minimal_build_flags.log`，完整日志见 `logs/minimal_build.log`。

## 三、与第 11 步原验收的关系

第 11 步的 `env -i` 清洁环境验收仍有效，但当时没有在真正无 ROS 的机器上
执行。本次补充验收的容器根文件系统不含 ROS、没有 `/opt/ros`、没有 ROS/
ament 包，只有编译器、CMake、Eigen、GoogleTest 和基础系统工具，因此补齐了
这一项。

## 四、边界

- 容器使用宿主内核和宿主 CPU（x86_64），不覆盖其他架构或交叉编译。
- 网络只用于安装系统包；仓库内容和构建过程不依赖网络。
- 源码以只读方式挂载，验收过程不在源码树内产生文件。
- 本项验收不替代整机/MoveIt E2E；该部分仍是仓库外集成。

## 五、产物

- `logs/environment.log`：容器 OS、工具链、依赖版本、无 ROS 包检查。
- `logs/installed_packages.log`、`logs/manual_packages.log`：完整/手动安装包列表。
- `logs/verify_install_console.log`、`logs/verify_install_run.log`：安装验收完整日志。
- `logs/gtest_counts.log`：11 个纯测试程序及 240 个用例结果。
- `logs/pure_jtac_demo.log`：完整示例输出。
- `logs/minimal_build.log`、`logs/minimal_build_flags.log`：最小生产库构建。
- `logs/consumer_link_ldd.log`：更换前缀后消费者的链接命令和动态依赖。
- `logs/run_metadata.log`：提交、镜像、容器和挂载信息。
