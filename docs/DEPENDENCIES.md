# 开发与验收依赖

## ROS 基线

操作系统与发行版基线：Ubuntu 22.04、ROS 2 Humble。当前包的 `package.xml` 和 `CMakeLists.txt` 是实际依赖清单。主要外部依赖包括 ros2_control、controller_manager、control_msgs、trajectory_msgs、pluginlib、realtime_tools、generate_parameter_library、kinematics_interface、kinematics_interface_kdl、tf2/Eigen/KDL、TinyXML2 和 ament 测试工具。

其中 `kinematics_interface_kdl` 是集成测试动态加载的实现；`ros2_control_test_assets`、GTest/GMock、controller_manager 等是测试依赖。无需 `moon_moveit_config`、`moon_description_v2`、`rokae_inex_hardware` 或 CANopen 驱动。

具备 rosdep 与包源的机器可先在仓库根目录执行：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

安装系统依赖按接收环境权限执行；仓库脚本不会自动使用 sudo 或联网安装。若系统没有 rosdep 数据索引，先按该环境的 ROS 安装流程准备。

ROS 验证脚本清除继承环境、只加载 `/opt/ros/humble` 和本次安装，避免用户终端已 source 其他工程造成隐式依赖。合包后仓库不再提供名为 `admittance_controller` 的包；该名称若仍由系统 underlay 提供，会和统一包的 legacy 插件声明冲突。`verify_ros.sh` 因此要求系统旧包不可发现，legacy 插件来源由 `tools/check_plugin_origin.sh` 另行核对。

## 无 ROS 的完整核心

C++17 编译器、CMake >= 3.16、Eigen >= 3.3；运行回归需 GoogleTest。Ubuntu 开发包对应 `build-essential`、`cmake`、`libeigen3-dev`、`libgtest-dev`。没有自动依赖下载。

生产源码仍只有一份，统一位于 `src/moon_jtac_controller`；统一包入口以 `JTAC_BUILD_ROS=OFF` 装配完整核心，`standalone/` 保留为兼容入口。纯构建包含命令历史和完整执行循环；ROS 运动学插件、legacy 串联插件、ROS 消息转换和 Action 通信由 ROS 构建提供。具体选项与安装命令见 [BUILDING.md](BUILDING.md)。
