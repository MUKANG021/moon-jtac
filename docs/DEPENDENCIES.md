# 开发与验收依赖

## ROS 基线

操作系统与发行版基线：Ubuntu 22.04、ROS 2 Humble。当前包的 `package.xml` 和 `CMakeLists.txt` 是实际依赖清单。主要外部依赖包括 ros2_control、controller_manager、control_msgs、trajectory_msgs、pluginlib、realtime_tools、generate_parameter_library、kinematics_interface、kinematics_interface_kdl、tf2/Eigen/KDL、TinyXML2 和 ament 测试工具。

其中 `kinematics_interface_kdl` 是集成测试动态加载的实现；`ros2_control_test_assets`、GTest/GMock、controller_manager 等是测试依赖。无需 `moon_moveit_config`、`moon_description_v2`、`rokae_inex_hardware` 或 CANopen 驱动。

具备 rosdep 与包源的机器可先在仓库根目录执行：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

安装系统依赖按接收环境权限执行；仓库脚本不会自动使用 sudo 或联网安装。若系统没有 rosdep 数据索引，先按该环境的 ROS 安装流程准备。

ROS 验证脚本使用固定系统路径和本次工作区 overlay，避免用户终端已 source 其他工程造成隐式依赖。本机已装的其他同名 `admittance_controller` 由本仓库 overlay 覆盖，实际包前缀会在测试前检查。

## 无 ROS 的现有纯模块

C++17 编译器、CMake >= 3.16、Eigen >= 3.3；运行回归需 GoogleTest。Ubuntu 开发包对应 `build-essential`、`cmake`、`libeigen3-dev`、`libgtest-dev`。没有自动依赖下载。

生产源码仍只有一份，来自 `src/admittance_controller`。当前便携构建不包含 ROS 运动学插件、命令历史、JTAC 主执行流程和 Action 等功能。
