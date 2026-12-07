# ROS2-Based-6-DOF-Robotic-Arm

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 24.04">
  <img src="https://img.shields.io/badge/MoveIt-2-4676B5" alt="MoveIt 2">
  <img src="https://img.shields.io/badge/C%2B%2B-Hardware-00599C?logo=cplusplus" alt="C++">
  <img src="https://img.shields.io/badge/Python-Vision-3776AB?logo=python&logoColor=white" alt="Python">
</p>

基于 ROS 2 Jazzy、MoveIt 2、ros2_control 与 RGB-D 视觉的实体机械臂控制系统。当前主线采用原始 STEP/DXF 重建的 Am1 CAD 机械臂模型，通过自定义 C++ `SystemInterface` 接入 YH-K32 总线舵机控制板，实现虚拟规划、真实关节反馈、实机轨迹执行和固定外置相机引导的目标接近实验。

> **当前主线：CAD 模型 + 眼在手外（Eye-to-Hand）固定相机。** 早期 `arm_description` / `arm_moveit_config` 中的眼在手上（Eye-in-Hand）视觉接触、示范和抓取实验是独立历史方案，仅在本文末尾归档，不属于当前 CAD 视觉执行链。两套方案共享部分通用代码，但不能混用模型、标定、TCP、夹爪单位或启动入口。
>
> 仓库沿用 6-DOF 命名，实际为五个独立旋转轴和一个主动夹爪执行器，不是六旋转轴工业机械臂。

<table>
  <tr>
    <td align="center" width="50%"><img src="docs/reference/2026-11-11/b0a7c4410f024515ddcc6f53945e0d60%281%29.jpg" alt="实体机械臂整体侧视" width="100%"><br>机械臂实物（历史照片）</td>
    <td align="center" width="50%"><img src="docs/cad_step/preview.png" alt="CAD URDF 模型预览" width="100%"><br>STEP 精细化 CAD 模型</td>
  </tr>
</table>

## 目录

- [1. 当前版本与开发沿革](#1-当前版本与开发沿革)
- [2. CAD 主线系统架构](#2-cad-主线系统架构)
- [3. 硬件组成](#3-硬件组成)
- [4. 工程目录](#4-工程目录)
- [5. CAD 建模与运动学](#5-cad-建模与运动学)
- [6. ros2_control 与实机驱动](#6-ros2_control-与实机驱动)
- [7. MoveIt 2 运动规划](#7-moveit-2-运动规划)
- [8. CAD 固定相机视觉定位](#8-cad-固定相机视觉定位)
- [9. CAD 视觉目标规划与夹爪实验](#9-cad-视觉目标规划与夹爪实验)
- [10. 环境配置与启动](#10-环境配置与启动)
- [11. ROS 2 通信接口](#11-ros-2-通信接口)
- [12. CAD 测试记录](#12-cad-测试记录)
- [13. 常见问题与排查](#13-常见问题与排查)
- [14. 后续开发计划](#14-后续开发计划)
- [15. 当前主线相关文档](#15-当前主线相关文档)
- [附录 A：旧版模型与眼在手上实验](#附录-a旧版模型与眼在手上实验)

## 1. 当前版本与开发沿革

### 1.1 Git 历史与版本边界

以下按 `main` 分支的实际提交划分开发阶段（日期为 UTC+8）。版本划分用于说明依赖关系，并非仓库已创建的 release 标签。

| 日期 | Git 提交 | 开发阶段 | 对应模型 |
| --- | --- | --- | --- |
| 2026-11-11 | [`815d726`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/815d7261e0e7a07772e51ce91ae688f81100c81c) | 初版 Xacro、MoveIt 虚拟控制 | 旧版 |
| 2026-11-14 | [`3d9148d4`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/3d9148d4) / [`c378cd66`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/c378cd66) | YH-K32 实机插件与虚实切换 | 旧版 |
| 2026-11-15 | [`f7405452`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/f7405452) | 眼在手上视觉靠近与示范 | 旧版 |
| 2026-11-18 | [`50ab5bfe`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/50ab5bfe) | 接触路径规划及固定腕旋转 | 旧版 |
| 2026-11-20 | [`a69c571a`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/a69c571a) | 球抓取任务与轴向 TCP 修正（实验记录为 11 月 19 日） | 旧版 |
| 2026-11-25 | [`1f4f9cc0`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/1f4f9cc0) | CAD V2 几何记录与导入工具 | CAD 几何准备 |
| 2026-11-27 | [`bb770eed`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/bb770eed) | 完整 CAD 模型、联动夹爪、MoveIt 与串口驱动集成（含 11 月 26 日测试） | CAD |
| 2026-11-27 | [`c26cd154`](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm/commit/c26cd154) | 固定外置相机标定与 CAD 目标运动流程 | CAD + Eye-to-Hand |

```mermaid
flowchart LR
    A[初版 Xacro] --> B[初版 MoveIt 与真实驱动]
    B --> C[眼在手上：视觉靠近与抓取实验]
    B -->|复用 ArmSystem| D[STEP / DXF CAD 重建]
    D --> E[CAD MoveIt 与联动夹爪]
    E --> F[固定外置相机标定]
    F --> G[CAD 视觉目标规划与实机靠近]
    C --> H[历史方案保留]
```

### 1.2 CAD 当前主线功能

| 模块 | 当前实现 |
| --- | --- |
| 机器人建模 | 基于 STEP 的精细化 URDF、153 个实体及碰撞凸包 |
| 运动学 | CAD TF 树、五轴 FK、KDL 位置逆解 |
| 运动规划 | MoveIt 2、OMPL、机器人自碰撞及已建模环境检查 |
| 轨迹控制 | 五轴手臂控制器与单主动夹爪控制器 |
| 实机驱动 | C++ SystemInterface、串口位置反馈、双向标定及异常检查 |
| 虚实切换 | GenericSystem 与 ArmSystem，CAD 模拟域 87 |
| 视觉感知 | YOLO 球类检测、对齐深度及三维反投影 |
| 外置相机 | Eye-to-Hand 样本采集、Park 外参估计、固定矩阵坐标变换 |
| 视觉运动 | CAD 指尖目标位置规划、实物预接近和球面接近实验 |
| 夹爪 | 独立开合实验；尚未完成可靠闭爪抓取与抬升 |

## 2. CAD 主线系统架构

本图只描述当前 CAD + Eye-to-Hand 版本。固定外置相机的目标变换由 `plan_fixed_camera_target.py` 直接读取外参矩阵完成，不经过旧版 `ball_to_base.py` 或旧相机 TF 发布器。

```mermaid
flowchart TD
    U[RViz / 用户目标] --> M[CAD MoveIt 2 / move_group]
    C[固定 Orbbec RGB-D 相机] --> V[ball_point.py：YOLO 与深度反投影]
    V -->|相机球面点| P[plan_fixed_camera_target.py]
    X[eye_to_hand_draft.json] -->|固定外参矩阵| P
    P -->|compute_fk / plan_kinematic_path| M
    M -->|规划轨迹| P
    P -->|execute_trajectory：显式执行| M
    R[arm_cad.urdf / arm_cad.srdf] --> M
    M -->|FollowJointTrajectory| CT[ros2_control 控制器]
    CT --> H{硬件接口}
    H --> G[GenericSystem 虚拟硬件]
    H --> A[ArmSystem CAD 模式]
    A -->|USB 串口| B[YH-K32 控制板]
    B --> S[000-005 总线舵机]
    S -->|位置反馈| B
    B --> A
    A --> JS[JointStateBroadcaster]
    G --> JS
    JS --> J[/joint_states/]
    J --> M
    J --> P
    J --> F[robot_state_publisher / CAD TF]
```

运动控制和视觉处理相互解耦；固定相机不随机械臂运动。CAD TF 用于机械臂状态与 FK，固定相机外参草稿不作为已验证的全局静态 TF 发布。

## 3. 硬件组成

| 硬件 | 用途 |
| --- | --- |
| RK3588S 平台 | ROS 2 节点、MoveIt 规划、视觉处理与系统管理 |
| YH-K32 控制板 | USB 串口与总线舵机通信 |
| 6 个总线舵机 | 五轴机械臂运动和夹爪开合 |
| Orbbec SV1301S_U3 深度相机 | RGB 与深度数据获取 |
| 机械臂连杆与联动夹爪 | 末端操作机构 |

<table>
  <tr>
    <td align="center" width="50%"><img src="docs/reference/2026-11-11/f8f3082a634b87c13c62f90c94d99f76%281%29.jpg" alt="机械臂上部与夹爪" width="100%"><br>机械臂上部及末端机构</td>
    <td align="center" width="50%"><img src="docs/reference/2026-11-11/992ba1009211fe170ce02b71541fd537%281%29.jpg" alt="底座关节" width="100%"><br>底座关节结构</td>
  </tr>
</table>

### 3.1 舵机与关节对应关系

| ID | CAD 关节名称 | 功能 | CAD 旋转轴 |
| --- | --- | --- | --- |
| 000 | `base_joint` | 底座旋转 | Z |
| 001 | `shoulder_joint` | 肩关节俯仰 | X |
| 002 | `elbow_joint` | 肘关节俯仰 | X |
| 003 | `wrist_pitch_joint` | 腕部俯仰 | X |
| 004 | `wrist_rotation_joint` | 腕部旋转 | Z |
| 005 | `gripper_drive_joint` | 夹爪主动驱动 | Y |

轴向均相对于对应关节局部坐标系。夹爪另外包含五个从动关节，由主动关节的 mimic 关系计算，不占用独立舵机 ID。

## 4. 工程目录

```text
ROS2-Based-6-DOF-Robotic-Arm/
├── arm_ws/
│   └── src/
│       ├── arm_description/          # 初版 Xacro、控制配置、启动文件
│       ├── arm_description_cad/      # CAD URDF、视觉与碰撞 STL
│       ├── arm_hardware/             # C++ 真实硬件插件、测试
│       ├── arm_moveit_config/        # 初版 MoveIt 与视觉 TF 配置
│       └── arm_cad_moveit_config/    # CAD MoveIt、实机标定与控制器
├── hardware/                         # 历史舵机标定与几何测量数据
├── tools/
│   ├── cad/                          # STEP 导出、夹爪联动、模型测试
│   ├── vision/                       # 视觉、标定、规划与抓取实验
│   └── servo_query_probe.py          # 舵机反馈查询工具
├── docs/                             # 设计文档、操作手册及测试记录
├── output/pdf/                       # 可打印标定棋盘
└── README.md
```

### 4.1 核心功能包

| 功能包 | 主要职责 | 关键入口 |
| --- | --- | --- |
| [`arm_description`](arm_ws/src/arm_description) | 初版模型及基本控制 | `urdf/arm.urdf.xacro`、`launch/control.launch.py` |
| [`arm_description_cad`](arm_ws/src/arm_description_cad) | CAD 精细模型 | `urdf/arm_cad.urdf`、`launch/preview.launch.py` |
| [`arm_hardware`](arm_ws/src/arm_hardware) | 自定义硬件接口及通信 | `src/arm_system.cpp`、`arm_hardware.xml` |
| [`arm_moveit_config`](arm_ws/src/arm_moveit_config) | 初版运动规划与视觉 TF | `launch/demo.launch.py`、`launch/real.launch.py` |
| [`arm_cad_moveit_config`](arm_ws/src/arm_cad_moveit_config) | CAD 规划与真实控制 | `launch/demo.launch.py`、`launch/real.launch.py` |

### 4.2 当前主线与历史模块的文件归属

| 分类 | 具体路径 | 用途 |
| --- | --- | --- |
| CAD 主线 | `arm_description_cad/urdf/arm_cad.urdf` | STEP 模型 |
| CAD 主线 | `arm_cad_moveit_config/launch/real.launch.py` | CAD 实机启动 |
| CAD 主线 | `arm_cad_moveit_config/launch/cad_hardware_description.py` | 生成实机 ros2_control XML |
| CAD 主线 | `tools/cad/` | 网格、四连杆、CAD 测试 |
| CAD 视觉 | `tools/vision/calibrate_eye_to_hand.sh` | 外置相机采集入口 |
| CAD 视觉 | `tools/vision/analyze_eye_to_hand.py` | 外置相机标定分析 |
| CAD 视觉 | `tools/vision/config/eye_to_hand_draft.json` | 固定相机外参草稿 |
| CAD 视觉 | `tools/vision/plan_fixed_camera_target.py` | CAD 指尖目标位置规划 |
| CAD 视觉 | `tools/vision/gripper_trial.py` | 独立 CAD 夹爪实验 |
| 两代共享 | `arm_hardware/src/arm_system.cpp` | 串口、生命周期、双模式映射 |
| 两代共享 | `tools/vision/ball_point.py`、`camera_utils.py`、`run.sh` | 相机检测和相机坐标输出 |
| 两代共享 | `tools/vision/collect_handeye.py`、`calibrate.sh` | 按显式 mode 分别采集标定数据 |
| 历史方案 | `arm_description/`、`arm_moveit_config/` | 旧模型、旧规划组与旧视觉 TF |
| 历史方案 | `ball_to_base.py`、`contact_moveit.py`、`grasp_ball.py`、`approach_demonstrated_target.py`、`record_approach.py`（均位于 `tools/vision/`） | 旧版 Eye-in-Hand 与抓取、示范实验 |

文件同处 `tools/vision/` 不代表它们属于同一版本。完整旧版兼容关系见附录 A。

## 5. CAD 建模与运动学

### 5.1 从 STEP 到 URDF

将原始 Am1 STEP 装配中的 153 个实体进行刚体分组，提取舵盘与关节轴线，根据 CAD 几何关系生成 Link、Joint、Origin 和 Axis，并分别导出视觉网格和碰撞网格。

```mermaid
flowchart LR
    A[STEP / DXF] --> B[实体提取与轴线识别]
    B --> C[刚体分组与关节坐标]
    C --> D[视觉 STL]
    C --> E[碰撞凸包 STL]
    D --> F[CAD URDF]
    E --> F
    F --> G[RViz / MoveIt]
```

| 模型数据 | 数值 |
| --- | ---: |
| STEP 实体数 | 153 |
| 视觉网格三角面 | 525,762 |
| 碰撞网格三角面 | 137,000 |
| 网格三角面减少比例 | 约 73.9% |
| 视觉网格离散参数 | 0.10 mm / 0.15 rad |

碰撞模型采用逐实体封闭凸包，保留实体之间的间隙；单个实体的孔与凹槽可能被填充。面数减少不代表碰撞计算耗时一定等比例降低。原始 CAD 仅提供几何信息，不能从中直接得到真实舵机零位、力矩、惯量和安全运动范围。

### 5.2 关键关节几何

| CAD 参数 | 长度 |
| --- | ---: |
| 底板底面至底座关节 | 67 mm |
| 底板底面至肩轴 | 105.401159 mm |
| 肩轴至肘轴轴向距离 | 105.069692 mm |
| 肘轴至腕俯仰轴轴向距离 | 87.161598 mm |
| 腕俯仰轴至 004 输出面 | 72 mm |
| 004 输出面至 CAD 指尖参考点轴向距离 | 98.97794 mm |

上述尺寸为 CAD 几何参数，不是经实物精密测量后的末端标定结果。完整参数参见 [`docs/cad_step/README.md`](docs/cad_step/README.md)。

### 5.3 TF 坐标树与正运动学

```mermaid
flowchart TD
    B[base_link] -->|base_joint| S[shoulder_mount]
    S -->|shoulder_joint| U[upper_arm_link]
    U -->|elbow_joint| F[forearm_link]
    F -->|wrist_pitch_joint| W[wrist_pitch_link]
    W -->|wrist_rotation_joint| R[wrist_rotation_link]
    R -->|fixed| T[tool0]
    R -->|fixed| P[cad_tip_reference]
    R --> G[夹爪主动与从动连杆]
```

正运动学通过关节角度和各级齐次变换计算末端位姿：

$$
{}^{base}T_{tip}=\prod_{i=1}^{5}{}^{i-1}T_i(q_i)\;{}^{5}T_{tip}
$$

`robot_state_publisher` 根据 URDF 与 `/joint_states` 发布动态、静态 TF。MoveIt 使用同一机器人模型计算 FK、IK 和碰撞状态。

### 5.4 夹爪四连杆与 mimic

CAD 模型中的夹爪有六个活动关节坐标，其中仅 `gripper_drive_joint` 独立受控。其他五个关节采用线性 mimic 近似：

$$q_{follower}=kq_{drive}+b$$

| 从动关节 | multiplier | offset |
| --- | ---: | ---: |
| `left_rocker_joint` | 0.9934791 | 0 |
| `left_finger_joint` | -1.0163844 | 0 |
| `right_drive_joint` | -1 | 0 |
| `right_rocker_joint` | -0.9934791 | 0 |
| `right_finger_joint` | 1.0163844 | 0 |

四连杆的精确闭环求解和线性拟合由 [`gripper_linkage.py`](tools/cad/gripper_linkage.py) 与 [`configure_gripper_mimic.py`](tools/cad/configure_gripper_mimic.py) 实现。原 0～0.58 rad 拟合区间中，记录的最大闭环位置偏差约 0.01952 mm；该值仅为数学模型拟合误差。后来扩展的负角度开口未包含在该原始误差统计中。

当前 CAD 命名目标为 `open = -0.14844025287 rad`、`close = 0.58 rad`，模型范围为 -0.153～0.58 rad；实际夹爪开口尺寸与抓持力仍需独立测量。

## 6. ros2_control 与实机驱动

### 6.1 控制框架

控制器与具体舵机硬件通过统一的 command/state interface 解耦。虚拟环境加载 `mock_components/GenericSystem`，实物环境加载自定义 `arm_hardware/ArmSystem`。

```mermaid
flowchart TD
    M[MoveIt 2] --> A[arm_trajectory_controller]
    M --> G[gripper_trajectory_controller]
    subgraph CM[Controller Manager]
      A --> R[Resource Manager]
      G --> R
      R --> J[joint_state_broadcaster]
    end
    R -->|position command| H[ArmSystem / GenericSystem]
    H -->|position and velocity state| R
    J --> S[/joint_states/]
```

| 控制器 | 控制对象或用途 |
| --- | --- |
| `joint_state_broadcaster` | 发布关节位置和速度 |
| `arm_trajectory_controller` | 五个旋转关节 |
| `gripper_trajectory_controller` | 单个夹爪主动关节 |

CAD 实机配置提供 6 个独立位置指令接口、11 个活动关节的位置和速度状态接口。夹爪从动状态根据主动关节实测位置及 mimic 系数计算。

### 6.2 自定义 C++ 硬件接口

核心源码：[`arm_system.cpp`](arm_ws/src/arm_hardware/src/arm_system.cpp)。驱动继承 `hardware_interface::SystemInterface`，使用 pluginlib 注册，在运行时由 ros2_control 加载。

```cpp
class ArmSystem : public hardware_interface::SystemInterface {
    // 生命周期、接口导出、read/write 和串口控制
};

PLUGINLIB_EXPORT_CLASS(
    arm_hardware::ArmSystem,
    hardware_interface::SystemInterface)
```

| 函数 | 主要职责 |
| --- | --- |
| `on_init()` | 校验关节数、名称、顺序、标定及安全参数 |
| `on_configure()` | 打开串口并读取舵机反馈 |
| `on_activate()` | 读取真实位置、初始化目标值并进入活动状态 |
| `export_state_interfaces()` | 向框架提供位置和速度状态 |
| `export_command_interfaces()` | 向框架提供主动关节的位置指令接口 |
| `read()` | 轮询舵机反馈、更新状态、检测反馈过期 |
| `write()` | 目标角度转换、范围与跟踪检查、下发变化指令 |
| `on_deactivate()` | 禁止继续活动控制，不主动释放扭矩 |
| `on_cleanup()` | 关闭串口、释放资源 |

### 6.3 Linux 用户态串口通信

串口配置为 115200 baud、8N1，无硬件流控。驱动使用 `open`、`termios`、`poll`、`read`、`write`、`flock` 等 Linux 用户态接口实现非阻塞读写、限时等待与协作式独占访问。

协议示例（仅说明帧格式）：

```text
#000PRAD!           查询 000 号舵机位置
#000P1600!          返回位置 Raw 1600
#000P1600T0180!     运动帧：位置 1600，时间 180 ms
```

接收程序检查帧头、帧尾、ID 和数字字段；仅对缺少回复的查询重试，写入错误和断开不盲目重发。串口协议由驱动封装，上层 MoveIt 不直接发送舵机协议帧。

### 6.4 关节标定与双向转换

ROS 2 旋转关节使用 rad，舵机返回原始位置编码 Raw。CAD 模式采用有符号的线性标定：

$$q=(raw-raw_{zero})k$$

$$raw=\operatorname{round}(raw_{zero}+q/k)$$

当前 CAD 标定配置见 [`hardware_calibration.yaml`](arm_ws/src/arm_cad_moveit_config/config/hardware_calibration.yaml)。

| ID | Raw 零位 | 比例方向 | 配置 Raw 范围 |
| --- | ---: | ---: | --- |
| 000 | 1600 | + | 500～2500 |
| 001 | 1500 | + | 700～2300 |
| 002 | 1500 | − | 500～2500 |
| 003 | 1500 | + | 500～2500 |
| 004 | 1500 | + | 500～2500 |
| 005 | 1500 | + | 1100～1770 |

比例绝对值为 0.00235619449 rad/raw，即约 0.135°/raw。负比例用于纠正 CAD 关节正方向与舵机读数方向的差异。CAD 真实启动器依据 Raw 范围生成关节角限制，夹爪再与模型角度范围取交集。

当前 `mapping_accepted_for_control: true`，但 `calibration_verified: false`；这代表映射已接受用于受控实验，而非完成独立精度标定。上表范围不是认证的机械安全限位。旧版映射仅用于附录 A 的 legacy 模式，不参与当前 CAD 控制。

### 6.5 控制循环与安全检查

```mermaid
flowchart LR
    R[read: 获取真实反馈] --> U[update: 轨迹插值与目标更新]
    U --> W[write: 校验并下发目标]
    W --> R
```

CAD 真实控制器配置 `update_rate: 50`，名义周期为 20 ms。驱动每轮查询一个舵机，若实际控制循环达到 50 Hz，则每个舵机名义反馈频率约 8.33 Hz；受同步串口等待影响，实际周期可能更长。

| 参数 | 当前 CAD 配置 |
| --- | ---: |
| 单次查询等待 | 40 ms |
| 缺回复额外重试 | 最多 2 次 |
| 最大反馈年龄 | 1200 ms |
| 最大跟踪偏差 | 80 Raw |
| 指令运动时间 | 180 ms |
| 最小发送变化量 | 2 Raw |
| 单次步长检查 | 当前关闭（配置阈值 8 Raw） |
| 实机运动默认权限 | 禁止 |

驱动启动时以反馈位置初始化目标，不主动回零；写入前检查反馈有效性、Raw 范围、运动权限及跟踪误差。发生异常返回 ERROR，由控制框架处理。该机制不是安全认证的急停系统，不能代替机械支撑、外部停机措施或经过验证的物理限位。

## 7. MoveIt 2 运动规划

### 7.1 规划流程

```mermaid
flowchart TD
    A[当前关节状态与目标] --> B[机器人模型和约束]
    B --> C[IK 或关节目标]
    C --> D[OMPL 关节空间搜索]
    E[Planning Scene 碰撞环境] --> D
    D --> F[路径有效性检查]
    F --> G[时间参数化]
    G --> H[RobotTrajectory]
    H --> I[FollowJointTrajectory Action]
    I --> J[ros2_control 执行]
```

规划层通过 SRDF 定义 `arm` 与 `gripper` 规划组，分别处理手臂运动和夹爪联动。`arm` 运动链由 `base_link` 延伸至 `cad_tip_reference`。

### 7.2 运动学与规划约束

当前 CAD 配置使用 KDL 插件：

```yaml
arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_timeout: 0.1
  kinematics_solver_search_resolution: 0.005
  position_only_ik: true
```

由于手臂有五个独立旋转轴，任意六维目标位姿不一定可达；新版采用位置逆解，不能把位置规划成功等同于夹爪抓持姿态正确。规划管线为 OMPL，具体采样规划算法以运行时配置和日志为准。

CAD `joint_limits.yaml` 中手臂规划速度上限为 0.5 rad/s、加速度上限为 0.5 rad/s²；夹爪主动关节速度上限为 0.3 rad/s，默认速度及加速度缩放均为 0.1。这些是配置值，不是实测性能。

### 7.3 碰撞检查与轨迹执行

CAD 碰撞模型保留机械结构细节，SRDF 对直接相邻或机械联动的指定连杆组合设置碰撞豁免，其余组合参与检查。外部桌面、球、线缆及相机等需要加入 Planning Scene，才会被规划器作为相应碰撞对象处理。

MoveIt 通过 `FollowJointTrajectory` 将轨迹分发到手臂及夹爪控制器。执行成功受控制器容差影响，并不代表实体末端精确达到指定空间坐标。

相关配置：[`arm_cad_moveit_config/config`](arm_ws/src/arm_cad_moveit_config/config)。

## 8. CAD 固定相机视觉定位

### 8.1 相机检测与三维反投影（共享感知模块）

[`ball_point.py`](tools/vision/ball_point.py) 通过 Orbbec SDK 读取 RGB 与深度图像，执行软件深度对齐，以 YOLO11n 权重、CPU 推理和类别 32 检测球类目标。该节点只输出相机光学坐标系中的球面点，不包含机器人模型相关的外参转换。

```mermaid
flowchart TD
    A[RGB / Depth 帧] --> B[软件深度对齐]
    B --> C[YOLO 球类检测]
    C --> D[检测框中心和深度 ROI]
    D --> E[深度有效值筛选与中值计算]
    E --> F{唯一检测且深度可靠?}
    F -->|否| G[发布无效状态]
    F -->|是| H[去畸变与三维反投影]
    H --> I[/vision/ball_surface_point/]
```

深度 ROI 半径由检测框较短边的 15% 决定（最少 2 像素）；有效深度为 100–10000 mm，要求至少 5 个有效像素且占 ROI 不少于 50%。以 10%–90% 分位差剔除不稳定深度。无畸变针孔模型下：

$$X=\frac{(u-c_x)Z}{f_x},\qquad Y=\frac{(v-c_y)Z}{f_y}$$

实际代码调用 `cv2.undistortPoints` 得到归一化视线，再乘深度 Z。输出单位为 m，X 向右、Y 向下、Z 向前。输出为可见球面而非球心，时间戳为主机收帧时间（推理前），不是硬件曝光同步时间。

### 8.2 Eye-to-Hand 标定：固定相机，移动棋盘

相机固定在机械臂外部，棋盘刚性安装在 004 后方的 `wrist_rotation_link` 对应末端，保持相机和底座不动。与眼在手上不同，待求变换为底座至相机的固定外参。

记 $B_i={}^{base}T_{wrist,i}$，$C_i={}^{camera}T_{board,i}$，$X={}^{base}T_{camera}$，$Y={}^{wrist}T_{board}$，每个静止采样满足：

$$B_iY=XC_i,\qquad Y=B_i^{-1}XC_i$$

[`collect_handeye.py`](tools/vision/collect_handeye.py) 按 `eye-to-hand` 模式采集棋盘位姿、内参、真实关节反馈及底座到腕部的 TF。[`analyze_eye_to_hand.py`](tools/vision/analyze_eye_to_hand.py) 以 $B_i^{-1}$ 和 $C_i$ 为输入调用 OpenCV `calibrateHandEye`，检查各样本推算的固定棋盘安装变换一致性，并计算留一验证误差。

```mermaid
flowchart LR
    A[固定相机与底座] --> B[末端固定棋盘]
    B --> C[多组静止姿态采集]
    C --> D[棋盘位姿 + 实测腕部 TF]
    D --> E[OpenCV 手眼求解与留一分析]
    E --> F[固定 T_base_camera 草稿]
    F --> G[CAD 目标点坐标转换]
```

当前 [`eye_to_hand_draft.json`](tools/vision/config/eye_to_hand_draft.json) 的记录：

| 参数 | 值 |
| --- | --- |
| 方法 | PARK |
| 样本数 | 14 |
| 留一平均平移误差 | 17.167 mm |
| 留一最大平移误差 | 29.027 mm |
| 相机相对底座平移（估计，m） | (-0.135861, 0.186480, 0.408873) |
| 状态 | `draft_preview_only` |

以上是标定一致性诊断指标，不是独立实测定位精度。旧版 `camera_handeye.json` 的 15 组样本和 13.4 mm RMS 不适用于该固定相机方案。

采集入口 [`calibrate_eye_to_hand.sh`](tools/vision/calibrate_eye_to_hand.sh) 当前明确传入 `--mode eye-to-hand --mount-frame wrist_rotation_link --square-mm 10`，配套棋盘为 8×6 内角点、10 mm 方格。历史说明曾写 18 mm；必须按实际打印并测量的方格尺寸选择参数，不能将两个规格混用。

## 9. CAD 视觉目标规划与夹爪实验

### 9.1 固定相机目标规划

核心程序：[`plan_fixed_camera_target.py`](tools/vision/plan_fixed_camera_target.py)。它直接订阅 `/vision/ball_surface_point` 与 `/joint_states`，而不是订阅旧版 `/vision/ball_surface_point_base`。通过 `/compute_fk` 获取 `cad_tip_reference` 当前坐标 $p_{tip}$，读取固定相机矩阵 $X$ 将球面点转换为底座坐标 $p_s$：

$$\begin{bmatrix}p_s\\1\end{bmatrix}=X\begin{bmatrix}p_c\\1\end{bmatrix}$$

设预接近距离为 $d$（默认 0.05 m），目标为当前指尖至球面连线上距离球面 $d$ 的点：

$$p_{goal}=p_s-d\frac{p_s-p_{tip}}{\lVert p_s-p_{tip}\rVert}$$

```mermaid
flowchart TD
    A[新鲜关节反馈与相机球面点] --> B[compute_fk：CAD 指尖位置]
    A --> C[读取固定相机外参矩阵]
    C --> D[计算底座球面坐标]
    B --> E[计算预接近目标]
    D --> E
    E --> F[plan_kinematic_path：arm + OMPL]
    F --> G{规划成功?}
    G -->|否| X[记录失败]
    G -->|是| H[发布 display_planned_path 和 JSON]
    H --> I{显式 execute?}
    I -->|否| J[仅预览]
    I -->|是| K[复查反馈时效及目标稳定性]
    K --> L[execute_trajectory]
    L --> M[记录结果，不控制夹爪]
```

| 实现项 | 当前参数或行为 |
| --- | --- |
| 规划组 | `arm` |
| 目标链接 | `cad_tip_reference` |
| 规划管线 | OMPL |
| 目标区域 | 半径 5 mm 的位置约束球 |
| 姿态约束 | 未指定 |
| 规划时间 / 尝试次数 | 8 s / 5 次 |
| 速度 / 加速度缩放 | 0.1 / 0.1 |
| 消息新鲜度 | 小于 0.5 s |
| 执行前目标变化检查 | 不超过 1 cm |
| 规划输出 | `tools/vision/analysis/latest_target_plan.json` |

`--xyz X Y Z` 可直接指定底座目标（m），跳过相机输入。默认只规划并发布轨迹；`--execute` 才请求单次轨迹执行。该程序没有调用旧版接触规划、球心估计或抓取任务，也没有闭爪逻辑。5 mm 目标约束是模型规划约束，不是实物定位精度。预接近目标沿当前指尖到球面的连线生成，但 OMPL 路径本身不保证是直线。

### 9.2 CAD 夹爪独立试验

[`gripper_trial.py`](tools/vision/gripper_trial.py) 通过 `/move_action` 请求 CAD `gripper` 规划组动作。`--open` 与 `--close` 分别指定主动关节 -0.14844025287 rad 和 0.58 rad；默认仅规划，显式 `--execute` 才执行。它与固定相机靠近程序是独立入口，当前尚未连接成经过验证的自动抓取状态机。

2026-11-27 记录：5 cm 预接近轨迹与球面接近轨迹各执行成功一次；随后闭爪时目标 Raw 1545、反馈 Raw 1464，偏差 81 超过 80 阈值，硬件与控制器停用。没有抬升或确认抓取成功的证据。

**当前版本实现的是固定相机视觉目标规划和实机靠近，不是已完成可靠自主抓取。** 后续需验证外参、抓持 TCP、实际开口曲线、抓持姿态、场景障碍物与夹爪跟踪，再将阶段动作集成为完整任务。

## 10. 环境配置与启动

### 10.1 开发环境

- Ubuntu 24.04 / ROS 2 Jazzy
- MoveIt 2、ros2_control、ros2_controllers、RViz2
- C++、Python 3、colcon、rosdep
- 视觉模块另需 Orbbec SDK / pyorbbecsdk、OpenCV、NumPy、Ultralytics 与可用模型权重

视觉脚本和 shell 启动器保留开发机器上的 SDK、虚拟环境和模型路径；迁移到其他机器前需修改相应路径。模型权重、SDK 和本地采集数据不随仓库分发。

### 10.2 获取并编译工程

```bash
git clone https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm.git
cd ROS2-Based-6-DOF-Robotic-Arm
source /opt/ros/jazzy/setup.bash
cd arm_ws

# 如尚未安装依赖，先完成 rosdep 初始化与更新
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
cd ..
```

以下命令默认在仓库根目录执行，并已加载工作空间环境。新终端需要重新 source。

### 10.3 CAD 模型预览

```bash
ros2 launch arm_description_cad preview.launch.py
```

用于检查原始 CAD 装配、关节轴和夹爪联动。仅操作模型，不连接实物硬件。

### 10.4 CAD 虚拟硬件与 MoveIt

```bash
ros2 launch arm_cad_moveit_config demo.launch.py
```

在 RViz MotionPlanning 面板选择 `arm` 或 `gripper` 规划组，选择命名目标或关节角度后点击 Plan / Execute。CAD demo 使用 `ROS_DOMAIN_ID=87` 隔离实机环境。

另开终端检查：

```bash
source /opt/ros/jazzy/setup.bash
source arm_ws/install/setup.bash
export ROS_DOMAIN_ID=87
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

GenericSystem 是虚拟状态执行，不包含真实舵机、负载、重力或抓取接触动力学。

### 10.5 CAD 实机只读启动

先确认供电、机械支撑和外部停止措施，退出其他占用串口的程序。不要同时启动两套实机控制器。

```bash
ls -l /dev/serial/by-id/
export ROS_DOMAIN_ID=0
ros2 launch arm_cad_moveit_config real.launch.py
```

默认串口为 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`。也可显式选择已核实的设备：

```bash
ros2 launch arm_cad_moveit_config real.launch.py serial_port:=/dev/ttyUSB0
```

默认只启动关节状态广播控制器，不激活运动控制器。检查 `/joint_states`、TF、实物姿态与模型一致性后，再按[实机接入手册](docs/cad_step/hardware.md)进行受控运动测试。物理方向、零位、限位和停止措施未核实之前，不应开启 `enable_motion`；`limits_verified` 是操作者确认参数，不是自动物理安全认证。

### 10.6 固定相机目标规划预览（CAD）

完成 CAD 真实反馈启动后，在另一个终端加载环境，确认相机 SDK 与模型路径：

```bash
export ROS_DOMAIN_ID=0
bash tools/vision/run.sh
```

再开一个终端：

```bash
source /opt/ros/jazzy/setup.bash
source arm_ws/install/setup.bash
export ROS_DOMAIN_ID=0
python3 tools/vision/plan_fixed_camera_target.py --standoff 0.05
```

默认进行规划预览，不下发动作。固定相机使用草稿外参，目标位置及碰撞场景应独立核对。也可以在无视觉数据的情况下使用 `--xyz X Y Z` 输入已知底座坐标（m）。详细操作见 [`tools/vision/README.md`](tools/vision/README.md)。

### 10.7 固定外置相机标定采集

在仓库根目录运行，先启动 CAD 实机反馈，关闭其他占用相机的程序。棋盘刚性固定于腕旋转后的末端；相机和底座保持静止。按实际方格尺寸采集，脚本默认 10 mm：

```bash
bash tools/vision/calibrate_eye_to_hand.sh
```

机械臂每次姿态稳定后采集，按 S 保存、Q 退出。建议覆盖多种俯仰及旋转方向；采集脚本不发送运动。采集后以本机相机 Python 环境运行离线分析：

```bash
python3 tools/vision/analyze_eye_to_hand.py tools/vision/captures/实际采集目录
```

不得将旧版眼在手上采集目录用于该分析。旧版模型及旧视觉启动流程仅见附录 A。

## 11. ROS 2 通信接口

| 接口 | 类型 | 用途 |
| --- | --- | --- |
| `/joint_states` | Topic / JointState | 关节位置和速度反馈 |
| `/robot_description` | Topic | 机器人描述 |
| `/tf`、`/tf_static` | Topic | 动态与静态坐标变换 |
| `/display_planned_path` | Topic | 规划轨迹可视化 |
| `/compute_fk` | Service | 正运动学计算 |
| `/compute_ik` | Service | MoveIt 逆运动学接口 |
| `/plan_kinematic_path` | Service | CAD 固定相机程序请求运动规划 |
| `/compute_cartesian_path` | Service | 笛卡尔路径计算 |
| `/move_action` | Action | MoveGroup 规划与执行请求 |
| `/execute_trajectory` | Action | 执行已有规划轨迹 |
| `/arm_trajectory_controller/follow_joint_trajectory` | Action | 手臂轨迹执行 |
| `/gripper_trajectory_controller/follow_joint_trajectory` | Action | 夹爪轨迹执行 |
| `/vision/ball_surface_point` | Topic / PointStamped | 相机坐标系球面点 |
| `/vision/ball_status` | Topic / String | 视觉有效性与状态 |
| `/vision/preview/compressed` | Topic / CompressedImage | 检测图像预览 |

具体接口是否存在取决于当前启动的模型、控制器及视觉程序；实机只读模式不会激活轨迹控制器。

## 12. CAD 测试记录

### 12.1 验证记录

| 日期 | 测试内容 | 结果与边界 |
| --- | --- | --- |
| 2026-11-26 | CAD 虚拟运动规划及碰撞检查 | OMPL 规划 71 个轨迹点并成功执行；重叠障碍物被检测 |
| 2026-11-26 | CAD 底座 +2° 实机测试 | 规划、执行均返回成功；反馈位移约 1.215°，误差约 0.785°，未通过精确到位检查 |
| 2026-11-27 | CAD 完整控制器启动及方向调整 | 用户报告实机启动运行成功；独立全机关节精度标定仍待完成 |
| 2026-11-27 | 固定相机实机视觉接近 | 预接近、球面接近各完成一次；夹爪闭合因 81 Raw 跟踪偏差超过 80 Raw 阈值中止，无成功抓取或抬升证据 |

以上是仓库已有记录，不代表本 README 编写时重新执行了测试。原始底座数据见 [`real_base_test_2026-11-26.json`](docs/cad_step/real_base_test_2026-11-26.json)。

### 12.2 测试程序

| 文件或目录 | 覆盖内容 |
| --- | --- |
| `arm_hardware/test/serial_retry.cpp` | 查询重试与串口故障 |
| `arm_hardware/test/cad_mapping.cpp` | CAD Raw 映射、从动状态、只读模式和越界拒绝 |
| `tools/cad/test_hardware_description.py` | 动态硬件描述及标定校验 |
| `tools/cad/test_gripper_linkage.py` | 夹爪联动几何 |
| `tools/cad/test_moveit_collision.py` | 规划场景碰撞检查 |
| `tools/cad/test_moveit_integration.py` | CAD MoveIt 集成 |
| `tools/cad/test_real_base_moveit.py` | CAD 底座实机专项验证（不是普通模拟测试） |

基础回归命令（不下发真实运动）：

```bash
cd arm_ws
colcon build --packages-select arm_hardware --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select arm_hardware
colcon test-result --verbose
```

CAD 规划和夹爪集成测试需启动对应隔离虚拟环境并设置 ROS_DOMAIN_ID=87。其他测试的依赖与执行方式参见各模块文档；不要将包含实机执行选项的脚本当作普通自动化测试运行。

## 13. 常见问题与排查

```bash
# 节点和控制器
ros2 node list
ros2 control list_controllers
ros2 control list_hardware_interfaces

# 实际反馈
ros2 topic echo /joint_states --once
ros2 topic hz /joint_states

# CAD 末端 TF
ros2 run tf2_ros tf2_echo base_link cad_tip_reference

# 规划和执行接口
ros2 service list
ros2 action list

# 设备连接
lsusb
ls -l /dev/serial/by-id/
```

| 现象 | 排查方向 |
| --- | --- |
| RViz 不显示机械臂 | robot_description、工作空间环境、模型网格路径 |
| 虚拟模型无法查询 | 检查 ROS_DOMAIN_ID 是否为 87 |
| Plan 成功但无法 Execute | 检查运动控制器是否 active、Action 映射及只读权限 |
| 实物方向与模型相反 | 核对 CAD 标定符号、零位及对应关节轴，不只修改发送方向 |
| `Missing PRAD response` | 排查供电、接线、USB 识别、串口占用及舵机反馈 |
| `tracking mismatch` | 核对实际反馈、负载、阻力及轨迹目标，避免单纯放宽阈值 |
| `IK failed: -31` | 检查目标可达性、姿态约束、TCP、外参及模型版本 |
| `TF extrapolation` | 检查关节反馈、消息时间戳、TF 更新及控制器状态 |
| `START_STATE_INVALID` | 检查起始关节范围、碰撞、夹爪角度及 Raw 量化边界 |
| 视觉目标位置偏移 | 核对 RGB-D 对齐、相机内参、外参、TCP 与桌面基准 |

优先查看 `~/.ros/log/` 下最新 ros2_control_node 与 move_group 的首个错误。发生硬件异常后，应先排查根因并恢复设备状态，不依赖 RViz Reset 或重复执行恢复运动。

## 14. 后续开发计划

- [x] 基于 C++ SystemInterface 的真实舵机驱动
- [x] STEP 精细化模型、碰撞网格与夹爪联动
- [x] CAD 真实反馈与受控实机轨迹执行
- [x] RGB-D 球类识别及三维坐标计算
- [x] 固定外置相机标定样本采集与初步外参估计
- [x] 固定相机视觉接近实机实验
- [ ] 完成全机关节零位、方向、比例、回差及安全范围的独立测量
- [ ] 完成相机外参和真实抓持 TCP 的独立误差验证
- [ ] 测量控制循环延迟、反馈年龄、丢包率与实际末端定位误差
- [ ] 优化夹爪跟踪异常，建立开口角度与实际夹持宽度的标定曲线
- [ ] 基于 CAD 模型设计独立完整抓取任务，建立桌面及目标碰撞场景（旧版任务仅作为算法参考）
- [ ] 增加可靠的抓取成功判断和失败恢复机制，统计真实抓取成功率

## 15. 当前主线相关文档

| 文档 | 内容 |
| --- | --- |
| [CAD 模型构建](docs/cad_step/README.md) | STEP 几何、模型来源和导出流程 |
| [CAD MoveIt 配置](docs/cad_step/moveit.md) | 规划、碰撞与虚拟验证 |
| [CAD 实机接入](docs/cad_step/hardware.md) | 舵机映射、实际反馈和受控运动流程 |
| [CAD 夹爪](docs/cad_step/gripper.md) | 四连杆计算与 mimic 近似 |
| [固定相机视觉说明](tools/vision/README.md) | 固定相机采集、规划及实验记录 |
| [参考资料](docs/reference/README.md) | 硬件手册、实物照片及历史截图 |

历史文档中的早期结论可能被后续提交替代。当前配置优先以实际 YAML、URDF、Launch 与脚本为准。

框架与技术资料：[ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)、[MoveIt 2](https://moveit.picknik.ai/)、[ros2_control](https://control.ros.org/jazzy/)、[OpenCV](https://docs.opencv.org/)、[Ultralytics](https://docs.ultralytics.com/)。

项目中的 CAD 原始图纸、硬件手册和第三方组件分别适用其原有权利及许可；仓库未明确提供全工程统一授权声明，不应将局部许可证视为整个工程的许可证。

---

## 附录 A：旧版模型与眼在手上实验

本附录仅用于开发历史回溯，**不属于当前 CAD + Eye-to-Hand 运行链**。不要将下述命令与 CAD 实机同时运行。

### A.1 两代系统的不可混用项

| 项目 | 旧版 Eye-in-Hand（历史） | CAD + Eye-to-Hand（当前） |
| --- | --- | --- |
| 模型 | `arm_description/urdf/arm.urdf.xacro` | `arm_description_cad/urdf/arm_cad.urdf` |
| MoveIt | `arm_moveit_config` | `arm_cad_moveit_config` |
| 俯仰轴 | Y | X |
| 底座几何基准 | 旧模型肩轴高 70 mm | CAD 底板至肩轴 105.401 mm |
| 手臂规划末端 | `tool0` | `cad_tip_reference` |
| 接触规划 | `contact_arm`、`contact_tcp_approx` | CAD `arm` 位置约束 |
| 指尖参考 | 004 轴向 110 mm | 004 输出面至参考点轴向 98.978 mm（另有 Y 偏移 1 mm） |
| 夹爪主动关节 | `left_finger_joint`，米 | `gripper_drive_joint`，弧度 |
| 相机安装 | 腕俯仰连杆，随机械臂运动 | 固定于外部，不随机械臂运动 |
| 标定 JSON | `arm_moveit_config/config/camera_handeye.json` | `tools/vision/config/eye_to_hand_draft.json` |
| 变换方式 | 检测时刻动态 TF + 安装外参 | 直接读取固定齐次矩阵 |
| 目标规划 | `contact_moveit.py` / `grasp_ball.py` | `plan_fixed_camera_target.py` |
| 夹爪控制 | 旧米制夹指控制 | `gripper_trial.py`，CAD 弧度接口 |
| 实机驱动模式 | legacy | cad |

### A.2 旧版完整链路

```mermaid
flowchart TD
    A[腕部安装 Orbbec 相机] --> B[ball_point.py]
    B --> C[ball_to_base.py]
    D[旧 camera_tf.launch.py] --> C
    E[旧模型 joint_states 与动态 TF] --> C
    C --> F[/vision/ball_surface_point_base/]
    F --> G[contact_moveit.py 或 grasp_ball.py]
    G --> H[旧 arm_moveit_config]
    H --> I[ArmSystem legacy 模式]
```

旧相机安装于 `wrist_pitch_link`，不会随 004 腕旋转。底座到相机变换随关节状态变化：

$$ {}^{base}T_{camera}(t)={}^{base}T_{wrist}(t){}^{wrist}T_{camera} $$

`ball_to_base.py` 按检测时间查询 TF，将相机球面点转换为底座点。历史手眼标定 15 组样本的留一 RMS 约 13.4 mm，未独立验证。旧版接触程序使用 `contact_arm` 位置逆解、固定 004 腕角和 110 mm 轴向接触 TCP，沿退让直线计算笛卡尔段并反转时间，再与自由空间轨迹拼接。`grasp_ball.py` 使用旧版 `arm` 完整位姿求解、球面到球心近似、米制夹爪开度，规划预抓取、接近、闭爪和抬升；不能直接用于新版 CAD。

<p align="center">
  <img src="docs/reference/2026-11-11/%E6%88%AA%E5%B1%8F2026-11-11%20%E4%B8%8B%E5%8D%884.12.21.png" alt="早期 RViz MoveIt 规划界面" width="85%">
</p>
<p align="center">早期 URDF 模型的 RViz / MoveIt 规划界面（历史开发截图）</p>

### A.3 历史实验结果

- 初版固定示范姿态复现已通过实机执行记录，不等于自主视觉跟踪。
- 11 月 19 日旧版隔离虚拟抓取实验完成全部阶段，21 项回归测试通过；没有真实接触动力学。
- 同日两次实物抓取尝试均出现 IK 无解，未发送完整抓取动作。
- 这些结果不能算作 CAD 模型的测试，也不能作为 CAD 自主抓取已完成的证据。

### A.4 历史启动入口与资料

```bash
# 仅在独立旧版环境使用
ros2 launch arm_moveit_config demo.launch.py
# 旧版实机只读，停止 CAD 实机进程后方可启动
ros2 launch arm_moveit_config real.launch.py serial_port:=/dev/ttyUSB0
```

完整旧视觉启动请参阅 [旧版视觉与机械臂操作手册](docs/vision_arm_operations.md)、[旧版接触规划](docs/contact_moveit.md)、[旧版抓取实验](docs/grasp_ball.md)、[旧模型几何记录](docs/arm_geometry_calibration.md)、[历史开发记录](docs/records/README.md)。旧版的 `camera_tf.launch.py`、`fingertip_tf.launch.py`、`ball_to_base.py` 和 `grasp_ball.py` 均不列入当前主线的启动指令。

---

**Maintainer:** [KiloMing](https://github.com/KiloMing)  
**Repository:** [ROS2-Based-6-DOF-Robotic-Arm](https://github.com/KiloMing/ROS2-Based-6-DOF-Robotic-Arm)  
**README 内容基准：** `main` / `c26cd154`，现行配置与仓库历史实验记录。
