# Hero Chassis Controller (英雄机器人麦克纳姆轮底盘控制器)

* **作者 (Author)**: lilinle1
* **开发环境**: Ubuntu (2024) + Docker (`my_ros_noetic:v1`) + CLion (Docker Toolchain)
* **仓库地址**: `https://github.com/lilinle1/hero_chassis_controller`

## 1. 考核指标完成情况总览

| 需求项 | 状态 | 实现概述 |
| :--- | :---: | :--- |
| **必做 1 & 2** | ✅ | 跑通 `rm_description_for_task` 与 `simple_chassis_controller`，使用 `catkin build` 与 CLion `Attach to Process (gzserver)` 进行断点调试 |
| **选做 1：创建新包** | ✅ | 基于 `rm_template` 构建 `hero_chassis_controller`，完整配置 `CMakeLists.txt`、`package.xml` 与插件导出文件 |
| **选做 2：版本管理** | ✅ | 按功能模块分步提交 Commit，包含分支开发与合并冲突处理记录 |
| **选做 3：代码规范** | ✅ | 严格遵循 ROS C++ Style Guide |
| **选做 4：四轮速度 PID** | ✅ | 使用 4 个独立的 `control_toolbox::Pid` 控制器，支持 `config/controllers.yaml` 参数配置及 `rqt_reconfigure` / `rqt_plot` 实时调参绘图 |
| **选做 5：逆运动学解算** | ✅ | 订阅 `/cmd_vel` (`geometry_msgs/Twist`)，解算四个麦克纳姆轮期望角速度 |
| **选做 6：正运动学里程计** | ✅ | 根据四轮实际角速度解算底盘实际速度并积分，发布 `/odom` (`nav_msgs/Odometry`) 并广播 `odom -> base_link` TF 变换 |
| **选做 7：全局坐标系控制** | ✅ | 使用 `tf::TransformListener::transformVector` 将全局坐标系（`odom`）下的速度指令转换至底盘坐标系（`base_link`），可在配置文件中切换 `base` / `global` 模式 |
| **选做 8：特色功能** | ✅ | 1. 配置文件可设定底盘线加速度与角加速度限制（斜坡速度规划防打滑）；<br>2. 集成 `teleop_twist_keyboard` 全向键盘控制；<br>3. 三段式电机过温保护（线性降额 + 高温锁死 + 滞回恢复） |
| **实车部署 (`rm_hw`)** | ✅ | 新增实车 CAN 总线/电机映射 (`config/rm_hw.yaml`)、实车 PID 与温控参数 (`config/controllers_real.yaml`) 及实车启动文件 (`launch/hero_real.launch`)，与仿真共用同一控制器插件 |

---

## 2. 运动学模型（O型麦克纳姆轮布局）

设底盘轮距为 $W = 0.4\text{ m}$（参数 `wheel_track`），轴距为 $L = 0.4\text{ m}$（参数 `wheel_base`），几何半和 $k = \frac{W + L}{2} = 0.4\text{ m}$，麦轮半径为 $R = 0.07625\text{ m}$。

### 2.1 逆运动学（底盘期望速度 $\rightarrow$ 四轮期望角速度）
$$\begin{bmatrix} \omega_{lf} \\ \omega_{rf} \\ \omega_{lb} \\ \omega_{rb} \end{bmatrix} = \frac{1}{R} \begin{bmatrix} 1 & -1 & -k \\ 1 & 1 & k \\ 1 & 1 & -k \\ 1 & -1 & k \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega_z \end{bmatrix}$$

### 2.2 正运动学（四轮实际角速度 $\rightarrow$ 底盘实际速度）
$$\begin{aligned}
v_x &= \frac{R}{4} (\omega_{lf} + \omega_{rf} + \omega_{lb} + \omega_{rb}) \\
v_y &= \frac{R}{4} (-\omega_{lf} + \omega_{rf} + \omega_{lb} - \omega_{rb}) \\
\omega_z &= \frac{R}{4k} (-\omega_{lf} + \omega_{rf} - \omega_{lb} + \omega_{rb})
\end{aligned}$$

---

## 3. 实车配置与三段式电机温控保护 (Real-Robot & Thermal Protection)

### 3.1 实车硬件与控制器配置 (`rm_hw`)

为支持从 Gazebo 仿真无缝迁移至英雄实车底盘，项目新增了实车专用配置与启动文件，与仿真共用同一个 `hero_chassis_controller` 插件：

* **硬件总线与电机映射（`config/rm_hw.yaml`）**：
  * 使用 `can1` 总线，硬件主循环频率 `1000 Hz`，线程优先级 `95`。
  * 四个底盘驱动电机均为 `rm_3508`（低通滤波截止频率 `150 Hz`），CAN ID 映射如下：
    * `left_front_wheel_motor`: `0x204`
    * `right_front_wheel_motor`: `0x201`
    * `left_back_wheel_motor`: `0x202`
    * `right_back_wheel_motor`: `0x203`
* **实车控制器参数（`config/controllers_real.yaml`）**：
  * 四轮独立速度环 PID 整定为 `p: 0.9, i: 0.06, d: 0.0`，积分限幅 `[-2.0, 2.0]` 并开启 `antiwindup: true`。
  * 实车斜坡加速度限制调为更保守的 `max_linear_acc: 2.0`、`max_angular_acc: 3.0`，防止急启停打滑与过流。
  * 包含完整温控保护参数与 `motor_names` 列表。
* **实车一键启动（`launch/hero_real.launch`）**：
  * 加载 `hero.urdf.xacro`、`rm_hw` 官方电机系数 `actuator_coefficient.yaml`、`config/rm_hw.yaml` 与 `config/controllers_real.yaml`，启动 `rm_hw` 节点（替代 Gazebo）并加载 `joint_state_controller` 与 `hero_chassis_controller`。
* **控制器复用性与包依赖设计依据**：
  * **编译期硬件解耦**：控制器源码仅面向 `hardware_interface::EffortJointInterface` 抽象接口读取轮速与下发力矩，`CMakeLists.txt` 不依赖任何具体硬件或仿真器包（如 `rm_hw` 或 `gazebo_ros_control`），同一份动态库插件由 `pluginlib` 动态加载，天然同时支持 Gazebo 仿真与实车部署。
  * **仿真与实车区分方式**：仅通过不同的启动与配置文件区分运行环境——仿真使用 `run_simulation_and_controller.launch` + `controllers.yaml`（由 `gazebo_ros_control` 注册 `EffortJointInterface`），实车使用 `hero_real.launch` + `rm_hw.yaml` + `controllers_real.yaml`（由 `rm_hw` 通过 `transmission` 与 CAN 总线注册 `EffortJointInterface`）。
  * **运行期依赖精确声明**：`package.xml` 对编译与运行均需用到的接口/消息包（如 `controller_interface`、`rm_msgs`、`std_msgs`）使用 `<depend>`，而对仅在 `launch` / `config` 启动阶段调用的 `rm_hw`、`controller_manager`、`joint_state_controller`、`robot_state_publisher`、`xacro`、`teleop_twist_keyboard` 均使用 `<exec_depend>` 声明，保持编译依赖最小化。

### 3.2 三段式电机过温保护（控温限制函数）

控制器在 `updateThermalProtection()` 中订阅 `/actuator_states`（`rm_msgs/ActuatorState`），按 `motor_names` 匹配四个底盘电机并忽略已停止（`halted`）的电机，取四轮最高温度 $T$ 计算力矩缩放系数 $k \in [0, 1]$，并将其乘到四轮 PID 输出力矩上：

| 温度区间 | 默认范围 | 保护策略与缩放系数 $k$ |
| :--- | :---: | :--- |
| **正常区** | $T \le T_{\text{warn}}$ ($\le 55^\circ\text{C}$) | 全额输出，$k = 1.0$ |
| **线性降额区** | $T_{\text{warn}} < T < T_{\text{max}}$ ($55^\circ\text{C} \sim 75^\circ\text{C}$) | 线性降额：$k = 1.0 - (1.0 - k_{\min}) \cdot \dfrac{T - T_{\text{warn}}}{T_{\text{max}} - T_{\text{warn}}}$，最低降至 $k_{\min} = 0.3$ |
| **过温锁死区** | $T \ge T_{\text{max}}$ ($\ge 75^\circ\text{C}$) | 输出强制清零（$k = 0.0$），同时重置四轮 PID 积分器与速度斜坡状态；采用**滞回恢复**，仅当 $T < T_{\text{resume}}$ ($< 65^\circ\text{C}$) 时才解除锁死，避免临界温度反复抖动 |

**关键参数配置（`config/controllers_real.yaml`）**：

| 参数名 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `temp_protect_enable` | `true` | 是否启用电机过温保护 |
| `temp_warn` | `55.0` | 预警/开始线性降额温度（$^\circ\text{C}$） |
| `temp_max` | `75.0` | 过温锁死阈值（$^\circ\text{C}$） |
| `temp_resume` | `65.0` | 锁死后允许恢复的滞回阈值（$^\circ\text{C}$），初始化时校验 `temp_warn < temp_resume < temp_max` |
| `temp_k_min` | `0.3` | 降额区最低力矩缩放系数（需满足 $0 \le k_{\min} \le 1$） |
| `temp_timeout` | `1.0` | 温度反馈超时时间（秒）；超时或无有效数据时保持上次保护状态（锁死时保持锁死）并节流警告 |
| `motor_names` | 四轮电机名列表 | 需要监控温度的底盘电机名称，按名称匹配以兼容 `/actuator_states` 顺序变化 |

**工程与调试接口**：
* **实时性保障**：1000Hz 控制循环中采用 `std::try_to_lock` 非阻塞读取温度缓存，避免回调函数锁阻塞实时控制周期。
* **状态发布（50Hz 分频）**：发布 `/controller/hero_chassis_controller/motor_temp`（监控到的最高电机温度）与 `/controller/hero_chassis_controller/thermal_k`（当前力矩缩放系数 $k$）。
* **模拟温度注入**：订阅 `/controller/hero_chassis_controller/sim_temperature`（`std_msgs/Float64`），在 `temp_timeout` 内优先覆盖真实温度反馈，便于无风险演示与验证降额、锁死与恢复流程。

---

## 4. 个人调试心得与工程排错记录 (Troubleshooting & Optimization)

在开发与调试过程中，针对仿真特性与工具链进行了以下工程优化：

1. **`rqt_plot` 高频阻塞优化（50Hz 分频发布机制）**：
   控制器 `update()` 运行在 1000Hz 物理引擎周期下，最初直接每周期发布 `Float64MultiArray` 会导致基于 Python 的 `rqt_plot` 绘图界面发生严重延迟与坐标轴停滞。为此在代码中引入了分频计数器 `publish_div_`（每 20 个控制周期即 50Hz 发布一次独立话题 `lf_target_vel` 与 `lf_actual_vel`），使阶跃响应曲线丝滑流畅。
2. **仿真时间重置（Reset Time）导致看门狗锁死问题修复**：
   最初在 `/cmd_vel` 回调函数中使用 `ros::Time::now()` 记录时间戳，当在 Gazebo 中重置时间或跨终端发布指令存在微小钟差时，易导致 `(time - last_cmd_time_).toSec()` 出现负数或异常跳变。后续改为通过布尔标志位 `new_cmd_received_` 在 `update(time, period)` 中统一使用物理引擎传入的 `time` 更新时间戳，并采用绝对值判断 `std::abs(...) > cmd_vel_timeout_`，彻底消除了重置仿真后的锁死现象。
3. **PID 参数整定与斜坡加速度配合**：
   测试过高的比例增益（如 $P=18.0, I=1.5$）在阶跃启动时易触发电机最大力矩饱和（URDF 中 `max_effort="5"`）并引发底盘打滑。最终整定为 $P=2.0, I=0.0, D=0.0$（仿真；实车整定不同，见 §3.1：p=0.9、i=0.06、d=0.0），并配合 `max_linear_acc: 4.5`、`max_angular_acc: 6.0` 的斜坡加速度限制器，实现了无超调、低纹波的平滑加减速跟随。
4. **YAML 格式解析排错**：
   排查了 `rosparam` 对键值对冒号后缺少空格导致报 `No p gain specified for pid` 的问题，规范了 `config/controllers.yaml` 中 PID 参数字典的键值语法。

---

## 5. 编译与运行指南

### 5.1 编译与代码规范检查
```bash
cd ~/workspace/hero_ws
catkin build -DCMAKE_BUILD_TYPE=Debug
catkin build hero_chassis_controller --no-deps --make-args roslint_hero_chassis_controller
```

### 5.2 一键启动 Gazebo 仿真与底盘控制器
```bash
source ~/workspace/hero_ws/devel/setup.bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch
```
> 注：Gazebo 默认以暂停模式（`paused:=true`）启动，点击 Gazebo 左下角的 **Play (▶)** 按钮即可开始物理仿真。

### 5.3 实车启动 (`rm_hw`)
确认 `can1` 接口已正常配置并拉起后，运行实车启动文件：
```bash
source ~/workspace/hero_ws/devel/setup.bash
roslaunch hero_chassis_controller hero_real.launch
```

### 5.4 键盘遥控与速度指令测试
开启新终端运行全向键盘控制节点（支持心跳保活发布）：
```bash
source ~/workspace/hero_ws/devel/setup.bash
roslaunch hero_chassis_controller teleop_keyboard.launch
```
或直接通过终端发布 `/cmd_vel` 组合速度指令（测试逆运动学与加减速斜坡）：
```bash
rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "linear: {x: 0.6, y: 0.2, z: 0.0}
angular: {x: 0.0, y: 0.0, z: 0.4}"
```

### 5.5 状态观测、模式切换与温控测试
* **运行数据与 PID 响应曲线观测 (`PlotJuggler` / `rqt_plot`)**：
  * 实车与仿真推荐使用 `PlotJuggler`（开启 ROS Topic Subscriber，订阅 `/actuator_states`、`/joint_states` 以及 `/controller/hero_chassis_controller/lf_target_vel`、`lf_actual_vel`、`motor_temp`、`thermal_k` 等话题，实时对比期望转速、实际转速、力矩电流与电机温度）：
    ```bash
    rosrun plotjuggler plotjuggler
    ```
  * 也可使用轻量级 `rqt_plot` 快速查看单轮阶跃响应：
    ```bash
    rqt_plot /controller/hero_chassis_controller/lf_target_vel/data /controller/hero_chassis_controller/lf_actual_vel/data
    ```
* **里程计与 TF 树观测 (`rviz`)**：
  启动 `rviz`，将 `Fixed Frame` 设为 `odom`，添加 `TF` 与 `Odometry`（话题 `/odom`）即可实时观测底盘航位推算轨迹。
* **底盘坐标系 (`base`) / 全局坐标系 (`global`) 模式切换**：
  在 `config/controllers.yaml` 或 `config/controllers_real.yaml` 中修改 `velocity_mode: "base"` 或 `"global"`，或在运行时动态修改参数：
  ```bash
  rosparam set /controller/hero_chassis_controller/velocity_mode "global"
  ```
* **三段式电机温控保护测试与观测**：
  * 实时观测当前最高电机温度与力矩缩放系数 $k$：
    ```bash
    rqt_plot /controller/hero_chassis_controller/motor_temp/data /controller/hero_chassis_controller/thermal_k/data
    ```
  * 通过模拟温度话题注入测试温度（例如 `65.0` 触发线性降额、`80.0` 触发过温锁死、降至 `65.0` 以下解除锁死）：
    ```bash
    rostopic pub -r 10 /controller/hero_chassis_controller/sim_temperature std_msgs/Float64 "data: 80.0"
    ```

