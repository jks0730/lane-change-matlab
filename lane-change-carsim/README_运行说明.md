# MATLAB 路径规划 + Simulink 控制 + CarSim 车辆联合仿真

## 直接运行

在 MATLAB 中将当前目录切换到本文件所在目录，执行：

```matlab
run_carsim                 % 固定课件场景，仿真并导出图像、轨迹和指标
run_carsim('random',9)     % 原项目归档的 seed_9 最终场景
run_carsim_suite           % 固定场景 + seed_0 到 seed_9，全套 11 场景
open_carsim_model          % 打开可编辑的 Simulink 模型
```

也可以先在 MATLAB 中打开 `run_carsim.m`，点击运行。默认执行固定场景。

本机依赖：MATLAB / Simulink R2024b Update 1、CarSim 2020.0，程序在 `E:\carsim`，数据库在 `E:\carsimdata`。配置集中在 `integration/lc_config.m`。无需安装额外 MATLAB 工具箱，不执行 MEX 重新编译。

本工程调用现有的官方 CarSim 运行时许可证管理器。若启动时出现授权选择窗口，请按已有授权完成选择；也可先手动启动已授权的 CarSim 主程序，再运行本工程。

项目移动位置或更换电脑后，先修正 `lc_config.m` 中的安装/数据库位置，再运行一次 `run_carsim`，以重新生成模型与本机路径。单独拷贝 `.slx` 不足以运行：需要本目录的 integration、baseline、运行配置及生成的 CarSim 文件。

## 工程内容

| 文件 / 目录 | 用途 |
| --- | --- |
| `lane_change_carsim.slx` | 实际调用 CarSim S-Function 的 Simulink 模型；批量运行结束后默认恢复固定场景 |
| `run_carsim.m` | 场景、规划、车辆配置、建模、仿真和分析的单场入口 |
| `run_carsim_suite.m` | 相同控制参数下验证 11 个归档场景 |
| `open_carsim_model.m` | 配置 MATLAB 搜索路径后打开模型 |
| `integration/lc_controller_sfun.m` | 20 ms 离散 Pure Pursuit、速度 PI、加速度执行器控制层、到达/安全检查 |
| `integration/lc_prepare_vehicle.m` | 生成独立 CarSim 参数和仿真文件，不覆盖原数据库 |
| `integration/lc_analyze.m` | 从真实 CarSim 输出计算跟踪、安全与加速度指标 |
| `baseline` | 上一轮在本机验证的原 MATLAB 基线副本，原算法文件保持不变 |
| `results/fixed_scene`、`results/seed_*` | 本次联合仿真的原始数据与结果 |
| `results/summary.csv` | 全套 CarSim 实测指标汇总 |
| `results/probe` | 油门、转向和制动的独立分段输入测试 |
| `verification` | 接口验证、完整日志及源文件哈希 |

`results/*/carsim_raw.csv` 是 CarSim 导出信号，按 0.5 ms 记录；`trajectory.csv` 是转换为 m、s、rad 后的约 20 ms 分析数据；`actuators.csv` 记录方向盘角度、油门和制动压力。`simulation.mat` 包含 Simulink 输出和配置，`vehicle.sim/.par` 是该场运行的 CarSim 文件。原始 CSV 保留 CarSim 原生单位，详见下表。

## 接口定义

CarSim 关闭内置路径和速度驾驶员，启用下列 3 路 Replace 输入，由 Simulink 控制：

| 输入顺序 | CarSim 名称 | 单位 |
| --- | --- | --- |
| 1 | `IMP_STEER_SW` | 方向盘角，deg |
| 2 | `IMP_THROTTLE_ENGINE` | 油门，0 到 1 |
| 3 | `IMP_PCON_BK` | 主缸制动压力，MPa |

输出顺序为 `Vx, Xo, Yo, Yaw, Ax, Ay, AVz, Steer_L1, Steer_R1, Steer_SW, Throttle, Pbk_Con`。其中 Vx 为 km/h，位置为 m，角度为 deg，角速度为 deg/s，Ax/Ay 为 g，压力为 MPa。接口将 Vx 除以 3.6、角度转换为 rad、加速度乘以 9.80665 后用于控制和分析。

车辆使用安装库 B-Class Sports Car 的完整 CarSim 动力学模型，轴距 2.330 m。原 MATLAB 基线轴距为 2.7 m，联合仿真使用实际轴距。所选车辆的 Xo/Yo 原点位于前轴；工程将前后轴中点定义为原规划矩形的中心，距该原点向后 1.165 m。Pure Pursuit 使用后轴反馈及相应平移后的参考路径。4.5 × 1.9 m 矩形仍是项目定义的规划和安全占用模型，不是对 CarSim CAD 车身外廓的精确测量。

## 保留内容与适配

保留原项目 A*、通道平滑、场景布局、4.5 m/s 设定车速和原安全/跟踪阈值。CarSim 运行不调用 `vehicle_step` 积分车辆状态；位置、姿态、速度、加速度和实际车轮转角来自 CarSim 求解器。

控制仍采用 Pure Pursuit 和速度 PI（Kp=1、Ki=0.2），增加必要的车辆接口适配：

1. 根据已安装车辆的左右车轮转向表和齿条传动关系，将虚拟前轮角转换为方向盘角，而非将 rad 直接送入方向盘输入。
2. 通常前视 3.5 m；接近有限路径终点时随剩余弧长连续减小，最小为 1.5 m，以改善末段车身姿态滞后。所有场景共用同一规则。
3. 速度 PI 输出目标加速度，限幅 ±1.6 m/s²，为 2 m/s² 的实际加速度限制留出动态余量。附加积分控制层依据真实 Ax 误差调整有符号执行器需求，再分配油门/制动；不直接指定车辆速度或替换动力学。
4. 使用 0.5 ms CarSim / Simulink 固定步长和 20 ms 控制周期。控制输出由离散状态保存，形成一个控制周期延迟，避免代数环。

## 判定与范围

安全检查使用真实 CarSim 位姿，按 0.5 ms 原始输出进行车身矩形碰撞/越界检查；控制中的安全停止以 20 ms 检查。横向误差按原项目最近路径点法向定义，2 s 起 RMSE ≤ 0.20 m、峰值 ≤ 0.50 m；速度误差 5 s 起 RMSE ≤ 0.30 m/s、末 2 s 最大绝对值 ≤ 0.20 m/s；超调 ≤ 10%，速度最终进入 ±2% 带。实际 Ax/Ay 绝对值 ≤ 2 m/s²、实际前轮平均角 ≤ 0.55 rad。

到达判定沿用原项目：中心 x ≥ 110.5 m，距终点车道中心的横向误差 ≤ 0.5 m，|航向角| ≤ 0.5 rad，车身在路内，60 s 内到达。到达后结束仿真，因此不代表已停车或完全回正。

静态障碍物和三车道边界在共享 MATLAB 场景中定义，用于规划、在线检查和结果图。CarSim 求解车辆在平坦、摩擦系数 0.85 路面上的动力学；本版没有将障碍车辆做成 CarSim Visualizer 三维对象，也没有仿真接触碰撞力。无碰撞结论来自真实位姿对应的项目矩形占用检查。

11 个场景使用原项目归档的最终布局，没有在 CarSim 测试失败时重新随机抽图。不是对任意道路、障碍布局或车速的保证。

本机已验证当前版本组合的 Normal 模式联合仿真；未验证实时部署、代码生成、CarSim GUI 的 Send to Simulink 工作流或其他版本。CarSim 2020 随附官方支持列表未覆盖 MATLAB R2024b 和 Windows 11，不能将本机通过等同为厂商认证。
