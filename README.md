# 三车道静态避障与定速跟踪

**CarSim 联合仿真入口：** 进入 `lane-change-carsim`，核对 `integration/lc_config.m` 的安装目录和数据库后运行 `run_carsim`，再用 `run_carsim_suite` 复验 11 场。脚本生成本机 SLX 和 MAT；生成前请备份手动编辑的模型。`results/summary.csv` 是同学原版 120 m 的历史数据。新版道路 140 m、终点 (132,1.75)，末段 8 m 沿中心线；到达要求 x≥130.5 m、横向偏差≤0.20 m、航向偏差≤3° 且全车在路内，进入后结束，不要求停车。新结果写入 `results_aligned/`。`test_alignment` 只验证规划与简化模型，不能替代 CarSim 实测。

以下为独立 MATLAB 基线说明。

解压后将 MATLAB R2024b 当前目录设为本包 matlab 子目录，执行 `run_all`。只用基础 MATLAB。`run_all(false)` 跳过绘图。保留 results 原始目录，运行会更新 results/closed_loop，复跑前如需对比请先备份该子目录。run_p2 是独立建图实验，复现无需执行。Octave 11.3 命令为 `octave-cli -qf --eval "run_all"`，Windows 下需要图形桌面和英文临时路径。

输入：results/fixed_scene、results/seeds 下的场景 JSON，以及 results/inputs 下由首次 Octave 实验冻结的完整抽样序列。跨平台随机数可能不同，因此逐一重新计算这些候选的路径，不读取历史轨迹或通过标记。候选耗尽时按 seed+1000×retry 再生成，最多重试 200 次。几何初筛与规划重试分别记录。固定布局不重采样。控制失败不触发重采样。

1. scenario / validate_scenario → 三车道 120×10.5 m，4～6 辆静态车。最终布局见 results/closed_loop/场景名/scenario.json，候选和失败原因见 attempts.json。
2. astar_grid → 0.25 m 八邻域、欧氏边长、八方向距离启发式，障碍半尺寸叠加自车半尺寸及 0.4 m，禁止切角。raw.csv 是原始路径。plan_path 提取绕行侧，按 0.25 m 横坐标建通道，最小化一阶差分平方和加权二阶差分平方和。活跃集求解后稠密插值，弧长间隔≤0.05 m。path.csv 列为 x,y,弧长,曲率,航向。footprint 对车身四轴做分离检测，并检查四角边界。规划净距下界≥0.12 m，边界余量≥0.08 m，4.5²|κ|≤2。
3. simulate → 最近点前视 3.5 m，Pure Pursuit 按实际弦长求转角；PI 增益 1、0.2，条件积分。vehicle_step 以 0.02 s 显式欧拉更新。trajectory.csv 每行为步初状态、限幅指令、参考、误差及安全量，末行无后续控制。tracking.png 含轨迹对比和四组时序。metrics.json 为单场指标。

结果目录下 summary.csv 每行一个场景，seed=-1 为固定场景；statistics.csv 三行依次为最小、最大、均值。所有量用 m、s、rad，超调为百分数。碰撞按接触或重叠计，越界按车角出界计。gap 是四个分离轴中最大投影间隙对全部障碍取最小，属净距下界。横向误差为最近点法向投影，2 s 起 RMSE≤0.20 m、峰值≤0.50 m；速度误差为设定减实际，5 s 起 RMSE≤0.30 m/s，末 2 s 最大绝对误差≤0.20 m/s；上升取 10%～90%，调节取持续进入 ±2%，超调≤10%。纵横加速度绝对值≤2 m/s²，转角≤0.55 rad。60 s 内 x≥110.5、|y−1.75|≤0.5、|ψ|≤0.5 且全车在路内即到达；要求全程无碰撞越界。
