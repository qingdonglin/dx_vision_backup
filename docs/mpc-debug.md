# MPC 调试版使用说明

## 本次行为变化

- hero.yaml 现在默认禁用自动发射。auto_fire 仅在启动时读取。关闭时，MPC 和串口发送端都会禁止发射。关闭自动发射后，云台仍可能运动。
- 检测确认期间和短暂丢失期间仍能看到估计框。只有状态为 tracking 且电控处于 AUTO_AIM 模式时，MPC 才能发送有效控制。hero.yaml 中的 min_detect_count 为 5。
- 两个 MPC 程序共用一个发送线程。目标帧或姿态数据达到 100 ms、时间倒退、模式变化、求解未收敛时，当前指令作废。退出时尝试再发一次停止指令。软件发送不能代替下位机自己的通信超时保护。
- 速度数据的控制有效区间为 10 到 25 m/s。越界、缺失或非有限值时，使用原工程的 22 m/s 假定速度保持云台跟踪，发射请求置零。调试红框与 PlotJuggler 继续使用旧版的 22 m/s 假定速度，并在画面标明 DEBUG assumed speed。该假定值用于预测和云台跟踪，不允许触发自动发射。plan_yaw、plan_pitch 表示计算值，output_yaw、output_pitch、output_control 表示实际准备发送的控制值。速度无效或模式为 IDLE 时也能观察调试预测。
- 大恒相机取 SDK 交付图像时的主机时间。帧龄不包含相机曝光、设备内部缓存和传输时间。相机超时返回空图。姿态异步读取最长等待约 50 ms，启动时等待前两份姿态数据各最多 2 秒。
- 同一帧内每块预测板至多使用一次观测。出现多个同编号同类型候选时，max_match_distance_m 限制候选板和预测板间的空间距离，默认 0.6 米。单个候选不套用该固定距离限制。有同编号干扰时仍需实测身份关联是否正确。
- 角度、速度、加速度的正常计算保留原有物理模型、MPC 权重和延时。规划时只在计算未来轨迹的副本上省去协方差传播。跟踪滤波器仍更新完整协方差。
- 卡尔曼更新使用先验新息和 Cholesky 分解。NIS 现在使用与测量维度匹配的 95% 上侧分位点。四维观测为 9.487729。没有真值时 NEES 不可计算，兼容字段置零并标记为无效。

## 调试界面

绿色表示当前帧的模型估计，红色表示未来位置，青色箭头连接同一块板。绿色框的数量不能当作实际检测数量。图像上会同时显示跟踪状态、电控模式、自动发射开关和速度读数。画面是否有框和是否允许发送控制是两件事。

| PlotJuggler 字段 | 含义 |
| --- | --- |
| w | 角速度估计，单位 rad/s |
| r1、r2 | 两组板的半径，单位米。四板目标的第二组为 r 加半径差 |
| frame_age_ms | 目标帧距发送检查的时间。无目标时为 -1 |
| pose_age_ms | 最近一次有效串口反馈的年龄 |
| tracking | 当前帧处于稳定跟踪状态 |
| input_valid | 当前帧通过模式、时间和输入检查 |
| mpc_converged | 两轴解均收敛并且输入仍有效 |
| planning_speed、debug_assumed_speed | 调试计算采用的速度，以及是否使用假定速度 |
| auto_fire | 启动时读取的配置开关 |
| fire、mode | 软件准备发送的请求，不代表机构已经执行 |
| nis | 最近一次有效滤波更新的归一化新息平方 |

若设备断流，先看 frame_age_ms 和 pose_age_ms。即使 w 或半径仍保留上次的值，input_valid 为零也表示该估计不可用于当前控制。

原来的两点距离插值、近端 W/S 和 A/D、远端 I/K 和 J/L、R 恢复、Q 退出保持不变。按键只改内存，不写 YAML。只有 ekf_noise 的八项支持运行中保存后整体重载，时间间隔约为 0.5 秒。其余配置改完需要重启程序。

## 离线验证

从工程根目录执行。下列测试不打开实机相机或控制端口，串口测试用 Linux 伪终端。构建目录使用独立路径以免替换工作程序。

~~bash
cmake -S . -B build/offline -DBUILD_TESTING=ON
cmake --build build/offline -j 4 --target guard_regression preview_regression serial_regression vision_replay planner_benchmark
ctest --test-dir build/offline --output-on-failure
./build/offline/vision_replay configs/hero.yaml assets/demo/demo.avi assets/demo/demo.txt 300
./build/offline/vision_replay configs/hero.yaml assets/demo/demo.avi assets/demo/demo.txt 300 --async
./build/offline/planner_benchmark configs/hero.yaml
~~

preview_regression 用项目原始两点插值和延时作为基准，修改标定或延时后需要用同一基准配置比较。vision_replay 固定按蓝色目标统计，时间文件每行按秒、四元数 w x y z 排列。计时跳过前 10 帧，不含视频解码和窗口显示。报告的 tracked 是跟踪状态计数，没有人工标注时不能推断检测准确率。planner_benchmark 只测规划函数，预热 100 次再统计 1000 次。

## 查看旧版

这次变更之前的版本是 Git 提交 2444012。要在旁边查看旧源码，可以在工程根目录执行下列命令，当前目录和本地修改都会保留。

~~bash
git worktree add --detach ../dx_vision_before_opt 2444012
~~

旧版没有这次添加的输出保护。旧配置的 auto_fire 为 true，比较源码时无需启动实机程序。
