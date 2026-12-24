# 实验记录、分析与绘图

## 画圆实验

仿真和真机使用同一格式，每次实验对应一个独立目录：

```text
experiments/circle/{sim,real}/日期-时间-微秒/
├── data/                  # 原始记录；离线分析不改写
│   ├── summary.json       # 参数、运行状态、准备运动、采样覆盖和原始指标
│   ├── target.csv         # 请求圆，m
│   ├── planned.csv        # 圆轨迹规划，s、m、rad
│   ├── ready_planned.csv  # 真机准备运动规划
│   └── tracking.csv       # 同步参考与反馈、关节角及误差
├── analysis/
│   ├── metrics.json       # 从原始数据重新计算的指标及执行状态
│   └── provenance.json    # 输入 SHA-256、分析代码 SHA-256 和软件版本
├── figures/               # maniplot 中文论文样式，PDF + 600 DPI PNG
│   ├── trajectory.{pdf,png}
│   └── errors.{pdf,png}
├── report.md              # 自动生成的分析报告，可重新生成
└── notes.md               # 可选的人工实验说明，不会被分析入口改写
```

`circle_demo`、`circle_real` 和仿真 launch 自动选择上述目录。
在本仓库的宿主机或 Docker 源码挂载布局中，默认写入**源码仓库的 `experiments/`**，
因此容器与宿主机可看到同一份记录。仅安装 ROS 包且找不到源码时，使用当前目录下的
`experiments/`。终端始终打印实际绝对路径。
`output_dir` 指定的是本次实验的根目录，必须尚不存在；其下自动创建 `data/`。

记录结束立即保存原始数据、数值分析和报告。生成论文图使用同一个离线入口，
无需启动 ROS、MoveIt 或机械臂。在**仓库根目录**执行：

```bash
pixi run analyze circle experiments/circle/sim/<实验目录>
```

需要 `~/Workspace/tools/maniplot`（或 `~/maniplot`）中的 maniplot 库，以及宋体或 `fonts-arphic-uming`。
只计算数值、不加载 ROS 或绘图依赖：

```bash
pixi run report experiments/circle/sim/<实验目录>
```

ROS 入口 `pixi run ros2 run franka_learning_demos analyze_circle <实验目录>` 使用同一实现，
推荐使用上述 `pixi run analyze circle` / `pixi run report` 入口。
旧版平铺的 `log/panda-circle*/日期-时间/` 可以直接作为输入，分析结果写到该目录的
`analysis/`、`figures/` 和 `report.md`，不会改写旧 CSV 或 `summary.json`。
也可传入新版的 `data/` 目录，输出会自动回到其所属实验目录。

分析会检查样本数量、有限数值、控制器时间递增、CSV 误差与同步参考/反馈的一致性，
并核对原始摘要中的指标。数据校验失败时拒绝生成新结果。
只规划、失败和取消记录可生成数值报告，明确标记为未完成；没有采样就没有跟踪指标，
只有成功完成的实验生成正式跟踪图。误差基于关节反馈的 URDF 正运动学，
不能当作外部测量的绝对定位精度。

`experiments/` 整体由仓库根目录的 `.gitignore` 忽略，原始数据、图表和实验报告仅保留在本地，
不随 Git 分发；新克隆的仓库需要先运行实验或导入已有数据目录。分析脚本、配置、测试以及这份说明随代码管理。

## 单臂模式切换

[只读记录流程](real-tactile-panda.md#63-只读记录一次模式切换)使用
`pixi run ctl record-switch` 观察单次外部切换。每次运行在
`experiments/mode_switch/时间戳/` 下生成以下文件。

| 文件 | 内容 |
|---|---|
| `data/summary.json` | 记录时间和 ROS 域、窗口设置、预期模式、每轮查询起止时间和返回的控制器状态、采集结果 |
| `data/states.jsonl` | 每行一帧，含接收时间 `t`（相对单调时钟，s）、消息时间 `stamp_ns`、机器人时间 `robot_s`、机器人模式、当前及上次运动错误、关节角和速度、实测及期望力矩、列优先的 `O_T_EE` 和 `F_T_EE` |
| `analysis/metrics.json` | 模式序列、时间区间、采样质量、复核原因、分阶段峰值及七轴明细 |
| `report.md` | 中文报告，关节指标取七轴中最大的绝对值 |

在仓库根目录重算报告（将时间戳替换为记录目录名）：

```bash
pixi run analyze switch experiments/mode_switch/时间戳
```

记录器每 0.2 秒查询一次控制器，在多模式控制器激活时再查询 Panda 当前的阻抗模式。
轮询区间从最后一次旧模式查询开始，到第一次新模式查询返回为止。分析按本地接收时间分段，
以区间前最后一帧为参考，计算末端位移、最短旋转角、关节角和实测、期望力矩的最大变化，以及关节速度绝对峰值。
`O_T_EE` 的参考点由机器人返回的 `F_T_EE` 决定。报告不假定它与指尖 TCP 重合。

`finished` 表示采集流程结束。出现多次切换、目标不符、机器人错误、参考点变化、采样不足、
时间不递增或窗口内任一时钟帧间隔超过 100 ms 等情况时，报告列出复核原因并返回非零退出码。
等待超时或收到 Ctrl+C 时保留已采集的数据。原始帧数量、数值或变换矩阵校验失败时不更新分析结果。
即使退出码为零，60 Hz 状态广播与 5 Hz 轮询仍可能漏掉短暂变化，不能据此推算精确切换耗时或 1 kHz 控制峰值。

## 可选的 FCI 力矩回调记录

`franka_hardware` 默认关闭回调记录。需要分析力矩命令复用、时延或动态辨识跳拍时，给启动真机硬件的进程传入 `PANDA_FCI_TRACE_DIR`。外部关节力矩回调将状态和命令快照推入每臂独立的预分配 SPSC 队列。只读、关节位置、速度、笛卡尔控制和 MuJoCo 不产生该记录。原有 ROS 2 话题、轨迹参考和 MCAP 继续保留。

在仓库根目录完成 `pixi run build franka_hardware`。以下命令只做离线测试和目录准备。

```bash
pixi run ctest --test-dir .pixi_ws/build/franka_hardware -R '^fci_trace_offline$' --no-tests=error --output-on-failure
trace_dir="$(mktemp -d "$HOME/panda-fci.XXXXXXXX")"
printf '%s\n' "$trace_dir"
```

把 `PANDA_FCI_TRACE_DIR="$trace_dir"` 放在**原有真机启动命令**前，仅该进程及其子进程继承。若使用会清空环境变量的包装器，须在清空环境之后传入。保持现有控制器切换和安全核验流程。启动日志应有 `FCI trace enabled` 与实际路径。未设置或空值关闭采集，目录不可用时报警并停用记录。只给录包进程设置变量无效。

- 使用已有、可写、支持硬链接的本机绝对路径。每臂 8192 帧，满时计数并丢弃新帧，不阻塞控制。每帧 616 B，1 kHz 约 2.22 GB/h。文件名包含机械臂地址。
- 每个 Robot 实例一个文件，力矩模式重启时递增 `epoch`。停止录包不会封存文件。按现场规程正常停止控制并退出驱动，Robot 析构后后台线程排空、同步并生成 `.bin`。无力矩回调时不生成数据文件。`.part` 表示尚未封存或写入失败。
- 在新终端将 `TRACE_FILE` 指向实际 `.bin` 文件。运行 `pixi run ros2 run franka_hardware check_fci_trace "$TRACE_FILE" --npz "$TRACE_FILE.npz"`。省略 `--npz` 只检查，已有输出拒绝覆盖。缺帧时仍保留所有已保存的行。

验收每个 `epoch` 的首拍 `period_ms=0`，其余拍 `period_ms=1` 且 `robot_ms` 逐毫秒递增。检查 `seq` 连续和 `dropped=0`。返回码 0 表示时间与记录连续，1 表示有断点或帧数不足，2 表示文件或参数错误。另核对模式、接触、故障、末帧 `finished`、命令成功率和实时性能。连续性通过不代表轨迹可直接用于辨识。

`write_seq` 在硬件写入时递增。相邻完整回调读到相同序号表示命令复用，跨过序号表示中间写入未被这两拍取到。`write_ns` 与 `entry_ns` 同属主机单调时钟，不能直接减 ROS 消息时间戳。`u_callback` 为回调返回的力矩，libfranka 0.9.2 随后仍执行限速。`tau_j_d` 来自当前输入状态，`tau_j` 为实测值。保留原 MCAP 和实验参数，单独校验回显延迟及跨时钟对齐。

## log 目录的用途

`experiments/` 保存用于实验分析的数据与图表；`log/` 保留工程运行日志和旧版记录。
工作区执行 colcon 构建和测试时会生成构建、测试日志；`tools/verify/verify_jazzy.py` 默认将
启动验证日志写入运行目录下的 `log/jazzy-verification/`，用于排查构建、启动与节点退出问题。
源码仓库的 `log/panda-circle*/` 是统一目录前的画圆记录，当前仍保留，分析入口可直接读取。
新的画圆运行默认写入 `experiments/`，不再向这些旧目录追加数据。
容器工作区的 `log/` 和挂载源码中的 `src/log/` 是不同目录；两者均可能存在。
