# 实验记录、分析与绘图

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
无需启动 ROS、MoveIt 或机械臂。在**宿主机仓库根目录**执行：

```bash
uv run --python 3.12 tools/analyze_circle.py \
  experiments/circle/real/20261108-140852-107882
```

需要 `~/Workspace/tools/maniplot`（或 `~/maniplot`）中的 maniplot 库，以及宋体或 `fonts-arphic-uming`。
uv 按脚本的 PEP 723 声明安装固定版本的 Matplotlib、NumPy。
只计算数值而不加载绘图依赖：

```bash
uv run --python 3.12 tools/analyze_circle.py 实验目录 --no-plots
```

ROS 入口 `ros2 run franka_learning_demos analyze_circle 实验目录` 使用同一实现。
旧的 `tools/plot_circle_maniplot.py` 和 ROS 的 `plot_circle` 保留为兼容入口。
ROS 入口绘图时也需要上述绘图库、字体及兼容的 Matplotlib；推荐使用 uv 入口。
旧版平铺的 `log/panda-circle*/日期-时间/` 可以直接作为输入，分析结果写到该目录的
`analysis/`、`figures/` 和 `report.md`，不会改写旧 CSV 或 `summary.json`。
也可传入新版的 `data/` 目录，输出会自动回到其所属实验目录。

分析会检查样本数量、有限数值、控制器时间递增、CSV 误差与同步参考/反馈的一致性，
并核对原始摘要中的指标。数据校验失败时拒绝生成新结果。
只规划、失败和取消记录可生成数值报告，明确标记为未完成；没有采样就没有跟踪指标，
只有成功完成的实验生成正式跟踪图。误差基于关节反馈的 URDF 正运动学，
不能当作外部测量的绝对定位精度。

`experiments/` 整体由仓库根目录的 `.gitignore` 忽略，原始数据、图表和实验报告仅保留在本地，
不随 Git 分发。分析脚本、配置、测试以及这份使用说明仍随代码管理。

本机已有的基准报告（以下路径相对于仓库根目录）：

- 真机半径 15 cm：`experiments/circle/real/20261108-140852-107882/report.md`。
- MuJoCo 半径 3 cm：`experiments/circle/sim/20261106-094043-559536/report.md`。

本机记录可以直接重算；新克隆的仓库需要先运行实验或另行导入原始数据。
Git 忽略只影响版本管理，不会删除本地文件。

## log 目录的用途

`experiments/` 保存用于实验分析的数据与图表；`log/` 保留工程运行日志和旧版记录。
工作区执行 colcon 构建和测试时会生成构建、测试日志；`tools/verify_jazzy.py` 默认将
启动验证日志写入运行目录下的 `log/jazzy-verification/`，用于排查构建、启动与节点退出问题。
源码仓库的 `log/panda-circle*/` 是统一目录前的画圆记录，当前仍保留，分析入口可直接读取。
新的画圆运行默认写入 `experiments/`，不再向这些旧目录追加数据。
容器工作区的 `log/` 和挂载源码中的 `src/log/` 是不同目录；两者均可能存在。
