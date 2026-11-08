# Panda 真机 15 cm 半径画圆记录

2026-11-08 在单臂、无夹爪 Panda 上完成准备运动和一圈画圆。
运行编号为 `20261108-140852-107882`，结果为 `completed`。
使用 `panda_link0` 基坐标系和 `panda_link8` 法兰参考点，圆位于基坐标系的 XY 平面，
半径 150 mm，直径 300 mm。准备到位后读取实测关节角，重新规划圆轨迹。
圆轨迹的速度和加速度缩放均为 0.03。

| 指标 | 本次结果 |
|---|---|
| 笛卡尔路径完整率 | 100% |
| 画圆轨迹时长 | 40.640 s |
| 画圆规划点数 | 408 |
| 同步样本数 | 3831 |
| 轨迹时间覆盖率 | 99.977% |
| 最大采样间隔 | 20.990 ms |
| 位置跟踪 RMSE | 1.559 mm |
| 最大位置跟踪误差 | 2.121 mm |
| 位置跟踪误差 P95 | 1.966 mm |
| 实际点到请求圆的距离 RMSE | 0.987 mm |

位置跟踪误差定义为同一控制器状态消息中 `FK(feedback) − FK(reference)`，
整体误差取该向量的二范数。到请求圆的距离同时包含径向偏离和离开圆平面的高度偏离，
沿圆周的相位差不计入该几何距离。所有指标均基于关节反馈和 URDF 正运动学。
这些数据描述本次运行的模型内跟踪表现，外部绝对定位精度需要独立测量。

以下两张图采用 maniplot 的中文论文预设 `cn_thesis`，画布宽度为 5.80 in。
中文使用 AR PL UMing CN 宋体，刻度使用 Liberation Serif，数学符号使用 STIX，
白色背景、带物理单位的坐标轴、固定 XYZ 配色，并导出矢量 PDF 和 600 DPI PNG。
绘图使用全部原始采样点，时间采用控制器轨迹时间。

第一张图的坐标原点取请求圆圆心。XY 投影使用相等的坐标比例，右图单独展示相对圆平面的高度偏差。
三条平面曲线在 300 mm 直径尺度下非常接近，误差细节在第二张图中展示。

![真机圆轨迹与法兰高度偏差](images/panda-circle-real-15cm-trajectory.png)

[下载轨迹图 PDF](images/panda-circle-real-15cm-trajectory.pdf)

第二张图展示三个笛卡尔误差分量、位置误差二范数以及到请求圆的距离。
XYZ 分量使用 maniplot 固定配色。

![真机画圆位置跟踪误差](images/panda-circle-real-15cm-errors.png)

[下载误差图 PDF](images/panda-circle-real-15cm-errors.pdf)

原始摘要见 [summary.json](validation/panda-circle-real-15cm-results.json)。
[原始数据压缩包](validation/panda-circle-real-15cm-20261108.tar.gz) 包含摘要、
`target.csv`、`planned.csv`、`ready_planned.csv` 和 `tracking.csv`，
均直接复制自本次实验。压缩包 SHA-256 为
`e2c9b4ee7639c6572ba2172a120e7797814e81c025b2b3699778d67a1c801942`。

在仓库根目录复现图表。需要将 maniplot 安装或克隆到 `~/maniplot`，
本次使用版本 0.1.0、提交 `2f077ecef28072a43c4749f37c27d0537886145f`。
绘图脚本的 PEP 723 声明固定 Matplotlib 和 NumPy 版本，uv 自动创建隔离环境。
中文字体需要宋体或 Ubuntu 的 `fonts-arphic-uming`，以保证 PDF 嵌入 TrueType 字体。

```bash
mkdir -p log/circle-real-15cm-reproduce
tar -xzf docs/validation/panda-circle-real-15cm-20261108.tar.gz \
  -C log/circle-real-15cm-reproduce
uv run --python 3.12 tools/plot_circle_maniplot.py \
  log/circle-real-15cm-reproduce --output-dir log/circle-real-15cm-reproduce/figures
```

脚本会重新计算误差并与原始摘要及 CSV 中的误差列核对，通过后输出两张 PDF 和两张 PNG。
真机操作流程和参数说明见[画圆教程](../franka_learning_demos/README.md#真机画圆)。
