# 现场观测与抓取前检查

打开 report.html 查看现场静态报告，页面内嵌两张原始画面，可离线切换标注。图像和数据留在本机与实验室主机，不宜对外发布。

- cam_high、cam_wrist 的 jpg、json 和 depth_m.npy 为第一轮实拍，深度单位米。status.json 为当时控制柜、力平台快照。
- burst.npz、validation.npz 分别含 15 帧 RGB、以毫米为单位的深度、相机内参、主机时间和历史外参。burst_review.jpg 是首组的 3 个裁剪视图。
- analyze.py 分析静止工位。先检查目标候选唯一性，拟合桌面，再用白块可见区域的轮廓中心与较高的表面样本估计参考点。没有估计夹爪实际接触面。两组 measurements.json 内 motion_permitted 固定为 false。阈值只用于这套数据的离线检查。
- capture.py 是相机采样工具，需确认设备空闲且现场允许，默认不会覆盖已有文件。复查已有数据无需采样。report.py 只读取存档生成报告。
- Ubuntu 复现已有结果，不打开任何设备：

~~~bash
source ~/Andy/RUA/env.sh
cd ~/Andy/RUA/experiments/white_block_1216
OPENBLAS_NUM_THREADS=1 python -B analyze.py
python -B report.py
~~~

本次没有执行任何机械臂或夹爪动作。未生成可下发控制命令。现场软件未提供经确认的自动抓取控制链。下一次应先由设备负责人核实夹爪实际工具点、工作空间、首个可用的受监督试动程序和独立停止手段。
