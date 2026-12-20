# EC66 机械臂与 EG 夹爪

Elite EC66 六轴机械臂 + 因时 EG 协议夹爪的可复用资料。自包含，不依赖上层实验代码，可整体复制到其它项目。

## 目录

- `EC66-Library/`：核心库与离线自检，入口见 `EC66-Library/接口速查.md`
  - `zwt_ec66/elite.py`：控制柜 TCP `192.168.1.200:8055`
  - `zwt_ec66/gripper.py`：EG 夹爪，CH340 `/dev/ttyUSB0`，115200，ID 1
  - `zwt_ec66/ft.py`：六维力 UDP 8001 接收与重力模型
  - `zwt_ec66/kin.py`：URDF 正运动学
  - `zwt_ec66/hdf_recorder.py`、`zwt_ec66/record_controls.py`：采集与遥操
  - `assets/ec66_description.urdf`、`config/ft_gravity_1106.json`
- `EC66-EG/`：设备档案与历史数据审计
  - `README.md`：2026-12-16 实测设备信息、远程使用与使用边界
  - `snapshot.json`：控制柜与夹爪快照
  - `snapshot.py`：现场手动查询（仅设备空闲时运行）
  - `audit.py`：审计历史 HDF5 记录（数据在 Ubuntu `~/下载/ljk/control_robot`）

## 离线自检

在 `EC66-Library/` 下执行 `python -B offline_check.py`。依赖 Python 3.10+、NumPy，以及相邻的 `../EC66-EG/snapshot.json`。不连接设备。

## 使用边界

- 当前仅有只读/离线资料与驱动库，无运动执行、急停与独立停止实现。
- 单位、工具偏移与标定未完全核实，以 `EC66-EG/README.md` 为准。
