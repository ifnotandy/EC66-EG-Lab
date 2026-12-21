# EC66 现场工作目录

先读 [真机项目交接](../../00-真机项目交接.md)。整个 `实验室-EC66与EG夹爪/` 现在是同一个 Git 仓库，`onsite/` 不再是独立仓库；旧实验历史保留在标签 structured-baseline、flash-simulation（原 onsite 分支历史已并入 main）。

## 只读采集

现场使用 `RUA实验室/实机/` 下的 到场检查-只读.cmd。launch.ps1 使用已有虚拟环境执行 station.py，经 SSH 向 Ubuntu 临时发送 station_probe.py。只读检查不会启动模型、定位目标或使能运动。结果在 station_runs/，不提交 Git。探针自 2026-12-20 起为 arm、gripper、force、cam_high、cam_wrist 每路附加 `captured_ns`。

## 影子视觉链路（只记录，不下发）

现场确认允许图像外发后，使用 `RUA实验室/实机/` 下的 影子视觉-只读.cmd（或直接 `python -B shadow_loop.py --confirm-upload`）。

- 每轮 `station.query()` 只读探针重新采集两路 RGB + 对齐深度 + 状态，校验各路时间戳、序列号、形状、静止/碰撞/夹爪故障、力读数有效性。
- 归一化像素坐标同历史约定：`u` 向右、`v` 向下，0..1000；frame_id 形如 `r01-cam_high-abcd1234`，只允许引用本轮 frame_id。
- 模型 `deepseek-flash`，请求格式参考 `../../../仿真/flash.py`（或 `git show flash-simulation:RUA实验室/EC66-adapter/onsite/flash.py`）中的 system + user 文本 + 两个 image_url data URL、`response_format` json_object、`thinking` disabled；本实现 `max_tokens=300`。密钥来自 `DEEPSEEK_API_KEY` 或隐藏输入，不落盘、不进日志。
- 模型每次只输出一个 JSON 工具：`depth`（`depth_query.py` 查该帧该像素深度，检查空洞、邻域有效比例、过期，返回 `ok/reason/depth_mm/xyz_camera_m`）、`select_target`（只记录候选，`executable=false`，原因 `no_verified_calibration`）、`finish`、`abort`。非法 JSON、多余字段、未知相机、过期 frame_id、越界数值一律拒绝并记录原因。
- 每次运行新建 `shadow_runs/日期时间/`（不读取旧目录，`exist_ok=False`）：每轮 `round-NN/` 含 `cam_high.png`、`cam_wrist.png`、`*_depth_mm.png`、`observation.json`、`transcript.jsonl`（原始回复、模型名、用量、校验结果、工具返回、拒绝原因），根目录 `summary.json`。
- 无任何机械臂/夹爪命令路径；不改控制权、不写串口、不发运动指令。没有经核验标定时不产生可执行基座目标。

## 受控运动后端（B/C 部分，2026-12-21 起）

`motion.py`（Windows 端）经 SSH 把单条受控命令交给 Ubuntu 端 `motion_probe.py`，每次动作前后读状态并写回执到 `motion_runs/<时间>/`（gitignored）：
- `python -B motion.py status` 读取机械臂与夹爪状态
- `python -B motion.py jog --dx 0 --dy 0 --dz 10 --speed 5` 平移点动，单次限幅 `|各轴|≤10 mm`、总位移 `2–10 mm`、速度 `2.5–5 mm/s`（≤4 s）、关节变化 `≤5°`、URDF 限位余量 `≥3°`、URDF 正解与控制柜法兰差 `≤5 mm`，走 TT（`tt_init 40/10/0.3`、`tt_set_current`、`tt_put` 100 Hz、`tt_clear`），运动中每 20 点查碰撞与状态，异常发 `stop`
- `python -B motion.py gripper 900` 夹爪移动（0–1000，单次最多改变 500）
- `python -B motion.py stop` 软停止（未实测）

实测（12-21，5 mm/s）：+Z 10 mm 实测 +9.90 mm；±Y 5 mm 误差 ≤0.11 mm；状态回到 `state=0 / mode=2 / collision=0 / tt=0`。夹爪位置反馈准确（500→498、100→99、0→0），腕部图像确认 `0=夹紧闭合、1000=张开`（`gripper.py` 的 MOTION_STATE 文本不可靠，1000 报“闭合到位”）。`test_motion.py` 8 项离线测试通过。

## 本地测试

虚拟环境执行：

    python -B -m pytest -q -p no:cacheprovider test_station.py test_shadow.py

仅使用模拟 SSH 响应、构造的图像/深度和伪模型客户端，未连接硬件、未调用真实 API。旧实验仅通过 Git 标签 structured-baseline 和 flash-simulation 管理，不要从历史版本向真实设备复用控制参数。
