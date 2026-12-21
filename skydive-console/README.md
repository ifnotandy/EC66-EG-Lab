# skydive-console · EC66 机械臂操作台

给实验室 Elite EC66 六轴机械臂 + 因时 EG 夹爪做的网页操作台。**界面跑在本机 Windows，经 SSH 操控
实验室 Ubuntu 上的真机**。左边两路相机，下方大号遥测，右边一组控制按钮：三轴平移、绕 Z 旋转、
夹取/松开、夹爪开度、步长、速度、急停。布局固定一屏、无弹窗无滚动，既给人用，也方便 **Skydive**
这类看屏点网页的智能体操作。

```
本机 Windows：浏览器 → server.py（127.0.0.1:8000）→ remote_backend.py
                                                        │ ssh -T ubuntu20 / ubuntu20-remote
实验室 Ubuntu：            /tmp/skydive_bridge/bridge_main.py → ec66_backend.py → 控制柜/夹爪/相机
```

## 启动方式（都在本机 Windows 上跑）

| 用途 | 双击 / 命令 | 说明 |
|---|---|---|
| 模拟演练 | `start.cmd` 或 `python server.py` | 不连硬件，内置虚拟臂+方块，画面为 canvas 合成 |
| 真机 | `启动-真机.cmd` 或 `python server.py --backend ec66` | SSH 连 Ubuntu，直接可运动；连上后先看读数与相机，确认无误再点 |

浏览器打开 `http://127.0.0.1:8000`。

前提：本机 `ssh ubuntu20` 或 `ssh ubuntu20-remote` 已配好免密（`BatchMode=yes` 能直接登录）；
Ubuntu 上 `~/Andy/RUA/env.sh` 能提供含 numpy / pyserial / pyrealsense2 / opencv 的 `python`。
默认按顺序尝试 `ubuntu20`（局域网 192.168.3.20），失败自动换 `ubuntu20-remote`（Tailscale），断线自动重连。

## 界面内容

**显示（下方遥测条）**

- 大号读数：`X 前后` `Y 左右` `Z 高度`（mm）、`偏航 Yaw`（°）、`夹爪开度`（%）
- 关节角 `J1`–`J6`（真机读数；模拟模式为 —）
- 状态胶囊：`模式`（示教/运行/远程）、`伺服`（开/关）、`夹持`（已夹住/在桌上/未知）、`阶段`（空闲/运动中/夹爪动作中）
- 状态消息行：每步动作的结果或拒绝原因
- 相机：`CAM_HIGH` 俯视 + `CAM_WRIST` 腕部（模拟为合成示意；真机为 RealSense 实拍快照）

**控制（右侧）**

| 控件 | 动作 | API action | 说明 |
|---|---|---|---|
| 前进 / 后退 | ±X | `x+` / `x-` | 基座系，+X 远离底座 |
| 左移 / 右移 | ±Y | `y+` / `y-` | 基座系，+Y 为左 |
| 上升 / 下降 | ±Z | `z+` / `z-` | 基座系，+Z 向上 |
| 左转 / 右转（方向键中心） | ±Yaw | `yaw+` / `yaw-` | 绕基座 Z 轴 15°；+Yaw 从上往下看逆时针 |
| 夹取 / 松开 | 夹爪 | `grip_close` / `grip_open` | 0（夹紧）/ 1000（张开） |
| 夹爪开度滑条 | 夹爪 | `POST /api/gripper` | 0–100%，任意开度 |
| 步长 | — | `POST /api/step` | 5 / 10 / 20 / 40 / 80 mm，每点一次移动的距离 |
| 速度 | — | `POST /api/speed` | 慢 15 / 中 30 / 快 60 mm/s |
| 急停停止 | 立即中止 | `stop` | 软停止（stop + 停止透传），不替代实体急停 |

- 点一次只走一步；运动中再点会提示“正在执行上一步”，不排队叠加。
- 模拟模式方块在 `(450, 120, 15)`，降到 z≈40 再夹取即可夹住；把开度拉到 ≥52% 或点“松开”放下。

## 真机参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `--ssh-host` | `ubuntu20,ubuntu20-remote` | 逗号分隔，按顺序尝试 |
| `--speed` | `30` | 初始点动速度 mm/s，进界面后可切档 |
| `--robot-ip / --robot-port` | `192.168.1.200 / 8055` | 控制柜 TCP |
| `--gripper-port / --gripper-id` | `/dev/ttyUSB0 / 1` | Ubuntu 上的串口与夹爪 ID |
| `--tool-xyz` | `0,0,0` | 工具偏移（米），默认用控制柜法兰坐标，未标定不要填 |
| `--no-cameras` | 关 | 不打开 RealSense |
| `--lib` | 相邻的 `EC66机械臂/EC66-Library` | 打包上传到 Ubuntu 的驱动副本来源 |

## 到实验室后的检查顺序

1. **先开 `启动-真机.cmd`，动作先别点。** 看顶栏 `EC66 真机 · SSH / 已连接 / 远程·停止`；
   遥测出现 X/Y/Z、Yaw、夹爪开度和 J1–J6；两路相机出图。
2. 若显示 `SSH 失败（ubuntu20）：…`，看后面的原因：连不上换网络/Tailscale；`Permission denied` 是免密没配好；
   远端 `Traceback/ModuleNotFoundError` 说明 `env.sh` 或依赖有问题，报错原文就在状态栏和 cmd 窗口里。
3. 确认控制柜**已切到远程模式**、工作区无人无障碍、手边是**实体急停**、有熟悉 EC66 的人在场。
4. 选步长 `10 mm`、速度 `慢`，先空载点一次（建议 `上升 +Z` 或 `后退 −X`）：
   - `控制柜不在远程模式（当前 0/1…）` → 示教器切远程。
   - `透明传输初始化被拒绝` → 检查伺服使能/远程权限。
   - `运动学模型与控制柜法兰位姿不一致（>15 mm）` → 模型零点/方向问题，已主动拒绝，不要绕过。
5. 空载试完 X/Y/Z、旋转、急停，再试夹爪空载开合，最后才放方块尝试夹取。

## SSH 桥接怎么工作

1. `remote_backend.py` 把 `bridge_main.py`、`ec66_backend.py`、`mock_backend.py`、只读副本的
   `zwt_ec66` 驱动 + URDF、`config.json` 打成 zip（约 30 KB），用
   `ssh <host> "cat > /tmp/skydive_bridge.zip"` 上传。
2. 长驻 `ssh -T <host>` 启动 `bash -c 'source ~/Andy/RUA/env.sh; PY=…; exec python -B -c "<解压并运行 bridge_main>"'`。
3. stdio 上跑 JSON 行协议：远端约 4 Hz 推送完整状态；有新相机帧就推 base64 JPEG；
   本机发命令并等同 id 回执（`action` / `step` / `speed` / `gripper` / `ping`）；本机关闭即 EOF，远端清理退出。
4. 收不到状态超过 4 s 判为断开，1 s 后换下一个 SSH 别名重试；上传失败/连接被拒会带 ssh stderr 摘要显示在状态栏。

真机运动路径（Ubuntu 端 `ec66_backend.py`）：读关节角/法兰位姿 → 校验（控制柜远程模式、无碰撞/报警、
URDF 正解与控制柜法兰位置差 < 15 mm）→ 数值 IK（平移改位置，Yaw 绕基座 Z 预乘旋转）→ 透明传输
`tt_init / tt_set_current / tt_put / tt_clear` 逐点下发；夹爪 `Gripper.move(raw)`。

其他 HTTP 接口：`GET /api/state`、`GET /api/cam/<high|wrist>.jpg`。

## 已验证 / 未验证

**已验证（本机，2026-12-21）**

- 25 项离线测试全过：模拟后端 16 项（移动/限位/步长/速度/偏航/夹取/开度百分比/急停/复位/HTTP 接口）
  + SSH 远程后端 9 项（打包上传、状态推送、动作回执、步长/速度/偏航/夹爪开度、急停、相机帧缓存、
  host 故障切换、全不可达报错、断线重连）。
- 用真实 bash 执行发给 Ubuntu 的同一串远程命令（换成本机路径）跑通桥接；EOF 正常退出。
- 浏览器实测：模拟模式全套抓放；真实点击验证速度切换、步长切换、前进、旋转 3 次=45°、开度滑条→60%、
  夹取/旋转画面同步；1366×768 与 1280×720 一屏无滚动、无裁剪。

**未验证（到实验室首测确认）**

- 真实 `ssh ubuntu20` / `ubuntu20-remote` 到实验室 Ubuntu 的端到端连接与 `env.sh` 环境。
- 真机从控制柜/夹爪/RealSense 到界面的实际读数与出图（D435i `036522071980`=high，D455 `046122250226`=wrist）。
- 透明传输时序、控制柜角度与 URDF 的符号/零位/圈数、IK 收敛、Yaw 旋转、速度档位对应的轨迹时长、
  夹爪任意开度的实际行程。
- 工具偏移、夹爪开度-毫米换算、手眼标定均未做；`--tool-xyz` 的旋转约定是假设。
- 没有独立于本进程的硬件急停链路。

## 文件

| 文件 | 位置 | 作用 |
|---|---|---|
| `server.py` | 本机 | 标准库 HTTP 服务：静态页 + `/api/state` `/api/action` `/api/step` `/api/speed` `/api/gripper` `/api/cam/<role>.jpg` |
| `remote_backend.py` | 本机 | SSH 传输层：打包上传、常驻连接、状态/相机缓存、回执匹配、重连 |
| `bridge_main.py` | Ubuntu（随包上传） | 远端 JSON 行桥接：推状态、转动作、推相机帧 |
| `ec66_backend.py` | Ubuntu（随包上传） | 真机后端：状态轮询、RealSense 快照、IK + 透明传输点动/偏航、夹爪控制 |
| `mock_backend.py` | 本机/测试 | 模拟后端 |
| `static/` | 本机 | 单页界面；模拟用 canvas 画合成图，真机用 `/api/cam/*.jpg` 快照 |
| `tests/` | 本机 | 离线测试 + `fake_ssh.py` 测试垫片 |
| `start.cmd`、`启动-真机.cmd` | 本机 | 双击启动 |

位于 `实验室-EC66与EG夹爪/` 仓库内，未修改 `EC66机械臂/` 与 `RUA实验室/` 的任何既有文件。
