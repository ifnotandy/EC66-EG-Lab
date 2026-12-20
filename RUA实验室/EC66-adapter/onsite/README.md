现场入口请看 [现场说明](现场说明.md)。直连 DeepSeek 仿真记录见 deepseek_results.json。以下为原 WorkBuddy 复跑说明。

# RUA · EC66 双物体 MuJoCo 实验

打开 实验报告.html 查看结果和双视角视频。全程不连接实验室。

- 双击 run.cmd 复用 decisions.json 的三轮选择，重新计算视觉观测和物理运动，刷新 red_return.mp4、red_hold.jpg、实验报告.html。观测与记录不匹配会停止。默认不扣积分。
- 在本目录 PowerShell 运行 .\run.ps1 -WorkBuddy 重新请求模型，最多三批，使用共享积分。通过本机 workbuddy-deepseek 技能 ask.cjs 传递纯文本任务、仿真相机估计的颜色与位置、已完成步骤、夹爪开度、接触力和 TCP 高度。无需手填密钥。登录和模型错误会终止。成功后更新 decisions.json。未达标的完整运行记录存入 failed_episode.json。
- 原始记录中每批的 models 为空、credits 未提供。实际模型和计费无法从记录确认。13 次高层选择对应 26 个环境动作。目标缺失中止不计作抓取。

## 运行路径

scene_pair.py 创建两个自由物体，使用模拟相机颜色分割和已知顶面高度估计位置。编号从左到右。rua.py 批量向 WorkBuddy 请求决策。bridge.mjs 使用上游 ora-pi 的 createPiRuntime 与 runTurn 分发工具。pi_runtime.py 通过进程管道回传结果。tasks.py 把 grasp、lift、replace、finish、abort 五个工具连接至 ORA 的 execute_runtime_action 和 EnvironmentSession。模型从结构化观测选工具。低层轨迹通过预设技能和数值逆解生成，物理真值独立评分。

批量模型交换和任务调度为自定义实现。没有运行原版 ora run 的完整 CLI、OraCore 上下文流水线和整套 Supervisor 评测及封存流程。结果不能作为官方基准。两个布局，边长 40 mm、50 g 红白方块，固定光照。EC66 沿用六轴 URDF，外壳、夹爪及其惯量、驱动和接触参数均为近似。原法兰惯量不满足物理约束，使用简化夹爪质量估计。未验证实机或开放场景泛化。

## 测试与依赖

本机 run.ps1 定位既有 EC66 虚拟环境。使用其解释器执行 python -B -m pytest -p no:cacheprovider -q，44 项通过。包含抓错颜色物理成功也判负、抓偏、不夹紧、动作篡改和失效观测等测试。

依赖相邻 EC66-Library 目录的 URDF、EC66-EG 的初始姿态快照和历史回归数据。环境为 Python 3.12、MuJoCo 4.2.0、imageio-ffmpeg 0.8.1、NumPy 2.5.5、SciPy、OpenCV、Pillow、httpx、pytest。ORA Git 提交 ccd1801ebec262ad5764af163519c14260c943a4 的 ora 子树在 site-packages 中。虚拟环境另含 node24/node_modules/node-win-x64/bin/node.exe 24.24.0 及同版本 ORA 的 ora-pi 子树，后者按锁文件安装 npm ci --ignore-scripts。

## 单物体对照

simulate.py 录制规则策略视频 grasp.mp4。simulate.py --benchmark 运行 10 个起点和不闭合、抓偏两项负对照。sim_agent.py 默认使用本地 HTTP 测试服务。report.py 与 result.json 仅对应早期无物理的存档回归。当前模型任务以 rua.py 和 decisions.json 为准。

