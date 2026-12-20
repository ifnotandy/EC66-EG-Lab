# RUA · EC66 MuJoCo 仿真

当前目标是本地仿真，不依赖实验室网络或设备。双击 run.cmd 运行规则策略并在当前目录生成 grasp.mp4 与 lift.jpg。直接打开视频即可看全景、指尖接触、抬升和两指法向力。改动方块初始位置请看 sim_session.py 的 episode(offset=(0,0))，单位为米。

## 任务与证据

1. sim_model.py 从桌面项目 EC66-Library 的 URDF 生成 ec66.xml。保留六个关节的轴、变换、限位、质量和惯性。STL 缺失，使用胶囊、圆柱、盒体。原始法兰惯量不满足物理约束，法兰和夹爪改为按几何与设定质量推算。夹爪是近似平行夹爪，不能代表 EG 真机性能。
2. physics.py 用位置执行器及重力偏置补偿，2 ms 步长。方块边长 40 mm、质量 50 g，自由物体，无焊接或吸附。夹爪中心距法兰 230 mm。几何、摩擦、驱动和照明是仿真假设。初始关节参考本地 EC66-EG/snapshot.json。
3. sim_session.py 使用 ORA ccd1801 的会话和动作校验。首次从模拟相机 RGB 识别唯一明亮顶面，结合已知桌高和方块尺寸估计中心，随后按固定工具顺序执行。该方案假设单目标、轴对齐和固定相机。使用独立循环，未接管 ORA 原生 Pi 或 Supervisor。
4. benchmark.json 记录 1 个基准起点和 9 个固定种子 66 的平面偏移起点，各轴偏移范围 ±25 mm。10/10 规则策略通过。故意偏移 85 mm 和不闭合均失败。成功要求悬停 1 秒全程抬升至少 100 mm、双指相向有力接触且方块无其他支撑，相对平移漂移小于 5 mm、旋转变化小于 5 度、升幅差小于 10 mm。不能由这些数据推断真实设备或大模型成功率。

## 运行与复查

run.ps1 使用此电脑现有的 EC66 虚拟环境。以下命令需要使用同一解释器，在当前目录运行。当前已安装 MuJoCo 4.2.0、imageio-ffmpeg 0.8.1、NumPy 2.5.5、SciPy、OpenCV、Pillow、httpx、pytest 及原 ORA 子树。41 项测试通过。

- python -B simulate.py 重新录制规则策略视频。
- python -B simulate.py --benchmark 重测十个起点和两项负对照。
- python -B sim_agent.py 通过本地 HTTP 假模型执行五次工具调用，验证通讯。
- python -B -m pytest -q -p no:cacheprovider 运行全部测试。
- python -B sim_model.py 修改模型生成器后重新生成场景。

sim_agent.py 可选 --deepseek-model 参数会启用最多五次付费请求，要求通过 DEEPSEEK_API_KEY 提供有效凭据。发送仿真估计坐标、工具历史、夹爪间距、接触力、提示词和工具定义。本次未调用该服务。模型只能选择当前合法工具或中止。未验证付费端兼容性，当前评测不属于自主规划研究结果。

## 历史数据的回归测试
原 report.py 和 result.json 仅用于无物理的历史数据回归。以下说明仅针对该入口。

- geometry.py 复用桌面的白块实机准备-1216/analyze.py，重新分析 burst 与 validation 两组采集。最后一组首帧的轮廓用于估计平面朝向。以历史假设的 230 mm 轴向工具偏移和四个候选朝向，按关节位移选取局部逆解。URDF 关节限位、桌面高度和非相邻连杆中心线距离做离散筛查。80 mm 距离及其他阈值仅供此次几何预演。缺少夹爪和障碍物精确模型、连续碰撞检测、接触力和动态约束，不能用来放行真机。
- memory_cell.py 读取 EC66-Library/assets/ec66_description.urdf 和 EC66-EG/snapshot.json。快照第三轴 237.27° 仅在几何计算时采用等价角。单帧法兰位置差 0.731 mm，不能表示抓取误差。关节与开度在内存中瞬时更新。
- archive_session.py 实现 ORA ccd1801 的 EnvironmentSession，调用官方环境、状态及 ora-action.v3 校验器。right 映射单臂 arm。每个动作绑定观测及摘要，限制动作内容和顺序。归档图像不随动作变化。会话输出观测、回执和结论。report.py 仅保留汇总，临时会话自动清理。
- preview.py 是独立的工具调用循环，未注册到官方 CLI、Pi 或 Supervisor。prompt.txt 对应五步及 abort。默认服务按历史顺序返回工具，不评估模型推理能力。可选参数 --deepseek-model 需要环境变量 DEEPSEEK_API_KEY 和有效模型名，最多五轮付费调用。本次没有使用。仅发送提示词、工具定义、历史工具名、模拟开度、离线标志、帧数和高度，不发送图像与关节坐标。真实服务兼容性待验证。
- 不要在共享项目中保存密钥。现有 Ubuntu 只读适配器未改动。正式实机前还需完成现场标定、控制和停止验证。


