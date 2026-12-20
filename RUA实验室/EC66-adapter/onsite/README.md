# EC66 白块离线预演

在当前 Windows 电脑双击 run.cmd。它只运行本地 HTTP 测试服务，重新生成 result.json。上次结果用 30 帧历史 RGB-D 数据估计白块顶面高于桌面 40.26 mm，两组中心差 0.40 mm。五步均通过内存预演。抓取成功状态始终为空。

## 能验证什么

- geometry.py 复用桌面的白块实机准备-1216/analyze.py，重新分析 burst 与 validation 两组采集。最后一组首帧的轮廓用于估计平面朝向。以历史假设的 230 mm 轴向工具偏移和四个候选朝向，按关节位移选取局部逆解。URDF 关节限位、桌面高度和非相邻连杆中心线距离做离散筛查。80 mm 距离及其他阈值仅供此次几何预演。缺少夹爪和障碍物精确模型、连续碰撞检测、接触力和动态约束，不能用来放行真机。
- memory_cell.py 读取 EC66-Library/assets/ec66_description.urdf 和 EC66-EG/snapshot.json。快照第三轴 237.27° 仅在几何计算时采用等价角。单帧法兰位置差 0.731 mm，不能表示抓取误差。关节与开度在内存中瞬时更新。
- archive_session.py 实现 ORA ccd1801 的 EnvironmentSession，调用官方环境、状态及 ora-action.v3 校验器。right 映射单臂 arm。每个动作绑定观测及摘要，限制动作内容和顺序。归档图像不随动作变化。会话输出观测、回执和结论。report.py 仅保留汇总，临时会话自动清理。
- preview.py 是独立的工具调用循环，未注册到官方 CLI、Pi 或 Supervisor。prompt.txt 对应五步及 abort。默认服务按历史顺序返回工具，不评估模型推理能力。可选参数 --deepseek-model 需要环境变量 DEEPSEEK_API_KEY 和有效模型名，最多五轮付费调用。本次没有使用。仅发送提示词、工具定义、历史工具名、模拟开度、离线标志、帧数和高度，不发送图像与关节坐标。真实服务兼容性待验证。
- 默认 run.cmd 不启用付费模式。不要在共享项目中保存密钥。现有 Ubuntu 只读适配器未改动。正式实机前还需完成现场标定、控制和停止验证。

## 开发测试

使用本机 EC66 虚拟环境。run.ps1 在原 Codex 工作区中查找解释器。环境继承本机 Python 3.12 的科学计算包，并加载上游 Git 提交 ccd1801ebec262ad5764af163519c14260c943a4 的 ora 子树。检查范围为本项目导入的模块。若迁移，保留桌面项目相对目录，并在已安装该版 ORA、NumPy、SciPy、OpenCV、Pillow、httpx、pytest 的环境执行以下命令。

```powershell
python -B -m pytest -p no:cacheprovider -q
python -B report.py
```

35 项测试覆盖会话、动作绑定、虚拟控制权、无目标、反馈不一致、拒绝越界、桌面筛查、不可达目标、正逆解一致性和本地 HTTP 调用。result.json 的 preview_complete 表示五个虚拟步骤完成，physical_motion 始终为 false。
