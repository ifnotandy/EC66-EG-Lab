# EC66 + EG 观测适配器
Ubuntu 项目 ~/Andy/RUA，ORA 本地分支 andy/ec66-observation，提交 f49a4a34c0505d5391957b6dcb18786dca543ea3。官方 main 保留。生效代码为 ORA/ora/environment/backends/ec66。外部 ec66_adapter/ec66 是交付副本，install.sh 比较两者。未发布。

在实验室 Ubuntu 的 Bash 中复现

    source ~/Andy/RUA/env.sh
    python -B -m pytest -q -p no:cacheprovider ../ec66_adapter/tests
    python -B ../ec66_adapter/render_replay.py

视频在 ~/Andy/RUA/experiments/episode60，重复渲染会更新同名视频。依赖项目原虚拟环境、ffmpeg、Noto Serif CJK 与 Ubuntu 上的 1215_T_Cube 原始数据。若重建虚拟环境，在该分支下运行 bash ~/Andy/RUA/ec66_adapter/install.sh。

默认 ORA_CELL 指向 configs/replay.yaml。通过 ora.cell.config.load 和 ora.cell.adapter.load_adapter 读取，seek(片段号, 帧号) 选择历史帧，frame() 提供双路 RGB、位姿、关节、力和独立时间差。无历史深度。第 60 段 366 帧已完成回放。记录是人工示教，不是模型控制。

显式加载 configs/readonly.yaml 才使用现场读取。已验证控制柜关节、夹爪状态、六维力及相机枚举。力单位未确认时返回 None。真实 RGB-D 采流未测，深度转换仅以模拟输入测试。7 项适配测试和官方 Synthetic 自检通过。后者仅验证原有框架。

未实现运动执行、操作面板总线检查、碰撞与标定、急停及 ora play 环境。运动类接口拒绝调用。不能用这套软件替代实体急停。不得把历史工具偏移、设定力或未标定开度作为控制参数。原始实验室驱动副本保留在 drivers 下，不直接运行。现有力平台占用 8765，勿同端口启动面板。
