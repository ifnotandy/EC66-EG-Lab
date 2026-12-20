# 实验室 RUA 接入记录 · 2026-12-16

Ubuntu 工作目录为 ~/rua_offline_1216。原项目 ~/下载/lzy/diffusion_policy 只读。复现无需安装 Python 包，视频测试调用系统 ffmpeg。

## 已验证

Ubuntu 20.04.6，系统 Python 3.8.10，驱动 535.247.01，RTX 4090 共 24564 MiB，检查时空闲 19714 MiB。主分区可用 141 GiB。当前 PATH 未发现 ora。USB 枚举出 D435i 和 D455，尚未确定哪个是腕部或固定相机，未打开摄像头。不能从 /dev/ttyUSB0 推断传感器型号。

| 位置 | 已核实的接口 |
|---|---|
| force_sensor/collect_force_csv_plot.py | 使用 force_sensor/force_receiver_djl.py 的 Force_Receiver.receive_msg() 和 .data，接收 UDP，再经 MyEltCtrl.getRobotPose() 读取位姿，使用 utils/gravity_compensation.py 补偿 |
| eval_tactile_VIC.py | 引入 Elite_FTSensor_lib/force_receiver.py 的 ForceReceiver，接收结果存入 .ft_data。两套接收器不能直接互换，未启动任一接收器 |
| force_sensor/data/*/force_data.csv | 时间为秒，TCP 为 xyz 毫米及 roll/pitch/yaw 弧度，原始和补偿后均按 Fx Fy Fz Tx Ty Tz 排列。单位按原图表代码为 N、N·m，未独立校准 |

11 组 152139 行，字段、有限数值及组内 elapsed_s 递增通过。每组平均记录频率 32.22–32.27 Hz，不代表传感器原生采样率。FT_20260919_164320 在第 270.565–270.786 秒出现唯一超过 100 ms 的间隔，跨越该段的窗口应标记缺口。未确定原因。report.json 中的峰值和 P95 是三轴合力模长统计，不是接触判定或控制阈值。

## 在 Ubuntu 复现

~~~bash
cd ~/rua_offline_1216
python3 offline.py --selftest
python3 offline.py --video ~/下载/lzy/diffusion_policy/data/0711_target_depth/20260711173521/processed/videos/177/0.mp4
python3 offline.py --replay ~/下载/lzy/diffusion_policy/force_sensor/data/FT_20260922_120221_vy8_tacdp/force_data.csv | wc -l
~~~

依次预期 9 项合成测试通过、11 组统计和 sent=false、3765 行 JSON。去掉 wc 管道可逐行读取记录，按记录顺序输出，不模拟真实时间。合成测试只检查回复结构，包括空响应、重复键和多余字段。视频首帧仅在内存构造图片请求，未提供标签真值。7 月视频与 9 月力数据分属不同记录，不能拼成同步样本。

## 下一步现场验证

1. 核对两台相机安装位置、相应标定文件、机械臂末端执行器和力传感器铭牌，确认当前采集端使用哪套接收器。未验证 PAXINI 在线。
2. 确认设备空闲及读取许可后，先只读采集静止场景，分别记录帧时间、力数据接收时间和位姿时间，检查时钟来源和间隔。不同步时不做融合。
3. 首个真实推理建议用自制标记 A/B 的非实验室图片，先确认 API 费用上限。只评估目标选择，不下发动作。实机前独立验证标定与安全限制。
4. [ORA 官方快速入门](https://github.com/fast-rua/ORA) 的 RoboDojo 推荐单卡至少 32 GB。本机未跑官方仿真。图片格式依据 [DeepSeek 视觉文档](https://api-docs.deepseek.com/guides/vision/)，服务端尚未实测。
