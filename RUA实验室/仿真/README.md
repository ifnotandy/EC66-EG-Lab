# RUA 仿真侧 · EC66 + EG（MuJoCo）

离线 MuJoCo 仿真，不连接实验室、不读写任何真实设备。2026-12-20 从 `flash-simulation`、`structured-baseline` 两个标签恢复到本目录并适配路径。与实机侧分开；共用 `../../EC66机械臂/` 的 URDF 与快照，以及 `../实机/白块实机准备-1216/` 的历史采集数据。

## 目录内容

| 类别 | 文件 |
|---|---|
| 场景与物理 | `sim_model.py`（由 EC66 URDF 构建 MuJoCo 模型）、`ec66.xml`、`physics.py`（Lab 物理与判分）、`ik.py`、`scene_pair.py`（双物体场景） |
| 结构化任务（双物体抓取/放回） | `tasks.py`、`rua.py`、`pi_runtime.py`、`bridge.mjs`、`decisions.json`、`deepseek_results.json`、`task_report.py`、`实验报告.html`、`red_return.mp4`、`red_hold.jpg` |
| 视觉 Flash 实验 | `flash.py`、`flash_result.json`、`test_flash.py` |
| 单物体规则基准 | `simulate.py`（`--benchmark`）、`benchmark.json`、`grasp.mp4`、`lift.jpg` |
| 归档会话 / 合同回归 | `memory_cell.py`、`archive_session.py`、`geometry.py`、`preview.py`、`prompt.txt`、`report.py`、`result.json` |
| 其他入口 | `sim_agent.py`（工具调用）、`direct.py`（DeepSeek 直连结构化） |

## 运行

在本目录用虚拟环境（`Documents/Codex/.../EC66-adapter/.venv`，含 mujoco/ora/scipy/cv2/imageio-ffmpeg/node24/ora-pi）执行：

```bash
python -B -m pytest -q -p no:cacheprovider test_sim.py test_flash.py test_memory.py test_session.py test_tasks.py   # 47 项
python -B rua.py              # 结构化任务离线回放
python -B flash.py --replay   # 视觉实验离线回放
python -B simulate.py --benchmark   # 单物体规则基准
python -B preview.py          # 归档会话本地 fixture
python -B sim_agent.py        # 结构化 agent 本地 fixture
```

真实模型调用（需要 `DEEPSEEK_API_KEY`，会产生费用，先确认预算）：
`flash.py`、`direct.py`、`preview.py --deepseek-model deepseek-flash`、`sim_agent.py --deepseek-model deepseek-flash`；`run.ps1 -WorkBuddy` 走本机 WorkBuddy 技能（需要登录）。

## 已核实状态（2026-12-20 本机复跑）

- 测试 47 passed。
- `rua.py` 离线回放 5/5 PASS（white hold / white return / red return / red hold / blue hold）。
- `simulate.py --benchmark` 10/10，负对照 no_close、miss 均失败；结果与归档 `benchmark.json` 完全一致。
- 结构化双物体历史结果：`decisions.json`（WorkBuddy）5/5，`deepseek_results.json`（DeepSeek 直连）5/5。
- `flash.py --replay` 与 `flash_result.json` 一致。历史 7 次模型调用中，模型把 `type:"json_object"` 混入命令被拒 3 次，最终 `success=false`：夹爪 gap 设成 40 mm 与方块同宽，没有形成双侧夹持。
- `test_flash.py::test_scripted_pick_succeeds` 是脚本化正对照：瞄准红块中心 → grip 30 → shift +110 mm → finish，`success=true`、`lift_mm≈109.74`、`bilateral=true`。仿真任务可解，历史失败是模型策略问题。
- 本次没有连接任何硬件；路径适配只改了 `memory_cell.py`（URDF/快照）与 `geometry.py`（历史采集数据路径）。

## 边界

- 仿真只验证逻辑/策略，不代表真机可执行。双物体布局、近似惯量与接触参数、无实测标定。
- 未运行官方 ORA `ora run` 完整 CLI/RoboDojo；本目录使用小型 Pi/协议兼容层与 ORA 合同校验。
- 未实测：deepseek-flash 重跑视觉实验（当前环境无 `DEEPSEEK_API_KEY`）。
