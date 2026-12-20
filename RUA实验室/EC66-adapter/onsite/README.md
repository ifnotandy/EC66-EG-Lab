# EC66 现场工作目录

先读 [真机项目交接](../../00-真机项目交接.md)。当前分支 onsite。这个 Git 仓库只管理本目录。上两级为 `RUA实验室/` 文件夹。

现场使用 `RUA实验室/` 下的 到场检查-只读.cmd。launch.ps1 使用已有虚拟环境执行 station.py，经 SSH 向 Ubuntu 临时发送 station_probe.py。只读检查不会启动模型、定位目标或使能运动。结果在 station_runs/，不提交 Git。

本地测试用虚拟环境执行 python -B -m pytest -p no:cacheprovider -q test_station.py。仅使用模拟 SSH 响应及构造的图像，未连接硬件。旧实验仅通过 Git 标签 structured-baseline 和 flash-simulation 管理。不要从历史版本向真实设备复用控制参数。
