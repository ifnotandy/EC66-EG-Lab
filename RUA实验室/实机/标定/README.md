# 标定资料

## 手眼外参（cam_high，固定 D435i）

- 来源：ubuntu20 `~/下载/ljk/Calibration/1213_d435i_view_you_calibration/eye_to_hand_result.json`（2026-12-13，ljk 项目；`Calibration/calibration.yaml` 当前指向它）
- 副本：`手眼_1213_d435i_view_you.json`
- 相机序列号 `036522071980`，与当前 cam_high 一致；Tsai 法，21 个样本。
- 定义：`base_to_camera_matrix` 即 `^base_T_camera`，把相机坐标点变换到机器人基座坐标点；平移单位 mm，旋转为 3×3 矩阵。相机系为 x 右、y 下、z 前（对齐深度像素的标准光学系）。
- 精度自报：重投影 RMS `0.51 px`；法兰到靶标一致性平移 RMS `5.56 mm`（max `8.7 mm`），姿态 RMS `0.91°`。
- 内参注意：标定时是 `1280×720`（fx≈910.36，cx≈644.1，cy≈359.1）；当前采集是 `640×480`、随帧给出 K（cam_high fx≈606.9，cx≈322.7，cy≈239.4）。外参 T 与分辨率无关，换算时用当前帧的 K，不能套用标定文件里的内参。
- 与 `../白块实机准备-1216/burst.npz` 的 `base_from_camera` 完全一致。
- 2026-12-21 现场验证：用 12:41 的 cam_high 帧，白块顶面像素 + 深度 → 基座坐标约 `(-335, 155, -5) mm`，位于夹爪法兰 `(-341, 182, 328) mm` 正下方、桌面高度附近，位置合理。

换算：`p_base = R @ [(u-cx)/fx*z, (v-cy)/fy*z, z] + t`，其中 z 为对齐深度 mm，p_base 单位 mm。

## 未解决

- 法兰 → 指尖 TCP：未找到实测标定文件；ljk 配置里默认 `tool_xyz_mm = (0, 0, 230)` 且注明“待现场量”。当前只有 230 mm 假设。
