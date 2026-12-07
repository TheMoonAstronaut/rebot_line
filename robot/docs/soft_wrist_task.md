# 柔性夹爪香蕉放盒：统一配置入口

当前任务入口是 [soft_banana_inside_box.yaml](../configs/tasks/soft_banana_inside_box.yaml)。它绑定机械臂控制模型、柔性夹指几何、夹爪源模型、D405 配置、桌面工作区与抓取参数。查看器的夹爪下拉框只切换显示；运行配置以本入口及预检报告为准。

当前离线查看器启动时也从该任务读取 arm、camera、名义安装高度和柔性接触参考；显示20 mm并标明待实测。标准夹爪对照模式隐藏这项柔性参考。修改任务后需重新加载查看器服务，已有页面刷新后读取新状态；模型姿态与参考值均不表示真机当前状态。

2026-12-04 固定滑台实机复测使用向右 13 mm、向下 10 mm、深入 10 mm，顶部相机确认香蕉已放入绿盒。该次预检的最小桌面净空为 0.25 mm。实际相机外参、柔性夹指的有效夹持位置和桌面相对角度仍待独立核对。[现场记录](../../work/banana-image-down10-live-20261204.s1Xtj2/result.json)

## 查看生效配置与离线回放

从 `/home/seeed/reBot_line` 使用 `robot/.venv/bin/python`。以下入口只读文件，不采实时相机、不连接 CAN 或串口：

```bash
robot/.venv/bin/python robot/scripts/wrist_task.py \
  --profile robot/configs/tasks/soft_banana_inside_box.yaml
```

输出列出模型与源配置的路径/哈希、控制 TCP、柔性几何、相机光学帧、接触参考、图像偏移、预抓取距离、深入候选、名义桌面和各项核对状态。

使用已有同步 RGB-D 记录做完整规划回放，`--output` 指向新目录：

```bash
YOLO_OFFLINE=true OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
robot/.venv/bin/python robot/scripts/wrist_task.py \
  --profile robot/configs/tasks/soft_banana_inside_box.yaml \
  --replay work/banana-right5-boxclear.uf3ii6ai/capture/wrist-scene.npz \
  --output work/soft-banana-replay
```

输出包含 `config/` 中的五份解析后配置和 `effective-config.json`，以及 `preflight.json` 中的实际规划/路径。快照中的模型和权重路径转换为绝对路径，移动配置文件不会改变它们的解释；模型资产仍由 SDK 维护。`source=rgbd_replay` 表示历史数据，规划通过不等于已经夹住或放盒。

默认从录制的真实关节反馈开始规划。精确重现某次控制轨迹时，可用 `--held-q '[...]'` 传入原 `preflight.json` 的六轴 `held_q_rad`；相机换算仍使用 RGB-D 中的同步真实反馈。实际反馈与当时保持命令存在余差时，两种起点的路径会略有不同，记录中分别保存输入帧哈希与保持目标，不把它们混为同一个量。

## 参数的含义与唯一来源

| 参数 | 维护位置 | 含义 |
|---|---|---|
| 控制 TCP / 六轴运动学 | 任务引用的 arm 配置 | 沿用 SDK 的 `gripper_end`，柔性网格不移动它 |
| 柔性夹指几何 | arm 的 `gripper_geometry_urdf`，与任务引用的 gripper 配置交叉核对 | 用于夹指包络、深度剔除和净空检查 |
| 相机安装链 | camera 的 `wrist_urdf` | 名义 D405 固定变换；装配是否吻合另行核对 |
| `contact_point_tool_x_m` | 任务引用的 skill 配置 | 旧 TCP 沿夹指伸出方向 +X 到有效夹持参考点的距离 |
| `target_offsets_camera_m` | 同一 skill 配置 | 识别帧相机坐标中的目标偏移，目前还不是手眼标定修正 |
| `pregrasp_offset_m` | 同一 skill 配置 | 沿工具前进反方向后退的预抓取距离 |
| `scene_clearance.insertion_candidates_m` | 同一 skill 配置 | 完整轨迹依次尝试的深入量；本入口独立预览也使用首个候选 |
| 核对状态/依据 | 任务配置的 `calibration` | 标记估计、名义安装和已测量项目；不自动把历史试验升级为标定 |

本任务不重复声明 `grasp_preview.insertion_depth_m`。若后续独立配置同时声明了它，任务加载器要求与首个深入候选一致，避免预览与正式抓放悄悄使用不同深入量。旧通用入口与已有其他物体配置仍保持兼容。

本配置保留 20 mm 接触参考，对香蕉抓点应用腕部画面向右 13 mm、向下 10 mm 的补偿。规划优先检查 0.38 截面的竖直进给，预抓取距离为 65 mm。每个截面优先尝试深入 10 mm，再尝试 7 mm 和 4 mm，选用整条轨迹通过净空检查的候选。实际选中的深入量和进给方式写入每次预检。接触参考与深入量分别维护，工具目标满足：

`工具目标 = 补偿后的可见表面点 + 工具前进方向 × (深入量 − 接触参考)`

例如接近竖直时，20 mm 接触参考使旧 TCP 相对零参考目标升高约 20 mm。它不是“额外向下 20 mm”，也不是 URDF 已延长 20 mm。柔性 CAD 指尖在旧 TCP 前方约 28.6 mm；用户估计的“指尖向内约 10 mm”对应约 18.6 mm，需实物确认后再替换基线。

预检 `grasp` 输出实际选中的 `insertion_depth_m`、`contact_point_tool_x_m`、两者差值 `tool_advance_from_surface_m`、补偿后的原始表面点、接触目标和工具/预抓取矩阵。`effective_config` 列出生效配置与模型哈希、参数及核对状态，避免只查看某一份 YAML 猜测现场用了什么。

## 接续正式会话

恢复真机动作、完成当次现场和设备预检后，柔性香蕉任务使用同一任务文件。以下是后续会话入口，**本次软件整理没有运行它**：

```bash
YOLO_OFFLINE=true OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
robot/.venv/bin/python robot/scripts/ready_session.py \
  --task-profile robot/configs/tasks/soft_banana_inside_box.yaml \
  --live --pick-place --execute-once --record-dir work/soft-banana-live/capture
```

`capture` 和同级 `capture-config` 必须为新目录。`--task-profile` 已绑定 arm、camera、workspace、skill、target，不能再混用这些单项覆盖参数。会话将解析后的五份配置保存到 `capture-config`，正式相机/规划 worker 和控制会话使用同一套快照。规划边界检查配置映射及模型哈希；混入另一套模型、修改快照或改变绑定目标会被拒绝。

原有 CAN 独占、完整轨迹、同步新帧、空夹判断、回零/Reset、到位直接释放及事后检查沿用正式会话。J1 保持 ±80°，本阶段滑台不动。其他物体和盒顶任务继续使用各自既有入口。
