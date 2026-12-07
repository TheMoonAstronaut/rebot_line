---
name: rebot-pick-and-place
description: 在 reBot Line 真机上执行腕部视觉抓取并放盒，适用于“把香蕉放进红盒”“抓取物体放入盒子”“把可乐放在绿色盒子上”等任务。按当前能力核对目标，使用正式会话完成新帧预检、夹持、到位自动释放、事后落盒验收和回零失能。纯代码修改或单独驱动诊断按项目文档处理。
---

# 腕部抓放

## 执行与汇报

用户发出抓放指令后，按本 Skill 一次启动。用 `--execute-once` 让会话自动到准备位并发起一次抓放。任务要求先回零时加 `--home-first`，六轴在零位停稳后，程序在同一通电会话中直接衔接准备位。控制器连续推进已通过预检的各段，感知进程将验收图和数值直接写入记录目录。常规执行全程静默。新帧预检不通过时正常回零；松爪后盒顶撤离证据不足时保持控制；故障或现场必须处置时报告。最终只汇报结果、停在哪一步、耗时和决定下一次优化的证据。

## 范围与入口

在 `/home/seeed/reBot_line` 工作。先读 [机器人软件入口](../../../robot/README.md)，核对 [生效配置](../../../robot/configs/skills/wrist_pick_and_place.yaml)。需要判断功能是否已验收时，读 [开发规划与验收状态](../../../.scratch/robot-skills/spec.md) 的当前说明；历史记录用于诊断和回放。

正式运行入口为 `robot/scripts/ready_session.py --live --pick-place`；实现位于 `robot/src/rebot_line_robot/skills/wrist_pick_and_place/`。SDK 使用本仓库的 `sdk/reBotArm_control_py`，运动保护使用 `/home/seeed/wrc`。

当前柔性夹爪香蕉放开口盒时，先读[统一柔性任务入口](../../../robot/docs/soft_wrist_task.md)，使用 `robot/configs/tasks/soft_banana_inside_box.yaml` 绑定的模型/相机/工作区/抓法；正式会话通过 `--task-profile` 接入，单项配置无需再拼接。预检以 `effective_config`、实际选中深入量和接触参考为准，核对其中的待测状态。查看器切换只代表显示；历史20 mm接触参考仍是估计，支架重装后需核对装配。纯配置整理或回放使用 `scripts/wrist_task.py`，不启动真机；本段不扩大用户的动作授权。其他物体与盒顶任务沿用各自入口。

正式入口通过 `--target` 接收配置 `yolo.classes` 中的精确物体标签，默认 `yellow banana`；放置目标是一个浅开口 `box`。把用户意图映射到已配置标签，未配置的目标先处理识别词表。目标或盒子有歧义时先消歧。普通抓取采用掩膜 OBB 多截面候选，检查局部深度、开口、IK 和完整轨迹后选择第一个合格组合，详见 [OBB 多候选抓取](../../../robot/README.md#obb-多候选抓取)。

盒顶任务使用 `robot/configs/skills/wrist_place_on_top.yaml`，精确目标为 `red soda can` 或 `water bottle`，目的地 `green box`，模式为 `placement.mode: on_top`。当前实现限定已观察到直立且由桌面承托的圆柱物体；支撑面、全物体落点、实体盒顶间隙，以及放置后夹指的撤离/回零与罐体间隙均须通过新帧预检。保留罐身直立，允许绕竖直轴转向。释放后保持全开撤到准备位，再确认夹爪 Reset、回零和夹爪归零。此配置关闭自动备用观察。 若本次独立配置含 `payload`，核对质量、估算不确定性和来源对应当前物体，并查看预检的 `payload_effort`；换物后重新核对质量，不沿用上次试验值。详见 [封闭盒顶放置](../../../robot/README.md#放在封闭盒顶)。

可乐按拖动示教从侧面略向下夹持上部罐身，夹指主体 **XY 平面**接近罐盖平面。读取配置 `cylinder_top_grasp.template_file` 的相对模板，用新帧罐盖中心和法向建立物体坐标系，按接近偏航候选生成目标。核对 `grasp_constraint`、`grasp.plane_angle_deg`、`contact_depth_below_lid_m` 和 `template_insertion_adjustment_m`。模板中的参考关节值用于核验来源，正式目标由当前物体位置重算。 水瓶沿用同一模板，并按配置尝试沿盖面法向的高度候选；核对 `candidate.axial_offset_m` 和 `object_radius_profile`。夹指进退按分层轮廓避碰，缺深度处沿用最大半径，完整搬运及落点仍按整瓶尺寸检查。罐盖不可确认或完整路径不通过时结束本次尝试并正常回零，保存具体拒绝原因。

按目标选择测量配置。

- 香蕉、笔、试管放开口盒使用单帧 RGB-D 掩膜 OBB 和截面深度。可乐盒顶使用盖面与单帧包络。
- 同一只已测量、竖直轴对称且仍装约 360 ml 水的蓝盖瓶放绿色盒顶，优先用 `robot/configs/skills/wrist_place_known_water.yaml`、`robot/configs/arm_rs_cola_top.yaml` 和 `--target 'water bottle'`。准备位新帧根据瓶盖、瓶身掩膜和桌面重新定位，历史文件提供沿瓶身中心轴的外形尺寸，瓶身绕自身轴的角度可任意。盒顶、落点和完整路径以本次新帧为准。
- 换型号、外形改变或同款几何匹配失败时，使用当前负载独立配置，从配置省略 `scene_shape`，启动新测量会话。D、C、B、A 四视角在同一会话内自动采完，然后直接抓取预检。若拒绝原因是盒顶边距或轨迹碰撞，保存该结果并回零，避免对同一证据重复采集。
- 使用已有本场景实测文件时，按 README 的“当前场景的多视角外形核实”校验 `scene_shape`，新帧仍须匹配物体与落点。

可乐任务使用 `robot/configs/arm_rs_cola_top.yaml` 作为 `--arm-config`。准备位用于俯视观察；带物过渡位置与朝向读取 `placement.transfer_xyz_m`、`transfer_orientation` 和 `transfer_yaw_deg`。`upright_heading` 只调整水平朝向，保留抓取偏角以保持瓶身直立。核对预检的 `transfer_base_matrix`、`transfer_joints_rad` 和 `carried_upright`；末端 RPY 全零可能使所夹瓶子倾斜，按 README 处理工具水平与瓶身直立的区别。放稳后的撤离包络以支撑面承托位置为基准并保留深度余量；通过 `place_await_placement_check` 的新图确认后，保持全开沿工具进给反向退出，再回观察准备位。真实录制回放或假设三维位移的离线结果都不能代替正式新帧预检。

各物体、补偿值和放置模式的真机状态见开发规划开头的“当前能力与后续优先级”。区分某个配置的成功、当前配置的复测，以及随机摆位的可靠性验收。盖面拟合读取类别专用的 `lid_depth_band_by_target_m`；检查 `grasp_constraint.lid_fit_region` 与 `lid_fit_diagnostics`，保持倾角、有效深度、面积和间隙门槛。盖面不成立时先分析拒绝原因，再确定新的测量方案。只读观察、离线回放或仅采图请求按各自范围执行。

## 1. 只读检查与启动确认

查看当前工作区改动及运行中的控制会话。使用 README 的六轴驱动检查、准备位只读预检及停放复核入口，核对 CAN、D405、关节停稳、控制模式和回零联锁。`MIT` 控制模式与 `Run/Reset` 驱动状态分别判断；读取角度或模式成功不能证明驱动失能。

只读停放复核命令：

```bash
cd /home/seeed/reBot_line
PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
  robot/.venv/bin/python -m rebot_line_robot.commissioning.reconcile_parked_arm \
  --arm-profile robot/configs/arm_rs.yaml
```

真机抓放由用户的执行指令启动。用当次观测及设备反馈核对驱动、目标、落点、作业区和停机条件。沿用本次已有授权，正常流程由 Codex 判断。设备故障或需要现场物理处置时报告具体情况。

## 2. 启动正式会话并录制

为每次尝试创建独立记录父目录；`--record-dir` 指向尚不存在的子目录。保存生效配置、会话输出及错误日志；保留控制进程，持续监控状态。

```bash
mkdir -p /home/seeed/reBot_line/work
run_dir="$(mktemp -d /home/seeed/reBot_line/work/pick-place.XXXXXX)"
cp robot/configs/skills/wrist_pick_and_place.yaml "$run_dir/skill-config.yaml"
YOLO_OFFLINE=true PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
  robot/.venv/bin/python robot/scripts/ready_session.py --live --pick-place --execute-once \
  --target 'yellow banana' \
  --arm-config robot/configs/arm_rs.yaml --wrc-config /home/seeed/wrc/configs/demo.yaml \
  --lift-config robot/configs/skills/wrist_pick_and_place.yaml \
  --camera-profile robot/configs/cameras/d405.yaml \
  --record-dir "$run_dir/capture" \
  > "$run_dir/session.jsonl" 2> "$run_dir/session.stderr"
```

将示例中的 `--target` 替换为本次目标的精确标签。通过工具的持续进程会话运行。要求启动前回零时加 `--home-first`；有回零联锁时先确认现场停机恢复和空爪，再加 `--recover-interrupted-home`。回零确认后继续保持六轴通电并自动接续准备位，日志用 `home_first_completed` 标记衔接。控制命令使用本次会话的 socket。已停止或故障的回零会话需要按现场恢复分支处理。

需要独立核对七驱动 Reset 时，在本次动作开始前按 README 的 `rs_contact_trace --include-gripper` 启动被动 CAN 记录，覆盖释放和退出阶段。它只旁听，可与控制会话并行。相机、推理和磁盘记录保持在 CAN 控制进程之外。

## 3. 新帧预检与夹持

会话自动到准备位并请求一次抓放。保持控制进程，直接等到释放观察、预检拒绝或故障状态。诊断时用以下命令读取状态。

```bash
robot/.venv/bin/python robot/scripts/ready_session.py \
  --socket "$control_socket" --command status
```

正式工作进程采集新 D405 同步帧，保存 `capture/wrist-scene.npz` 和 `capture/preflight.json`。从 JSON 按字段读取目标、选中的 OBB 候选、结论与间隙，避免将整份轨迹打印到聊天中。核对返回目标与请求相符，以当前 `live_d405` 新帧的预检结果为准；原有新鲜度检查继续生效。

当前配置对柔性夹爪要求扣除深度预留后的桌面间隙严格大于 `0 mm`，盒沿间隙至少 `8 mm`；参数修改属于单独工作，不能为通过某一帧临时降低门槛。首帧通过或因间隙不足被拒绝时只使用首帧。只有夹指遮挡导致抓取截面深度不足，且备用姿态、回零与可见性预检通过，正式流程才允许自动补拍一次。沿用程序的判定和帧数上限。

预检拒绝时等待自动回零失能，完成第 5 步后报告原因；到此结束本次尝试。需要重试时先处理已知原因，使用新记录目录和新帧重新预检。

如果初始开爪出现 `gripper_open_timeout`，且尚未进入预抓取运动，执行器会自动请求空夹爪 Reset。先查看新图确认目标仍在桌上、夹爪为空；确认新鲜 Reset 后发送 `shutdown`，等待正常回零和夹爪归零。开爪、释放的配置时限均为 `4.5 s`；禁止将此空载恢复分支套用于带物或未知故障。

闭爪必须由执行器确认夹持后才抬升。监控 `place_closing`、`place_lift` 与后续状态，必要时在抬升或转运阶段采图确认实际带物。空夹分支先确认夹爪 Reset，沿已预检路径撤回，最终以 `empty_grasp_parked` 结束；它不是放盒成功。

## 4. 到位释放与事后验收

正式抓放默认 `placement.release_policy: on_arrival`。用户已要求先执行释放、随后判断结果：新帧完整预检通过、释放位反馈到位并停稳后，会话自动请求开爪，不等待释放前采图、点位判断、聊天回复或 `confirm-release`。停止请求、驱动故障、夹持变化和轨迹保护仍阻止自动释放。原预抓取、抓取和放置定义保持，不因柔性夹指长度另加未经验证的TCP补偿。

开口盒从 `place_releasing` 开始在独立相机进程录制约8秒的释放/撤离序列，保存到本次 `record-dir/release-recording/`。`release_recording_started` 表示记录已请求，`release_recording_ready` 给出索引和帧数。录像准备、失败或事后判断不阻塞开爪、反馈确认、已预检撤离或回零。录像在开爪启动后采集，部分帧可能处于开爪中或撤离中；按 `frames.jsonl` 中的 `frame_t_s` 对照会话阶段，只用实际释放后的帧判断落盒。`first.npz`、`last.npz` 仅含相机数据，不宣称同步关节定位。记录失败或看不清落盒时报告“放置结果未确认”，不能因日志出现 `released` 就宣称成功。

盒顶任务同样默认到位自动释放。松爪后的站稳、负载卸除及撤离净空检查仍在释放之后执行。同款轴对称水瓶启用 `--execute-once` 和 `automatic_bottle_cycle` 时，工作进程返回 `position_check`、`retreat_check`、`upright_confirmed`，通过后自动撤离回零；证据不足时保持当前位置并报告。其他盒顶配置在 `place_await_placement_check` 全开保持，查看新的实时图像和相应数值检查；确认独立站稳、夹指分开且撤离净空成立后自主发送 `confirm-placement`。这是松爪后的撤离核对，不重新引入释放前点位判断。

需要盒顶补充证据时，优先查看会话输出的 `placement_evidence_ready` 及 `pair.jpg`。自行补拍使用 `python -m rebot_line_robot.commissioning.bottle_placement_evidence --socket <本次控制socket> --preflight <本次preflight.json> --config <本次配置> --arm <臂配置> --camera <相机配置> --output <新目录>`。只读腕部观察可用已连接的MCP或README中的相机适配器，核对来源为 `live_d405`、采集时间及本次阶段；历史成功照片不能替代本次结果。

只有明确要求逐步调试释放时才使用独立 `placement.release_policy: confirmed` 配置和 `confirm-release`。当前用户策略采用 `on_arrival`，不要自行退回逐次确认。

## 5. 完成验收与退出

完成条件同时包括：

- 释放后的实际图像确认目标物在盒内，或直立站稳在目标盒顶；开爪命令被接受或夹爪张开只说明释放过程发生。
- 正式会话自动回到机械零位，六轴保持零位时将空夹爪闭合到零位，反馈确认停稳且夹爪 Reset 后才释放六轴；日志出现 `gripper_home_confirmed`、`home_confirmed` 和 `released`。夹爪与六轴的 Reset 由会话和本次 CAN 反馈核实。
- 控制会话释放 CAN 后，独立运行第 1 步的停放复核，保存读回、最大零位偏差及 `pending_home`。该只读命令验证位置和联锁，七驱动 Reset 需由对应状态反馈证明。

保存本次预检、原始帧、阶段日志、落盒图像、Reset 证据和停放读回，报告结果、关键间隙及证据路径。结束本次相机和被动监听进程。

预检拒绝或空夹时核对其自动退出结果。带物状态不明、反馈故障或回零失败时保留控制会话与联锁，报告当前状态并等待现场处置；按 README 的停止和恢复流程处理。`stop` 是停止推进并保持，实体停机由现场人员执行。`shutdown` 也不会授权在可能悬挂物体时直接卸力。回零联锁只通过现有恢复入口解除。
