# 腕部抓放 Skill 回放记录

| 记录 | 来源 | 当前结果 |
| --- | --- | --- |
| `place-jaw.jsonl.gz`、`place-events.jsonl`、`place-parked-reset.json`、`released-into-box.jpg` | 2026-11-25 真机成功放入红盒。夹爪 CAN、会话事件、停放复读和释放后的图像 | 闭爪约 2.04 秒确认夹持，实测释放角 4.846 rad。独立停放复读确认七个驱动 Reset，最大零位误差约 0.00349 rad |
| `empty-jaw.jsonl.gz`、`empty-report.json` | 真机空夹校准复测 | 闭爪约 1.61 秒判空，夹爪回报 Reset |
| `missed-banana-jaw.jsonl.gz`、`missed-banana-report.json` | 曾放入香蕉、闭爪时未夹到的实机记录 | 闭爪约 1.60 秒判空，夹爪回报 Reset |
| `pen-held-jaw.jsonl.gz`、`pen-held-report.json`、`pen-held.jpg` | 笔已被夹住，但旧规则误判为空夹；现场确认与停放图像均能看到笔在夹指之间 | 初段基线约 `-0.129 N·m`，停稳约 `-0.194 N·m`，原增量门槛约 `0.166 N·m`。增加近零静态保持负载判据后，同一 CAN 回放约 `1.20 s` 确认夹持；两个真空夹仍判空 |
| `close-box.npz` | 箱子贴近香蕉时的真机准备位 D405 彩色深度和关节姿态 | 正式预检拒绝，执行路径为空 |
| `simulated-separated-box.npz` | 基于同一录制把盒位移远的合成场景 | 正常抓放和空夹撤离均通过离线预检。全开合范围下撤离路径的最小桌面间隙约 8.38 mm，整段最小盒沿间隙约 10.03 mm |
| `finger-occlusion.npz` | 2026-11-25 真机第一次放盒尝试的同步 D405 深度帧，右夹指在香蕉边缘掩膜内 | 原预检误把近处夹指深度当成香蕉，拒绝落点。新版剔除香蕉掩膜内的 138 个夹指深度像素，同一帧通过完整离线预检 |

压缩的 CAN 文件保留原始时间戳，只筛选了驱动 7 的反馈。回放以闭合指令出现前最近的静止开爪帧为起点，成功记录按会话事件的时刻提供释放确认。成功放盒的原始同步深度帧未保存，真机成功记录可复跑夹爪状态机并复核事件、图像和停放结果。完整几何预检用后两份 RGB-D 记录运行。

在 `/home/seeed/reBot_line` 执行以下命令。它们只读文件。

```bash
PYTHONPATH=robot/src robot/.venv/bin/python .scratch/robot-skills/replay/replay_gripper.py \
  --config robot/configs/skills/wrist_pick_and_place.yaml
```

```bash
export PYTHONPATH=robot/src:/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src
export YOLO_OFFLINE=true OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
robot/.venv/bin/python -m rebot_line_robot.commissioning.pick_place_replay \
  --replay .scratch/robot-skills/replay/simulated-separated-box.npz \
  --config robot/configs/skills/wrist_pick_and_place.yaml \
  --camera-profile robot/configs/cameras/d405.yaml \
  --arm-profile robot/configs/arm_rs.yaml \
  --wrc-config /home/seeed/wrc/configs/demo.yaml
```

将 `--replay` 改为 `.scratch/robot-skills/replay/close-box.npz` 可复跑间隙拒绝，预期状态 `no_pick_and_place_with_verified_clearance`，退出码为 `1`。

将 `--replay` 改为 `.scratch/robot-skills/replay/finger-occlusion.npz` 可复跑夹指遮挡，预期状态 `trajectory_preflight_passed`，报告的 `finger_depth_exclusion.target_overlap_pixels` 为 `138`。
