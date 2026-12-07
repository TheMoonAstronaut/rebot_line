---
name: rebot-grasp-teaching
description: "采集和分析 reBot 手扶或 leader 臂示教，配对 leader 请求、follower 实际反馈与 RGB-D，生成物体相对抓取模板。用于 leader 接入、遥操作采集、拖动示教和复用示教；普通抓放使用 rebot-pick-and-place。"
---

# 示教优化抓取

在 `/home/seeed/reBot_line` 工作，机器人入口使用 `robot/.venv/bin/python`。迁入的LeRobot保留独立Python3.12运行环境，配置和命令见采集契约。优化前先读[现有经验与证据](references/memory.md)，将基线与新候选分开保存。录制和离线优化的授权不等于重放或运动授权。

## 每次现场调用的前置条件：双臂重新零位校准

用户要求：**每次开始新的现场示教会话，leader和follower都必须重新做一次零位校准，包含各自夹爪；两臂当次校准及读回复核均通过后，才进入跟随或正式录制。** 即使设备未断电、已有标定文件或上次成功，也不得复用上次“已校准”的结论。具体流程与记录见[每次会话的双臂零位校准](references/recording-and-leader.md#每次会话的双臂零位校准)。

先将实物对齐既定机械零姿态，再执行各臂校准并读回；禁止在任意姿态写零来制造通过结果。任一臂缺席、失败或无法验证时，停在准备/诊断阶段，不开始正式采集或跟随。会话中断后重启、设备重连或零点/映射变化，均重新完成双臂校准。

这是一道Skill现场启动门槛；底层只读工具可用于完成校准检查，但不因此获得“正式示教已就绪”状态。仅修改代码、离线分析历史数据不启动真机校准，也不将历史数据改写为本次已校准。一次会话内录制、标记及离线分析共用本次校准记录，不在示教中途反复写零。

## 选择工作

- 复用已有示教：核对 `assets/baseline/manifest.json` 和所指原始记录，向新候选文件导出模板。
- 新拖动示教：使用只读录制入口；现场既定流程负责机械臂承托、拖动或助力，录制器不使能、不回零、不改变模式。
- Leader只读、遥操作事件采集或双臂来源核对：读[录制契约](references/recording-and-leader.md)。已适配源码迁入`sdk/lerobot`，支持只读UART与外部控制器事件两种采集；同一UART只保留一个拥有者。源SDK控制入口不等于已接入本地运动保护的现场跟随入口。

## 录制并检查质量

确认本次双臂零位校准记录已通过，再核对现场拖动方式、承托状态及控制进程/相机占用，沿用本次已明确的授权。通过持续进程会话运行，记下实际目录和 PID：

```bash
cd /home/seeed/reBot_line
run_dir="$(mktemp -d work/grasp-teach.XXXXXX)"
PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
  robot/.venv/bin/python robot/scripts/commissioning/record_grasp_demonstration.py \
  --record-dir "$run_dir/capture" --max-seconds 1800 \
  > "$run_dir/recorder.stdout" 2> "$run_dir/recorder.stderr"
```

检查 `heartbeat.json` 的图像、七轴反馈、查询错误和新鲜度；leader模式另检查`leader_fresh`与事件完整性。抓取接触、桌面放稳、全开和退出姿态各停约三秒，避免手遮住盖面/夹指。`MARK.json` 保存阶段标记；`STOP` 文件或 SIGINT 结束录制，格式见参考文档。等到 `closed.json` 后核对输出完整。软件收帧/插值不是硬件同步；录制结束不证明机械臂已回零失能。

## 生成候选

实际查看关键帧，单独标注该帧盖面内部掩膜，排除侧壁、夹指和边缘。当前提取器适用于直立、近轴对称、有可测盖面的物体；其他物体先确定物体坐标系和抓取策略。历史掩膜像素坐标只属于原帧。

```bash
robot/.venv/bin/python robot/scripts/commissioning/analyze_grasp_demonstration.py \
  --record-dir /本次录制目录 --keyframe frame-XXXXXX \
  --lid-mask /本帧盖面内部掩膜.png --output /新候选目录/grasp-reference.json
robot/.venv/bin/python -m rebot_line_robot.commissioning.extract_grasp_template \
  --reference /新候选目录/grasp-reference.json --output /新候选目录/grasp-template.yaml
```

使用同一项目环境与 PYTHONPATH。分析器要求前后关节样本包围收帧时间，单侧最多 `100 ms`、相邻关节变化最多 `0.003 rad`；质量不足则换停稳帧，保留原因。历史参考保留当时的软件插值和人工核验说明，不宣称已经通过新增筛选。

模板保存物体相对 TCP 变换；新场景用新视觉建立物体坐标并重新解 IK。相机FK始终使用follower实际反馈，leader请求只作来源和跟踪比较；超界、裁剪或缺失数据不能包装为跟随成功。已确认的工具主体 XY 平面与盖面接近这一语义保留；参考关节值用于追溯，不直接重放。

## 验证与保留经验

用独立候选配置先回放真实录制，检查目标、接触/开口、完整路径、随行物体、夹持、载荷、撤离和回零。真机执行交给[腕部抓放 Skill](../rebot-pick-and-place/SKILL.md)，使用当次新帧与现场条件，保持所有既有保护。

保存候选、来源/哈希、拒绝原因和实际结果，更新开发规划与经验索引。经过相应验证后才更新生效配置；`assets/baseline/` 为初始只读参考快照，原始记录和失败证据持续保留。
