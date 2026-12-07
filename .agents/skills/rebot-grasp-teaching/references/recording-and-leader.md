# 录制契约与 leader 采集

## 运行环境和源码

已适配的 LeRobot 源码从 `/home/seeed/rebot_lerobot/lerobot` 复制到仓库 `sdk/lerobot/`，原提交、许可证和逐文件哈希见 `REBOT_LINE_IMPORT.json`；原目录未修改。原始源码保持不变，新增桥接在 `sdk/lerobot/rebot_line/`。

LeRobot需要Python3.12，现有机器人主环境为3.10。录制器继续使用 `robot/.venv/bin/python`；配置 `robot/configs/teaching/rebot_102_leader.yaml` 选择独立3.12解释器和本地SDK reader。当前指向本机已有的 `miniforge3/envs/lerobot`，不在机器人环境安装整套LeRobot或替换电机依赖。迁移说明见 [`sdk/lerobot/MIGRATION.md`](../../../../sdk/lerobot/MIGRATION.md)。

## 每次会话的双臂零位校准

这是用户指定的每次现场示教前置条件，覆盖手扶拖动、leader采集及遥操作示教。**leader和follower都重新校准，包含夹爪，并取得本次读回复核结果；任一臂未通过时不进入正式录制/跟随。** 保持既有现场承托、CAN独占和受控恢复条件，先对齐实物零姿态，不在未知姿态下直接改电机零点。

1. 明确本次会话和实际设备：leader UART身份、follower CAN通道/电机ID及当前零姿态。机械臂暂停状态下先按既定现场流程安置两臂至各自机械零位、夹爪归零。不能把“上次已归零”或本次只读位置看起来接近零作为已经完成重新校准。
2. **Leader重新校准。** 使用已适配驱动的零位流程，在实物零姿态确认后重新设置各舵机origin；原SDK检测到已有标定并询问是否复用时，必须选择重新校准（`c`），而不是回车复用。驱动`is_calibrated=true`或文件存在不能跳过本步骤。
3. **Follower重新校准。** 按当前RS硬件的已核对流程，在机械零姿态确认后完成本次六轴及夹爪零位设置。上游`calibrate()`会调用电机`set_zero_position()`，普通`connect()`还可能使能，不能将其当无副作用的状态查询。仍需遵守本地CAN/WRC/恢复联锁；校准不擅自清除pending-home标记。
4. **当次读回复核。** 设置后分别读回两臂完整七轴，检查新鲜、无异常、停稳及零位误差符合各自已验证容差；同时核对两臂方向、RS正负号及夹爪倍率。只修改JSON或看到保存成功不算通过。任何缺失、失败、设备重连、会话中断后重启或零点/映射变化都要求两臂重新校准。
5. 在本次工作目录保存`zero-calibration.json`及所引用的真实日志，记录会话标识、两臂设备/关节ID、实物零姿态确认、本次校准起止时间、实际重校准结果、随后七轴读回与容差、标定文件路径/哈希及结论。Skill进入正式采集前核对两臂均为本次通过，不能用手写`passed`替代证据。本文件属于流程记录，底层只读录制器不会替用户完成校准，也不自动验证此记录。

当前源码迁移仅完成采集桥接，尚未实机验收本地受保护的双臂重新校准/跟随流程；在该接入完成前保持诊断阶段，不能以本规则为由直接启动原SDK的使能入口。上述要求不等于已执行过真机校准，也不改写旧manual_drag数据。离线分析、代码维护和`--describe`不触发运动；这些操作也不能替代现场前置校准。

## 选择采集模式

三种模式共用 `robot/scripts/commissioning/record_grasp_demonstration.py`。使用新的 `--record-dir`，最多1800秒，机械臂/相机配置与普通拖动一致。

### 手扶拖动

省略leader参数，保持既有 `manual_drag` 来源。录制器不提供使能、重力助力或回零。现场既定流程负责承托与拖动。

### Leader只读检查

`--leader-port` 指定已核对的reBot 102 UART设备；不是C3的串口。原始FashionStar IDs、方向、夹爪倍率和角度展开直接复用迁入SDK。先用无设备的描述命令核对来源：

```bash
/home/seeed/miniforge3/envs/lerobot/bin/python   sdk/lerobot/rebot_line/leader_reader.py --describe
```

正式录制在原命令上增加：

```text
--leader-port /dev/serial/by-id/实际Leader设备
--leader-calibration /已有且已核对的Leader标定.json
```

底层只读接口允许省略标定文件以便准备阶段诊断；提供时只校验关节ID并保存哈希，不写舵机零位。**正式Skill会话仍必须先完成上述本次双臂重新校准，旧文件不能作为当次校准证明。** 只读reader仅ping、读状态、关闭串口；它不调用原LeRobot的connect/configure，因为后者会解锁、重置多圈计数。没有启动follower跟随，来源为 `leader_observation`。

### 已有遥操作控制器的事件采集

**同一leader UART只有一个进程拥有。** 已获授权的遥操作进程使用 `rebot_line.recording_leader.RecordingLeader`，配置类型 `rebot_102_leader_recording`，设置新的 `event_path`。它保留原leader连接流程，在每次get_action时写原始角度、展开值、未裁剪请求与实际返回的裁剪动作；丢包、缓存或非有限值会明确失败，不重用上一帧。

本地注册入口 `PYTHONPATH=sdk/lerobot:sdk/lerobot/src <3.12解释器> -m rebot_line.teleoperate --help` 可以离线检查配置；其中实际运动仍属于原SDK控制入口，**不是已经接入本地CAN lease、WRC、回零联锁的现场执行器**。本轮源码迁移和mock测试不等于本安装场景可直接使能；恢复真机遥操作前需完成这层保护对接及现场授权。原follower连接会使能电机、退出可能卸力，不能当只读查询调用，也不能与正式抓放控制器并行运行。

录制器使用 `--leader-events /遥操作进程的新events.jsonl`，仅尾读该文件，不再打开UART；与 `--leader-port` 互斥。来源为 `external_teleoperation_events`。事件采集适配器已离线验证，不自动启动外部遥操作或自动判定其运动安全。

## 数据与新鲜度

原输出保留：`metadata.json`、原生RGB-D的`d405.db3`、矫正视频`color.mp4`、`frames.jsonl`、follower的`joint-sweeps.jsonl`、`can-raw.jsonl`、约每秒的`keyframes/`、`heartbeat.json`、`closed.json`。

leader模式增加 `leader.jsonl`；只读子进程还保存 `leader.stderr`。元数据包含本地SDK来源、配置/reader哈希、leader会话与主机boot ID、关节ID/顺序、角度单位、标定文件哈希。主机接收/查询区间是软件时间，不是硬件同步。

- 同一帧分别保存leader请求和follower实际反馈，含夹爪。RS转换为 `q_raw_rad = - public_deg * pi/180`；leader方向和夹爪−6倍率由原SDK应用，避免重复乘号或重复缩放。
- 只有完整七轴、驱动标记reliable=true、本次会话且时间递增的数据才有效；不把缓存值当新采样。默认样本最老年龄上界150ms，未来样本不配给较早图像。
- 请求预览按当前URDF和安装限位检查，1轴保留±80°及原规划余量；超界或源动作裁剪明确记录rejected，不静默裁成“可执行”。预览不发送运动，也不代替路径/WRC检查。
- leader错误或持续无新鲜数据结束录制并留下原因。外部生产者正常关闭可结束采集。停止录制不等于停止外部控制器；外部跟随的失联处理属于控制器本身。
- **相机FK和关键帧分析始终使用follower实际反馈**。leader来源帧还需有新鲜请求及匹配会话，模板保留该来源；请求绝不替代实际关节位姿。旧manual_drag数据不改来源。

## 现场标记和完成条件

`MARK.json`例如 `{"phase":"release_open","note":"bottle stable; gripper open; view unobstructed"}`，标记下一关键帧；空`STOP`文件或录制器SIGINT只结束采集。

在抓取接触、瓶底放稳、完全开爪和退出点分别停约3秒，避免手遮住盖面与夹指。采集过程中看心跳的七轴、leader_fresh和错误，不只看录像有画面。结束需确认closed.json、原始RGB-D/视频/七轴/leader事件完整，并保留失败原因；录制器关闭不能证明机械臂已回零失能。
