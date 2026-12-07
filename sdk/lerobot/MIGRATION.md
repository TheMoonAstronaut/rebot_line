# reBot Line 本地 LeRobot 迁移

来源为用户已适配的 `/home/seeed/rebot_lerobot/lerobot`，提交 `d490e472a5d1a207cfe0255caaaf74b6d66e4656`。本机原始迁移复制 1389 个受 Git 管理的文件，`REBOT_LINE_IMPORT.json` 保存这一快照的逐文件 SHA-256。发布版包含运行源码、测试代码、文档、许可证和依赖定义。需要运行依赖 Git LFS 测试数据的上游测试时，从同一版本的 [LeRobot 上游仓库](https://github.com/Seeed-Projects/lerobot) 获取原始测试数据。

新增文件仅在`rebot_line/`以及本迁移说明/清单；不改原leader/follower驱动。复用已适配的rebot_102_leader、rebot_b601_follower（DM/RS）及原始teleoperate/record程序。完整LeRobot使用Python>=3.12，本项目机器人核心保持Python3.10。

## 本机运行

沿用 `/home/seeed/miniforge3/envs/lerobot/bin/python`，通过本地PYTHONPATH优先加载迁入源码，不修改原环境的editable安装：

```bash
PYTHONPATH=/home/seeed/reBot_line/sdk/lerobot:/home/seeed/reBot_line/sdk/lerobot/src   /home/seeed/miniforge3/envs/lerobot/bin/python -m rebot_line.teleoperate --help

/home/seeed/miniforge3/envs/lerobot/bin/python   /home/seeed/reBot_line/sdk/lerobot/rebot_line/leader_reader.py --describe
```

两条命令均不打开设备。已有运行环境含motorbridge-smart-servo 0.0.4、MotorBridge 0.6.0；本迁移沿用，不升级/降级已工作的依赖。另一台机器需按pyproject建立独立3.12环境，并核对实际电机库版本兼容性。

## 新增采集桥接

- `rebot_line/leader_reader.py`：原映射的只读UART采集；仅ping/read/close，不调用上游会改舵机配置的connect/configure/calibrate。
- `rebot_line/recording_leader.py`：可由已有遥操作控制器选择的事件tap，注册类型`rebot_102_leader_recording`，额外参数`event_path`。沿用上游连接流程，因此属于控制端而非只读诊断。完整七轴新鲜数据才返回动作，原始/展开/未裁剪/裁剪后动作均保留。
- `rebot_line/teleoperate.py`：注册上述类型后进入迁入的原teleoperate CLI；原SDK使能/退出行为保持。它尚未接入reBot Line的CAN lease/WRC/回零联锁，当前不作为Codex可直接运行的本地现场运动入口。命令迁移、数据tap可用与实机受保护跟随验收是不同状态。
- 机器人录制器支持`--leader-port`（自己读UART）或`--leader-events`（只读外部控制器事件），二者互斥，防止双进程抢同一UART。原D405/follower反馈数据格式保留，映射预览不发送CAN。

使用方式及来源/时钟/结束判据见[示教Skill录制契约](../../.agents/skills/rebot-grasp-teaching/references/recording-and-leader.md)。当前只完成源码迁移与离线验证，未校准设备、使能双臂或实际跟随。
