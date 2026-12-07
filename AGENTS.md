# reBot Line

在本仓库根目录运行，现场路径为 `/home/seeed/reBot_line`。使用 `robot/.venv/bin/python`。新对话按下面的任务入口读取对应的 `SKILL.md`，并用其中的命令和验收条件执行。

## 任务入口

| 用户任务 | 先读 | 执行入口 |
| --- | --- | --- |
| 固定滑台抓取和放置，开口盒、盒顶或白色区域 | [rebot-pick-and-place](.agents/skills/rebot-pick-and-place/SKILL.md) | `robot/scripts/ready_session.py --live --pick-place` |
| 滑台自动停靠、空载走查、带物移动后放置 | [rebot-slide-pick-and-place](.agents/skills/rebot-slide-pick-and-place/SKILL.md) | `robot/scripts/line_pick_and_place.py` |
| 手扶或 Leader 示教、录制、复用抓取模板 | [rebot-grasp-teaching](.agents/skills/rebot-grasp-teaching/SKILL.md) | `robot/scripts/commissioning/record_grasp_demonstration.py` |
| 只看腕部、拍照、读取定位 | [Codex 只读观察](robot/README.md#codex-只读观察) | `rebot-line` MCP 或 `rebot-line-observe` |
| C3/S3 通讯、固件、原点和顶部相机对位 | [桥接和固件](README.md#启动上位机与测试)、[滑台对位](robot/docs/line_docking.md) | `tools/run_usb_jog.py`、`robot/scripts/line_docking.py` |

开工时按[实机验收与适用边界](docs/validation/2026-12-04.md)核对物体、相机和夹爪配置。固定滑台抓香蕉使用 `soft_banana_inside_box.yaml` 任务配置。已验收的滑台联动用 Gemini 336 顶部相机计算粗略 X，D405 腕部相机在各停靠点重新测量抓放。水瓶盒顶、可乐、白色区域和其他物体按各自的验收范围执行；新增场景先用新帧预检。接续给客户发水或 Gemini 305 标定时读[顶部相机与传送带出水方案](.scratch/robot-skills/spec.md#顶部相机与传送带出水)。

## 执行和复核

- 用本次明确的真机请求启动动作。仅查看、拍照、回放或软件修改时，走只读或离线入口。历史验收用于选择技能；现场状态、抓放点和完成情况以本次新帧及设备回读为准。
- 真机走对应 Skill 的正式入口，沿用 CAN 独占、轨迹预检及回零联锁。抓放到位后按任务配置自动释放，事后用实拍、位置和失能反馈验收。示教每次先完成 Leader 与 Follower 双臂零位校准及读回复核，现场跟随的保护接入状态见示教 Skill。
- 首次搭建先读 [SDK 依赖](sdk/README.md)与[机器人软件](robot/README.md)。项目模型在 `sdk/model_assets`，工作记录在本机 `work/`。克隆仓库后的滑台配置是未验收模板，按现场录入零点、参考和通行区间。
