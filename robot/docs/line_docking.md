# Top定位与C3滑台对位

联动抓放从 [rebot-slide-pick-and-place](../../.agents/skills/rebot-slide-pick-and-place/SKILL.md) 进入。独立的 `line_docking.py` 只提交滑台停靠，带物交接由联动会话负责。

## 坐标与参考

视觉和C3统一X正方向、毫米单位。C3仍是STEP累计位置估计，不代表六轴TCP或编码器位置。每个阶段分别记录一次真实成功动作：

```text
R抓 = 抓取前香蕉视觉X − 当时滑台X
R放 = 放置时盒子视觉参考X − 当时滑台X
目标滑台X = 当前物体视觉X − 对应R
移动量 = 目标滑台X − 当前滑台X
```

固定的基座中心偏移包含在R中，无需底座CAD。R本身不是底座中心到物体的几何间距。抓取参考必须确认香蕉处于基座+X侧；滑台移动量仍可以为正、负或零。间距不预设，不搜索正负抓取侧。

`configs/line_docking.yaml` 默认 `commissioned: false`，抓取/放置参考、设备 ID、视觉标定 ID 和软行程边界均留空。`max_move_mm: null` 取消额外的主机单次距离上限。现有站点配置里显式填写的距离上限仍会生效。滑台定位继续核对软行程、速度、固件脉冲预算和超时，带物移动额外核对实际验收的通行区间。

参考保留原视觉坐标、C3脉冲数、原点版本、来源证据与采样时间。成功后录入旧采样时，不将其伪装成新图；`--axis-history` 从桥接日志找最接近原帧时刻的C3记录。重新置零、相机/投影几何、脉冲比例或安装变化后拒绝旧参考，核对后再绑定。

## 模块与入口

- `src/rebot_line_robot/line_docking/core.py`：参考录入、目标与位移计算、停稳/原点/行程/新鲜度检查和移动状态机；不打开设备。
- `vision.py`：由相机帧、检测掩膜和固定相机标定输出香蕉/盒子的独立X观测、身份、置信度及时间戳。
- `calibration.py`：通过已知黑方块边长的零点ArUco和导轨+X像素方向生成候选标定，不自动验收物理零点对应。
- `bridge.py`：接入原有双板USB桥接的定位请求队列，不再打开第二个C3串口。按键、遥测和MOVE统一由同一个桥接程序管理。
- `XIAO/XIAO_ESP32C3/axis_c3_jog/AxisPositionMove.h`：C3目标脉冲移动、加减速及脉冲预算；原手动点动、USR3解锁和硬件限位保护保留。

从仓库根目录运行，使用机器人环境：

```bash
robot/.venv/bin/python robot/scripts/line_docking.py simulate
```

模拟输出明确标为 `simulation`；使用内存中的假参考和假轴，不修改正式配置。测试覆盖前进抓取停靠、后退放置停靠、缺失参考、丢失目标、错误原点、超行程、过期数据、假到位、心跳/故障停车等分支。

## Top采图与零点

Gemini 336只读RGB入口为 `configs/cameras/gemini336_rgb.yaml`；设备型号、序列号和输出光学帧独立于Gemini 305。图像经SDK内参去畸变，深度缺失时保持全零，不生成假深度。新入口 `orbbec.open_gemini` 支持336，旧 `open_gemini305` 保留305专用行为。

`configs/perception/top_docking.yaml` 使用已有YOLO资产和1280推理，香蕉阈值0.50、盒子0.35。`configs/perception/top_docking_calibration.yaml` 默认未标定，不能输出有效X。保存帧回放：

```bash
YOLO_OFFLINE=true robot/.venv/bin/python robot/scripts/line_docking.py observe \
  --replay /绝对路径/top-frame.npz \
  --detector-profile robot/configs/perception/top_docking.yaml \
  --calibration robot/configs/perception/top_docking_calibration.yaml \
  --output work/top-docking-replay-new
```

新证据目录内保存 `frame.npz`、`objects.json`；有观测后分别生成 `pick-observation.json`、`place-observation.json`。`no_match/ambiguous/low_confidence` 不生成可执行目标。历史帧保留 `rgbd_replay`，执行端拒绝回放数据。下次现场只读采图时，将 `--replay` 换为 `--live --camera-profile robot/configs/cameras/gemini336_rgb.yaml`。

零点板放稳后，对保存的已去畸变图选择一个唯一的DICT_4X4_50标记，输入黑方块实测边长，以及沿物理导轨+X依次选择的两个像素点：

```text
line_docking.py calibrate --frame <已保存帧> --marker-id <ID> \
  --marker-length-mm <实测边长> --axis-pixels <u1> <v1> <u2> <v2> \
  --registration-id <本次标定版本> --output <新候选标定.yaml>
```

默认以所选标记中心定义视觉零点；若板的指定零点不在该标记中心，可通过 `--zero-marker-offset-mm` 指定标记局部XY偏移。输出保持 `commissioned: false`。现场核对该点与C3物理零点同X、轴方向和尺度后，才验收标定并在站点配置绑定版本。

默认 `reference_plane` 是RGB桌面投影的粗X，会有物体高度引起的视差；只能用于滑台停靠，不能作为精确放置TCP。需要高度修正时用 `known_height_plane` 并提供物体视觉参考面的高度，或采用已对齐深度的 `depth` 模式。切换投影参数会改变几何指纹并使旧动作参考失效。相机/桌面前后布局、同类物体参考点定义及停靠误差需要现场核对；腕部保留抓取精定位。

## 下次现场操作顺序

1. 准备支持定位的 C3 固件、S3 桥接、物理零点和顶部标定，核对设备 ID、方向、脉冲比例和软行程边界。
2. 按用户约定先实际验证抓取和放置。抓取前保存香蕉Top观测，放置阶段保存盒子Top参考；桥接的 `axis-history.jsonl` 保留对应C3数据。
3. 成功后用 `reference` 子命令生成新的站点配置，分别填入抓取/放置参考；抓取必须给 `--positive-x-confirmed`，并给出 `--physical-success --evidence <本次成功记录>`。两个参考未录完前不要启用整轮流程。
4. 机械臂处于已验证的收拢/携物转运姿态时，再单独测试滑台对位。此程序不代替机械臂姿态/净空检查。

### 带物转运顺序

1. 空夹机械臂收拢。滑台按香蕉 X 停靠，确认到位并静止后，腕部采新帧规划抓取。
2. 确认夹牢并提起后，机械臂到过渡位。确认关节到位、夹持稳定、转运路径净空，再允许滑台带物移动。
3. 滑台按绿盒 X 停靠。转运期间机械臂保持过渡位，持续核对夹持与设备反馈，异常时中止滑台运动。
4. 滑台确认停稳后，腕部重新采图，在盒口中心尝试不同放置姿态。选中下放、撤离和回零均通过预检的轨迹后，到位释放，再验证落盒并回零。

2026-12-04 实机已验证从 C3 −94.8 mm 带香蕉移动到 +39.3 mm，停稳后用腕部相机重新定位并放入绿盒。更长的路线按现场摆位复核导轨、线缆和携物净空。[验收记录](../../work/restart-linked.B8dX5p/full-live/result.json)

同日长行程复测从 C3 −93.35 mm 到 +120.21 mm，带物 213.56 mm，确认落盒和回零失能。此前 300.64 mm 测试已完成带物移动，停在放置轨迹规划阶段。[实机验收与落盒照片](../../docs/validation/2026-12-04.md)

只有完成一次正式的空载 `pick` 停靠后，才启动带物会话。`--transport-profile` 与桥接使用同一个已验收的配置，`--transport-directory` 指向该桥接会话，`--transport-top-calibration` 指向已验收的顶部标定。站点配置的 `loaded_transport` 记录 `clearance_evidence`、`hold_q_rad`、`verified_slide_interval_mm` 和 `minimum_holding_torque_nm`。夹爪以本次闭爪确认的夹持角度监测滑移。第一次联调仍使用准备位能看到香蕉和空盒的短行程摆位。

绿盒固定时，可将本轮顶部 `observe --stage place --live` 的输出目录传给 `--transport-box-reference`。到带物过渡位后，程序在新帧里搜索已确认的盒口，再按现有标定换算 X。匹配不明确或相机标定变化会拒绝该次定位。

站点和作业区核对后，从仓库根目录运行联动入口。`<本轮顶图目录>` 来自当前 `observe --live`，含已核验的盒子检测。加 `--empty-survey pick` 或 `--empty-survey place` 时只运行对应的空载停靠，保存前后画面供核对。

```bash
PYTHONPATH=sdk/reBotArm_control_py:/home/seeed/wrc/src YOLO_OFFLINE=true \
  robot/.venv/bin/python robot/scripts/line_pick_and_place.py --live \
  --station <桥接使用的站点配置> --bridge-directory <活动桥接目录> \
  --top-calibration <已验收顶部标定> --box-reference <本轮顶图目录> \
  --record-dir <新记录目录>
```

联动入口重新观测目标和盒子，在同一桥接会话验证空载抓取停靠后启动腕部程序。故障恢复后需要从已实际核验的抓取位继续时，加 `--resume-pick-dock`，腕部程序会用新帧重新规划抓取。

```bash
robot/.venv/bin/python robot/scripts/ready_session.py \
  --task-profile robot/configs/tasks/soft_banana_inside_box.yaml \
  --live --pick-place --execute-once --record-dir <新记录目录> \
  --transport-profile <桥接使用的站点配置> \
  --transport-directory <活动桥接目录> \
  --transport-top-calibration <已验收顶部标定>
```

会话持有活动标记时，桥接屏蔽 S3 点动，按键作为停机信号处理。过渡位的反馈证明持续刷新；夹持、姿态或通信证明失效即停止滑台。到位后腕部重新观察盒子，用抓取前建立的工具系物体包络重新检查下放、撤离和回零。正常回零失能后释放会话标记。故障后标记保留，待按现场停机恢复流程确认机械臂状态再处理。

通过一个桥接程序排他占用 C3 和 S3 USB 串口。现场桥接入口如下。

```text
robot/.venv/bin/python tools/run_usb_jog.py <两个USB路径> \
  --dock-profile <已验收的站点配置.yaml> --dock-directory <私有会话目录>
```

会话目录内有 `state.json`、`axis-history.jsonl`、`requests.jsonl` 和 `responses.jsonl`。启动时跳过旧请求；异常后不自动重试。`queue` 子命令默认仅PREVIEW；明确 `--execute` 才请求DOCK，桥接仍会重新验证新鲜Top观测、参考、C3停稳、原点和限位。`--arm-clearance` 必须来自当次已验证转运停放检查，格式为 `valid: true`、`state: transport_parked` 和当前主机单调时间 `t_s`；程序不自行捏造此证明，缺少或过期即拒绝。

C3必须支持 `CAPS.position_move=1`。旧固件不会退回自动模拟按键执行。原USR3解锁/松键屏障保留；任一S3按键在自动运动中触发STOP并锁定。位置到达后保持驱动，必须有匹配移动ID、正确脉冲位置和至少3个新遥测跨越停稳时长才返回 `arrived`。原点开关在自动移动及到位保持期间不会改变零点；重新手动点动后恢复原手动原点逻辑，原点版本变化使旧参考失效。

## 协议扩展（仍兼容协议4的点动和S3屏幕）

```text
{"cmd":"CAPS"}
{"cmd":"MOVE","id":1,"zero":7,"target":8533,"hz":853,"budget":8533}
```

`target` 为当前零点下的绝对有符号脉冲坐标；`zero` 必须匹配，`id` 必须递增，预算最多128000脉冲，频率最多854 Hz。C3仅在已由USR3解锁的READY、按键全松、已置零且无限位/故障时接受。ISR继续执行端部限位、10 ms输出租约及硬脉冲预算；USB心跳150 ms失联、故障、异常按键或180秒总时限都会停止，不能重连自动续跑。自动寻零仍保持禁用。

## 验证边界

离线回放、固件模拟、C3 的 STEP 估计和实机带物验收分别记录。放置结果以释放后的实际图像为准，定位到位以 C3 反馈和实际滑台画面核对。
