# reBot Line 机器人软件

Codex 新对话的项目入口位于 [AGENTS.md](../AGENTS.md)。固定滑台的腕部抓放使用 [rebot-pick-and-place](../.agents/skills/rebot-pick-and-place/SKILL.md)，带滑台停靠和转运的抓放使用 [rebot-slide-pick-and-place](../.agents/skills/rebot-slide-pick-and-place/SKILL.md)。

记录手扶或leader示教、复用已有抓法时，使用 [rebot-grasp-teaching](../.agents/skills/rebot-grasp-teaching/SKILL.md)。`scripts/commissioning/record_grasp_demonstration.py` 只读D405/follower七轴，可加 `--leader-port` 从迁入SDK读取主臂，或加 `--leader-events` 尾读外部遥操作事件，二者互斥。`scripts/commissioning/analyze_grasp_demonstration.py` 使用follower实际反馈做离线关键帧/盖面分析，`commissioning.extract_grasp_template` 导出独立物体相对模板并保留来源。已适配LeRobot源码在 [`sdk/lerobot`](../sdk/lerobot/MIGRATION.md)，独立Python3.12环境由 `configs/teaching/rebot_102_leader.yaml` 指定；原SDK运动入口尚未接入本地CAN/WRC/回零保护，不直接作为现场跟随入口。Skill保留历史经验与基线快照，详细采集契约见Skill引用。

目前可以对保存的彩色图像运行腕部目标识别，也可以对录制的 RGB-D 帧做三维定位。检测器返回类别、置信度、像素框和与输入图像对齐的实例分割掩膜。reBot Line 直接运行 YOLOE-26l-seg 和 MobileCLIP2 文本提示方案，视觉部分无需 ROS2。执行及轨迹预检仍使用项目现有的 SDK 和 WRC。

## 代码入口

模型文件统一入口为 [`sdk/model_assets/README.md`](../sdk/model_assets/README.md)：包含当前完整装配URDF、D405及其他已导入支架STEP/STL、标准/柔性夹爪源文件与打印STEP、来源清单。相机/夹爪配置现直接指向SDK；当前查看器无需其他项目资产。可用 `scripts/export_arm_model.py --camera-profile configs/cameras/d405.yaml` 导出带相机的完整模型。

顶部相机与 C3 滑台 X 对位使用 `scripts/line_docking.py`，完整联动使用 `scripts/line_pick_and_place.py`。从 Gemini 336、ArUco 零点和成功抓放参考计算停靠点，再由 D405 新帧重测末端抓放位置。仓库中的站点配置默认未验收且参考留空，现场按[滑台对位说明](docs/line_docking.md)建立。软件模拟用 `simulate`，`queue` 默认仅预览。[实机验收](../docs/validation/2026-12-04.md)

夹爪模型支持独立切换标准/柔性装配，与相机配置分开选择。使用 `configs/grippers/standard.yaml`、`soft.yaml` 和只读导出入口 `scripts/export_arm_model.py`；当前[离线仿真界面](http://127.0.0.1:8765/)已提供“夹爪装配”下拉框，默认柔性夹爪。保留原本体运动学/惯性、TCP、相机关系与当前51 mm安装高度（底板上表面61 mm），柔性件使用未变形STL，未改正式硬件配置。详见[模型装配说明](models/gripper_assemblies/README.md)。

正式规划可在独立臂配置指定 `gripper_geometry_urdf`，以所选模型读取夹指网格和深度剔除包络；控制模型仍使用 `urdf`。覆盖模型必须保留相同链接及全部关节定义，不能把桌面安装根变换混入基座控制链。独立开口盒配置可指定 `grasp_preview.contact_point_tool_x_m`（默认0，合法0–0.04 m）：它将接触目标转换为工具命令位置，沿工具+X减去该接触距离后重新求IK/全轨迹；不修改TCP定义，非零值仅支持inside_box。20 mm为待实测的历史候选，最近实物试验已进入抓取但为空夹，不能当作成功验收；详见[坐标/控制审计](../work/ros-grasp-deep-audit-20261203/findings.md)。

当前柔性夹爪香蕉放盒使用 [`configs/tasks/soft_banana_inside_box.yaml`](configs/tasks/soft_banana_inside_box.yaml) 统一绑定模型、D405、桌面和抓取参数。用 `scripts/wrist_task.py --profile ...` 查看生效参数或加 `--replay` 离线规划；后续正式会话以 `ready_session.py --task-profile ...` 读取同一入口。接触参考/相机安装仍待实物核对，配置整理不代表精度问题已修复。快照、深入量唯一来源和预检报告说明见[柔性任务入口](docs/soft_wrist_task.md)。

| 路径 | 用途 |
| --- | --- |
| `src/rebot_line_robot/skills/wrist_pick_and_place/` | 正式抓放 Skill 的感知结果处理、轨迹预检和执行序列 |
| `configs/skills/wrist_pick_and_place.yaml` | 识别、夹爪、抓取和间隙参数 |
| `scripts/ready_session.py` | 机械臂准备位、正式抓放和回零会话 |
| `scripts/commissioning/` | 短抬升、备用观察、自动补拍验收、驱动检查和准备位预览 |
| `src/rebot_line_robot/commissioning/` | 离线回放、夹爪检查、CAN 旁听和停放复核 |
| `tests/` | 自动化测试 |

## 离线识别

安装 Python 包及 Ultralytics CLIP 分词器。若当前环境已经安装该分词器，可跳过第二条命令。

```bash
cd /home/seeed/reBot_line/robot
python -m pip install -e .
python -m pip install 'clip @ git+https://github.com/ultralytics/CLIP.git@7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40'
```

将可信来源的 `yoloe-26l-seg.pt` 和 `mobileclip2_b.ts` 放在 `models/weights/`，也可在 YAML 中指定本地路径。相对路径以 YAML 所在目录为准。类别使用模型的英文文本提示，抓取物品变化时通过 YAML 更新类别列表。 可用 `yolo.text_prompts` 为规范标签指定视觉提示词；例如盒顶配置将 `green box` 映射到 `green block` 的文本嵌入，返回标签仍是 `green box`。映射只影响视觉提示，目的地身份、深度与完整路径检查保持。

```bash
rebot-line-detect /绝对路径/彩色图像.jpg \
  --config /home/seeed/reBot_line/robot/configs/skills/wrist_pick_and_place.yaml \
  --mask-dir /tmp/rebot-line-masks
```

命令返回 JSON。`--mask-dir` 可选，用来导出每个实例的原图尺寸 PNG 掩膜。结果中的 `source: saved_image` 表示图像回放，`detections: []` 表示本帧没有符合配置阈值的目标。参见[开发规划](../.scratch/robot-skills/spec.md)。

识别阈值默认 `0.50`。`detection.class_conf_thresholds` 可按配置中的类别指定阈值，当前 `box` 使用 `0.35`（现场红盒新帧曾为 `0.386`）；目标物保持默认 `0.50`。正式抓放仍要求目标物和空盒各有一个匹配，并通过同步深度、落点和轨迹检查。

`yolo.image_size` 可指定推理输入尺寸（320–1536之间的32倍数，默认640），输出掩膜仍对应原始RGB-D像素网格。深绿色开口盒在1280下已改善识别，独立现场配置及原始分数见 `work/green-box-opt.af7wnqw8/`，不代表三维定位或放盒精度已验收。`detection.require_complete_labels: [box]` 可要求目的地完整入镜，按 `detection.image_border_px`（默认8）排除边缘截断框；该项默认关闭，多个完整盒子仍按歧义拒绝，不选最高分替代身份判断。高分辨率增加推理耗时，启用前应核对正式工作进程时限。

## RGB-D 定位

从 `robot/` 运行。回放支持 `wrc-record` 的 `rgb`、`depth_m`、`K` 数组格式。`rgb` 为 BGR，深度为浮点米制，两个图像必须已经对齐在矫正后的彩色像素网格中，`K` 也必须对应这个网格。

```bash
rebot-line-observe --replay /绝对路径/frame.npz \
  --config configs/skills/wrist_pick_and_place.yaml \
  --target 'yellow banana'
```

添加 `--camera-profile configs/cameras/d405.yaml --arm-profile configs/arm_rs.yaml` 可对含同步姿态的记录计算基座坐标。记录需提供 `camera_model`、`optical_frame`、`frame_t_s`、`timestamp_kind=synchronized_capture`、`pose_t_s`、`joint_names` 和 `q_rad`。两个时间戳以秒为单位并使用同一时钟。相机配置若指定 `serial`，记录也必须包含对应的序列号。此模式需要 `pin`，并通过 SDK 中的本体 URDF 计算正运动学。

连接 D405 后，可使用 SDK 的彩色对齐采集接口单独验证相机。安装 `python -m pip install -e '.[realsense]'` 后运行：

```bash
rebot-line-observe --live --config configs/skills/wrist_pick_and_place.yaml \
  --camera-profile configs/cameras/d405.yaml --save-frame /tmp/rebot-wrist-frame.npz
```

静止时，在实时采集命令中添加 `--arm-profile configs/arm_rs.yaml` 可读取 CAN 六轴关节位置。安装 `can` 和 `kinematics` 两项可选依赖后，程序会在收帧前后分别读取真实位置。两次读数足够接近且时间覆盖收帧时，基座坐标标为 `nominal_urdf_static`。这是基于主机收帧时间和名义 URDF 的静止估算。反馈缺失、时间条件不满足或机械臂在动时，仅返回相机坐标和原因。

实机控制会话占用 CAN 时，观察模块旁听它发起的六轴位置回读。结果的 `joint_feedback.source` 为 `passive_can`，相机进程无需成为 CAN 命令所有者。

带同步关节样本的回放基座坐标标为 `nominal_urdf`。深度样本不足时返回 `insufficient_depth`，同类候选有多个时全部返回并标为 `ambiguous`。

## Gemini 305 顶部只读观察

顶部相机使用 `configs/cameras/gemini305.yaml`，独立光学帧为 `top_camera_color_optical_frame`（右 X、下 Y、前 Z），不复用腕部 URDF 或静止关节采样。安装官方 **v2** Python 分发 `pyorbbecsdk2==2.1.3`（导入名仍为 `pyorbbecsdk`，实测内置 SDK `2.10.6`）；旧分发 `pyorbbecsdk` 是 v1。机器人环境已有 NumPy/OpenCV 时可用 `robot/.venv/bin/python -m pip install --no-deps pyorbbecsdk2==2.1.3`，避免仅运行官方可视化示例才需要的大型依赖。普通用户须具备官方 Orbbec udev USB 权限。

从仓库根目录运行；入口仅打开 Gemini，相机释放后才进行离线推理，不读取 CAN、不驱动机械臂、滑台或传送带。

```bash
YOLO_OFFLINE=true robot/.venv/bin/python -m rebot_line_robot.perception.top_scene \
  --live --camera-profile robot/configs/cameras/gemini305.yaml \
  --config robot/configs/perception/top_scene.yaml --frames 5 \
  --output work/top-camera-new-session
```

输出目录须为新目录，保存相机/识别配置、彩色图、米制深度 NPZ、内参、帧来源、掩膜、深度预览与场景 JSON。`--capture-only` 省略模型加载。回放使用 `--replay work/top-camera-new-session/frame-000.npz` 替代 `--live --camera-profile ... --frames ...`，并指定另一个新的输出目录。通用 `rebot-line-observe --replay ...` 也可读取这些 NPZ；其 live 入口仍用于 D405。

实测设备 `CV2TC5100053`、固件 `1.0.70` 在 USB2.1 下使用彩色 `848×530 YUYV@10` 和深度 `848×530 Y16@10`。软件 D2C 显式设置 `TargetDistortion=1`，再用完整 Brown K6 系数和同一个 OpenCV `R=I` 映射去畸变两图，K 取彩色 profile；深度最近邻、不填洞、无效边界为零。`get_depth_scale()` 先从毫米换为米。不能把 SDK 默认的去畸变深度网格直接配上原始彩色。官方依据见 [SDK 核对笔记](../.scratch/robot-skills/orbbec-sdk-v2-notes.md)。

`frame_t_s` 是主机 monotonic 收帧时刻，`timestamp_kind=host_receipt`；NPZ 中的 `capture_metadata_json` 另保留彩色/深度设备启动时钟、帧号、深度比例、畸变参数及 SDK 版本。新版采集也保留 `host_receipt_unix_s`。设备时间不能直接配滑台主机时钟。默认拒绝彩深差超过 `20 ms` 的帧；这不代表与运动底座已同步。首次验收相差约 `2.15 ms`。

顶部识别给出可见掩膜表面的粗位置，不代表瓶盖中心、人员脚点或人脸位置。桌面白区用现场确认的 ROI 与竖立白纸区分，ROI 内多个候选仍报告歧义；相机移动后必须重新选择 ROI。没有正式标定时 `line_x_m=null`，且不输出基座位置；可通过 `--line-profile` 加载带 `calibrated: true`、设备序列号、光学帧、`line_frame`、证据路径及刚体 `line_from_optical` 的固定顶部标定。移动底座的同一时刻位置及变换尚待接入，不能用相机光学 X 替代产线 X。

`destination_region.local_search` 可配置 `padding_pixels`（0–128）和 `upsample_factor`（1–4）。整图在已选 ROI 内没有白区候选时，才用同一模型、提示词和置信度阈值检查附近裁剪图，再把掩膜还原到原始像素网格。已有单个或多个候选均保留；裁剪边界截断的候选拒绝，新增多个候选仍报告歧义。结果的 `destination_search` 记录来源。该补检仅改善 RGB 识别，不构成桌面标定、空区或抓放通过结论。

首次证据见 [Gemini 305 只读验收](../work/gemini305-adaptation/validation.md)。当前机械臂仍按用户要求暂停。

### 顶部画质与标定模式

静态桌面观察可选 `configs/cameras/gemini305_high_resolution.yaml`：1280×800、YUYV、5 fps，保留相机当前自动控制。原 Gemini 配置保留为已有 848×530/10 fps 采集基线。新采集同时保存无损 PNG 和标准 NPZ，JPEG 用于预览。

`configs/cameras/gemini305_calibration.yaml` 是当前室内照明下的桌面 ArUco 标定采图配置：1280×800、YUYV、5 fps，锁定曝光117、增益16、白平衡4600、锐度50（均为 SDK 原始参数单位）。该配置为提高黑白标记识别牺牲了场景亮度；不把它称为所有场景下的最佳画质。`color_controls` 会在取流打开后应用，在关闭或失败时恢复原设置；无读写支持或数值不合法会拒绝，不写入一半设置后继续。手动曝光/增益与白平衡必须显式关闭对应自动模式。更换照明后重新对照。

2026-11-27 使用 80 mm、ID0–5 桌面标定板，在此配置的独立 20 帧中均完整识别。打印时选择 A4 实际大小（100%），确认最外侧黑方块边长 80 mm。[桌面标定板 PDF](docs/calibration/top-aruco-a4-80mm.pdf)

相对于同分辨率和帧率的自动控制对照，所选黑白边缘的 10–90% 过渡宽度中位数从约 1.22 降到 1.08 像素。现场 SDK 未开放该设备的 focus 读写控制。设备最高标称彩色分辨率为 1280×800。[官方规格](https://www.orbbec.com/gemini-305/) · [本机画质复测记录](../work/top-aruco80-test.P3izzW4D/validation.md)

### 顶部只输出 X 的观察接口

`perception/line_x.py` 将任务结果限制为人员X、白区X、基座X及同一帧时间。顶部人员X内部用掩膜和粗深度沿已标定的一维轴投影，不要求顶部Z精标定，不输出人体Y/Z；桌面白区用RGB平面映射，独立于深度。人员不可直接套用桌面单应矩阵。当前入口始终 `observation_only: true`，不会启动 CAN、机械臂或滑台。

```bash
YOLO_OFFLINE=true robot/.venv/bin/python -m rebot_line_robot.perception.top_scene \
  --replay work/top-x-validation.8GNLFruq/baseline/frame-000.npz \
  --config robot/configs/perception/top_scene.yaml \
  --x-profile work/top-x-validation.8GNLFruq/x-profile-candidate.json \
  --output work/top-x-new-replay
```

实时观察把 `--replay ...` 换为 `--live --camera-profile robot/configs/cameras/gemini305_high_resolution.yaml`。`--x-profile` 与三维 `--line-profile` 互斥；入口保存生效X配置。配置校验设备型号/序列号、光学帧、分辨率、K、单位轴、平面映射与时间戳。

当前候选以桌面板中心为X原点，通过可见滑台平行边确定+X向右，`commissioned: false`。`static_visual_roi` 基座模式仅可在滑台停放时使用。用户说明控制端可以提供移动数据、目前XIAO尚未接入，因此**后续优先接入控制端位置/位移，不要求再贴基座标记**。接入时只需一次对应相机X与控制端X的零点、正方向和单位，并配对时间。当前未发现XIAO串口，软件尚未接收实时滑台位置；现有C3协议4源码中的 `AXIS.pos` 为带原点偏移的STEP累计脉冲位置，屏幕按37.5/3200 mm/pulse换算，不是编码器实际位置。后续按真实接入的数据源标注脉冲估算或驱动反馈，不将二者混淆。

可选的 `aruco_marker` 模式在同一帧 RGB 图像中读取随基座移动的标记。选择此模式时，以 A4 实际大小（100%）打印并测量黑方块边长，以下述字段替换已标定 X 配置中的 `base_reference`，保留当前站点的相机内参、台面映射和轴向。将示例中的 `null` 替换为实测的 `X_基座中心 − X_标记中心`，单位为米。标记丢失、重复 ID 或位姿异常时，基座 X 返回空值。[ID10 基座标记 PDF](docs/calibration/rebot-base-marker-id10-80mm.pdf)

```json
{
  "base_reference": {
    "mode": "aruco_marker",
    "dictionary": "DICT_4X4_50",
    "marker_id": 10,
    "marker_length_m": 0.08,
    "base_center_x_minus_marker_center_x_m": null
  }
}
```

用户已安排后续在滑台0点的同一X位置放置固定标定板，以板中心建立视觉X零点，再接控制端位移作为基座X变化；固定安装X偏移一次计入。该固定0点板与可选的随基座移动标记是两种用途。当前0点板尚未放置、控制端尚未连接，不把现有候选板中心原点当作已完成滑台零点对齐。当前视觉工作集中在人员X与桌面白区X，不追加整条传送机构的定位标定流程。

人员缺失/多候选分别返回 `no_match/ambiguous`，其X和相对基座X为空；白区同样独立报告选择状态。基座标记按已知尺寸求标记中心，只沿X投影并加实测偏移，基座X不依赖深度。当前未完成移动基座实物验收。

2026-11-27 首轮人员X验证：用户右移约30 cm，观测约25.5 cm；座椅左右不动改为坐直，观测漂移约1.5 cm。只是一组粗对照，不能当作全工况精度/停靠通过；原始数据及范围见 [X验证记录](../work/top-x-validation.8GNLFruq/validation.md)。

## Codex 只读观察

`rebot-line-mcp` 使用 MCP stdio，并复用 `rebot-line-observe` 的配置和定位逻辑。`wrist_status` 返回当前来源、检测类别以及实时相机的连接状态。`wrist_observe` 可按标签过滤，返回目标坐标与同帧 JPEG。将 `include_image` 设为 `false` 可只返回定位数据。`bbox_xyxy` 使用原始图像尺寸，缩小的预览会单独标注尺寸。

本机使用以下命令注册实时 D405 服务。项目环境需要 `mcp`、`realsense`、`can` 和 `kinematics`，以及离线识别所用的模型和分词器。

```bash
codex mcp add rebot-line --env YOLO_OFFLINE=true -- \
  /home/seeed/reBot_line/robot/.venv/bin/rebot-line-mcp --live \
  --config /home/seeed/reBot_line/robot/configs/skills/wrist_pick_and_place.yaml \
  --camera-profile /home/seeed/reBot_line/robot/configs/cameras/d405.yaml \
  --arm-profile /home/seeed/reBot_line/robot/configs/arm_rs.yaml
```

离线验证时可以独立启动服务，将 `--live` 换成 `--replay /绝对路径/frame.npz`。回放结果的 `source` 是 `rgbd_replay`。已启动的 Codex 会话需要由宿主重新加载工具配置后才能发现新增服务。

## 抓取姿态预览

`plan_wrist_grasp` 接受配置中的精确标签，例如 `yellow banana`。它会重新采一帧，要求静止关节反馈和唯一、完整的目标。通过后返回名义开口宽度、预抓取位和抓取位，并用 SDK 检查两个端点的 IK。`ik_preview_ready` 只代表两个端点求解成功。完整轨迹、避碰和实机执行分别验收。

`plan_wrist_pick_and_place` 在同一帧上预览目标和浅开口盒。reBot Line 在本地完成实例分割、RGB-D 取点和抓取姿态计算。程序从实例掩膜计算最小旋转包围矩形，按短轴确定夹爪开合方向，使用实际掩膜横截面修正抓取中心。TCP 进给沿工具 `+X`，夹爪开合沿工具 `+Y`。参考释放高度和姿态保存在 `box_place_preview`。检测结果同时提供盒内深度估计及释放高度与观测盒沿的差值。`release_at_or_below_observed_rim` 表示当前参考释放高度需要复核。

### OBB 多候选抓取

`grasp_preview.section_fractions` 按顺序指定沿长轴投影的分位数，当前为 `[0.5, 0.35, 0.65]`，优先检查中段，再检查两侧截面。OBB 短长边比达到 `near_square_ratio` 时，两种正交开合方向都生成候选。候选中心必须位于物体掩膜内；每个截面使用自己的有效深度分位数，局部深度不足时拒绝，保留夹指遮挡诊断。开口仍按实际夹指带内的深度、横向偏心和配置余量计算。

通用开口盒配置的 `grasp_preview.pose_strategy: auto` 先按截面生成竖直候选，使工具沿基座 `−Z` 进给，再检查原有 OBB 姿态候选。可用 `mask_vertical` 或 `obb` 固定一种策略。`pick_place_preflight.approach_tilt_ratio` 只用于 OBB 姿态。`grasp_preview.depth_reference` 默认 `section`，使用所选夹持截面的深度分位数；可设为 `object` 使用整个物体掩膜的深度分位数，夹持截面仍须有足够的有效深度。未指定姿态策略的配置沿用 `obb`。

`grasp_preview.target_offsets_camera_m` 可按精确目标标签设置 TCP 平移修正，单位为米，坐标为采图时的 D405 光学系（`+X` 对应画面右侧）。当前 `marker pen` 按用户要求归零为 `[0.0, 0.0, 0.0]`。此前 `+3 mm` 的成功放盒与 `+13 mm` 的预检拒绝保留在历史记录中。修正后重新计算偏心开口、基座位姿和完整轨迹间隙，报告的 `target_offset_camera_m` 记录生效值。每次改变补偿后按新帧重新验收。

端点预览选择第一个通过深度、开口和 IK 检查的候选。正式抓放会对每个候选依次检查插入量，要求正常抓放、带物转运、空夹撤离和回零路径全部通过，才选用第一个合格组合。报告的 `grasp.candidate` 记录选中的截面、方向和图像位置，`grasp.pose_strategy` 记录选中的姿态策略，`clearance_candidates` 记录逐次预检及拒绝原因。候选全部因局部深度不足被拒绝且存在夹指遮挡证据时才允许进入原有补拍判定；几何、可达性或间隙拒绝不会转为补拍。

正式会话通过 `--target 'water bottle'` 等参数选择 `yolo.classes` 中的精确物体标签，默认仍为 `yellow banana`。通用开口盒配置启用 `yolo.focus_pick_target`，在抓放与备用观察中只激活所选目标和 `box` 提示词，避免词表内其他类别争抢同一实例。通用场景观察仍使用完整词表。目标和盒子各需有唯一实例。当前策略面向可分离、具备有效深度且在夹爪和工作空间范围内的桌面物体。新增类别或更换摆位时，真机验收使用实际新帧和独立记录目录。

桌面识别沿用当前场景的 `scene_clearance.table_hue_opencv` 设置。通用配置中的色相范围对应蓝桌面。木色桌面的录制需要对应的桌面色相范围和安装参数，完整预检会在桌面平面不可用时拒绝抓放。

## 抓放离线预检

在静止抓拍时同时指定 `--arm-profile` 和 `--save-frame`，通过静止校验的关节姿态会随 RGB-D 帧保存。下面的入口只读取录制、模型和配置，并生成一份 JSON 预检报告。

```bash
YOLO_OFFLINE=true PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
  robot/.venv/bin/python -m rebot_line_robot.commissioning.pick_place_replay \
  --replay /绝对路径/wrist-scene.npz \
  --config robot/configs/skills/wrist_pick_and_place.yaml \
  --camera-profile robot/configs/cameras/d405.yaml \
  --arm-profile robot/configs/arm_rs.yaml \
  --wrc-config /home/seeed/wrc/configs/demo.yaml \
  --output /tmp/pick-place-preflight.json
```

预检从同一帧定位 `--target` 指定的物体和一个空盒，用桌面深度和夹指模型依次检查插入候选。确认夹持后先垂直抬升，经准备位移向盒上方。放置高度和角度根据盒沿、盒内可见底面及物体尺寸检查。SDK 路径逐点检查夹指、随行物体和桌面或盒沿的间隙。`trajectory_preflight_passed` 表示正常抓放和空夹撤离路径均通过检查，并已演练夹持、等待释放和回零分支。回放的相机帧仅用于离线验收。

当前柔性夹爪的桌面间隙由 `scene_clearance.minimum_table_gap_m: 0.0` 单独设置，扣除深度预留后的最小桌面间隙必须严格大于零。盒沿仍使用 `minimum_finger_gap_m: 0.008`，要求至少 `8 mm`。未配置桌面覆盖值时，桌面沿用 `minimum_finger_gap_m`，保持旧配置的门槛。

定位前，正式预检通过腕部装配和夹爪 URDF 找到夹指附近的近景深度，并剔除与夹指相连的近处像素。`scene_clearance.finger_depth_tip_reserve_m` 给柔性指尖的实测深度预留余量，报告中的 `finger_depth_exclusion` 记录剔除像素与目标、盒子掩膜的重叠数量。剔除后的深度仍需通过目标定位、落点和间隙检查。录制文件保留原始深度，复跑时重新执行剔除。

夹指包络与近景深度剔除从当前臂配置URDF的 `gripper_left/right` 视觉网格读取，并应用各网格的路径、局部位置/旋转及比例；不再固定读取SDK目录的 `pla_left/right.STL`。柔性装配纳入实际安装座和柔性夹指；桌面/盒沿检查沿用非金属夹指表面，深度剔除另包含金属滑块。标准夹爪逐段包络与原方法一致。用安装模型做离线SDK规划时，导出不带桌面根的基座URDF，并将桌面高度设在WRC基座坐标内；避免世界根高度与SDK目标坐标重复偏移。

正式抓放确认空夹后，先失能夹爪并等待新鲜的 Reset 反馈。随后沿已预检的抓取路径反向撤到预抓位和准备位，再回机械零位。预检按夹爪失能后的全开合范围计算撤离间隙。六轴确认 Reset 后，日志以 `empty_grasp_parked` 结束该次任务。夹爪 Reset 未获确认时，机械臂保持原位置。

到位自动释放的真机会话必须指定 `--record-dir /绝对路径/本次记录`，指定一个尚未创建的目录。预检保存实际用到的彩色、深度、内参和有效关节姿态到 `wrist-scene.npz`，并将六轴保持目标、预检结论及通过的关节路径写入 `preflight.json`。预检拒绝时也会保存观测和诊断。如果录制失败，会话拒绝使用该预检结果。已有历史记录的复跑方法见 [抓放回放记录](../.scratch/robot-skills/replay/README.md)。

夹指遮挡时可用同一套回放参数，将模块换成 `rebot_line_robot.commissioning.observation_pose` 来预览备用观察姿态。当前候选以录制时的腕部位置为中心增加基座坐标系俯仰角 `+5°`，校验到达姿态和回机械零位的 SDK 路径、桌面间隙及盒沿间隙。`projected_visibility` 用录制中可见的深度点估算目标和盒子在画面里的位置，实机补拍仍需采集新的同步 RGB-D 再做定位和抓放预检。

正式抓放预检在 `observation_fallback` 中记录是否满足补拍的感知条件。目标仍须有足够的整体深度。抓取截面的有效点低于阈值，且截面内有足够的夹指遮挡像素解释缺口时，`eligible` 为真。

`observation_fallback.automatic` 启用单次自动补拍。只有首帧因上述原因无法规划抓放，才用同一帧检查备用姿态和回零轨迹。系统要求桌面和盒沿间隙通过检查，目标的预计可见性有所改善，盒子的预计像素余量满足原视角的水平。正式会话确认首帧新鲜、机械臂停稳且夹爪失能后，才移动到备用姿态。到位后采一张新帧，完整重跑正式抓放预检。再次失败就回零失能；该任务的补拍次数上限为一次。启用录制时，补拍的原始帧和预检报告保存在录制目录的 `backup/` 下。

## 备用观察真机验收

现场确认后可用 `robot/scripts/commissioning/backup_observation.py` 启动监督会话。启动参数为 `--live`、`--arm-config`、`--wrc-config`、`--camera-profile`、`--config` 和 `--record-dir`。该入口只驱动六轴。

用同一个脚本通过 `--socket 路径 --command move-ready` 到准备位。看到 `holding` 后发 `move-backup`，工作进程采集并保存准备位同步帧，用这帧预检备用姿态及回零轨迹。到达 `backup_holding` 后，用 `rebot-line-observe --live --save-frame` 及相同配置保存第二帧，然后发 `shutdown`，等 `home_confirmed` 和 `released`。预检拒绝或超时时自动回零。正式抓放入口仍使用自己的抓放预检。

要在真机验收正式的补拍判定，使用 `robot/scripts/commissioning/automatic_observation.py`，启动参数与备用观察入口相同。发 `move-ready`，到位后发 `preflight-once`。首帧符合正式条件才移动到备用姿态并补拍一次。验收全程保持夹爪失能，预检结束后自动回机械零位并确认失能。预检通过时 `place_capture_verified.frames` 报告使用的帧数，预检拒绝时可从录制和会话报告核对是否发出了 `place_backup_capture_requested`。

开爪宽度根据同一帧 D405 数据动态计算。YOLO 掩膜给出夹取中段，深度点投影到实际夹爪开合轴，补偿香蕉相对 TCP 的横向偏心。两侧预留间隙由 `grasp_preview.opening_clearance_m` 配置，报告同时给出毫米开口对应的电机角度。宽度数据不足或所需开口超过软限位时，预检拒绝下降。

报告中的 `gripper_rehearsal` 使用模拟反馈检查开爪到位、接触后保持、空夹到底和反馈失效。柔性夹爪朝已标定的机械零位闭合，并记录本次闭爪初段的力矩中值和波动。开始闭爪至少 `0.40 s` 后，夹爪的位置和速度需连续稳定 `0.25 s` 才作判断。闭合方向的力矩持续明显上升可确认夹持，包括接近零位的情况。细物体进入近零减速保持阶段后，也可由持续的静态保持负载确认夹持：负载至少达到近零制动指令 `brake_torque_nm` 幅值的 `settled_hold_torque_fraction`（当前 `0.50`，默认制动 `-0.30 N·m`，即约 `0.15 N·m`），仍要求同样的位置、速度与连续时间条件。近零且两类受力证据均不足时才确认空夹。变化判据按初段波动和闭合指令的比例计算，在 `gripper_rs` 配置。放置时张开到软限位，当前 RS 配置为 `4.9 rad`（名义 `88.2 mm`），并使用单独的放置张开时限；等到位且速度稳定后才结束释放。

## 真机腕部抓放

在已确认现场可运行时启动下列会话。六轴控制进程独占 CAN，视觉进程在准备位采集一帧同步 RGB-D，使用与回放相同的预检。未通过时不启动抓取，回零后仍执行空夹爪归零。

```bash
YOLO_OFFLINE=true PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
  robot/.venv/bin/python robot/scripts/ready_session.py --live --pick-place \
  --target 'yellow banana' \
  --arm-config robot/configs/arm_rs.yaml --wrc-config /home/seeed/wrc/configs/demo.yaml \
  --lift-config robot/configs/skills/wrist_pick_and_place.yaml --camera-profile robot/configs/cameras/d405.yaml \
  --record-dir /绝对路径/本次新记录目录
```

用同一脚本的 `--socket 路径 --command move-ready` 移到准备位，看到 `holding` 后发送 `pick-place-once`。正式配置默认 `placement.release_policy: on_arrival`。新帧预检通过、释放位反馈到位停稳后，会话自动请求开爪，不等待释放前图像判断或 `confirm-release`。停止、驱动故障、夹持变化及原有预检继续生效。开口盒在开爪启动后于独立进程采集约8秒释放/撤离序列，保存 `release-recording/recording.json`、带时间戳的JPEG序列和首末RGB-D；记录失败不阻塞动作或回零，事后按阶段时间确认实际落盒。仅显式调试配置 `release_policy: confirmed` 保留逐步释放命令。执行器打开夹爪、确认夹爪 Reset、撤回并回零。六轴在零位受控保持时，再将空夹爪闭合至零位；新鲜反馈连续 `0.25 s` 满足位置误差不超过 `0.08 rad`、速度不超过 `0.10 rad/s` 后，失能夹爪并确认新鲜 Reset，最后释放六轴。日志依次记录 `gripper_home_confirmed`、`home_confirmed` 和 `released`。夹爪归零超过 `5 s` 或反馈/Reset 异常时保持控制和 CAN 联锁。此流程也覆盖空夹及预检拒绝后的正常退出；未挂接夹爪的只采图或六轴归零入口不驱动夹爪。用释放后的新画面确认香蕉是否实际落入盒内。

初始开爪与全开释放的时限均为 `4.5 s`，让结束时回到零位的夹爪有足够的行程和停稳时间；位置、速度与新鲜反馈判据仍须满足。只有发生在预抓取运动之前的 `gripper_open_timeout`，执行器会自动失能空夹爪并等待新鲜 Reset。确认物体仍在桌上、夹爪为空且夹爪 Reset 后，可发送 `shutdown` 走受控回零和夹爪归零流程；其他未知故障或可能带物状态仍保持控制。

## 放在封闭盒顶

现场红色可乐易拉罐放上绿色封闭盒顶，使用独立配置 `robot/configs/skills/wrist_place_on_top.yaml`。正式入口为 `ready_session.py --live --pick-place --target 'red soda can'`，指定该 `--lift-config`、`robot/configs/arm_rs_cola_top.yaml` 作为 `--arm-config`，以及新的 `--record-dir`。默认 `wrist_pick_and_place.yaml` 用于浅开口盒内放置。

当前策略限定直立且由桌面承托的圆柱物体，目的地为 `placement.destination_label`。顶面由同帧深度拟合，倾角最多 `5°`，拟合残差计入深度预留，支撑范围使用保守凸包。当前绿色盒子的检测阈值为 `0.35`，可乐罐为 `0.50`，自动备用观察关闭。抓取与自动放置的真机验收状态见[开发规划](../.scratch/robot-skills/spec.md)。

### 从示教生成相对物体的抓取姿态

操作者的拖动示教澄清了抓法：夹指主体 **XY 平面**接近罐盖平面，工具 `+X` 从侧面略向下接近上部罐身，`+Y` 为开合方向。当前策略已修正此前将 `YZ` 平面平行罐盖、工具向下进给的错误。示教用于提取相对姿态，规划器每次用新视觉定位重新生成目标。

`cylinder_top_grasp.template_file` 指向 `robot/configs/grasp_templates/upright_can_upper_side.yaml`。模板保存 `object_from_tcp`：物体原点为观测罐盖中心，`+Z` 为盖面向上法向，`+X` 为基座指向物体的方向在盖面上的投影，`+Y=Z×X`。圆柱绕自身轴对称，因此该坐标系稳定地选择从基座一侧接近；OBB 提供掩膜形状检查，深度提供盖面和夹持带宽度。对当前物体坐标系应用模板和配置中的接近偏航候选，生成 TCP、预抓取位及其 IK，逐个检查完整路径。

模板由约 `149.94 s` 的示教帧提取，接触位置在罐盖下方约 `25.8 mm`，夹指 XY 平面对罐盖偏角约 `13.85°`。这些是物体坐标系下的偏移与旋转；模板中的参考关节值仅用于来源核验。`scene_clearance.insertion_candidates_m` 在此策略中是沿工具 `+X` 的额外修正，默认 `0`。`maximum_plane_angle_deg` 检查工具 XY 平面与盖面，默认 `15°`。模板文件、刚体变换、局部接触范围和偏角在占用 CAN 前验证。

水瓶使用同一配置中的 `water bottle` 标签。`cylinder_top_grasp.axial_offsets_m` 按顺序尝试沿观测盖面法向上移 `0/10/20 mm`，保留示教旋转，调整后的 TCP 仍须在盖下 `5–50 mm`。每个高度重新测量夹指接触带、偏心开口和完整路径；报告 `candidate.axial_offset_m` 保存实际选择。该策略仍限于直立、近似轴对称且有有效深度的物体。

可从已检查的示教参考重新提取模板，以下入口完全离线：

```bash
robot/.venv/bin/python -m rebot_line_robot.commissioning.extract_grasp_template \
  --reference work/cola-drag-teach.OPLJAT67/grasp-reference.json \
  --output /绝对路径/新的抓取模板.yaml
```

输出必须为新文件。报告 `grasp_constraint` 保存罐盖法向、OBB 参考及模板摘要；`grasp.candidate` 保存物体坐标系和相对变换，`grasp.plane_angle_deg`、`contact_depth_below_lid_m` 和 `template_insertion_adjustment_m` 保存本次实际值。

### 盖面测量与水瓶验收参数

`cylinder_top_grasp.lid_depth_band_m` 是用于拟合盖面的顶部高度带，默认 `12 mm`。`lid_depth_band_by_target_m` 可为已配置抓取类别指定测量带，水瓶默认 `8 mm`，减少盖侧壁混入平面；这与模板的实际抓取深度分开。新鲜点云仍须通过原有有效点、平面内点比例、最小跨度/面积以及最多 `15°` 的倾角检查。拟合后重新计算的倾角同样受限，失败时不会生成抓取路径。类别映射与数值在占用 CAN 前验证。

报告 `grasp_constraint.lid_fit_region` 记录实际测量带和点数，`lid_fit_diagnostics` 区分深度不足、内点不足、拟合倾角超限、跨度或面积不足。真实蓝盖水瓶点云已加入回归：旧 `12 mm` 带混入盖侧壁后拟合约 `15.18°`，继续正确拒绝；类别专用 `8 mm` 带通过同一门槛。该配置处理本次已知原因；其他形状仍须由当前数据和所有守卫判定。

当前蓝盖、约 `360 ml` 水瓶的新过渡动作真机验收记录为 `work/water-transition-live.f5tyk0sn/result.json`，生效快照为同目录 `skill-config.yaml`。强夹持和较低盖部接触使用该瓶的独立配置；共享盒顶配置已保存水瓶测量带与直立水平转运策略。新任务核对负载与选用的外形档案，所有场景坐标取自本次观测。历史真机验收由现场观察补足瓶底视角。当前由抓放 Skill 按新帧、瓶身轮廓和支撑高度自主判定释放及放稳；缺少充分证据时保持并报告。

### 已测量的蓝盖 360 ml 水瓶

同一瓶和水量使用 `configs/skills/wrist_place_known_water.yaml`，准备位、相机和控制命令见抓放 Skill。`--execute-once` 会自动到准备位、发起一次抓放，原控制 socket 仍提供状态查询和停机。进入准备位前，用腕部新帧拟合瓶子周围的桌面。瓶盖相对桌面的高度计入平面估计余量后须落在 135–205 mm 内，准备位和退出路径仍以基座坐标验证。放置判定使用一次预热、两张新图及一份盒边余量/稳定性报告。

对象档案来自 2026-11-27 的真机 D405 外形记录 `work/water-single-session.COwlZTJp/isolated.B1nhKV/capture`。配置的 `axisymmetric: true` 声明这款瓶身绕自身竖直中心轴旋转时外形一致。新帧根据盖面和桌面确定瓶盖中心与高度，核对瓶身轮廓；历史外形的各高度截面按中心轴计算圆形边界。搬运和落点仍使用完整的几何包络。换型号或匹配失败时使用四视角重新测量。盒边余量不足时在抓取前结束并自动归零。

同款轴对称水瓶使用两次桌面拟合的高度交集限制瓶身竖向包络。启用 `retreat_displacement` 后，预检结合历史松爪侧移筛选夹持横向偏置、盒顶落点和放置偏航。在通过净空的候选中优先选择 5 号关节接近中位的姿态。预检覆盖释放起点、抬高点、返回准备位和回零，按关节路径各段的夹指扫掠包络验证至少 3 mm 净空。准备位路径以 20 ms 间隔重采样，随后执行限速和完整预检。

释放起点及瓶身撤离检查先用轴对齐包络；其间隙不足时，按旋转夹指凸盒与各瓶身凸棱柱的单位方向投影间隙复核，避免把旋转包络的空角当成实体。投影间隙是欧氏距离的保守下界，仍须至少3mm；扫掠阶段继续扣除原关节弧长推导的顶点运动半径，瓶身侧移和测量误差均保留。抓低约8mm的两个历史录制已通过完整离线预检，当前尚未实机验证，见[修正记录](../work/lower-grasp-clearance.16nyifme/validation.md)。

当前蓝盖水瓶使用已验证的居中夹瓶盖。放置预检在配置限定的高度范围内筛选偏航和释放高度，优先选择较低的合格释放位。到抬高点的扫掠净空单独记录为 `minimum_release_to_lift_gap_m`。若找不到净空合格的放置姿态，在抓取前拒绝本次路径。

启用 `automatic_bottle_cycle` 后，到达预检释放位自动开爪。松爪后用两张新帧确认水瓶直立、静止且完整受盒顶承托，以实测偏移和当前关节位置复核撤离和回零。满足这些条件且净空至少 3 mm 时，夹爪全开先向上抬高，再自动回零。盒边 8 mm 余量保留为放置质量指标。落点仍完整受承托且撤离净空合格时，盒边余量不足会记录在结果中，机械臂继续自动撤离。

### 当前场景的多视角外形核实

双相机桌面白区目前另有固定基座监督试验：`placement.destination_geometry: table_region` 加 `placement.top_destination`，显式提供 `registration`、`scene_config`、`camera_profile`、`live_stream` 路径。顶部RGB输出基座系内缩白区XY；Z必须与注册中独立实测的桌面高度和本轮WRC安全配置一致，不采用顶部深度。注册仍依赖名义腕部链及RGB板，未完成独立精度验收。RGB空白区判断不等于障碍高度测量，低对比或透明障碍不在此监督试验的完备检测能力内。旧腕部白区深度占用分支保持原要求。详见[本轮限制与实机结果](../work/wrist-table-trial.8gvccEt8/validation.md)。

顶部进程 `robot/.venv/bin/python -m rebot_line_robot.perception.top_stream --camera-profile <配置> --output <新目录> --seconds <时长>` 只读取相机，预热后原子更新 `latest.npz`；可在相机配置中设置 `rgb_only: true`，未测量的深度全部明确为未知零值。正式入口在机械臂使能前要求生产进程存活、本次开机、匹配相机身份及≤2秒新帧，仍保留原≤5秒规划新鲜度。不要用历史文件冒充热取流。试验配置的 `target_search` 可在腕部整图无目标时用相同检测阈值局部补检，所有掩膜须回到原RGB-D像素网格；该ROI仅限制图像搜索，不提供抓取坐标。

两个RS臂配置现含 `operating_joint_limits_deg.joint1: [-80, 80]` 与1°规划余量。此安装限位不改URDF几何，覆盖IK、SDK轨迹、重建、归零、驱动目标及实际反馈；工作阶段另保留原WRC关节余量。当前监督试验最后因新帧瓶身外形匹配不足在抓取前拒绝，七驱动已Reset并回零，保持停止。

正式入口对当前透明蓝盖小水瓶的盒顶任务调用 `shape_survey.py`。当任务配置省略 `scene_shape`，使用新的 `--record-dir`，同一会话按 D → C → B → A 停稳采四帧并核对每段观察及退出路径，最后在 A 位重建外形并进入正式抓取新帧预检。开口盒 OBB 与可乐盒顶分支沿用单帧策略。该分支已有真机连续采图、抓取和转运记录，完整自动放稳和归零仍待验收。


透明瓶的主体深度可能折射到桌面后方。可在物体保持原位时，沿已通过轨迹、桌面、支撑面和目标包络预检的观察位采集同步 RGB-D。当前外形测量记录在 `work/water-shape-survey/`：四个真机视角、每个两帧；使用不透明背景 SIFT 与深度 PnP 配准，并用瓶盖中心交叉核对。轮廓交集的体素外包络包含分割、配准及体素余量，盒顶落点使用扩张后的完整凸多边形；夹指进退按分层凸多边形逐点检查，保留 `3 mm` 间隙要求。

没有显式指定对象档案作用域时，`scene_shape.file` 和 `scene_shape.sha256` 指向当前未换物场景的不可变测量文件。正式入口先验证文件与质量；真机新帧仍须唯一识别目标与盒顶，瓶盖 XY 差不超过 `5 mm`、Z 差不超过 `8 mm`，新掩膜覆盖率至少 `98%`、IoU 至少 `0.65`，测量不超过一小时。历史回放允许复核旧文件，执行仍要求新的 `live_d405` 帧和既有五秒新鲜度检查。此测量不写入共享配置，换物或现场变化后重新测量。

盒顶路径会按已观察盒顶高度及完整物体底部包络计算最低竖直抬升量，再横向转运；固定短抬升不足时增加抬升行程。仍检查完整 SDK 路径、随行包络、支撑面间隙和回零。

### 抓放、避碰与退出

有完整轮廓测量时，盒顶落点先对齐包络与顶面的中心；若边界间隙不足，则在同一已观测凸顶面内搜索平移，使整个轮廓的最小边界距离最大。报告 `clearance_candidates[].landing_centering` 保存原间隙、平移量和新间隙。此搜索不改变轮廓或 `8 mm` 门槛，选中的位置仍须通过完整运动、持物和撤离预检。

本次试验可通过独立配置的 `payload` 指定质量 `mass_kg`、估算不确定性 `mass_uncertainty_kg` 和来源 `source`；该质量只适用于当前物体，换物后重新提供。当前带物补偿验收入口限定盒顶模式，质量加不确定性不超过 `0.5 kg`（软件试验上限）。新帧物体包络中点用于估算夹爪坐标系重心，按最重情况逐点检查搬运静态重力力矩；额外补偿在确认夹持后用一秒渐入。开爪初段保持补偿，使用连续的新鲜夹爪反馈核对开度变化和低接触力矩，或确认已到全开位置，随后用 `350 ms` 平滑卸载。故障保留已有保持量；到位容差、跟踪和反馈保护保持。质量与重心估计不能代替实际带物验收，盒顶释放后的新图确认仍须执行。共享配置不保存本次水瓶质量。

独立试验可将 `gripper_rs.hold_torque_nm` 的闭合方向幅值设得高于 `brake_torque_nm`，但不超过既有闭爪力矩边界。近零制动和初次细物体判据保持不变；确认接触后先进入 `preloading`，要求实测持续负载达到保持指令幅值的配置比例，并连续停稳 `0.25 s`，才允许抬升。搬运中实测负载持续不足会触发 `grasp_load_lost` 并保留已有保持指令。本次水瓶独立配置使用闭爪 `-1.50 N·m`、近零制动 `-0.30 N·m`、持续保持 `-1.00 N·m`，抓点比此前盖部试验降低 `5 mm`；共享配置未沿用这一物体的参数。

使用独立桌面拟合剔除低于桌面深度预留范围的目标异常点；此类点超过 `5%` 或保留深度不足时拒绝。保留点仍须满足原有直立承托、盖面、开口和完整路径检查，报告为 `target_depth_consistency`。

夹指与物体的进退避碰使用同轴分层半径，报告为 `object_radius_profile`。各层保留横向深度余量，将相邻高度及盖面拟合深度预留纳入计算；深度不足或没有覆盖整层时沿用整瓶最大半径。搬运包络与盒顶足迹仍使用整个物体的最大尺寸。放稳后分层高度按支撑面承托范围平移、扩张，再检查全开撤离。

可乐专用准备位提供俯视观察，带物过渡由独立的 `placement.transfer_xyz_m` 指定基座坐标，当前为 `[0.30, 0.0, 0.30] m`。`transfer_orientation: upright_heading` 和 `transfer_yaw_deg: 0.0` 在安全竖直抬升后，将工具 X 的水平投影朝向基座正 X，再前往盒顶；旋转只绕基座竖直轴，保留瓶子相对夹爪的抓取偏角。对抬升、过渡和最后放置的每个 SDK 路点检查持物轴相对初始竖直轴的倾角，不得超过 `1°`。报告含 `transfer_base_matrix`、`transfer_rpy_rad`、`transfer_joints_rad` 和 `carried_upright`。末端 RPY 全零表示工具坐标轴与基座对齐；存在抓取偏角时不等于瓶身直立。旧配置的 `grasp` 保持抓取朝向，`ready` 使用观察位朝向；未设置独立位置时沿用准备位位置。释放只绕基座竖直轴按配置转向。圆柱落点用保守外切多边形检查，搬运使用带深度余量的保守包络，足迹距盒顶边界至少 `8 mm`。释放底部间隙参考值为 `12 mm`，为夹指避碰增加高度后最多 `25 mm`。桌面间隙严格大于零，实体盒顶间隙至少 `8 mm`。

正式预检还逐点检查张开夹指在预抓取和进给阶段与原目标圆柱的间隙，至少 `3 mm`；开口包络包含允许的到位误差。正常抓放、空夹撤离、回零均须通过检查。放稳后的罐体按支撑面承托高度建模，上下边界保留支撑面深度预留，物体高度仍含余量，报告记录 `placed_object_model`。撤离和回零时夹指相对已放罐体的间隙同样至少 `3 mm`。

默认 `release_policy: on_arrival` 在合格释放位到位后直接开爪，释放前不等待图像点位核对。开爪到位后在 `place_await_placement_check` 保持全开，查看新图确认实际站稳后自主发送 `confirm-placement`。此后沿工具进给反向退出，再保持全开回观察准备位；两段已预检路径合并为撤离阶段。开口偏离允许范围时停止推进并保持控制。

返回准备位后确认夹爪 Reset，六轴回到机械零位并受控保持，再将空夹爪闭合归零，确认夹爪 Reset 后释放六轴。最终仍需七驱动 Reset 与独立停放复核。物体摆位变化由新帧和相对模板重新计算；真实录制回放、假设三维位移和实际真机成功须分别报告。

## 短抬升离线演练

使用相同的回放参数，将模块换成 `rebot_line_robot.commissioning.lift_preflight`。演练使用 `lift_trial.height_m` 规划垂直抬升、放回原位置、撤回准备位及安全回零。报告同时演练确认夹持、空夹、夹爪反馈丢失和未确认承托。空夹停止抬升，反馈丢失停止推进，未确认承托时保持夹持。回放只用于预检，真机抬升使用现场新采的 RGB-D 画面和实测起点。

短抬升真机会话通过 `robot/scripts/commissioning/short_lift.py` 启动，使用与正式抓放相同的 `--live`、`--arm-config`、`--wrc-config`、`--lift-config` 和 `--camera-profile` 参数。同一脚本提供 `--socket 路径 --command` 命令入口。到准备位后，`lift-once` 启动独立进程采图、推理和规划，六轴控制进程继续独占 CAN。现场确认香蕉已放回桌面后，在状态 `lift_await_support` 下发送 `confirm-support`，才会张开夹爪并开始回零。完成后需看到 `home_confirmed` 和 `released`。若带物或反馈状态不明时触发停止，保留控制会话并等待现场处置。

本机从独立克隆的 SDK 目录加载运动学模块。在 `codex mcp add` 的 `--` 之前加入 `--env PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py` 即可启用 SDK 导入。

## 准备位路径预检

从项目根目录运行以下命令。它读取两组真实 CAN 关节位置，随后在本地用 WRC 的参考工作空间和护栏检查准备位路径。`reference_path_passed` 表示参考离线预检通过。

```bash
PYTHONPATH=/home/seeed/wrc/src robot/.venv/bin/python robot/scripts/commissioning/preview_ready_pose.py \
  --arm-config robot/configs/arm_rs.yaml \
  --wrc-config /home/seeed/wrc/configs/demo.yaml
```

准备位保存在 `robot/configs/arm_rs.yaml`。真机执行器需要接管当前姿态、检查发送的轨迹点，并在反馈确认到位后保持姿态。

在预检命令末尾加入 `--simulate-execution`，可用理想关节反馈演练同一条路径的目标提交与到位确认。演练通过时，`simulation.status` 为 `holding`。实机 CAN 只用于读取起始姿态。

真机轨迹控制参考 SDK 的 `example/8_arm_traj_control.py`。运动入口采用 `RebotArm`、`RebotArmEndPose` 和 `move_to_traj()` 的米、弧度、秒参数约定。使用下面的预检可查看这个示例生成的笛卡尔路径及其参考检查结果。程序只捕获关节目标，现场 CAN 用于读取起始角度。

```bash
PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
  robot/.venv/bin/python robot/scripts/commissioning/preview_ready_pose.py --sdk-example \
  --arm-config robot/configs/arm_rs.yaml --wrc-config /home/seeed/wrc/configs/demo.yaml
```

在命令末尾加入 `--stage-sdk-motion --simulate-execution` 可把 SDK 重复的起点拆成一段独立的原地保持，再检查所有运动点并演练控制循环。此模式保持原有工具轨迹和关节限位，返回独立保持时间、运动点数和模拟到位状态。

示例的 `end()` 会回机械零位并断开。供用户摆料的准备位需要控制会话继续运行，保持到位后的姿态。原生路径通过检查、反馈确认和停止链路验收后，再接入真机运动。

## 六轴 CAN 驱动

查看六轴反馈、当前控制模式和读取耗时。在项目根目录运行：

```bash
robot/.venv/bin/python robot/scripts/commissioning/inspect_rs_drive.py --arm-config robot/configs/arm_rs.yaml
```

CAN 诊断从 SDK 的硬件配置读取机械臂关节组，通过 MotorBridge 读取这六个电机。腕部采样和六轴诊断共享项目内的 CAN 占用锁。底层实验代码的使能和保持只在模拟总线上验证。正式轨迹执行以 SDK 示例 8 为参考。

## 准备位控制会话

`ready_session.py` 默认用实机反馈重新预检 SDK 准备位轨迹，并打印名义重力补偿。这个默认入口只读 CAN。

```bash
PYTHONPATH=/home/seeed/reBot_line/sdk/reBotArm_control_py:/home/seeed/wrc/src \
  robot/.venv/bin/python robot/scripts/ready_session.py \
  --arm-config robot/configs/arm_rs.yaml --wrc-config /home/seeed/wrc/configs/demo.yaml
```

现场验收可加 `--live` 进入六轴静态保持。服务公布一个仅本机用户可访问的控制套接字。用同一脚本的 `--socket 路径 --command status` 查询状态。保持期间，控制器以已经下发的保持目标为起点重新生成并检查 SDK 轨迹。关节反馈用于校验偏差。看到 `holding_start` 后，`move-ready` 才会提交准备位轨迹。`stop` 停止推进并持续保持最后的目标。

长轨迹在 `checking_path` 阶段分批完成整条路径的逐点检查，各批之间继续刷新静态保持和六轴反馈。路径全部通过后才进入 `moving`。运动中仍逐点检查，反馈过旧或起点变化时停止推进。

`--command shutdown` 和 Ctrl+C 都进入安全退出。控制器先停止原轨迹，再按 SDK 示例 8 的最小急动度轨迹逐点回到六轴机械零位。回零阶段检查工作空间、台面高度、禁入区和 URDF 硬关节限位。六轴新鲜反馈在 `0.02 rad` 内稳定至少 `0.2 s` 后，控制器记录 `home_confirmed`，向六轴发送失能命令。六轴都回报新鲜的 Reset 后才记录 `released` 并交接 CAN。回零超时保留原会话。若已到零但缺少失能反馈，会话保留 CAN 联锁，停止发送保持指令，允许重新发送 `shutdown` 核实 Reset。异常中断后的 CAN 会话记录会阻止下一次使能，需现场恢复后再交接。

接触诊断时可在独立终端运行 `robot/.venv/bin/python -m rebot_line_robot.commissioning.rs_contact_trace --arm-profile robot/configs/arm_rs.yaml --output /tmp/approach.jsonl --seconds 90`。采样器旁听 CAN，记录各轴角度、反馈力矩、驱动状态及最近的目标角度。加 `--include-gripper` 同时记录夹爪。日志中的 `t_s` 和控制会话阶段日志使用同一单调时钟。

`--home-only` 只预检回零轨迹。加上 `--live` 后，静态保持通过时可以用 `shutdown` 提交回零。控制器旁听六轴驱动器的 CAN 状态，确认六轴进入 Run 后才接受运动目标。驱动器复位、报故障或状态过期都会触发故障停止。

现场完成异常停机恢复确认后，可在 `--home-only --live` 模式下加 `--recover-interrupted-home` 接续未完成的回零记录。只有实际确认回零并卸力后才清除记录。此入口只接受回零。

抓放需要先回零时，给同一次 `--live --pick-place --execute-once` 命令加 `--home-first`。控制器停稳后直接提交受控回零。六轴在机械零位停稳后，程序在同一 CAN 会话中保持通电，自动完成准备位新帧预检与抓放。最终回零继续确认驱动失能。现场完成异常停机恢复后，可同时加 `--recover-interrupted-home`。会话用 `home_first_started` 和 `home_first_completed` 标记阶段。

若实体停机后机械臂已经落在机械零位，先固定承托机械臂并确认夹爪无物，再结束已暂停的旧会话。`robot/.venv/bin/python -m rebot_line_robot.commissioning.reconcile_parked_arm --arm-profile robot/configs/arm_rs.yaml` 会只读检查六轴零位。加 `--confirm-stopped` 时，会先验证零位，再发送驱动停止请求并等待所有已登记驱动报告 Reset，最后再次确认六轴稳定在零位才会清除记录。这条入口无需重新使能。如果 CAN 反馈不足、驱动未报告 Reset 或零位超差，记录继续保留。

## 空夹爪实机检查

机械臂归零、现场清空并确认夹爪内无物后，先执行只读预检。

夹爪短测前后都会读取两组六轴位置，间隔 `0.2 s`，确认机械臂停稳。RS 配置允许停放的底座关节 1 在 `0.025 rad` 内通过夹爪短测，其余五轴按 `0.02 rad` 验收。短测期间六轴保持失能。

```bash
robot/.venv/bin/python -m rebot_line_robot.commissioning.rs_gripper_check \
  --arm-profile robot/configs/arm_rs.yaml \
  --config robot/configs/skills/wrist_pick_and_place.yaml \
  --opening-m 0.0473
```

加 `--live` 执行一次短测。该入口只使能 SDK 硬件配置中单独注册的 RS00 夹爪，确认张开后闭合到空夹位置，再验证驱动恢复 Reset。六轴只读反馈用于确认测试前后均处于机械零位。结果包括空夹分类、夹爪峰值温度及卸力确认。CAN 已被占用或留有未完成的回零记录时，实机检查拒绝使能。

固定支撑已承托测试物、人员离开夹爪范围且现场允许短测时，追加 `--expect contact` 可验收带物夹持。夹爪确认接触并保持 `0.25 s` 后才重新张开，最后卸力并确认 Reset。报告记录接触角、保持时间和重新张开的位置反馈。测试物是否实际脱离夹爪由现场确认。

独立夹爪短测和六轴会话共用 `RsGripperDrive`。六轴会话通过 `attach_gripper()` 在已持有的 CAN 控制器上登记夹爪，先在只读阶段检查夹爪位置和控制模式。六轴保持确认后，接口才允许使能夹爪。回零后，只有确认夹爪报告 Reset，六轴会话才可卸力并释放 CAN。

起点在关节限位的预留边界附近时，控制器先生成一段朝有效范围内侧移动的短过渡。WRC 逐点检查过渡和 SDK 轨迹。`ready_pose.commissioning_max_joint_velocity_rad_s` 通过延长轨迹时间限制验收速度，保留规划的目标点。
