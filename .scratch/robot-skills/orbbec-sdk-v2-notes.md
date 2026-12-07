# Gemini 305：Orbbec SDK v2 API 核对

核对日期：2026-11-27。仅查阅官方文档和源码；本记录不表示真机验收，不启动相机或机械臂。当前机械臂保持暂停。适用目标是相机适配、只读采集与离线验证。

为避免分支漂移，以下源码链接固定到此次核对的提交：OrbbecSDK_v2 `f5d59930ccb9a189f200e58fba4e2ae42664792d`（2026-11-02）、pyorbbecsdk 的 `v2-main` 为 `68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2`（2026-11-03）。Python 包 2.1.3 的 changelog 明确其底层 SDK 是 2.10.6；不要混淆 Python wrapper 版本与 native SDK 版本。[Python changelog](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/docs/CHANGELOG.md#213---2026-10-30)

## 支持与安装

- SDK v2 明列 Gemini 305，最低固件 1.0.30，当前 README 推荐固件 1.1.20。Linux x64 官方验证平台包括 Ubuntu 20.04、22.04、24.04。本任务不执行固件升级。[SDK README](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/README.md#14-supported-devices)
- 官方 v2 Python 的 PyPI 包名是 `pyorbbecsdk2`，导入名仍为 `pyorbbecsdk`；v1 `main` 与 v2 `v2-main` 需区分。官方提供 Linux x64 Python 3.8–3.14 wheel，包含 Python 3.12。若仓库现有环境为 Python 3.10，应沿用 `robot/.venv/bin/python`，无需为此切换 Python。安装应在该虚拟环境进行并锁版本，例如 `robot/.venv/bin/python -m pip install 'pyorbbecsdk2==2.1.3'`。记录环境实际导入路径以排除旧 `pyorbbecsdk` 包覆盖。[Python README](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/README.md#getting-started)
- 包的依赖约束会按 Python 版本变化：3.8–3.11 为 NumPy <2；3.12 起为 NumPy >=2.1。官方 OS setup 会配置 metadata/udev，涉及系统配置，不等于安装 Python wheel；诊断时应将二者分开。[pyproject](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/pyproject.toml)、[环境配置入口](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/scripts/env_setup/setup_env.py)

## USB2 流配置

Gemini 305 的源码专门处理 `connectionType == "USB2.1"`：常规 depth 默认为 **848×530 Y16 @10 fps**，常规 color 默认为 **848×530 YUYV @10 fps**；双彩流 color-left/right 默认 15 fps。它们是默认选择意图，不是保证每台固件支持的全量 profile；代码最终仍要从设备枚举列表匹配。适配器应先记录 connection type、所有 profile，再选择当次存在且双方兼容的分辨率/FPS。不能将官方示例中的 RGB-only 搜索当作 USB2 可靠配置。[G305Device::loadDefaultStreamProfile](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/device/gemini305/G305Device.cpp#L1347)

YUYV 是 packed 2-channel 数据，不能直接按三通道 RGB reshape；官方转换示例对 YUYV 使用 `cv2.COLOR_YUV2BGR_YUYV`，对 MJPG 使用 `cv2.imdecode`。应检查每帧 format 与尺寸。[官方 utils](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/examples/utils.py#L132)

## AlignFilter 与 rectification：最容易混淆的地方

`AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)` 是软件 D2C；`process(frames)` 返回新的 frameset，处理失败可为 `None`。必须从返回 frameset 重新取得 color/depth frame。`set_match_target_resolution(True)` 可显式要求 color 尺寸。硬件 D2C 则是独立路线，必须通过 `get_d2c_depth_profile_list(color_profile, OBAlignMode.HW_MODE)` 检查支持，并设置 config；不能以软件 AlignFilter 可用推断硬件 D2C 可用。[Python filter binding](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/src/pyorbbecsdk/filter.cpp#L371)、[官方对齐例程](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/examples/beginner/03_color_and_depth_aligned.py)

**默认软件 Align 的 `TargetDistortion` 是 false。** 输出 depth profile 采用目标 color 的内参，但畸变清零；目标原始 color frame 本身不会由 Align 自动改成无畸变图。故“尺寸相同 + depth aligned to color”不能单独证明原始 color 与该 depth 已处于同一像素模型。通过继承的 `set_config_value("TargetDistortion", 1)` 可选择投影到原始目标畸变像素；实际版本须先核对 `get_config_schema_vec()` / `get_config_value()`。[Align 默认与 schema](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/filter/publicfilters/Align.cpp#L36)、[输出 profile 生成](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/filter/publicfilters/Align.cpp#L278)、[通用 config binding](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/src/pyorbbecsdk/filter.cpp#L84)

对现有无畸变 pinhole 下游，一条可选处理顺序如下（这是根据源码推导的适配建议，不是 Gemini 305 真机验收；当前适配优先采用下文 OpenCV 路线）：

1. `UnDistortionFilter(OBStreamType.COLOR_STREAM).process(raw_frames)`，保留完整 frameset 及其 metadata。
2. 将返回 frameset 交给 `AlignFilter(COLOR_STREAM)`，显式 `TargetDistortion=0` 与匹配目标尺寸。
3. 由最终 frame profile 读取 K/distortion，确认最终 color/depth 尺寸、K 一致且畸变系数为零，再按同一 `(u,v)` 取 depth 与 pinhole 反投影。检查边缘/孔洞有效性，保留 raw 与 processed 的区别。

`UnDistortionFilter` 会按 model 去畸变，输出 profile 的畸变清零；设置新 camera matrix 时也更新 K，未设置时保留原 K。它能处理 frameset 中指定流；MJPG 需先解码，最新实现自带解码。官方新示例也展示了“color 去畸变先于 software alignment”的顺序，但例程自动启用条件只覆盖 Dabai A 的 PID，不能直接当作 305 已自动处理。[UnDistortionFilter 实现](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/filter/publicfilters/UnDistortionFilter.cpp#L158)、[例程顺序](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/examples/beginner/03_color_and_depth_aligned.py#L232)、[PID 条件](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/examples/utils.py#L47)

若采用“保持原始 color 像素 + `TargetDistortion=1`”，之后的像素到射线转换必须使用该畸变模型。不能将该结果直接送进仅使用 K 的 pinhole 公式。

## 本次适配优先路线：D2C 到原 color，再统一去畸变

此路线方便直接产出 BGR 数组和按 nearest 采样的深度，不需要为 OpenCV 构造 SDK frameset：

1. `AlignFilter(COLOR_STREAM)`，显式 `set_config_value("TargetDistortion", 1)`、匹配目标尺寸。由返回的 aligned depth profile 核对 K 和完整 K6 与原 color 一致。
2. 原始 YUYV color 解码为 BGR；aligned depth 保留 uint16 和其 scale。
3. 用 color K、完整 8 项 K6、`R=I`、选定 `newK` 与同一输出尺寸调用 `cv2.initUndistortRectifyMap`。同一对 map 同时重采样 BGR 与 aligned depth。BGR 可 linear，depth 必须 nearest；边界 `BORDER_CONSTANT=0`。有效 mask 也用 nearest，零深度保持无效。
4. 下游保存 `newK`、零畸变、光学坐标系与实际输出尺寸。若另做 ROI crop，调整 cx/cy。

**几何结论（源码推导）**：D2C 输出的深度已经是 color 相机坐标中的 Z，而非简单搬运原 depth Z。SDK 2.10.6 的 `CalcNormCorrdWithSSE` 计算 `depth_o = depth*coeff_z + translation_z`，fill 函数把该 Z 写入输出；K6 路线复用这一计算。当 OpenCV 去畸变的 `R=I` 时，改变的是采样射线/内参，color 光学轴没有转动，故 remap 时保留 Z 正确。若使用非单位 rectification R，则必须重新旋转三维点并计算新 Z，不能照搬此结论。[SDK 2.10.6 Z 计算与写出](https://github.com/orbbec/OrbbecSDK_v2/blob/v2.10.6/src/filter/publicfilters/AlignImpl.cpp#L1256)、[OpenCV 相机模型、8 项顺序与 initUndistortRectifyMap](https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html)、[OpenCV remap](https://docs.opencv.org/4.13.0/da/d54/group__imgproc__transform.html)

限制：Align 自身的投影取整、遮挡选择和填充，再加去畸变 nearest 重采样，会带来离散误差和孔洞。应离线验证边缘与有效 mask，不宣称其等于一次浮点三维重投影的精确结果。若后续直接把 depth 以 `TargetDistortion=0` 投到目标无畸变 K，可少一次深度重采样，但需要严格保持 color 和 depth 输出 K 一致。

补充版本核对：SDK **2.10.6 本身已支持 UnDistortionFilter 的 YUYV**，其 dispatch 明列 YUYV 并调用 remapYUYV；先前“可能不支持 YUYV”的顾虑可排除。但 C2D 对原始 YUYV 不支持，不能把 D2C/去畸变的格式支持泛化到 C2D。[2.10.6 YUYV 去畸变](https://github.com/orbbec/OrbbecSDK_v2/blob/v2.10.6/src/filter/publicfilters/UnDistortionImplGeneric.cpp#L314)、[2.10.6 C2D 格式分支](https://github.com/orbbec/OrbbecSDK_v2/blob/v2.10.6/src/filter/publicfilters/AlignImpl.cpp#L1528)

## Gemini 305 的内参/畸变参数

305 源码从固件读出参数后，把 depth 模型设置为 `BROWN_CONRADY`，color 模型设置为 **`BROWN_CONRADY_K6`**，再按所选流与 decimation 调整、绑定内参。是否实际有非零畸变应读取当次 profile，不能从其他系列假定；官方 distortion 状态表当前甚至没有 Gemini 305 行。[305 参数读取](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/device/gemini305/G305AlgParamManager.cpp#L104)、[profile 绑定](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/device/gemini305/G305AlgParamManager.cpp#L409)、[状态表边界](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/docs/tutorial/orbbec_camera_distortion.md)

K6 的 radial 项为 `(1+k1*r²+k2*r⁴+k3*r⁶)/(1+k4*r²+k5*r⁴+k6*r⁶)`；若另用 OpenCV 的 rational Brown 模型，应完整保留 `[k1,k2,p1,p2,k3,k4,k5,k6]`，不能截成常见 5 项。[官方 K6 公式实现](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/filter/publicfilters/UnDistortionImplGeneric.cpp#L42)

Python API 有 `frame.get_stream_profile().as_video_stream_profile().get_intrinsic()` / `get_distortion()`；`get_extrinsic_to(other_profile)` 获得流间外参。以实际返回对象类型为准，已是 VideoStreamProfile 时不需再次 cast。[stream profile bindings](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/src/pyorbbecsdk/stream_profile.cpp#L103)

`pipeline.get_camera_param()` 仍存在，但底层 C++ 已标记为 deprecated；其实现取 **pipeline config 的 enabled profiles** 拼出参数，没有跟踪外置 Align/UnDistortion filter 输出。故处理后几何应由**处理后 frame 的 profile**读取，不能拿 pipeline 初始参数覆盖它。开始前无 config 时 get_camera_param 可返回零结构。[兼容 API](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/include/libobsensor/hpp/Pipeline.hpp#L500)、[当前实现](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/src/pipeline/Pipeline.cpp#L454)

## 深度单位与时间戳

`depth_frame.get_depth_scale()` 绑定 C++ `getValueScale()`，定义为 **原始 uint16 × scale = 毫米**；转换米用 `depth_m = raw.astype(float32) * scale * 0.001`，与 RealSense 常见“scale 直接是米”不同。应保存当次 frame scale，不硬编码 1 或 0.001。[Python depth binding](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/src/pyorbbecsdk/frame.cpp#L402)、[单位定义](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/include/libobsensor/hpp/Frame.hpp#L659)

- `get_timestamp()` 是硬件时间戳，**毫秒**；`get_timestamp_us()` 为同一设备时钟域的采集时刻，微秒。
- `get_system_timestamp_us()` 是 host 收到帧的时刻，host 时钟域、微秒；它并非相机曝光时刻，USB 队列会影响它。
- `get_global_timestamp_us()` 是由设备采集时刻拟合到 host 时钟域后的值。C++ API 说明关闭时返回 0，且需先检查 `device.is_global_timestamp_supported()`；不能假定 305 的该值总有效。保存 device/system timestamp 以及 host 采集时刻有助于离线判断延迟、配对与过期帧；不同 clock domain 不应直接相减解释物理延迟。

来源：[Python timestamp bindings](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/src/pyorbbecsdk/frame.cpp#L60)、[SDK 各时钟域定义](https://github.com/orbbec/OrbbecSDK_v2/blob/f5d59930ccb9a189f200e58fba4e2ae42664792d/include/libobsensor/hpp/Frame.hpp#L166)、[global timestamp 支持 API](https://github.com/orbbec/pyorbbecsdk/blob/68cdfa181e09f0ddd0f21b77dff29cb3e7a0f0d2/src/pyorbbecsdk/device.cpp#L700)

## 尚需离线/只读验证的证据

安装后记录 Python/package/native SDK 版本和导入路径；只读枚举实机 profile 与固件、USB connection type；保存 raw/processed color、depth、K、完整 distortion model/coefficients、depth scale、每流 timestamp。由处理后 metadata 和棋盘格/直边叠图验证 rectification、D2C 与实际有效覆盖范围；软件链通过并不代替相机到机器人/传送带外参标定，也不授权机械臂动作。
