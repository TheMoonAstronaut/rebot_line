> 当前维护入口已迁至 [`sdk/model_assets`](../../../sdk/model_assets/README.md)。本目录保留历史回放兼容；运行配置与查看器使用SDK文件。

# 可切换夹爪装配

夹爪与腕部相机分别配置。相机仍由 `configs/cameras/d405.yaml` 的 `wrist_urdf` 选择；夹爪由 `configs/grippers/standard.yaml` 或 `soft.yaml` 的 `assembly_urdf` 选择。两种夹爪均安装在原来的 `gripper_end`，不平移抓取TCP，也不改变相机外参。

`standard/standard.urdf` 保留SDK原夹指外形。`soft/soft.urdf` 提取用户提供模型中的柔性安装座、夹指及原金属滑块，包含视觉与碰撞网格；网格为米制、未受力外形，不模拟弯曲。4个STL均核对上游记录的SHA-256。原始STEP、转换记录、说明和CERN-OHL-W-2.0许可证保存在 `soft/upstream/`；用户原始URDF及导入范围记录在 `soft/source.urdf`、`soft/source.json`。

用户文件还包含本体质量/质心变化、未经本机验证的夹指惯性及右滑块71.5 mm上限。组合器仅替换左右夹指的视觉和碰撞形状，保留SDK原六轴、所有惯性、夹指关节与行程、`gripper_end`、TCP和相机挂载关系。两侧对称显示的滑块合计行程上限仍是90 mm；它不是柔性指尖的实测距离。动力学与硬件开合标定不随模型切换改变。

从仓库根目录导出独立URDF（仅模型操作）：

```bash
robot/.venv/bin/python robot/scripts/export_arm_model.py \
  --gripper-profile robot/configs/grippers/soft.yaml \
  --mount-height-mm 51 \
  --output work/arm-soft-table51.urdf
```

改为 `standard.yaml` 可切回标准夹爪；省略安装高度则保持本体基座为根坐标。缺少网格或输入已包含桌面安装变换时拒绝导出，避免残缺模型或重复抬高。

当前离线仿真 `work/urdf-inspector.4vdd7rd_/launch.sh` 预加载两套模型，默认柔性夹爪。在界面“夹爪装配”下拉框切换时保持关节姿态、滑块行程、51 mm安装高度及相机关系。柔性夹爪启用后关闭并禁用旧的20 mm示意延长层，避免重复加长。正式真机配置仍使用原控制模型；本次模型导入和切换没有驱动硬件。
