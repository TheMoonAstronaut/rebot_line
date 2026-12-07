# reBot 模型与打印资源入口

当前模型资产统一从本目录及同级 `../reBotArm_control_py/urdf/RS/` 读取。运行URDF使用相对网格路径，不依赖下载目录、`rebotarm_ros2`、ROS包索引或其他项目。`catalog.json` 列出入口，`runtime-manifest.json` 记录运行文件哈希，`source-manifest.json` 记录导入来源及原始文件哈希。

## 你现在看到的是哪个模型

离线查看器默认显示 **柔性夹爪 + D405 + 51 mm安装高度**：

**[完整虚拟模型 URDF](assemblies/ReBot_Arm_RS_soft_d405_table51.urdf)**

这个文件已包含机械臂、两侧柔性夹爪、D405支架和相机外壳的完整定义，可独立加载；它是生成结果，调整装配时应修改下方源文件再重新导出。

| 用途 | 正式源文件 |
| --- | --- |
| 原机械臂控制本体 | [ReBot_Arm_RS.urdf](../reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf) |
| 当前柔性夹爪定义 | [grippers/soft/soft.urdf](grippers/soft/soft.urdf) |
| 标准夹爪定义 | [grippers/standard/standard.urdf](grippers/standard/standard.urdf) |
| D405固定安装关系及外观 | [cameras/d405/d405.urdf](cameras/d405/d405.urdf) |
| 仅柔性外形的完整本体，用于几何检查 | [ReBot_Arm_RS_soft.urdf](assemblies/ReBot_Arm_RS_soft.urdf) |
| 标准夹爪+D405+51 mm完整模型 | [ReBot_Arm_RS_standard_d405_table51.urdf](assemblies/ReBot_Arm_RS_standard_d405_table51.urdf) |
| 51 mm安装的标准本体 | [ReBot_Arm_RS_table51.urdf](installations/ReBot_Arm_RS_table51.urdf) |

## 重新打印用的文件

| 零件 | 可编辑 STEP | 网格 |
| --- | --- | --- |
| **当前D405支架** | [D405_305_Mount.step](camera_mounts/D405_305_Mount/D405_305_Mount.step) | [STL](camera_mounts/D405_305_Mount/D405_305_Mount.stl) |
| D435/Gemini2共用支架 | [D435_Gemini2_Mount.step](camera_mounts/D435_Gemini2_Mount/D435_Gemini2_Mount.step) | [STL](camera_mounts/D435_Gemini2_Mount/D435_Gemini2_Mount.stl) |
| 柔性夹指 | [Soft_Gripper_Finger.step](grippers/soft/upstream/source/Soft_Gripper_Finger.step) | [左](grippers/soft/meshes/soft_gripper_left_finger.STL) / [右](grippers/soft/meshes/soft_gripper_right_finger.STL) |
| 柔性夹爪安装座 | [Soft_Gripper_Mount.step](grippers/soft/upstream/source/Soft_Gripper_Mount.step) | [左](grippers/soft/meshes/soft_gripper_left_mount.STL) / [右](grippers/soft/meshes/soft_gripper_right_mount.STL) |

两套相机支架STL的原始单位为mm，URDF使用 `scale="0.001 0.001 0.001"`；柔性夹爪四个STL已经是m，URDF不再缩放。柔性夹指是未受力网格，不能将显示行程当作实际指尖间距。

D405现有安装参数原样迁入，尚未因重新打印而重新标定。打印完成后的孔位、朝向和安装关系仍需核对，不能把资源迁移当作外参标定成功。

## 配置与导出

运行选择入口在仓库内：

- `robot/configs/cameras/d405.yaml` 的 `wrist_urdf` 指向本目录D405 URDF。
- `robot/configs/grippers/{soft,standard}.yaml` 的 `assembly_urdf` 指向本目录相应夹爪源文件。
- `robot/configs/arm_rs_soft.yaml` 保留原SDK控制本体，几何检查选择本目录不带相机/桌面根的柔性本体；它是明确的柔性配置入口，不自动使能设备。

从仓库根目录生成完整离线模型：

```bash
robot/.venv/bin/python robot/scripts/export_arm_model.py \
  --gripper-profile robot/configs/grippers/soft.yaml \
  --camera-profile robot/configs/cameras/d405.yaml \
  --mount-height-mm 51 \
  --output sdk/model_assets/assemblies/ReBot_Arm_RS_soft_d405_table51.urdf
```

省略 `--camera-profile` 可导出只有本体与夹爪的模型；省略安装高度则以原基座为根。新增相机只是固定无质量的装配，保留原关节、惯性、TCP及D405光学变换。完整查看模型不直接替换SDK控制本体URDF。

## 来源与历史文件

柔性夹爪来自用户提供的 `ReBot_Arm_RS_soft_gripper.urdf` 及资源，四个柔性STL与既有导入记录哈希一致。运行装配仅采用夹指/安装座外观与碰撞形状，保留本机SDK的原关节、惯性和TCP。用户提供的原始完整文件及依赖位于 [upstream/user_soft_gripper](upstream/user_soft_gripper/)，不作为运行默认模型。

`upstream/rebot_visual_grasp/`、`upstream/realsense/` 是原始装配与厂家描述快照，可能保留原 `package://` 写法，仅供追溯，不作为运行入口。D435i外壳及Gemini2/D435i历史装配输入已归档；当前启用的腕部相机仍为D405。顶部Gemini336/305采集配置不使用机械臂安装URDF。相关许可证随资源保留。

`robot/models/gripper_assemblies/` 和 `robot/models/wrist_assemblies/` 的旧文件仅用于历史记录兼容。当前配置和查看器均从SDK加载；后续维护请以本页列出的SDK源文件为准。
