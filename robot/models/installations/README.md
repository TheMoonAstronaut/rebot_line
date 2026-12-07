> 当前完整查看模型生成于 [`sdk/model_assets/assemblies`](../../../sdk/model_assets/README.md)，51 mm安装本体也位于SDK。此目录的旧文件保留用于历史对照。

# 同步带安装模型

当前使用 `ReBot_Arm_RS_table51.urdf`，是完整RS本体的安装版本，供离线仿真使用。它保留SDK本体关节、惯性和视觉/碰撞网格，通过固定关节 `table_to_base` 定义：

```text
table_surface → base_link: xyz = (0, 0, 0.051) m, rpy = (0, 0, 0)
```

桌面为 `table_surface` 的 Z=0，基座安装面高出51 mm。用户实测并确认大矩形底板上表面距桌面61 mm，模型底板厚10 mm，因此安装底面为61−10=51 mm；不是将61 mm直接用于根变换。这是安装高度，不是夹爪TCP补偿。网格使用相对路径引用SDK原文件。若本体模型更新，需要同步重新生成并复核此安装版本。旧 `ReBot_Arm_RS_table48.urdf` 保留用于历史对照。

离线查看器 `work/urdf-inspector.4vdd7rd_/launch.sh` 使用同样的51 mm固定安装变换，并按所选夹爪生成 `sdk/model_assets/assemblies/ReBot_Arm_RS_{standard,soft}_d405_table51.urdf`，界面同时显示基座坐标和桌面坐标。夹爪可在标准/柔性装配之间切换，见[夹爪说明](../gripper_assemblies/README.md)。历史规划点原本属于 `base_link`，显示时也随基座安装变换转换。

正式控制配置 `robot/configs/arm_rs.yaml` 仍加载SDK原本体URDF；SDK原生FK/IK可能按URDF根坐标计算，不能只替换根坐标而不核对调用方。现有基座坐标抓放点保持原定义。51 mm安装对应桌面高度在基座坐标Z=-0.051 m；本轮仅在独立离线回放WRC配置使用该值，未覆盖全局控制配置，不能再次叠加旧的约50 mm补偿。

48→51 mm验证覆盖四个姿态、27个柔性装配视觉部件：桌面坐标仅Z增加3 mm，基座相对末端/相机、关节限位及重力矩保持一致。两组同帧正式回放的基座抓点、IK和间隙结果完全相同；3 mm高度修正不能自动补偿此前横向/深度偏差。记录：`work/mount51-20261203/geometry-validation.json`、`grasp-impact.json`。原48 mm历史验证在 `work/mount48.vt6ckxoz/validation.json`。本轮未连接或驱动硬件。
