# D405装配

`d405.urdf` 是运行使用的固定坐标链，同时包含支架及D405外壳visual。

- 支架打印文件：`../../camera_mounts/D405_305_Mount/D405_305_Mount.step`。
- 支架网格：同目录STL，单位mm，URDF缩放0.001。
- D405外壳：`meshes/d405.stl`，来自本地RealSense描述快照，许可证见 `../../licenses/`。
- 坐标链：`gripper_end → camera_mount_link → camera_bottom_screw_frame → camera_link → camera_color_optical_frame`。

本次只迁移引用并加入外观，原有光学变换未改变。重装支架后应核对实际安装，不自动复用“外参已验收”的结论。
