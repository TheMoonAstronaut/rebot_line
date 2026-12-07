# 当前柔性夹爪

运行定义：**`soft.urdf`**。这是左右夹指装配片段，完整机械臂模型见 `../../assemblies/ReBot_Arm_RS_soft_d405_table51.urdf`。

四个实际引用的柔性网格均位于 `meshes/`：

- `soft_gripper_left_mount.STL`、`soft_gripper_right_mount.STL`：柔性夹爪安装座。
- `soft_gripper_left_finger.STL`、`soft_gripper_right_finger.STL`：柔性夹指。

打印/编辑源文件在 `upstream/source/Soft_Gripper_{Mount,Finger}.step`。网格单位为m、未受力；两侧原金属滑块仍引用SDK机械臂包内的 `cnc_{left,right}.STL`。

这些文件来自用户之前提供的柔性夹爪资源，迁移前后四个STL哈希完全一致。本次没有替换成另一套夹指，没有重新解释TCP或夹爪动力学。`upstream/original-input.urdf` 是原始输入快照，运行入口请使用本目录的 `soft.urdf` 或SDK生成的完整装配。
