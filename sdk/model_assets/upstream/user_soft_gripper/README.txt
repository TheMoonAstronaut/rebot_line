reBot B601-RS 柔性夹爪 URDF

打开 urdf/ReBot_Arm_RS_soft_gripper.urdf。
网格全部使用相对路径 ../meshes_rs/，请保留目录结构。
夹爪已替换为 Yang-Ci/reBot-DevArm 的柔性夹爪安装座和夹指。
保留原有金属滑块、两侧滑动关节及机械臂关节。

这是网页可视化模型，显示柔性夹爪未受力形状，不模拟弯曲。
质量、惯量为原模型参数，未按新夹爪重新测量，不可视为新夹爪动力学标定。
相机模型由网页独立挂载，本 URDF 不包含相机和支架。
实物换装后需要重新标定 J7 开合范围并核对安装间隙。

机械臂模型来源：Yang-Ci/ReBot_Arm_DigitalTwin_RS
提交：68ff6e45701ebee5d580066260700f907457423f
柔性夹爪来源：https://github.com/Yang-Ci/reBot-DevArm
提交：f33fa5feb56ef16ee292ff6db28d9aff9e1d8d0c
柔性夹爪许可证：CERN-OHL-W-2.0，见 soft_gripper_source/LICENSE.txt。
柔性夹爪原始 STEP、转换记录及说明见 soft_gripper_source/。
机械臂原模型源仓库未找到明确许可证；再分发前请确认授权。
