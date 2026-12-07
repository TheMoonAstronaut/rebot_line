# reBot SDK入口

- **[模型、相机支架和夹爪打印资源](model_assets/README.md)**：当前完整装配URDF、可编辑STEP、STL、配置入口及来源清单。
- `reBotArm_control_py/`：机械臂控制SDK及原本体URDF；模型资源迁移不改变其控制模型。
- `lerobot/`：已迁入的示教/遥操作代码，使用约束见其 `MIGRATION.md` 和项目示教Skill。

当前离线完整模型：`model_assets/assemblies/ReBot_Arm_RS_soft_d405_table51.urdf`。

## 新检出所需的外部依赖

本仓库包含装配资源和示教源码。机械臂规划还使用独立的控制 SDK 和 WRC。以本仓库根目录为当前目录，将控制 SDK 放在 `sdk/reBotArm_control_py`，WRC 放在同级的 `../wrc`。已有安装时检查其版本和下表路径。

| 依赖 | 现场复测使用的提交 | 路径 |
| --- | --- | --- |
| [Seeed reBotArm_control_py](https://github.com/Seeed-Projects/reBotArm_control_py) | `131dcf2c252802be54903e3f14c3222e16ce4125` | `sdk/reBotArm_control_py` |
| [WRC](https://github.com/TheMoonAstronaut/wrc) | `723121ffabe1371e55c3c62d38d6d717cc8db7ce` | `../wrc` |

用 [机器人软件安装](../robot/README.md#离线识别)准备 Python 环境、所需相机/CAN/运动学依赖和视觉权重。供离线测试使用的模块路径为 `PYTHONPATH="$PWD/sdk/reBotArm_control_py:$PWD/../wrc/src"`。
