# RS 柔性夹爪模型

网页默认夹爪已替换为 [Yang-Ci/reBot-DevArm 的柔性夹爪套装](https://github.com/Yang-Ci/reBot-DevArm/tree/f33fa5feb56ef16ee292ff6db28d9aff9e1d8d0c/hardware/reBot_B601_DM/3D_Printed_Parts/Soft_Gripper)。上游说明该套装由 RS、DM 共用。原始 STEP 保存在 `source/`，来源、校验值及变换记录在 `source.json`，许可证见 `LICENSE.txt`（CERN-OHL-W-2.0）。2026-12-02 转换为米制 STL 并适配项目现有的左右滑块坐标，零件形状未修改。

`ReBot_Arm_RS_visual.urdf` 的左右夹指均由原有金属滑块/齿条、新安装座、新柔性夹指组成。安装座后面四孔与原金属件的 15 × 10 mm 孔阵列对齐；夹指的三孔与安装座的 20 × 14 mm 孔阵列对齐。右侧沿夹指局部 Z 轴旋转 180°，保留两侧原有滑动关节及网页开合映射。STL 已转换为米，不需要额外缩放。

模型显示未受力形状；不模拟柔性材料弯曲。滑块零行程时，名义指尖最小间隙约 3.72 mm；开合百分比表示已有指令映射，不是实测指尖间距。装配和相机支架间隙尚未实机验证。控制用 URDF 中的质量、惯量和负载仍为原有实测/估算值，不能用本次外观替换推断新夹爪的重力参数。

实物换装后需重新测量 J7 开合角度（`tools/gripper_j7_calibrate.py`，结果写入 `config/grasp.yaml`），并核对新夹指包络与相机支架、桌面的间隙。本次未改动真机角度、速度或控制参数。

从源文件重新生成网格：

```bash
uv run --no-project --with cadquery==2.5.2 python models/soft_gripper/source/build_meshes.py
```

转换时校验七组安装孔位置，导出左右安装座和夹指四份网格到 `assets/robot/description/meshes_rs/`。CAD 依赖只用于离线生成，网页运行无需安装。
