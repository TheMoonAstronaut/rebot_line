"""Export an arm + interchangeable jaw model; does not connect to devices."""
import argparse
from pathlib import Path

from rebot_line_robot.model_assembly import export_arm_model


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm-urdf', type=Path, default=root / 'sdk/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf')
    parser.add_argument('--gripper-profile', required=True, type=Path)
    parser.add_argument('--mount-height-mm', type=float, default=0.)
    parser.add_argument('--camera-profile', type=Path, help='append the fixed wrist camera and its local meshes')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    print(export_arm_model(args.arm_urdf, args.gripper_profile, args.output,
                           mount_height_m=args.mount_height_mm / 1000,
                           camera_profile_path=args.camera_profile))


if __name__ == '__main__':
    main()
