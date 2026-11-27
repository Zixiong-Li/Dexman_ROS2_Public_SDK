#!/usr/bin/env python3
"""URDF rpy → 示教器 rpy → intrinsic rpy → axis-angle.

Dexman 左右臂示教器安装姿态相对 URDF 都是 yaw + 90°（工程师实测）。
轴角必须从「示教器 rpy」来，不能从 URDF 原样来：否则重力在基座 XY
上差 90°，电机会报负载与理论值不一致。

    URDF / Diana rpy2Axis:  R = Rz(yaw)·Ry(pitch)·Rx(roll)   # scipy 小写 xyz
    intrinsic XYZ:          R = Rx(rx)·Ry(ry)·Rz(rz)         # scipy 大写 XYZ
"""

from __future__ import annotations

import argparse
import math
import sys
import warnings

from scipy.spatial.transform import Rotation

_EPS = 1e-12

DEFAULT_YAW_OFFSET_DEG = 0.0


def convert(
    roll: float,
    pitch: float,
    yaw: float,
    *,
    degrees: bool,
    yaw_offset_deg: float = DEFAULT_YAW_OFFSET_DEG,
) -> dict:
    if degrees:
        urdf_deg = (float(roll), float(pitch), float(yaw))
    else:
        urdf_deg = tuple(math.degrees(c) for c in (roll, pitch, yaw))
    urdf_rad = tuple(math.radians(c) for c in urdf_deg)
    pendant_deg = (urdf_deg[0], urdf_deg[1], urdf_deg[2] + yaw_offset_deg)
    pendant_rad = tuple(math.radians(c) for c in pendant_deg)

    rot = Rotation.from_euler("xyz", pendant_deg, degrees=True)
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected")
        intrinsic_rad = tuple(float(c) for c in rot.as_euler("XYZ", degrees=False))
    intrinsic_deg = tuple(math.degrees(c) for c in intrinsic_rad)

    rotvec = rot.as_rotvec()
    angle = float(math.sqrt(float(rotvec @ rotvec)))
    if angle < _EPS:
        axis = (1.0, 0.0, 0.0)
        rotvec = (0.0, 0.0, 0.0)
        angle = 0.0
    else:
        axis = tuple(float(c) / angle for c in rotvec)
        rotvec = tuple(float(c) for c in rotvec)

    return {
        "urdf_deg": urdf_deg,
        "urdf_rad": urdf_rad,
        "pendant_deg": pendant_deg,
        "pendant_rad": pendant_rad,
        "yaw_offset_deg": yaw_offset_deg,
        "intrinsic_deg": intrinsic_deg,
        "intrinsic_rad": intrinsic_rad,
        "rotvec_rad": rotvec,
        "rotvec_deg": tuple(math.degrees(c) for c in rotvec),
        "axis": axis,
        "angle_rad": angle,
        "angle_deg": math.degrees(angle),
    }


def format_vec(values, spec: str = ".6f") -> str:
    return ", ".join(format(v, spec) for v in values)


def print_result(
    roll: float,
    pitch: float,
    yaw: float,
    *,
    degrees: bool,
    yaw_offset_deg: float,
) -> None:
    unit = "deg" if degrees else "rad"
    out = convert(roll, pitch, yaw, degrees=degrees, yaw_offset_deg=yaw_offset_deg)

    print()
    print(f"  输入 URDF rpy           ({unit}) :  roll={roll:.6f}  pitch={pitch:.6f}  yaw={yaw:.6f}")
    print(f"  URDF rpy                (deg) :  {format_vec(out['urdf_deg'])}")
    print(f"  示教器 rpy              (rad) :  {format_vec(out['pendant_rad'])}")
    print(f"  示教器 rpy  (yaw{out['yaw_offset_deg']:+.0f}°) (deg) :  {format_vec(out['pendant_deg'])}")
    print(f"  intrinsic rpy           (deg) :  {format_vec(out['intrinsic_deg'])}")
    print(f"  intrinsic rpy           (rad) :  {format_vec(out['intrinsic_rad'])}")
    print(f"  轴角 (x, y, z)          (deg) :  {format_vec(out['rotvec_deg'])}")
    print(f"  轴角 (x, y, z)          (rad) :  {format_vec(out['rotvec_rad'])}   ← setGravAxis")
    print(f"  旋转角度                (deg) :  {out['angle_deg']:.6f}")
    print(f"  旋转轴 (单位向量)             :  [{format_vec(out['axis'])}]")
    print()
    print(f" 请在示教器中填入轴角参数 :  {format_vec(out['rotvec_deg'])}")
    print()


def parse_three_floats(tokens: list[str]) -> tuple[float, float, float] | None:
    if len(tokens) != 3:
        return None
    try:
        return float(tokens[0]), float(tokens[1]), float(tokens[2])
    except ValueError:
        return None


def tokenize(line: str) -> list[str]:
    return line.replace(",", " ").split()


def print_banner(degrees: bool, yaw_offset_deg: float) -> None:
    unit = "度 (deg)" if degrees else "弧度 (rad)"
    print("=" * 64)
    print("  URDF rpy → 示教器 rpy (yaw{:+.0f}°) → intrinsic rpy → 轴角".format(yaw_offset_deg))
    print("  输入 : URDF roll pitch yaw（desktop.urdf.xacro 原样）")
    print("  示教器 rpy = (roll, pitch, yaw{:+.0f}°)，与工程师安装姿态一致".format(yaw_offset_deg))
    print(f"  单位 : {unit}")
    print("-" * 64)
    print("  三个数字           转换")
    print("  d / r              切换 度 / 弧度")
    print("  yaw 90 / yaw 0     示教器 yaw 偏移（默认 90）")
    print("  h                  帮助")
    print("  q                  退出")
    print("  例: r -1.04919817121 -0.698280688524 -0.372433749971  左臂 URDF")
    print("      r  1.05214067504 -0.692711003581  0.362864230278  右臂 URDF")
    print("=" * 64)


def interactive(degrees: bool, yaw_offset_deg: float) -> int:
    print_banner(degrees, yaw_offset_deg)
    while True:
        try:
            line = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        if not line:
            continue

        tokens = tokenize(line)
        cmd = tokens[0].lower()

        if cmd in {"q", "quit", "exit"}:
            return 0
        if cmd in {"h", "help", "?"}:
            print_banner(degrees, yaw_offset_deg)
            continue
        if cmd == "yaw" and len(tokens) >= 2:
            try:
                yaw_offset_deg = float(tokens[1])
            except ValueError:
                print("  用法: yaw 90   或  yaw 0")
                continue
            print(f"  示教器 yaw 偏移 → {yaw_offset_deg:g}°")
            continue
        if cmd in {"d", "deg", "degree", "degrees"}:
            if len(tokens) == 1:
                degrees = True
                print("  单位 → 度 (deg)")
                continue
            values = parse_three_floats(tokens[1:])
            if values is None:
                print("  用法: d roll pitch yaw")
                continue
            print_result(*values, degrees=True, yaw_offset_deg=yaw_offset_deg)
            continue
        if cmd in {"r", "rad", "radian", "radians"}:
            if len(tokens) == 1:
                degrees = False
                print("  单位 → 弧度 (rad)")
                continue
            values = parse_three_floats(tokens[1:])
            if values is None:
                print("  用法: r roll pitch yaw")
                continue
            print_result(*values, degrees=False, yaw_offset_deg=yaw_offset_deg)
            continue

        values = parse_three_floats(tokens)
        if values is None:
            print("  无法解析。请输入三个数字 roll pitch yaw，或 h 查看帮助。")
            continue
        print_result(*values, degrees=degrees, yaw_offset_deg=yaw_offset_deg)


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "URDF rpy 经示教器 yaw 偏移后转 intrinsic rpy 再转轴角。"
            "无参数进入交互。"
        ),
    )
    parser.add_argument(
        "angles",
        nargs="*",
        type=float,
        help="URDF roll pitch yaw（默认单位为度）",
    )
    unit = parser.add_mutually_exclusive_group()
    unit.add_argument("--deg", action="store_true", help="输入为度（默认）")
    unit.add_argument("--rad", action="store_true", help="输入为弧度")
    parser.add_argument(
        "--yaw-offset",
        type=float,
        default=DEFAULT_YAW_OFFSET_DEG,
        help="示教器相对 URDF 的 yaw 偏移（度），默认 90",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    degrees = not args.rad
    if args.angles:
        if len(args.angles) != 3:
            print("需要恰好三个角度: roll pitch yaw", file=sys.stderr)
            return 2
        print_result(*args.angles, degrees=degrees, yaw_offset_deg=args.yaw_offset)
        return 0
    return interactive(degrees=degrees, yaw_offset_deg=args.yaw_offset)


if __name__ == "__main__":
    sys.exit(main())
