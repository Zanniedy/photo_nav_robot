"""命令行同源存图工具（与手机网关 1004 SAVE_MAP 共享 MapStore 原子打包逻辑）。

用法示例（笔记本 + 板载建图测试期，无需打开手机 App）：
  ros2 run robot_remote save_map_cli lab_floor1 --home 0.0 0.0 0.0
  ros2 run robot_remote save_map_cli lab_floor1 --skip-service --staging-dir ~/max_robot/maps/_staging
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import sys
from typing import Callable, Sequence

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from robot_remote.map_store import MapStore, SliceConfig


def _call_ros_save_service(target_dir: Path, timeout_s: float = 30.0) -> tuple[bool, str]:
    del target_dir
    owns = False
    if not rclpy.ok():
        rclpy.init()
        owns = True
    node = Node('save_map_cli_node')
    try:
        client = node.create_client(Trigger, '/zhao_lio/backend/save_map')
        if not client.wait_for_service(timeout_sec=5.0):
            return False, '/zhao_lio/backend/save_map 服务未在线（请确认 mapping_session 已启动）'
        fut = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
        if not fut.done():
            return False, '等待 /zhao_lio/backend/save_map 响应超时'
        res = fut.result()
        return bool(res.success), str(res.message)
    finally:
        node.destroy_node()
        if owns and rclpy.ok():
            rclpy.try_shutdown()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='save_map_cli',
        description='调用 Zhao-LIO save_map 并原子生成 3D+2D 地图包与 points.json',
    )
    parser.add_argument('map_name', help='保存后的地图目录名（仅限字母数字、下划线、短横线）')
    parser.add_argument(
        '--maps-root',
        default='~/max_robot/maps',
        help='地图仓库根目录（默认 ~/max_robot/maps）',
    )
    parser.add_argument(
        '--staging-dir',
        default='',
        help='建图会话输出临时目录（默认 <maps-root>/_staging）',
    )
    parser.add_argument(
        '--skip-service',
        action='store_true',
        help='跳过调用 /zhao_lio/backend/save_map，直接打包已有 staging 目录文件',
    )
    parser.add_argument(
        '--home',
        nargs=3,
        type=float,
        metavar=('X', 'Y', 'YAW'),
        help='可选设置地图返航点/重定位初值 home 坐标 (m, m, rad)',
    )
    parser.add_argument(
        '--point',
        action='append',
        nargs=4,
        metavar=('NAME', 'X', 'Y', 'YAW'),
        default=[],
        help='可选追加业务点位（可重复多次）',
    )
    parser.add_argument('--resolution', type=float, default=0.05, help='2D 栅格分辨率 (m)')
    parser.add_argument('--ground-z', type=float, default=0.0, help='地面基准高度 (m)')
    parser.add_argument('--z-min', type=float, default=0.18, help='切片最低相对高度 (m)')
    parser.add_argument('--z-max', type=float, default=1.40, help='切片最高相对高度 (m)')
    return parser


def main(
    argv: Sequence[str] | None = None,
    *,
    save_service_caller: Callable[[Path], tuple[bool, str]] | None = None,
) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else None)
    slice_cfg = SliceConfig(
        ground_z=float(args.ground_z),
        z_min=float(args.z_min),
        z_max=float(args.z_max),
        resolution=float(args.resolution),
    )
    store = MapStore(args.maps_root, slice_cfg=slice_cfg)
    ext_staging = (
        Path(os.path.expanduser(args.staging_dir)).resolve()
        if args.staging_dir
        else store.staging_dir
    )

    if not args.skip_service:
        caller = save_service_caller or _call_ros_save_service
        ok, msg = caller(ext_staging)
        if not ok:
            print(f'[save_map_cli] ERROR: 保存 3D 地图包失败: {msg}', file=sys.stderr)
            return 1

    if ext_staging != store.staging_dir:
        store.reset_staging()
        for req_file in ('keyframes.txt', 'clouds.bin', 'map.pcd'):
            src = ext_staging / req_file
            if not src.is_file():
                print(f'[save_map_cli] ERROR: 缺少 {src}', file=sys.stderr)
                return 2
            shutil.copy2(src, store.staging_dir / req_file)

    store.clear_draft()
    for raw_name, rx, ry, ryaw in args.point:
        store.record_draft_point(str(raw_name), float(rx), float(ry), float(ryaw))
    if args.home is not None:
        hx, hy, hyaw = args.home
        store.set_draft_home(pose=(float(hx), float(hy), float(hyaw)))

    summary = store.finalize_staging_map(args.map_name)
    print(json.dumps(summary, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
