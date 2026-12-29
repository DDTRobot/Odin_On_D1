#!/usr/bin/env python3
"""Start the ONS2 web console. Source the ROS 1 or ROS 2 environment first."""

import argparse
import os
import threading

from web_console.hub import MonitorStateHub
from web_console.live_grid import DEFAULT_RESOLUTION, LiveGrid
from web_console.safety import StallDetector
from web_console.runtime import RobotRuntime
from web_console.server import make_server
from web_console.ws_server import LiveMapWebSocketServer


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="ONS2 web console: map, control, safety, camera and intercom")
    parser.add_argument("--robot", choices=["d1", "sw01"], default=os.environ.get("ONS2_ROBOT", "sw01"))
    parser.add_argument("--chassis-namespace", default=None, help="D1 chassis namespace; match the real controller")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=18090, help="HTTP + HTTPS share this port")
    parser.add_argument("--no-tls", action="store_true", help="Disable the HTTPS side of the port")
    parser.add_argument("--map-topic", default="/map")
    parser.add_argument("--map-frame", default=None)
    parser.add_argument("--mapping-map-frame", default=None,
                        help="Frame used for the persistent live 2D grid")
    parser.add_argument("--base-frame", default=None)
    parser.add_argument("--pose-hz", type=float, default=10.0)
    parser.add_argument("--odom-topic", default=None)
    parser.add_argument("--cmd-vel-topic", default=None)
    parser.add_argument("--image-topic", default=None)
    parser.add_argument("--cloud-topic", default=None, help="PointCloud2 topic used for live 2D mapping")
    parser.add_argument("--height-frame", default=None,
                        help="Frame in which min/max height filtering is evaluated")
    parser.add_argument("--min-height", type=float, default=None)
    parser.add_argument("--max-height", type=float, default=None)
    parser.add_argument("--range-min", type=float, default=0.05)
    parser.add_argument("--range-max", type=float, default=30.0)
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION)
    parser.add_argument("--initial-size-m", type=float, default=20.0)
    parser.add_argument("--max-cells", type=int, default=4_000_000,
                        help="Budget for allocated live-map tile cells (rounded down to whole tiles)")
    parser.add_argument("--mapping-hz", type=float, default=5.0)
    parser.add_argument("--live-map-topic", default="/web_console/live_map",
                        help="ROS OccupancyGrid topic for the bounded live-map preview")
    parser.add_argument("--ws-port", type=int, default=None,
                        help="Live-map WebSocket port (default: HTTP port + 1)")
    parser.add_argument("--stall-window-sec", type=float, default=30.0)
    parser.add_argument("--stall-radius-m", type=float, default=0.20)
    parser.add_argument("--ros-version", choices=["1", "2"], default=os.environ.get("ROS_VERSION"))
    return parser.parse_args(argv)


def _ensure_fastdds_large_shm(runtime=None):
    if os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        return
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    runtime = runtime or RobotRuntime.resolve(repo_root)
    candidate = os.path.join(repo_root, runtime.workspace, "src", "map_planner", "config", "odin_cloud_filter_fastdds.xml")
    if os.path.isfile(candidate):
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = candidate


def main():
    args = parse_args()
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    runtime = RobotRuntime.resolve(repo_root, args.robot, args.chassis_namespace)
    for key in ('map_frame', 'base_frame', 'odom_topic', 'cmd_vel_topic', 'image_topic',
                'cloud_topic', 'min_height', 'max_height'):
        if getattr(args, key) is None:
            setattr(args, key, getattr(runtime, key))
    if args.mapping_map_frame is None:
        args.mapping_map_frame = runtime.mapping_map_frame
    if args.height_frame is None:
        args.height_frame = runtime.mapping_height_frame
    if args.min_height > args.max_height:
        raise ValueError("--min-height must not exceed --max-height")
    if args.mapping_hz <= 0:
        raise ValueError("--mapping-hz must be positive")
    os.environ["ROS_DOMAIN_ID"] = runtime.domain
    ros_version = args.ros_version or "2"
    if runtime.robot == 'd1' and os.environ.get("ROS_DISTRO", "humble") != "humble":
        raise ValueError("Please source ddt_ws/setup.bash (ROS 2 Humble) before starting the D1 console")
    if runtime.robot == 'd1' and ros_version != '2':
        raise ValueError('D1 web console requires ROS 2 Humble')
    if ros_version == "1":
        from web_console import ros1_adapter as adapter
    else:
        _ensure_fastdds_large_shm(runtime)
        from web_console import ros2_adapter as adapter
    live_grid = LiveGrid(
        resolution=args.resolution,
        initial_size_m=args.initial_size_m,
        max_cells=args.max_cells,
        min_height=args.min_height,
        max_height=args.max_height,
        min_range=args.range_min,
        max_range=args.range_max,
        cloud_topic=args.cloud_topic,
        height_frame=args.height_frame,
        map_frame=args.mapping_map_frame,
    )
    hub = MonitorStateHub(
        runtime=runtime,
        stall_detector=StallDetector(window_sec=args.stall_window_sec,
                                     stall_radius_m=args.stall_radius_m),
        live_grid=live_grid,
    )
    server = make_server(args.host, args.port, hub, enable_tls=not args.no_tls)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    ws_port = args.ws_port
    if ws_port is None:
        ws_port = args.port + 1 if args.port else 0
    ws_server = LiveMapWebSocketServer(
        hub,
        host=args.host,
        port=ws_port,
        path="/ws",
        ssl_context=server.ssl_context,
    )
    try:
        ws_server.start()
    except Exception as exc:
        print("Live-map WebSocket unavailable: {}".format(exc), flush=True)
    has_tls = server.ssl_context is not None
    scheme = "https" if has_tls else "http"
    print("ONS2 web console: {}://{}:{} (ROS {})".format(scheme, args.host, args.port, ros_version), flush=True)
    if ws_server._server is not None:
        print("Live map WebSocket: {}://{}:{}{}".format(
            ws_server.scheme, args.host, ws_server.port, ws_server.path), flush=True)
    try:
        adapter.run(args, hub)
    except KeyboardInterrupt:
        pass
    finally:
        ws_server.stop()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
