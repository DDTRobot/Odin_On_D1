"""Aggregates pose, map, safety, camera, intercom, mission and control state for the HTTP API."""

import json
import os
import threading
import time
from array import array
from typing import Callable, Optional

from web_console.odin_launch import OdinLauncher
from web_console.pcd_workflow import PcdWorkflow
from web_console.pair_capture import PairCapture
from web_console.camera import OnDemandImageGate
from web_console.core import ConsoleState, load_pgm_yaml
from web_console.intercom import AudioIntercom
from web_console.live_grid import LiveGrid
from web_console.map_editor import edit_grid
from web_console.mission import MissionController
from web_console.recorder import HEAVY_TYPES, BagRecorder
from web_console.safety import StallDetector
from web_console.stack import NavStack
from web_console.runtime import RobotRuntime
from web_console.teleop import NavigationAndTeleopController

API_VERSION = 3
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


class MonitorStateHub:
    """Central thread-safe state hub shared between ROS callbacks and the HTTP server."""

    def __init__(self, stall_detector: Optional[StallDetector] = None,
                 intercom: Optional[AudioIntercom] = None, runtime: Optional[RobotRuntime] = None,
                 live_grid: Optional[LiveGrid] = None):
        self.runtime = runtime or RobotRuntime.resolve(REPO_ROOT)
        self.console = ConsoleState()
        self.stall = stall_detector or StallDetector()
        self.camera = OnDemandImageGate(subscribe_fn=lambda: None, unsubscribe_fn=lambda: None, default_fps=8.0)
        self.intercom = intercom or AudioIntercom()
        self.nav = NavigationAndTeleopController(require_chassis_gate=self.runtime.robot == "d1")
        self.mission = MissionController()
        self.stack = NavStack(repo_root=self.runtime.repo_root, runtime=self.runtime)
        self._operation_lock = threading.Lock()
        self.odin = OdinLauncher(self.runtime)
        self.pcd = PcdWorkflow(self.runtime)
        self.pair_capture = PairCapture(self.runtime)
        self.recorder = BagRecorder(bag_root=self.runtime.bag_root, repo_root=self.runtime.repo_root, runtime=self.runtime)
        self.live_grid = live_grid or LiveGrid(
            min_height=self.runtime.min_height,
            max_height=self.runtime.max_height,
            cloud_topic=self.runtime.cloud_topic,
            height_frame=self.runtime.mapping_height_frame,
            map_frame=self.runtime.mapping_map_frame,
        )
        self._list_topics: Callable[[], dict] = lambda: {}
        self._lock = threading.Lock()
        self.system_health: Optional[dict] = None
        self._websocket_info: Optional[dict] = None
        self.started_at = time.time()
        self._ros_bound = False
        self._last_disk_map_check = 0.0
        self._loaded_disk_yaml: Optional[str] = None

    def pcd_command(self, req):
        with self._operation_lock:
            if req.get('action') in ('capture', 'convert'):
                self._check_odin_idle()
            return self.pcd.command(req.get('action'), req.get('name'), req.get('output'))

    def start_recording(self, req):
        with self._operation_lock:
            self._pcd_idle()
            return self.recorder.start(req.get("topics"), name=req.get("name", ""), topic_types=self.topic_types())

    def _pcd_idle(self):
        if self.pcd.status()['active']:
            raise ValueError('请等待 PCD 采集或转换结束')

    def _check_odin_idle(self):
        self._pcd_idle()
        status = self.stack.status()
        control = self.nav.get_status()
        if (status['session_active'] or (status['job'] and status['job']['running'])
                or self.pair_capture.status()['active'] or self.live_grid.status()['enabled']
                or control['teleop_active'] or control['chassis_enabled'] is True
                or self.recorder.status()['active']):
            raise ValueError('请先结束建图、停止导航与录包，并退出手控或底盘使能')

    def start_odin(self):
        with self._operation_lock:
            self._check_odin_idle()
            return self.odin.start()

    def stop_odin(self):
        with self._operation_lock:
            self._check_odin_idle()
            return self.odin.stop()

    def start_pair_capture(self, name):
        with self._operation_lock:
            self._pcd_idle()
            status = self.stack.status()
            if status['session_active'] or (status['job'] and status['job']['running']):
                raise ValueError('请先停止导航栈并等启动/停止操作完成')
            if (self.odin.stopping or self.odin.external_shutdown) and self.odin.status()['state'] in ('stopping', 'stop_timeout'):
                raise ValueError('Odin1 驱动正在停止，请等待')
            return self.pair_capture.start(name)

    def edit_saved_grid(self, req, save=False):
        with self._operation_lock:
            def check_idle():
                self._pcd_idle()
                status = self.stack.status()
                if (status['session_active'] or (status['job'] and status['job']['running'])
                        or self.pair_capture.status()['active'] or self.live_grid.status()['enabled']):
                    raise ValueError('请先结束建图或停止导航栈，再保存地图')
            result = edit_grid(self.stack.maps_dir, req, save=save, check_idle=check_idle)
            if save:
                self._loaded_disk_yaml = None
            return result

    def start_navigation(self, *args, **kwargs):
        with self._operation_lock:
            self._pcd_idle()
            if self.pair_capture.status()['active']:
                raise ValueError('双地图采集未结束，不能启动导航')
            if (self.odin.stopping or self.odin.external_shutdown) and self.odin.status()['state'] in ('stopping', 'stop_timeout'):
                raise ValueError('Odin1 驱动正在停止，请等待')
            return self.stack.start(*args, **kwargs)

    def bind(self, call_trigger: Callable, publish_cmd_vel: Callable, publish_neupan_stop: Callable,
             publish_estop: Callable, subscribe_image: Callable, unsubscribe_image: Callable,
             start_mission: Callable, list_topics: Optional[Callable] = None,
             set_chassis_enabled: Optional[Callable] = None) -> None:
        if list_topics is not None:
            self._list_topics = list_topics
            self._ros_bound = True
        self.camera._subscribe_fn = subscribe_image
        self.camera._unsubscribe_fn = unsubscribe_image
        self.nav._set_chassis_enabled_fn = set_chassis_enabled
        self.nav._call_service_fn = call_trigger
        self.nav._publish_cmd_vel_fn = publish_cmd_vel
        self.nav._publish_neupan_stop_fn = publish_neupan_stop
        self.nav._publish_estop_fn = publish_estop
        def motion_allowed():
            status = self.nav.get_status()
            return (not status['estop_locked'] and not status['teleop_active']
                    and status['chassis_enabled'] is True)

        def checked_start(*args):
            if self.runtime.robot == 'd1' and not motion_allowed():
                return False, 'D1 桥未允许非零指令、软件停止锁定或手控仍在接管；拒绝下发任务', ''
            return start_mission(*args)

        def checked_trigger(name):
            if self.runtime.robot == 'd1' and name == '/waypoint_manager/return_home' and not motion_allowed():
                return False, '请先解除软件停止并退出手控，再返回起点'
            return call_trigger(name)

        self.mission.bind(checked_start, checked_trigger)

    def topic_types(self) -> dict:
        return {name: list(types) for name, types in self._list_topics().items()}

    def set_websocket_info(self, info: Optional[dict]) -> None:
        with self._lock:
            self._websocket_info = dict(info) if info else None

    def websocket_info(self) -> Optional[dict]:
        with self._lock:
            return dict(self._websocket_info) if self._websocket_info else None

    def set_live_mapping(self, enabled, clear=False) -> dict:
        with self._operation_lock:
            if enabled:
                self._pcd_idle()
            if not self.live_grid.status()["available"]:
                raise ValueError("实时建图不可用：ROS 2 点云订阅尚未绑定")
            status = self.live_grid.set_enabled(bool(enabled), clear=bool(clear))
            if clear:
                self.console.clear_map("live")
            if enabled and self.console.has_map("live"):
                self.console.select_map_source("live")
            return {"ok": True, "mapping": status, "map_sources": self.console.map_sources()}

    def clear_live_map(self) -> dict:
        with self._operation_lock:
            if not self.live_grid.status()["available"]:
                raise ValueError("实时建图不可用：ROS 2 点云订阅尚未绑定")
            status = self.live_grid.clear()
            self.console.clear_map("live")
            return {"ok": True, "mapping": status, "map_sources": self.console.map_sources()}

    def save_live_map(self, name) -> dict:
        with self._operation_lock:
            if not self.live_grid.status()["has_map"]:
                raise ValueError("实时地图为空，不能保存")
            saved = self.live_grid.save(self.runtime.maps_dir, name)
            return {"ok": True, "saved": saved, "mapping": self.live_grid.status()}

    def select_map_source(self, source) -> dict:
        if not self.console.select_map_source(source):
            raise ValueError("地图源 {} 当前不可用".format(source))
        return {"ok": True, "map_sources": self.console.map_sources()}

    def publish_live_map(self):
        """Update the web preview and return the same window for ROS publication."""
        with self._operation_lock:
            if not self.live_grid.needs_publish():
                return None
            snapshot = self.live_grid.occupancy_snapshot(preview=True)
            if snapshot is None:
                return None
            generation, width, height, resolution, origin_x, origin_y, cells = snapshot
            data = array("b", cells.tobytes())
            had_live = self.console.has_map("live")
            mapping = self.live_grid.status()
            self.console.set_map(width, height, resolution, origin_x, origin_y, data, source="live",
                                 preview_cropped=mapping["preview_cropped"])
            if mapping["enabled"] and not had_live:
                self.console.select_map_source("live")
            self.live_grid.mark_published(generation)
            return width, height, resolution, origin_x, origin_y, data

    def topics(self) -> list:
        return [{"name": n, "types": t, "heavy": any(x in HEAVY_TYPES for x in t)}
                for n, t in sorted(self.topic_types().items())]

    def on_odom(self, x, y, vx, vy, vyaw, yaw) -> None:
        self.stall.update_odom(x, y, vx=vx, vy=vy, vyaw=vyaw, yaw=yaw)

    def on_cmd_vel(self, vx, vy, vyaw) -> None:
        self.stall.update_cmd_vel(vx, vy, vyaw)

    def on_mission_status(self, status: dict) -> None:
        self.mission.update_status(status)
        self.console.note_path_mission_state(status["state"])
        self.stall.update_mission_state(
            status["state"],
            distance_to_target_m=status.get("distance_to_target_m"),
            progress_percent=status.get("progress_percent"),
            current_waypoint_idx=status.get("current_waypoint_idx"),
            total_waypoints=status.get("total_waypoints"),
        )

    def update_system_health_json(self, raw_json: str) -> None:
        try:
            parsed = json.loads(raw_json)
            with self._lock:
                self.system_health = parsed
        except Exception:
            pass

    def _maybe_load_disk_map(self, now: float) -> None:
        if now - self._last_disk_map_check < 2.0:
            return
        self._last_disk_map_check = now
        yml = self.stack.active_map_yaml()
        if not yml:
            return
        if self.console.has_map("static") and yml == self._loaded_disk_yaml:
            return
        loaded = load_pgm_yaml(yml)
        if loaded is not None:
            self._loaded_disk_yaml = yml
            self.console.set_map(*loaded)

    def get_snapshot(self) -> dict:
        websocket = self.websocket_info()
        now = time.time()
        if self._ros_bound:
            self._maybe_load_disk_map(now)
        console = self.console.snapshot()
        with self._lock:
            health = self.system_health
        return {
            "ok": True,
            "api_version": API_VERSION,
            "runtime": self.runtime.snapshot(),
            "server_time": now,
            "uptime_sec": round(now - self.started_at, 1),
            "pose": console["pose"],
            "map": console["map"],
            "map_sources": console["map_sources"],
            "mapping": self.live_grid.status(),
            "websocket": websocket,
            "paths": console["paths"],
            "mission": self.mission.get_status(),
            "safety": self.stall.evaluate(),
            "camera": self.camera.get_status(),
            "intercom": self.intercom.get_status(),
            "control": self.nav.get_status(),
            "system_health": health,
        }
