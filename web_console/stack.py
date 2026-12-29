"""Start and stop the selected robot navigation stack by running the existing launcher scripts."""

import os
import re
import shutil
import subprocess
import threading
import time
from collections import deque
from typing import Callable, Optional

from web_console.runtime import RobotRuntime

MODES = ("replan_periodic", "escape", "neupan_only")
PLANNERS = ("neupan", "sru")
# Same shorthands as ros2_ws/scripts/sru/start_sru_ros2.sh (SRU_POLICY_MODEL). Keep in sync.
SRU_POLICIES = {
    "main": "nav_policy_sw01.onnx",
    "conservative": "nav_policy_sw01_conservative.onnx",
    "roll_v2": "nav_policy_sw01_roll_v2.onnx",
}
SESSION = "ons2_sw01"
EXCLUDED_MAPS = {"empty"}


def tmux_session_active(name: str) -> bool:
    try:
        return subprocess.run(["tmux", "has-session", "-t", name], capture_output=True, timeout=5).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


class _Job:
    def __init__(self, kind, map_name=None, mode=None, planner=None, sru_policy=None):
        self.kind = kind
        self.map = map_name
        self.mode = mode
        self.planner = planner
        self.sru_policy = sru_policy
        self.lines = deque(maxlen=500)
        self.rc = None
        self.started_at = time.time()
        self.finished_at = None

    @property
    def running(self):
        return self.rc is None

    def summary(self):
        return {"kind": self.kind, "map": self.map, "mode": self.mode, "planner": self.planner,
                "sru_policy": self.sru_policy, "running": self.running,
                "returncode": self.rc, "started_at": self.started_at, "finished_at": self.finished_at}


class NavStack:
    def __init__(self, repo_root: str, maps_dir: Optional[str] = None, reloc_dir: Optional[str] = None,
                 start_script: Optional[str] = None, stop_script: Optional[str] = None,
                 session_active: Optional[Callable[[], bool]] = None,
                 has_tmux: Optional[Callable[[], bool]] = None, sru_models_dir: Optional[str] = None,
                 runtime: Optional[RobotRuntime] = None):
        self.repo_root = repo_root
        self.runtime = runtime or RobotRuntime.resolve(repo_root)
        self.session = self.runtime.session
        self.planners = self.runtime.planners
        self.sru_models_dir = sru_models_dir or os.path.join(repo_root, "sru", "models")
        self.maps_dir = maps_dir or self.runtime.maps_dir
        self.reloc_dir = reloc_dir or os.path.join(repo_root, "customer_file")
        self.start_script = start_script or os.path.join(repo_root, "scripts", "ons2_" + self.runtime.robot + ".sh")
        self.stop_script = stop_script or os.path.join(repo_root, "scripts", "ons2_" + self.runtime.robot + "_stop.sh")
        self._session_active = session_active or (lambda: tmux_session_active(self.session))
        self._has_tmux = has_tmux or (lambda: shutil.which("tmux") is not None)
        self._lock = threading.Lock()
        self._job: Optional[_Job] = None

    def list_maps(self):
        maps = []
        if not os.path.isdir(self.maps_dir):
            return maps
        for fname in sorted(os.listdir(self.maps_dir)):
            name, ext = os.path.splitext(fname)
            if ext != ".yaml" or (name in EXCLUDED_MAPS and self.runtime.robot != "d1"):
                continue
            if not os.path.isfile(os.path.join(self.maps_dir, name + ".pgm")):
                continue
            maps.append({"name": name, "label": "无地图（空地图）" if name == "empty" else name, "reloc": os.path.isfile(os.path.join(self.reloc_dir, name + ".bin"))})
        pairs = os.path.join(self.maps_dir, 'pairs')
        if self.runtime.robot == 'd1' and os.path.isdir(pairs):
            for name in sorted(os.listdir(pairs)):
                if (re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_-]{0,63}', name) and
                        os.path.isfile(os.path.join(pairs, name, 'manifest.json'))):
                    maps.append({'name': 'pair:' + name, 'label': name + '（Odin 双地图）', 'reloc': True})
        return maps

    def list_sru_policies(self):
        if self.runtime.robot == "d1":
            return []
        return [{"name": name, "file": fname, "available": os.path.isfile(os.path.join(self.sru_models_dir, fname))}
                for name, fname in SRU_POLICIES.items()]

    def start(self, map_name: str, navigation_mode: str, planner: str = "neupan", sru_policy: str = "main") -> dict:
        self._require_tmux()
        if map_name not in {m["name"] for m in self.list_maps()}:
            raise ValueError("未知地图：{}".format(map_name))
        if navigation_mode not in MODES:
            raise ValueError("未知导航模式：{}".format(navigation_mode))
        if planner not in self.planners:
            raise ValueError("未知局部规划器：{}".format(planner))
        map_arg = ("--pair=" + map_name[5:] if self.runtime.robot == "d1" and map_name.startswith("pair:")
                   else "--map=" + map_name)
        cmd = ["bash", self.start_script, map_arg, "--navigation-mode={}".format(navigation_mode)]
        if planner == "sru":
            policy = {p["name"]: p for p in self.list_sru_policies()}.get(sru_policy)
            if policy is None:
                raise ValueError("未知 SRU 策略：{}".format(sru_policy))
            if not policy["available"]:
                raise ValueError("SRU 策略文件缺失：{}（请放入 sru/models/）".format(policy["file"]))
            cmd += ["--local-planner=sru", "--sru-policy={}".format(sru_policy)]
        else:
            sru_policy = None
        with self._lock:
            self._ensure_idle()
            if self._session_active():
                raise ValueError("导航已在运行（tmux 会话 {} 已存在），请先停止".format(self.session))
            self._job = self._spawn(_Job("start", map_name, navigation_mode, planner, sru_policy), cmd)
        label = "SRU/{}".format(sru_policy) if planner == "sru" else "NeuPAN"
        return {"ok": True, "message": "开始启动导航：{} / {} / {}".format(map_name, navigation_mode, label)}

    def stop(self) -> dict:
        self._require_tmux()
        with self._lock:
            self._ensure_idle()
            self._job = self._spawn(_Job("stop"), ["bash", self.stop_script])
        return {"ok": True, "message": "开始停止导航"}

    def status(self) -> dict:
        job = self._job
        active = self._session_active()
        return {"state": self._state(job, active), "session_active": active, "tmux": self._has_tmux(),
                "robot": self.runtime.robot, "session": self.session,
                "job": job.summary() if job else None,
                "log": list(job.lines)[-200:] if job else []}

    def active_map_yaml(self) -> Optional[str]:
        job = self._job
        if job is not None and job.kind == "start" and job.map:
            cand = os.path.join(self.maps_dir, job.map + ".yaml")
            if self.runtime.robot == "d1" and job.map.startswith("pair:"):
                cand = os.path.join(self.maps_dir, "pairs", job.map[5:], "grid.yaml")
            if os.path.isfile(cand):
                return cand
        if not self._session_active():
            return None
        try:
            res = subprocess.run(["pgrep", "-af", "map_server"], capture_output=True, text=True, timeout=2)
            for line in (res.stdout or "").splitlines():
                m = re.search(r"yaml_filename:=([^\s]+)", line)
                if m and os.path.isfile(m.group(1)):
                    return m.group(1)
        except Exception:
            pass
        return None

    def _require_tmux(self):
        if not self._has_tmux():
            raise ValueError("未安装 tmux，无法管理导航会话")

    def _ensure_idle(self):
        if self._job is not None and self._job.running:
            raise ValueError("已有导航任务进行中，请等待其完成")

    def _state(self, job, active):
        if job is not None and job.running:
            return "starting" if job.kind == "start" else "stopping"
        if job is not None and job.rc != 0:
            return "failed"
        return "running" if active else "stopped"

    def _spawn(self, job, cmd):
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = self.runtime.domain
        if self.runtime.robot == 'd1':
            env['D1_CHASSIS_NAMESPACE'] = self.runtime.namespace
        proc = subprocess.Popen(cmd, env=env, cwd=self.repo_root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, text=True, encoding="utf-8", errors="replace",
                                bufsize=1, start_new_session=True)

        def reader():
            for line in proc.stdout:
                job.lines.append(line.rstrip("\n"))
            job.rc = proc.wait()
            job.finished_at = time.time()

        threading.Thread(target=reader, daemon=True).start()
        return job
