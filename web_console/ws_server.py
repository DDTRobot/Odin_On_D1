"""Dedicated WebSocket service for live occupancy-grid updates."""

import base64
import json
import threading
import time

from websockets.sync.server import serve
from websockets.datastructures import Headers
from websockets.http11 import Response


class LiveMapWebSocketServer:
    """Serve the live map on a dedicated port so HTTP status polling stays independent."""

    def __init__(self, hub, host="0.0.0.0", port=18091, path="/ws", ssl_context=None):
        self.hub = hub
        self.host = str(host)
        self.requested_port = int(port)
        self.path = str(path)
        self.ssl_context = ssl_context
        self.port = self.requested_port
        self._server = None
        self._thread = None
        self._stop_event = threading.Event()
        self._info_lock = threading.Lock()
        self._clients = 0
        self._last_send_at = None
        self._last_error = ""

    @property
    def scheme(self):
        return "wss" if self.ssl_context is not None else "ws"

    def _info(self, running):
        with self._info_lock:
            return {
                "running": bool(running),
                "scheme": self.scheme,
                "host": self.host,
                "port": self.port,
                "path": self.path,
                "clients": self._clients,
                "last_send_at": self._last_send_at,
                "last_error": self._last_error,
            }

    def _publish_info(self, running):
        self.hub.set_websocket_info(self._info(running))

    def _set_error(self, error):
        with self._info_lock:
            self._last_error = str(error or "")

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return self
        self._stop_event.clear()
        try:
            self._server = serve(
                self._handle_connection,
                self.host,
                self.requested_port,
                ssl=self.ssl_context,
                compression=None,
                process_request=self._process_request,
                ping_interval=20.0,
                ping_timeout=20.0,
                close_timeout=2.0,
                max_size=1024 * 1024,
            )
        except Exception as exc:
            self._set_error("WebSocket 启动失败：{}".format(exc))
            self._publish_info(False)
            raise
        self.port = int(self._server.socket.getsockname()[1])
        self._publish_info(True)
        self._thread = threading.Thread(target=self._serve, name="live-map-websocket", daemon=True)
        self._thread.start()
        return self

    def _process_request(self, _connection, request):
        path = request.path.split("?", 1)[0]
        if path == self.path:
            return None
        body = b"live map WebSocket is available at " + self.path.encode("ascii") + b"\n"
        return Response(
            404,
            "Not Found",
            Headers([
                ("Content-Type", "text/plain; charset=utf-8"),
                ("Content-Length", str(len(body))),
            ]),
            body,
        )

    def _serve(self):
        try:
            self._server.serve_forever()
        except Exception as exc:
            if not self._stop_event.is_set():
                self._set_error("WebSocket 服务异常退出：{}".format(exc))
        finally:
            self._publish_info(False)

    def stop(self):
        self._stop_event.set()
        server = self._server
        if server is not None:
            try:
                server.shutdown()
            except Exception:
                pass
        thread = self._thread
        if thread is not None:
            thread.join(timeout=3.0)
        self._server = None
        self._thread = None
        self._publish_info(False)

    def _send_json(self, connection, payload):
        connection.send(json.dumps(payload, ensure_ascii=False, separators=(",", ":")))

    def _handle_connection(self, connection):
        request = getattr(connection, "request", None)
        request_path = getattr(request, "path", self.path)
        if request_path.split("?", 1)[0] != self.path:
            connection.close(1008, "unsupported path")
            return

        with self._info_lock:
            self._clients += 1
        self._publish_info(True)
        last_version = -1
        try:
            self._send_json(connection, {
                "type": "mapping",
                "mapping": self.hub.live_grid.status(),
                "selected": self.hub.console.selected_map_source(),
            })
            while not self._stop_event.is_set():
                packet = self.hub.console.map_packet("live")
                if packet is not None:
                    meta = packet["map"]
                    version = int(meta["version"])
                    if version != last_version:
                        self._send_json(connection, {
                            "type": "map",
                            "source": "live",
                            "generation": version,
                            "map": meta,
                            "png": base64.b64encode(packet["png"]).decode("ascii"),
                        })
                        last_version = version
                        with self._info_lock:
                            self._last_send_at = time.time()
                        self._publish_info(True)
                try:
                    message = connection.recv(timeout=0.2)
                except TimeoutError:
                    continue
                if message is None:
                    break
        except Exception:
            # A browser tab closing or a Wi-Fi handover is a normal reconnect path.
            pass
        finally:
            with self._info_lock:
                self._clients = max(0, self._clients - 1)
            self._publish_info(self._stop_event.is_set() is False)
