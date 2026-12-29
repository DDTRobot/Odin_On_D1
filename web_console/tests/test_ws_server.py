import array
import base64
import json
import threading
import urllib.error
import urllib.request

import pytest
from websockets.sync.client import connect

from web_console.hub import MonitorStateHub
from web_console.server import make_server
from web_console.ws_server import LiveMapWebSocketServer


@pytest.fixture
def live_ws():
    hub = MonitorStateHub()
    hub.live_grid.set_available(True)
    server = LiveMapWebSocketServer(hub, host="127.0.0.1", port=0, path="/ws")
    server.start()
    yield hub, server
    server.stop()


def recv_json(connection, timeout=3.0):
    return json.loads(connection.recv(timeout=timeout))


def test_websocket_sends_mapping_then_live_png(live_ws):
    hub, server = live_ws
    url = "ws://127.0.0.1:{}/ws".format(server.port)
    with connect(url, open_timeout=3.0, proxy=None) as connection:
        mapping = recv_json(connection)
        assert mapping["type"] == "mapping"
        assert mapping["selected"] == "static"
        assert mapping["mapping"]["available"] is True

        hub.console.set_map(
            2, 2, 0.1, 1.0, 2.0, array.array("b", [0, 100, -1, 0]), source="live")
        message = recv_json(connection)
        assert message["type"] == "map"
        assert message["source"] == "live"
        assert message["map"]["source"] == "live"
        assert message["map"]["version"] == message["generation"]
        assert message["map"]["origin"] == {"x": 1.0, "y": 2.0}
        png = base64.b64decode(message["png"], validate=True)
        assert png.startswith(b"\x89PNG\r\n\x1a\n")

    info = hub.websocket_info()
    assert info is not None
    assert info["running"] is True
    assert info["port"] == server.port


def test_websocket_rejects_other_paths_with_404(live_ws):
    _, server = live_ws
    with pytest.raises(urllib.error.HTTPError) as err:
        urllib.request.urlopen(
            "http://127.0.0.1:{}/not-ws".format(server.port), timeout=3)
    assert err.value.code == 404
    assert b"/ws" in err.value.read()


def test_http_state_polling_is_independent_of_map_websocket(live_ws):
    hub, ws_server = live_ws
    http_server = make_server("127.0.0.1", 0, hub, enable_tls=False)
    thread = threading.Thread(target=http_server.serve_forever, daemon=True)
    thread.start()
    try:
        url = "ws://127.0.0.1:{}/ws".format(ws_server.port)
        with connect(url, open_timeout=3.0, proxy=None) as connection:
            assert recv_json(connection)["type"] == "mapping"
            with urllib.request.urlopen(
                    "http://127.0.0.1:{}/api/state".format(http_server.server_address[1]),
                    timeout=3) as response:
                payload = json.load(response)
            assert payload["ok"] is True
            assert payload["api_version"] == 3
            assert payload["websocket"]["running"] is True
    finally:
        http_server.shutdown()
        http_server.server_close()
        thread.join(timeout=3)
