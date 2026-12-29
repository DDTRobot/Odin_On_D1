import json
from threading import Thread
from urllib.request import urlopen

import pytest
import yaml

from web_console.hub import MonitorStateHub
from web_console.map_catalog import inspect_catalog
from web_console.runtime import RobotRuntime
from web_console.server import make_server


@pytest.fixture
def dirs(tmp_path):
    grid, reloc = tmp_path / 'maps', tmp_path / 'customer_file'
    grid.mkdir()
    reloc.mkdir()
    return grid, reloc


def grid_pair(grid, name, **fields):
    (grid / (name + '.pgm')).write_bytes(b'P5\n1 1\n255\n\xff')
    meta = dict(image=name + '.pgm', resolution=0.1, origin=[-1, 2, 0.25])
    (grid / (name + '.yaml')).write_text(yaml.safe_dump(dict(meta, **fields)))


def test_includes_orphans_bin_inventory_and_placeholder(dirs):
    grid, reloc = dirs
    grid_pair(grid, 'empty')
    grid_pair(grid, 'hall', image='./hall.pgm')
    (reloc / 'hall.bin').write_bytes(b'local archive, not driver feedback')
    (reloc / 'other.bin').touch()
    (grid / 'partial.pgm').touch()
    result = inspect_catalog(grid, reloc)
    assert not result['warnings']
    by_name = {m['name']: m for m in result['maps']}
    assert list(by_name) == ['empty', 'hall', 'other', 'partial']
    assert by_name['empty']['kind'] == 'placeholder'
    assert by_name['empty']['files']['bin'] == 'missing'
    assert by_name['hall'] == dict(name='hall', kind='site', files=dict(yaml='present', pgm='present', bin='present'),
                                   grid_state='metadata_ok', metadata=dict(resolution=0.1, origin=[-1, 2, .25]), problem=None)
    assert by_name['other']['files'] == dict(yaml='missing', pgm='missing', bin='empty')
    assert by_name['partial']['grid_state'] == 'incomplete'


@pytest.mark.parametrize('fields', [dict(image='../hall.pgm'), dict(image='else.pgm'), dict(resolution=0),
                                    dict(resolution=float('nan')), dict(origin=[0, 0]), dict(origin=[0, True, 0])])
def test_bad_coordinate_metadata_does_not_hide_valid_neighbour(dirs, fields):
    grid, reloc = dirs
    grid_pair(grid, 'bad', **fields)
    grid_pair(grid, 'hall')
    bad, good = inspect_catalog(grid, reloc)['maps']
    assert bad['grid_state'] == 'invalid' and bad['problem'] and bad['metadata'] is None
    assert good['grid_state'] == 'metadata_ok'


def test_oversized_malformed_and_linked_yaml_are_not_trusted(dirs):
    grid, reloc = dirs
    for name in ('large', 'malformed', 'link'):
        (grid / (name + '.pgm')).write_bytes(b'P5')
    (grid / 'large.yaml').write_bytes(b'#' * 65537)
    (grid / 'malformed.yaml').write_text('image: [')
    (grid / 'link.yaml').symlink_to(grid / 'malformed.yaml')
    large, link, malformed = inspect_catalog(grid, reloc)['maps']
    assert large['grid_state'] == malformed['grid_state'] == 'invalid'
    assert link['files']['yaml'] == 'not_regular' and link['metadata'] is None


def test_missing_directories_are_reported_without_creating_them(tmp_path):
    result = inspect_catalog(tmp_path / 'maps', tmp_path / 'customer_file')
    assert result['maps'] == [] and len(result['warnings']) == 2
    assert not list(tmp_path.iterdir())


def test_http_catalog_is_read_only_and_uses_selected_runtime(tmp_path):
    hub = MonitorStateHub(runtime=RobotRuntime.resolve(str(tmp_path), 'd1', 'test'))
    grid = tmp_path / 'ddt_ws/src/map_planner/maps'
    grid.mkdir(parents=True)
    grid_pair(grid, 'hall')
    server = make_server('127.0.0.1', 0, hub, enable_tls=False)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with urlopen('http://127.0.0.1:{}/api/map/catalog'.format(server.server_port), timeout=5) as res:
            payload = json.load(res)
        assert payload['ok'] and payload['maps'][0]['name'] == 'hall'
        assert payload['maps'][0]['files']['bin'] == 'missing' and payload['warnings']
        assert not hub.console.has_map('static') and not hub.live_grid.status()['enabled']
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=3)
