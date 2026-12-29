import base64
import fcntl
import json

import pytest

from web_console.map_editor import edit_grid
from web_console.odin_pair import FILES, digest, verify


def fixture_grid(root, stem):
    root.mkdir(parents=True, exist_ok=True)
    (root / (stem+'.pgm')).write_bytes(b'P5\n# test\n3 1\n255\n\x0a\xcd\x00')
    (root / (stem+'.yaml')).write_text(f'image: {stem}.pgm\nresolution: 0.05\norigin: [1, 2, 0]\n'
                                      'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


@pytest.mark.parametrize('pair', [False, True])
def test_in_place_revision(tmp_path, pair):
    folder = tmp_path/'pairs'/'lab' if pair else tmp_path
    stem = 'grid' if pair else 'lab'
    fixture_grid(folder, stem)
    if pair:
        (folder/'odin.bin').write_bytes(b'specific bin')
        (folder/'manifest.json').write_text(json.dumps(dict(version=1, name='lab',
            frame_contract='mapping-odom-is-bin-map', sha256={f: digest(folder/f) for f in FILES})))
    key = 'pair:lab' if pair else 'lab'
    spec = (folder/(stem+'.yaml')).read_bytes()
    req = edit_grid(tmp_path, {'name': key})
    assert base64.b64decode(req['pixels']) == b'\x0a\xcd\x00'
    req['pixels'] = base64.b64encode(b'\x0a\xcd\xfe').decode()
    saved = edit_grid(tmp_path, req, save=True)
    assert saved['revision'] == edit_grid(tmp_path, {'name': key})['revision'] != req['revision']
    assert (folder/(stem+'.pgm')).read_bytes().endswith(b'\x0a\xcd\xfe')
    assert (folder/(stem+'.yaml')).read_bytes() == spec
    with pytest.raises(ValueError, match='重新加载'):
        edit_grid(tmp_path, req, save=True)
    if pair:
        assert verify(folder).read_bytes() == b'specific bin'
        assert set(p.name for p in folder.iterdir()) == {*FILES, 'manifest.json'}
        assert set(p.name for p in folder.parent.iterdir()) == {'lab', '.device.lock'}
        req = edit_grid(tmp_path, {'name': key})
        (folder/'odin.bin').write_bytes(b'damaged')
        with pytest.raises(ValueError, match='校验和'):
            edit_grid(tmp_path, req, save=True)


def test_refuse_invalid_and_locked(tmp_path):
    fixture_grid(tmp_path, 'lab')
    req = edit_grid(tmp_path, {'name':'lab'})
    for key in ['empty','../lab','pair:../../x']:
        with pytest.raises(ValueError):
            edit_grid(tmp_path, {'name':key})
    with (tmp_path/'pairs'/'.device.lock').open() as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        with pytest.raises(ValueError, match='占用'):
            edit_grid(tmp_path, req, save=True)
    for bad in [b'\xff\xcd\x00', b'']:
        with pytest.raises(ValueError):
            edit_grid(tmp_path, {**req, 'pixels':base64.b64encode(bad)}, save=True)
    (tmp_path/'link.yaml').symlink_to(tmp_path/'lab.yaml')
    with pytest.raises(ValueError, match='链接'):
        edit_grid(tmp_path, {'name':'link'})


def test_busy_navigation_rejects_save(tmp_path, monkeypatch):
    from web_console.hub import MonitorStateHub

    fixture_grid(tmp_path, 'lab')
    hub = MonitorStateHub()
    hub.stack.maps_dir = tmp_path
    monkeypatch.setattr(hub.stack, 'status', lambda: {'session_active': True, 'job': None})
    req = hub.edit_saved_grid({'name': 'lab'})
    with pytest.raises(ValueError, match='停止导航栈'):
        hub.edit_saved_grid(req, save=True)
