import io
from types import SimpleNamespace

import pytest

from web_console.odin_legacy import LegacyDriver


@pytest.fixture
def driver(tmp_path):
    d = LegacyDriver.__new__(LegacyDriver)
    d.dest, d.auto, d.connection = tmp_path, True, 'legacy:123'
    d.guard = lambda: None
    d.log = io.BytesIO()
    return d


def test_recent_matched_save(driver):
    path = driver.dest/'map_20261214_121314.bin'
    evidence = [('service', f'Map save triggered, will transfer to [{path}]'),
                ('map_transfer', f'Map transfer completed: {path}')]
    def request(name, **kw):
        assert (name, kw) == ('save_map', {'value':1})
        path.write_bytes(b'new bin')
    driver.events = lambda *_: iter(evidence)
    assert driver.save(SimpleNamespace(call=request)).path == str(path)
    with pytest.raises(RuntimeError, match='已存在'):
        driver.save(SimpleNamespace(call=request))


@pytest.mark.parametrize('records', [[], [('map_transfer', 'Map transfer completed: /old.bin')],
                                     [('map_transfer', 'Map transfer failed, error code: -1')]])
def test_no_publication_on_missing_evidence(driver, records):
    def events(*_):
        yield from records
        raise TimeoutError('no evidence')
    driver.events = events
    with pytest.raises((TimeoutError, RuntimeError)):
        driver.save(SimpleNamespace(call=lambda *a, **kw: None))


def test_reject_stale_buffered_and_unrelated_logs(driver):
    driver.log = io.BytesIO(b'[INFO] [1.100000000] [service]: old\n'
                            b'[INFO] [2.000000000] [other]: noise\n'
                            b'[INFO] [2.000000001] [service]: new\n')
    assert next(driver.events(2_000_000_000, 1)) == ('service', 'new')


def test_upload_acceptance_alone_never_arms_mode_two(driver):
    path = driver.dest/'odin.bin'
    def events(*_):
        yield 'service', f'set_reloc_map: transferring [{path}]'
        raise TimeoutError('no completion')
    driver.events = events
    calls = []
    dev = SimpleNamespace(call=lambda n, **kw: calls.append((n, kw)), wait_stream=lambda: None)
    with pytest.raises(TimeoutError):
        driver.restore(dev, path)
    assert calls == [('set_slam_mode', {'mode':0}), ('set_reloc_map', {'map_path':str(path)})]
