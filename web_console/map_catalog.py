"""Read-only inventory of local navigation assets, independent of ROS and the launcher."""

import math
import os
import stat
from pathlib import Path

import yaml

_MAX_YAML = 64 * 1024


def _scan(directory, suffixes, entries, warnings):
    try:
        with os.scandir(directory) as it:
            for item in it:
                stem, ext = os.path.splitext(item.name)
                if ext not in suffixes or item.name.startswith('.'):
                    continue
                try:
                    info = item.stat(follow_symlinks=False)
                    if not stat.S_ISREG(info.st_mode):
                        status = 'not_regular'
                    else:
                        status = 'present' if info.st_size else 'empty'
                except OSError:
                    status = 'unknown'
                entries.setdefault(stem, {})[ext[1:]] = status
    except FileNotFoundError:
        warnings.append(f'本机未找到 {Path(directory).name} 目录')
    except OSError:
        warnings.append(f'无法读取 {Path(directory).name} 目录')
        return 'unknown'
    return 'missing'


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _metadata(path):
    # Only read the discovered YAML; never open a path supplied by its image field.
    with path.open('rb') as stream:
        data = stream.read(_MAX_YAML + 1)
    if len(data) > _MAX_YAML:
        raise ValueError('YAML 超过 64 KiB')
    meta = yaml.safe_load(data)
    if not isinstance(meta, dict):
        raise ValueError('YAML 应为键值表')
    pgm = path.stem + '.pgm'
    if meta.get('image') not in (pgm, './' + pgm):
        raise ValueError('image 未指向本目录同名 PGM')
    resolution, origin = meta.get('resolution'), meta.get('origin')
    if not _finite(resolution) or resolution <= 0:
        raise ValueError('resolution 应为有限正数')
    if not isinstance(origin, list) or len(origin) != 3 or not all(map(_finite, origin)):
        raise ValueError('origin 应为有限的 [x, y, yaw]')
    return {'resolution': resolution, 'origin': origin}


def inspect_catalog(maps_dir, reloc_dir):
    """Check asset presence and grid coordinate metadata, not pixels or localization."""
    entries, warnings, maps = {}, [], []
    grid_default = _scan(maps_dir, {'.yaml', '.pgm'}, entries, warnings)
    bin_default = _scan(reloc_dir, {'.bin'}, entries, warnings)
    for name, found in sorted(entries.items()):
        files = {k: found.get(k, grid_default) for k in ('yaml', 'pgm')}
        files['bin'] = found.get('bin', bin_default)
        state, metadata, problem = 'incomplete', None, None
        if files['yaml'] == files['pgm'] == 'present':
            try:
                metadata = _metadata(Path(maps_dir) / (name + '.yaml'))
                state = 'metadata_ok'
            except (yaml.YAMLError, UnicodeError, OverflowError, RecursionError):
                state, problem = 'invalid', 'YAML 编码、结构或数值无效'
            except ValueError as exc:
                state, problem = 'invalid', str(exc)
            except OSError:
                state, problem = 'unreadable', '读取过程中 YAML 不可用'
        maps.append({'name': name, 'kind': 'placeholder' if name == 'empty' else 'site',
                     'files': files, 'grid_state': state, 'metadata': metadata, 'problem': problem})
    return {'maps': maps, 'warnings': warnings}


if __name__ == '__main__':
    import argparse
    import json
    from web_console.runtime import RobotRuntime

    parser = argparse.ArgumentParser(description='离线查看本机地图资产（不连接机器人）')
    parser.add_argument('--robot', choices=['d1', 'sw01'], required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    runtime = RobotRuntime.resolve(str(root), args.robot)
    print(json.dumps(inspect_catalog(runtime.maps_dir, root / 'customer_file'), ensure_ascii=False, indent=2))
