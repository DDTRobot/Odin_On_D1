"""Save edited planning grids under a new name without touching their source."""
import base64
import ctypes
import errno
import fcntl
import hashlib
import json
import math
import os
import re
import shutil
import tempfile
from pathlib import Path

import numpy as np
import yaml

from web_console.odin_pair import verify

MAX_CELLS = 8 * 1024 * 1024
SEP = rb'(?:\s|\#[^\r\n]*[\r\n])+'
HEADER = re.compile(rb'P5' + SEP + rb'(\d{1,5})' + SEP + rb'(\d{1,5})' + SEP + rb'255(?:\r\n|\s)')


def read_file(path, limit):
    if path.is_symlink() or not path.is_file() or path.stat().st_size > limit:
        raise ValueError(f'文件不存在、过大或为符号链接：{path.name}')
    return path.read_bytes()


def version(*parts):
    return hashlib.sha256(b''.join(hashlib.sha256(p).digest() for p in parts)).hexdigest()


def publish_bundle(stage, dest):
    # RENAME_NOREPLACE keeps the destination safe even if another writer races us.
    rename = getattr(ctypes.CDLL(None, use_errno=True), 'renameat2', None)
    if not rename:
        raise OSError('文件系统不支持安全发布双地图')
    if rename(-100, os.fsencode(stage), -100, os.fsencode(dest), 1) != 0:
        err = ctypes.get_errno()
        if err == errno.EEXIST:
            raise ValueError('地图名已存在，请换一个名称')
        raise OSError(err, os.strerror(err))


def edit_grid(root, req, *, save=False, check_idle=None):
    root = Path(root)
    key = req.get('name')
    if not isinstance(key, str) or not re.fullmatch(r'(?:pair:)?[A-Za-z0-9_][A-Za-z0-9_-]{0,63}', key) or key == 'empty':
        raise ValueError('请选择已保存的地图（不含占位图）')
    store = root / 'pairs'
    if store.is_symlink():
        raise ValueError('不支持链接地图目录')
    store.mkdir(exist_ok=True)
    with os.fdopen(os.open(store / '.device.lock', os.O_NOFOLLOW | os.O_CREAT | os.O_RDWR, 0o644), 'r+') as lock:
        try:
            fcntl.flock(lock, (fcntl.LOCK_EX if save else fcntl.LOCK_SH) | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('地图正被其他设备操作占用，请稍后重试') from exc
        if save and check_idle:
            check_idle()
        paired = key.startswith('pair:')
        folder = store / key[5:] if paired else root
        if folder.is_symlink():
            raise ValueError('不支持链接地图包')
        stem = 'grid' if paired else key
        pgm = folder / (stem + '.pgm')
        meta = read_file(folder / (stem + '.yaml'), 65536)
        spec = yaml.safe_load(meta)
        if (spec['image'] != pgm.name or spec.get('mode', 'trinary') != 'trinary' or spec['negate'] != 0
                or not 1/255 < spec['free_thresh'] < spec['occupied_thresh'] < 1
                or not math.isfinite(spec['resolution']) or spec['resolution'] <= 0):
            raise ValueError('只支持引用同目录同名 PGM 的标准非反色三值地图')
        manifest = read_file(folder / 'manifest.json', 65536) if paired else b''
        raw = read_file(pgm, MAX_CELLS + 4096)
        m = HEADER.match(raw[:4096])
        w, h = map(int, m.groups()) if m else (0, 0)
        if not (0 < w <= 8192 and 0 < h <= 8192 and w*h <= MAX_CELLS and len(raw)-m.end() == w*h):
            raise ValueError('不支持的 PGM：需要完整的 8 位 P5 栅格（最多 8M 格）')
        rev = version(raw, meta, manifest)
        pixels = raw[m.end():]
        if not save:
            return dict(ok=True, name=key, width=w, height=h, resolution=spec['resolution'], revision=rev,
                        occupied_thresh=spec['occupied_thresh'], pixels=base64.b64encode(pixels).decode('ascii'))
        if req.get('revision') != rev:
            raise ValueError('地图已被修改，请重新加载后再编辑')
        target = req.get('target_name')
        if (not isinstance(target, str) or not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_-]{0,63}', target)
                or target == 'empty'):
            raise ValueError('新名称必须为 1–64 位英文字母、数字、下划线或短横线，且不能以短横线开头或使用 empty')
        dest = store / target
        pgm_dest, yaml_dest = root / (target + '.pgm'), root / (target + '.yaml')
        if any(os.path.lexists(p) for p in (dest, pgm_dest, yaml_dest, root / (target + '.bin'))):
            raise ValueError('地图名已存在，请换一个名称')
        edited = base64.b64decode(req['pixels'], validate=True)
        if len(edited) != len(pixels):
            raise ValueError('栅格尺寸不一致')
        arr = np.frombuffer(edited, np.uint8)
        if np.any((arr != np.frombuffer(pixels, np.uint8)) & (arr != 0) & (arr != 254)):
            raise ValueError('只能写入障碍或空闲栅格')
        new = raw[:m.end()] + edited
        with tempfile.TemporaryDirectory(prefix='.edit-', dir=store if paired else root) as temp:
            stage = Path(temp) / 'map'
            stage.mkdir()
            pgm_name = pgm.name if paired else pgm_dest.name
            (stage / pgm_name).write_bytes(new)
            shutil.copymode(pgm, stage / pgm_name)
            if paired:
                verify(folder)
                for name in ('odin.bin', 'grid.yaml'):
                    shutil.copy2(folder / name, stage / name)
                data = json.loads(manifest)
                data['name'] = target
                data['sha256']['grid.pgm'] = hashlib.sha256(new).hexdigest()
                manifest = json.dumps(data, indent=2).encode()
                (stage / 'manifest.json').write_bytes(manifest)
                shutil.copymode(folder, stage)
                publish_bundle(stage, dest)
            else:
                spec['image'] = pgm_dest.name
                meta = yaml.safe_dump(spec, sort_keys=False, allow_unicode=True).encode()
                (stage / yaml_dest.name).write_bytes(meta)
                # Publish YAML last: map lists only show complete PGM/YAML pairs.
                try:
                    os.link(stage / pgm_name, pgm_dest)
                    try:
                        os.link(stage / yaml_dest.name, yaml_dest)
                    except OSError:
                        pgm_dest.unlink()
                        raise
                except FileExistsError as exc:
                    raise ValueError('地图名已存在，请换一个名称') from exc
        return dict(ok=True, name=('pair:' if paired else '') + target, revision=version(new, meta, manifest))
