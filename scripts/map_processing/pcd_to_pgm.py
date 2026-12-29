#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#   http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Standalone PCD to PGM + YAML occupancy grid converter (no ROS dependency).

Slices a 3D PCD point cloud along the Z axis based on sensor mounting height
and projects it onto the XY plane to generate a 2D occupancy grid compatible
with ROS map_server:
  1. Read PCD point cloud (supports ascii, binary, and binary_compressed).
  2. Slice Z axis within [lidar_height - slice_below, lidar_height + slice_above].
  3. Mark all cells containing any point as free (254).
  4. Mark cells containing points within the Z slice as occupied (0).
  5. Leave unobserved cells as unknown (205).
  6. Write binary PGM (P5) and YAML configuration files.

Usage:
    python pcd_to_pgm.py <input.pcd> [options]
    python pcd_to_pgm.py --gui [input.pcd]
    python pcd_to_pgm.py input.pcd --package map_bundle --start X Y --goal X Y
"""

import argparse
import os
import sys
import time

import numpy as np


def lzf_decompress_pure(compressed, uncompressed_size):
    """Strict pure-Python LZF decompressor; malformed files raise ValueError."""
    out = bytearray()
    ip = 0
    try:
        while ip < len(compressed):
            ctrl = compressed[ip]
            ip += 1
            if ctrl < 32:
                count = ctrl + 1
                if ip + count > len(compressed):
                    raise ValueError("Truncated LZF literal")
                out.extend(compressed[ip:ip + count])
                ip += count
            else:
                length = (ctrl >> 5) + 2
                if length == 9:
                    length += compressed[ip]
                    ip += 1
                offset = ((ctrl & 0x1f) << 8) + compressed[ip]
                ip += 1
                ref = len(out) - offset - 1
                if ref < 0:
                    raise ValueError("Invalid LZF back reference")
                if len(out) + length > uncompressed_size:
                    raise ValueError("LZF output exceeds declared size")
                for _ in range(length):
                    out.append(out[ref])
                    ref += 1
            if len(out) > uncompressed_size:
                raise ValueError("LZF output exceeds declared size")
    except IndexError as exc:
        raise ValueError("Truncated LZF data") from exc
    if len(out) != uncompressed_size:
        raise ValueError("LZF decompressed size mismatch")
    return bytes(out)


def read_pcd(filepath):
    """Read XYZ from ascii/binary/binary_compressed PCD, honoring field COUNT.

    Auxiliary fields are skipped. Binary layouts are little-endian; compressed
    layouts are field-major. Errors never terminate the caller or GUI process.
    """
    with open(filepath, 'rb') as stream:
        header = {}
        while True:
            raw = stream.readline()
            if not raw:
                raise ValueError('Unexpected EOF before PCD DATA line')
            line = raw.decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split(None, 1)
            if len(parts) != 2:
                raise ValueError(f'Invalid PCD header line: {line}')
            header[parts[0].upper()] = parts[1]
            if parts[0].upper() == 'DATA':
                break
        fields = header.get('FIELDS', header.get('FIELD', 'x y z')).split()
        sizes = [int(x) for x in header.get('SIZE', '4 4 4').split()]
        types = header.get('TYPE', 'F F F').upper().split()
        counts = [int(x) for x in header.get('COUNT', ' '.join(['1'] * len(fields))).split()]
        if not len(fields) == len(sizes) == len(types) == len(counts) or len(set(fields)) != len(fields):
            raise ValueError('Inconsistent PCD FIELDS/SIZE/TYPE/COUNT')
        dtype_codes = {(4, 'F'): '<f4', (8, 'F'): '<f8'}
        dtype_codes.update({(size, kind): f'<{kind.lower()}{size}'
                            for size in (1, 2, 4, 8) for kind in ('I', 'U')})
        if any(count < 1 for count in counts) or any((size, kind) not in dtype_codes
                                                    for size, kind in zip(sizes, types)):
            raise ValueError('Unsupported PCD type/size/count')
        if any(axis not in fields for axis in ('x', 'y', 'z')):
            raise ValueError('PCD must contain x, y and z fields')
        indices = [fields.index(axis) for axis in ('x', 'y', 'z')]
        if any(counts[index] != 1 for index in indices):
            raise ValueError('XYZ fields must have COUNT 1')
        width, height = int(header.get('WIDTH', '0')), int(header.get('HEIGHT', '1'))
        number = int(header.get('POINTS', str(width * height)))
        if number < 0 or width < 0 or height < 1:
            raise ValueError('Invalid PCD point count/dimensions')
        mode = header['DATA'].lower()
        if mode == 'ascii':
            rows = []
            column_offsets = np.cumsum([0] + counts[:-1])
            xyz_columns = [column_offsets[index] for index in indices]
            while len(rows) < number:
                raw = stream.readline()
                if not raw:
                    raise ValueError('Truncated ASCII PCD data')
                line = raw.decode('ascii').strip()
                if not line or line.startswith('#'):
                    continue
                values = line.split()
                if len(values) != sum(counts):
                    raise ValueError('ASCII PCD row has incorrect number of columns')
                rows.append([float(values[index]) for index in xyz_columns])
            return np.asarray(rows, dtype=np.float64).reshape(number, 3)
        point_size = sum(size * count for size, count in zip(sizes, counts))
        expected_size = point_size * number
        if mode == 'binary':
            raw = stream.read(expected_size)
            if len(raw) != expected_size:
                raise ValueError('Truncated binary PCD data')
            dtype = np.dtype([(name, dtype_codes[size, kind], (count,))
                              for name, size, kind, count in zip(fields, sizes, types, counts)])
            records = np.frombuffer(raw, dtype=dtype, count=number)
            return np.column_stack([records[axis][:, 0] for axis in ('x', 'y', 'z')]).astype(np.float64)
        if mode == 'binary_compressed':
            import struct
            sizes_header = stream.read(8)
            if len(sizes_header) != 8:
                raise ValueError('Truncated compressed PCD size header')
            compressed_size, uncompressed_size = struct.unpack('<II', sizes_header)
            if uncompressed_size != expected_size:
                raise ValueError('PCD uncompressed size does not match header fields')
            compressed = stream.read(compressed_size)
            if len(compressed) != compressed_size:
                raise ValueError('Truncated compressed PCD data')
            try:
                import lzf
            except ImportError:
                raw = lzf_decompress_pure(compressed, uncompressed_size)
            else:
                try:
                    raw = lzf.decompress(compressed, uncompressed_size)
                except Exception:
                    raw = None
                if raw is None or len(raw) != uncompressed_size:
                    raw = lzf_decompress_pure(compressed, uncompressed_size)
            result = np.empty((number, 3), dtype=np.float64)
            offset = 0
            for name, size, kind, count in zip(fields, sizes, types, counts):
                block_size = size * count * number
                if name in ('x', 'y', 'z'):
                    result[:, ('x', 'y', 'z').index(name)] = np.frombuffer(
                        raw, dtype=dtype_codes[size, kind], count=number, offset=offset)
                offset += block_size
            return result
        raise ValueError(f'Unsupported PCD data format: {mode}')


def workflow_module():
    if __package__:
        from . import map_workflow
    else:
        import map_workflow
    return map_workflow


def conversion_config(args):
    return workflow_module().ConversionConfig(resolution=args.resolution,
        max_cells=getattr(args, 'max_cells', 20_000_000), lidar_height=args.lidar_height, slice_above=args.slice_above,
        slice_below=args.slice_below, use_origin_center=args.use_origin_center,
        occupied_thresh=args.occupied_thresh, free_thresh=args.free_thresh)


def analysis_config(args, defaults=None):
    defaults = defaults or workflow_module().AnalysisConfig()
    values = {}
    for key in ('robot_radius', 'safety_margin', 'risk_distance', 'risk_weight'):
        value = getattr(args, key, None)
        values[key] = getattr(defaults, key) if value is None else value
    return workflow_module().AnalysisConfig(**values)


def convert_pcd_to_pgm(args):
    """Backward-compatible conversion entry point, returning an editable document."""
    workflow = workflow_module()
    started = time.monotonic()
    document = workflow.MapDocument(conversion=conversion_config(args),
        analysis=analysis_config(args))
    if getattr(args, 'load_package', None):
        document = workflow.load_package(args.load_package)
        config = analysis_config(args, document.analysis)
        if config != document.analysis:
            document.analyze(config)  # Explicit footprint changes invalidate the stored route.
    elif getattr(args, 'map_yaml', None):
        document.occupancy = workflow.load_map(args.map_yaml)
    else:
        print(f'Reading PCD: {args.input}')
        document.import_pcd(args.input)
        document.convert()
    workflow.export_map(document.occupancy, args.output)
    occupied, free, unknown = document.occupancy.classify()
    print(f'Map: {document.occupancy.grid.shape[1]} x {document.occupancy.grid.shape[0]}, '
          f'resolution {document.occupancy.resolution:g} m')
    print(f'Occupied: {occupied.sum():,}; free: {free.sum():,}; unknown: {unknown.sum():,}')
    if getattr(args, 'start', None) is not None:
        route = document.plan(tuple(args.start), tuple(args.goal))
        print(f'A*: {route.length:.3f} m, weighted cost {route.cost:.3f}, {route.expanded} expanded')
    if getattr(args, 'package', None):
        document.save_package(args.package, overwrite=getattr(args, 'overwrite_package', False))
        print(f'Map package: {args.package}')
    print(f'Output: {args.output}.pgm + {args.output}.yaml ({time.monotonic() - started:.2f} s)')
    return document


def main():
    parser = argparse.ArgumentParser(
        description='Standalone PCD to PGM + YAML occupancy grid converter (compatible with map_server)',
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    parser.add_argument('input', nargs='?',
                        help='Input PCD file path (optional with --gui or --load-package)')
    parser.add_argument('-o', '--output', default=None,
                        help='Output file prefix (default: input stem)')
    parser.add_argument('-r', '--resolution', type=float, default=0.05,
                        help='Grid resolution in meters (default: 0.05)')
    parser.add_argument('--max-cells', type=int, default=20_000_000, help='Maximum output grid cells')
    parser.add_argument('--lidar-height', type=float, default=0.545,
                        help='Sensor mounting height in meters (default: 0.545)')
    parser.add_argument('--slice-above', type=float, default=1.5,
                        help='Slice height above sensor in meters (default: 1.5)')
    parser.add_argument('--slice-below', type=float, default=0.2,
                        help='Slice depth below sensor in meters (default: 0.2)')
    parser.add_argument('--occupied-thresh', type=float, default=0.65,
                        help='Occupancy threshold (default: 0.65)')
    parser.add_argument('--free-thresh', type=float, default=0.196,
                        help='Free threshold (default: 0.196)')
    parser.add_argument('--use-origin-center', dest='use_origin_center',
                        action='store_true', default=True,
                        help='Ensure grid bounds include coordinate origin (0,0) (default: enabled)')
    parser.add_argument('--no-origin-center', dest='use_origin_center',
                        action='store_false',
                        help='Use bounding box min corner as origin')

    parser.add_argument('--gui', action='store_true', help='Open graphical map editor')
    parser.add_argument('--package', help='Save a complete map package to this directory')
    parser.add_argument('--load-package', help='Load a previously saved map package')
    parser.add_argument('--map-yaml', help='Load an existing PGM via its companion YAML')
    parser.add_argument('--overwrite-package', action='store_true', help='Explicitly replace an existing map package')
    parser.add_argument('--robot-radius', type=float, default=None, help='Circular robot radius in meters (default: 0.20; package: saved value)')
    parser.add_argument('--safety-margin', type=float, default=None, help='Additional clearance in meters (default: 0.05; package: saved value)')
    parser.add_argument('--risk-distance', type=float, default=None, help='Risk falloff distance beyond footprint (default: 0.80; package: saved value)')
    parser.add_argument('--risk-weight', type=float, default=None, help='Nonnegative risk penalty for A* (default: 4.0; package: saved value)')
    parser.add_argument('--start', type=float, nargs=2, metavar=('X', 'Y'), help='A* start in world meters')
    parser.add_argument('--goal', type=float, nargs=2, metavar=('X', 'Y'), help='A* goal in world meters')
    args = parser.parse_args()
    if bool(args.start is not None) != bool(args.goal is not None):
        parser.error('--start and --goal must be supplied together')
    if sum(bool(value) for value in (args.input, args.load_package, args.map_yaml)) > 1:
        parser.error('Choose only one of PCD input, --load-package, or --map-yaml')
    if not args.input and not args.load_package and not args.map_yaml and not args.gui:
        parser.error('Input PCD is required unless --gui or --load-package is used')
    if args.input and not os.path.isfile(args.input):
        parser.error(f'Input PCD does not exist: {args.input}')
    workflow = workflow_module()
    try:
        config = conversion_config(args)
        config.validate()
        analysis = analysis_config(args)
        analysis.validate()
    except ValueError as exc:
        parser.error(str(exc))
    if args.gui:
        if args.map_yaml:
            parser.error('With --gui, use the Load PGM/YAML button')
        if args.package or args.start is not None or args.output:
            parser.error('With --gui, use the GUI to export, save packages and select endpoints')
        try:
            if __package__:
                from .map_editor import launch_gui
            else:
                from map_editor import launch_gui
            launch_gui(args.input, args.load_package, config, analysis)
        except (ImportError, RuntimeError) as exc:
            parser.exit(1, f'GUI unavailable: {exc}\n')
        return
    if args.output is None:
        args.output = (os.path.splitext(args.input)[0] if args.input else
                       os.path.splitext(args.map_yaml)[0] + '_analyzed' if args.map_yaml else
                       os.path.join(args.load_package, 'export'))
    try:
        convert_pcd_to_pgm(args)
    except (OSError, ValueError, KeyError, ImportError) as exc:
        parser.exit(1, f'Error: {exc}\n')


if __name__ == '__main__':
    main()
