import hashlib
import json
import math
import os
from pathlib import Path
import re

import numpy as np
import yaml

from grid_data import FREE, Geometry, OCCUPIED, UNKNOWN


BUNDLE_FILES = ('mola.mm', 'mola.simplemap', 'map.yaml', 'map.pgm')
NAV2_METADATA = {
    'image': 'map.pgm', 'mode': 'trinary', 'negate': 0,
    'occupied_thresh': 0.65, 'free_thresh': 0.196,
}


def version_path(root, map_id, version):
    for value in (map_id, version):
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}', value):
            raise ValueError('map_id and version each require 1 to 64 letters, digits, _, - or .')
    folder = root / map_id / version
    if folder.parent.is_symlink() or folder.is_symlink():
        raise ValueError('Map ID and version directories must not be symbolic links')
    return folder


def _digest(path, sync=False):
    if path.is_symlink() or not path.is_file() or path.stat().st_size == 0:
        raise ValueError(f'Missing or empty bundle file: {path.name}')
    with path.open('rb') as stream:
        checksum = hashlib.file_digest(stream, 'sha256').hexdigest()
        if sync:
            os.fsync(stream.fileno())
    return checksum


def _read_metadata(path):
    if path.is_symlink():
        raise ValueError(f'Unexpected symbolic link: {path.name}')
    with path.open('rb') as stream:
        data = stream.read(16_385)
    if len(data) > 16_384:
        raise ValueError(f'Bundle metadata exceeds size limit: {path.name}')
    return data


def _sync_directory(path):
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_grid(directory, geometry, cells):
    metadata = dict(NAV2_METADATA, resolution=geometry.resolution,
                    origin=[geometry.origin_x, geometry.origin_y, 0.0])
    image = np.where(cells == UNKNOWN, 205, np.where(cells == FREE, 254, 0)).astype(np.uint8)
    with (directory / 'map.pgm').open('wb') as stream:
        stream.write(f'P5\n{geometry.width} {geometry.height}\n255\n'.encode('ascii'))
        stream.write(image[::-1].tobytes())
    (directory / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')


def commit_bundle(staging, destination, map_frame):
    manifest = {
        'schema': 1, 'map_id': destination.parent.name, 'version': destination.name,
        'frame_id': map_frame,
        'sha256': {name: _digest(staging / name, sync=True) for name in BUNDLE_FILES},
    }
    with (staging / 'manifest.json').open('x', encoding='utf-8') as stream:
        json.dump(manifest, stream, indent=2)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    _sync_directory(staging)
    if destination.exists():
        raise FileExistsError('This map version already exists')
    # Same-filesystem rename makes the whole version visible at once.
    staging.rename(destination)
    _sync_directory(destination.parent)


def read_bundle(directory, map_frame):
    manifest = json.loads(_read_metadata(directory / 'manifest.json'))
    if (not isinstance(manifest, dict) or manifest.get('schema') != 1
            or manifest.get('map_id') != directory.parent.name
            or manifest.get('version') != directory.name or manifest.get('frame_id') != map_frame):
        raise ValueError('Bundle manifest metadata does not match the requested map and frame')
    actual = {name: _digest(directory / name) for name in BUNDLE_FILES}
    if actual != manifest.get('sha256'):
        raise ValueError('Bundle file checksum mismatch')

    metadata = yaml.safe_load(_read_metadata(directory / 'map.yaml'))
    if (not isinstance(metadata, dict)
            or any(metadata.get(key) != value for key, value in NAV2_METADATA.items())):
        raise ValueError('Unsupported map YAML')
    origin = metadata.get('origin')
    resolution = metadata.get('resolution')
    if (not isinstance(origin, list) or len(origin) != 3
            or any(type(value) not in (int, float) or not math.isfinite(value)
                   for value in [resolution, *origin])
            or origin[2] != 0.0):
        raise ValueError('Invalid resolution or origin in map YAML')

    with (directory / 'map.pgm').open('rb') as stream:
        if stream.readline(32) != b'P5\n':
            raise ValueError('Map image must be a binary PGM')
        size = stream.readline(32)
        if not re.fullmatch(rb'[0-9]{1,4} [0-9]{1,4}\n', size) or stream.readline(16) != b'255\n':
            raise ValueError('Unexpected PGM header')
        width, height = map(int, size.split())
        geometry = Geometry(width, height, float(resolution), float(origin[0]), float(origin[1]))
        geometry.validate()
        data = stream.read(width * height + 1)
        if len(data) != width * height:
            raise ValueError('PGM data length does not match its dimensions')
    image = np.frombuffer(data, dtype=np.uint8).reshape(height, width)[::-1]
    valid = (image == 205) | (image == 254) | (image == 0)
    if not valid.all():
        raise ValueError('Unexpected pixel value in trinary PGM')
    cells = np.where(image == 205, UNKNOWN, np.where(image == 254, FREE, OCCUPIED)).astype(np.int8)
    return geometry, cells
