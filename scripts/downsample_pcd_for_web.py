#!/usr/bin/env python3
"""Create a compact XYZ/I PCD suitable for browser visualization."""

import argparse
from pathlib import Path

import numpy as np


TYPE_MAP = {
    ('F', 4): '<f4',
    ('F', 8): '<f8',
    ('I', 1): '<i1',
    ('I', 2): '<i2',
    ('I', 4): '<i4',
    ('U', 1): '<u1',
    ('U', 2): '<u2',
    ('U', 4): '<u4',
}


def read_binary_pcd(path):
    metadata = {}
    with path.open('rb') as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('PCD header has no DATA line')
            text = line.decode('ascii').strip()
            if not text or text.startswith('#'):
                continue
            key, *values = text.split()
            metadata[key.upper()] = values
            if key.upper() == 'DATA':
                break

        if metadata['DATA'][0].lower() != 'binary':
            raise ValueError('Only binary PCD input is supported')
        fields = metadata['FIELDS']
        sizes = [int(value) for value in metadata['SIZE']]
        types = metadata['TYPE']
        counts = [int(value) for value in metadata.get('COUNT', ['1'] * len(fields))]
        if any(count != 1 for count in counts):
            raise ValueError('PCD fields with COUNT other than 1 are not supported')
        dtype = np.dtype([
            (name, TYPE_MAP[(kind, size)])
            for name, kind, size in zip(fields, types, sizes)
        ])
        points = int(metadata['POINTS'][0])
        return np.fromfile(stream, dtype=dtype, count=points)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--leaf-size', type=float, default=0.10)
    args = parser.parse_args()

    if args.leaf_size <= 0.0:
        raise ValueError('leaf-size must be positive')
    cloud = read_binary_pcd(args.input)
    for required in ('x', 'y', 'z'):
        if required not in cloud.dtype.names:
            raise ValueError(f'PCD is missing field {required}')

    xyz = np.column_stack((cloud['x'], cloud['y'], cloud['z'])).astype('<f4')
    valid = np.isfinite(xyz).all(axis=1)
    xyz = xyz[valid]
    source_indices = np.flatnonzero(valid)
    voxel = np.floor(xyz / args.leaf_size).astype(np.int32)
    _, selected = np.unique(voxel, axis=0, return_index=True)
    selected.sort()
    xyz = xyz[selected]

    output = np.empty((len(xyz), 4), dtype='<f4')
    output[:, :3] = xyz
    if 'intensity' in cloud.dtype.names:
        output[:, 3] = cloud['intensity'][source_indices[selected]].astype('<f4')
    else:
        output[:, 3] = 0.0

    args.output.parent.mkdir(parents=True, exist_ok=True)
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z intensity\n'
        'SIZE 4 4 4 4\n'
        'TYPE F F F F\n'
        'COUNT 1 1 1 1\n'
        f'WIDTH {len(output)}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {len(output)}\n'
        'DATA binary\n'
    ).encode('ascii')
    with args.output.open('wb') as stream:
        stream.write(header)
        output.tofile(stream)
    print(
        f'Web PCD: {len(cloud)} -> {len(output)} points '
        f'(leaf={args.leaf_size:.3f} m): {args.output}')


if __name__ == '__main__':
    main()
