"""Write low-polygon copies of the CAD meshes to meshes/low/ (originals are untouched).

Software rendering (WSL, VMs, laptops without a working GPU path) slows down sharply with the
full CAD meshes (about 550,000 triangles). The low copies keep the shape at demo distance.

    pip install fast-simplification numpy
    python tools/simplify_meshes.py
"""
import os
import struct
import sys

import fast_simplification
import numpy as np

TARGETS = {                      # maximum triangles per mesh
    'base_link.stl': 80000,
    'front_left_wheel_link.stl': 2500,
    'front_right_wheel_link.stl': 2500,
    'rear_left_wheel_link.stl': 2500,
    'rear_right_wheel_link.stl': 2500,
    'ultrasonic_yoke_link.stl': 2500,
    'webcam_tilt_link.stl': 2500,
    'webcam_slider_link.stl': 2500,
}


def read_stl(path):
    with open(path, 'rb') as f:
        f.read(80)
        n = struct.unpack('<I', f.read(4))[0]
        data = np.frombuffer(f.read(50 * n), dtype=np.dtype(
            [('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    tri = data['v'].reshape(-1, 3).astype(np.float64)
    verts, inv = np.unique(np.round(tri, 7), axis=0, return_inverse=True)
    return verts, inv.reshape(-1, 3).astype(np.int64)


def write_stl(path, verts, faces):
    v = verts[faces].astype(np.float32)
    nrm = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(faces), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    rec['n'] = nrm
    rec['v'] = v
    with open(path, 'wb') as f:
        f.write(b'low-poly copy made by tools/simplify_meshes.py'.ljust(80, b' '))
        f.write(struct.pack('<I', len(faces)))
        f.write(rec.tobytes())


def main():
    pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    src_dir = os.path.join(pkg, 'meshes')
    out_dir = os.path.join(src_dir, 'low')
    os.makedirs(out_dir, exist_ok=True)
    total_in = total_out = 0
    for name, target in TARGETS.items():
        verts, faces = read_stl(os.path.join(src_dir, name))
        n_in = len(faces)
        if n_in > target:
            reduction = 1.0 - target / n_in
            verts, faces = fast_simplification.simplify(verts, faces, target_reduction=reduction)
        write_stl(os.path.join(out_dir, name), verts, faces)
        lo, hi = verts.min(0), verts.max(0)
        print(f'{name:28s} {n_in:>7,} -> {len(faces):>6,} triangles   extent {np.round(hi - lo, 4)}')
        total_in += n_in
        total_out += len(faces)
    print(f'total {total_in:,} -> {total_out:,} triangles ({100 * total_out / total_in:.1f} %)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
