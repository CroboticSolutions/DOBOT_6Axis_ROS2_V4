"""Dobot ES01 suction cup as STL meshes (m), for cra_description and dobot_rviz: python3 make_es01.py

Sizes: Dobot publishes 74 x 65 x 65 mm; the rest is measured on its product picture (+-1.5 mm). Frame of link
`es01`: origin on the CR5AF's flange face, z out of the flange, x = the 65 mm side, y = the 74 mm side.
  es01_body.STL         the housing
  es01_cup_<k>.STL      the silicone cup, lip pressed in by k mm (0 = at rest, tip at z 78.5 mm). The simulated
                        conveyors (apple_conveyor_gazebo, apple_conveyor_mujoco) show the one that fits the apple.
"""
import math
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
OUT = [HERE, HERE.parents[2] / 'dobot_rviz/meshes/cr5af']
LEVELS = 6            # 0..5 mm
N = 72


def write(name, tris):
    tris = np.asarray(tris, float) / 1000
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    keep = np.linalg.norm(n, axis=1) > 1e-14
    tris, n = tris[keep], n[keep]
    rec = np.zeros(len(tris), dtype=[('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    rec['n'], rec['v'] = n / np.linalg.norm(n, axis=1)[:, None], tris.reshape(-1, 9)
    for d in OUT:
        (d / name).write_bytes(b'ES01'.ljust(80) + np.uint32(len(tris)).tobytes() + rec.tobytes())


def loft(rings, closed):
    """Triangles between consecutive rings (N, 3), counter-clockwise seen from +z, z rising along them; closed: the
    last ring joins the first (a torus), else both ends get a cap."""
    tris = []
    for a, b in zip(rings, rings[1:] + ([rings[0]] if closed else [])):
        a2, b2 = np.roll(a, -1, 0), np.roll(b, -1, 0)
        tris += list(np.stack([a, a2, b2], 1)) + list(np.stack([a, b2, b], 1))
    if not closed:
        for r, flip in ((rings[0], True), (rings[-1], False)):
            c = np.broadcast_to(r.mean(0), r.shape)
            t = np.stack([c, r, np.roll(r, -1, 0)], 1)
            tris += list(t[:, ::-1] if flip else t)
    return tris


def circle(r, z):
    t = np.arange(N) * 2 * math.pi / N
    return np.c_[r * np.cos(t), r * np.sin(t), np.full(N, z)]


def rounded(hx, hy, rc, z):
    """Rounded rectangle, one point per direction as in circle()."""
    ring = circle(1.0, z)
    for p in ring:
        u, lo, hi = np.abs(p[:2]), 0.0, 2 * (hx + hy)
        for _ in range(40):         # bisection on the signed distance along the ray
            s = (lo + hi) / 2
            q = u * s - [hx - rc, hy - rc]
            inside = np.linalg.norm(np.maximum(q, 0)) + min(max(q), 0) < rc
            lo, hi = (s, hi) if inside else (lo, s)
        p[:2] *= lo
    return ring


def cup(press):
    """Closed profile (radius, z), outer wall down to the lip, inner wall back up; the skirt bulges and flares as the
    lip is pushed in."""
    neck, lip, z0, z1 = 13.3, 17.5 + 0.35 * press, 72.8, 78.5 - press
    s = np.linspace(0, 1, 9)
    r = neck + (lip - neck) * s + 0.45 * press * np.sin(math.pi * s)
    z = z0 + (z1 - z0) * s
    outer = [(neck, 70.3), *zip(r, z)]
    return outer + [(a - 1.1, b - (0.25 if i > 1 else 0)) for i, (a, b) in reversed(list(enumerate(outer)))]


if __name__ == '__main__':
    write('es01_body.STL', loft([circle(32.7, 0), circle(32.7, 11)] +
                                [(1 - s) * circle(32.7, 11 + 12 * s) + s * rounded(32.5, 37, 9, 11 + 12 * s)
                                 for s in np.linspace(0.2, 1, 5)] +
                                [rounded(32.5, 37, 9, 64), rounded(31.5, 36, 8, 65)], closed=False))
    for k in range(LEVELS):
        write(f'es01_cup_{k}.STL', loft([circle(r, z) for r, z in cup(k)], closed=True))
