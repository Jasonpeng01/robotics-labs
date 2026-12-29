"""A deterministic, metre-scale freight yard made from sampled surfaces and lines.

This is geometry for an algorithm demonstration, not a physical LiDAR simulator.
The matched points keep their order for scoring only. ICP never sees that order.
"""
import numpy as np


def make_yard(seed=42):
    rng = np.random.default_rng(seed)
    parts = []

    def line(p, q, step=.085):
        count = 1 + int(np.ceil(np.linalg.norm(np.subtract(q, p)) / step))
        parts.append(np.linspace(p, q, count))

    def box(x, y, z, length, width, height, density=12):
        # Base centre and dimensions. Give the surface a sparse interior and crisp edges.
        origin = np.array([x - length/2, y - width/2, z])
        size = np.array([length, width, height])
        for i in range(3):
            j, k = (i + 1) % 3, (i + 2) % 3
            for side in (0, 1):
                for edge in (0, 1):
                    start = origin.copy()
                    start[j] += side * size[j]
                    start[k] += edge * size[k]
                    end = start.copy()
                    end[i] += size[i]
                    line(start, end)
                face = rng.random((int(density * size[j] * size[k]), 3))
                face[:, i] = side
                parts.append(origin + face * size)

    def container(x, y, z, length=5.9):
        box(x, y, z, length, 2.3, 2.45, 7)
        for side in (-1, 1):
            edge = y + side * 1.155
            for pos in np.arange(x - length/2 + .2, x + length/2, .28):
                line([pos, edge, z+.1], [pos, edge, z+2.35], .145)
            for dy in (-.69, -.29, .29, .69):
                end = x + side * (length/2 + .015)
                line([end, y+dy, z], [end, y+dy, z+2.45])

    container(-5.6, 3.9, 0)
    container(-5.6, 3.9, 2.47)
    container(.85, 3.9, 0)
    # Truck, cab, wheels and trailer.
    box(-3.3, -2.4, .68, 7.6, 2.15, .27)
    container(-2.3, -2.4, .98, 5.55)
    box(-6.23, -2.4, .68, 1.85, 2.25, 1.14)
    box(-6.14, -2.4, 1.82, 1.64, 2.18, 1.02, 3)
    box(-6.14, -2.4, 2.84, 1.71, 2.24, .13)
    for x in (-6.1, -2, -.85):
        for side in (-1, 1):
            for radius in (.21, .47):
                angle = np.linspace(0, 2*np.pi, 56)
                parts.append(np.column_stack((x + np.cos(angle) * radius,
                                              np.full(len(angle), -2.4 + side * 1.08),
                                              .49 + np.sin(angle) * radius)))
    # A rail-mounted gantry, diagonal truss braces, hoist and spreader.
    for y in (-4.6, 4.6):
        box(6.5, y, .12, 3.7, .55, .42)
        for side in (-1, 1):
            x = 6.5 + side * 1.45
            box(x, y, .54, .35, .36, 6.65)
            line([x, y, 1.2], [13-x, y, 6.8], .06)
            line([x, y, 5.3], [x, y*.57, 7.25])
            box(x, 0, 7.2, .46, 11.7, .68)
        box(6.5, y, 6.84, 3.4, .48, .36)
    box(6.5, -.75, 7.91, 3.55, 1.65, .52)
    box(5.1, 2.7, 5.95, 1.26, 1.37, 1.22)
    for x in (5.44, 7.56):
        for y in (-1.27, -.23):
            line([x, y, 4.16], [x, y, 7.92], .06)
    box(6.5, -.75, 3.94, 3.5, 1.6, .22)
    # Pallets with deliberately different gaps to expose radius sensitivity.
    for x, y, h in [(3, -3, 1.3), (3, -1.3, 1.9), (3, .61, 1.0), (-8, -5, .88)]:
        box(x, y, .05, 1.24, 1.29, h, 30)
    for x in (-4, -2, 0, 2, 4, 6, 8):
        line([x, -5.55, 0], [x+1, -5.55, 0], .05)
    for y in (-.18, 1.66):
        line([-9, y, 0], [9, y, 0], .08)

    # Sparse scan arcs mark the ground. Keep the sensor origin above it.
    for radius in np.arange(1, 21, .36):
        angle = np.arange(0, np.pi, .16/radius)
        ring = np.column_stack((radius*np.cos(angle), radius*np.sin(angle)-6,
                                np.zeros(len(angle))))
        parts.append(ring[(abs(ring[:, 0]) < 9.6) & (ring[:, 1] < 6)])
    target = np.vstack(parts)
    target += rng.normal(0, .012, target.shape)
    theta = np.radians(8)
    rotation = np.array([[np.cos(theta), -np.sin(theta), 0],
                         [np.sin(theta), np.cos(theta), 0], [0, 0, 1.]])
    source = target @ rotation.T + [.68, -.44, .24] + rng.normal(0, .02, target.shape)
    # A wall visible only in the source scan. Its correspondences bias ordinary ICP.
    wall = rng.uniform([10.2, -4.7, 0], [10.3, 4.7, 4.3], (len(source)//7, 3))
    source = np.vstack([source, wall])
    speckle = rng.uniform([-10, -6, 0], [10, 6, 8.5], (180, 3))
    return source, target, np.vstack([target, speckle])
