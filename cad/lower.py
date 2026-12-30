# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 红象 Robot
"""C1. One-piece lower alignment gauge for the 70 mm fork.
Millimetres. X towards the bill, Z up. Nominal table is Z=0.
No template mesh, robot model or external CAD file is read.
"""

import cadquery as cq

FACE = 17.333087530517577
HOLES = (
    (-0.0003198892341226133, 79.67944792283248),
    (-0.00031988923404242456, 87.4740911479657),
)
PILOT = 2.50  # cylindrical pilot, not modelled threads
DEPTH = 13.0
OUTSIDE = 64.5  # half span across ankle guides
BACK = -21.15
TOP = 78.40
HEEL = 19.6


def box(x, xx, y, yy, z, zz, r=0.0, along="X"):
    p = cq.Solid.makeBox(xx - x, yy - y, zz - z, (x, y, z))
    if r:
        p = cq.Workplane(obj=p).edges("|" + along).fillet(r).val()
    return p


def yz(points, x, xx):
    wire = cq.Wire.makePolygon([(x, y, z) for y, z in points], close=True)
    return cq.Solid.extrudeLinear(wire, [], (xx - x, 0, 0))


def xz(points, y, yy):
    wire = cq.Wire.makePolygon([(x, y, z) for x, z in points], close=True)
    return cq.Solid.extrudeLinear(wire, [], (0, yy - y, 0))


def reflected(parts):
    return parts + [p.mirror("XZ") for p in parts]


def lower():
    # Continuous table datum, grip window and necked attachment block.
    parts = [
        box(2.34, FACE, -8.8, 8.8, 0, 61.6, 2.4, "Z"),
        box(-2, FACE, -34.8, 34.8, 57.8, 63.95, 2.4),
        box(-2, FACE, -5.4, 5.4, 60, 92.3456, 1.6),
    ]
    # Two rising shoulders. Relieved behind the hip covers, stop short
    # of the underside of the upper servos. Two ribs brace the centre.
    half = [
        yz([(5, 48), (7.5, 48), (17.3, 58.4), (5, 61)], 3.3, FACE),
        yz(
            [
                (22, 58.6),
                (31.5, 58.6),
                (42, 66.5),
                (46, 66.5),
                (46, 75.7),
                (31.4, 75.7),
                (29.65, 74),
                (29.65, 62.9),
                (22, 62.9),
            ],
            -2,
            FACE,
        ),
        box(-2, FACE, 29.65, 37.85, 63.3, 78.4, 1.6),
        box(BACK, FACE, 44.15, 51.8, 66.5, TOP, 1.7),
        box(BACK, -10.9, 44.15, 51.8, HEEL, TOP, 1.7),
        box(BACK, -10.9, 44.15, OUTSIDE, HEEL, 52.1, 2.7),
        xz(
            [(-15, 30), (-11, 30), (FACE, 61.5), (FACE, 70), (14.5, 70), (-15, 41.5)],
            44.15,
            51.8,
        ),
    ]
    parts += reflected(half)
    frame = parts[0].fuse(*parts[1:]).clean()
    tools = [box(0, FACE + 2, -4.4, 4.4, 9, 49, 4.3)]
    tools += reflected([box(-23, -9, 53.25, 59.65, 26.7, 45, 3.1)])
    # Chamfer the outer toes to clear both ankle lips while retaining the span.
    tools += reflected(
        [
            yz(
                [(62.0, 17), (67, 17), (67, 28), (64.50, 27), (63.8, 26), (63.8, 22)],
                -23,
                -9,
            )
        ]
    )
    for y, z in HOLES:
        tools.append(
            cq.Solid.makeCylinder(PILOT / 2, DEPTH + 1, (FACE - DEPTH, y, z), (1, 0, 0))
        )
        tools.append(
            cq.Solid.makeCone(
                PILOT / 2, PILOT / 2 + 0.55, 0.55, (FACE - 0.40, y, z), (1, 0, 0)
            )
        )
    obj = frame.cut(*tools).clean()
    if not obj.isValid() or len(obj.Solids()) != 1:
        raise ValueError("Check solids after any dimension change")
    return obj.Solids()[0]


if __name__ == "__main__":
    from pathlib import Path

    cq.exporters.export(lower(), str(Path.cwd() / "C1-rebuilt.step"))
