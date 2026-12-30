# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 红象 Robot
"""A and B. The 70 mm torso fork, lateral clip and latch samples.
All dimensions in mm. Includes relief behind the two hip plates.
"""

import cadquery as cq
from lower import FACE as face
from lower import HOLES
from lower import box as b
from lower import xz as section

MOUNT_Z = 75.5375715542068
front = 25.091182318115234


def clean(part):
    part = part.clean()
    if not part.isValid() or len(part.Solids()) != 1:
        raise ValueError("Invalid body")
    return part.Solids()[0]


def join(parts):
    return clean(parts[0].fuse(*parts[1:]))


def rnd(x0, x1, y0, y1, z0, z1, r, axis="X"):
    return b(x0, x1, y0, y1, z0, z1, r, axis)


def plan(ps, z0, z1):
    return cq.Solid.extrudeLinear(
        cq.Wire.makePolygon([(x, y, z0) for x, y in ps], close=True),
        [],
        (0, 0, z1 - z0),
    )


def hole(x0, x1, y, z, r):
    return cq.Solid.makeCylinder(r, x1 - x0, (x0, y, z), (1, 0, 0))


def flip(p):
    return p.mirror("YZ", (26, 0, 0))


def two(p):
    return [p, flip(p)]


def rel(p):
    return [p, p.mirror("XZ")]


def rad(x0, x1, y0, y1, z0, z1, r):
    return rnd(x0, x1, y0, y1, z0, z1, r, "Z")


Z0 = 191.45
ZT = 201.05


def dock():
    # Twin smooth ramps. Each end of the fork deflects out by 0.55 mm,
    # then returns into a side recess. No compression of the neck.
    support = [
        b(9, 44.5, 17.97, 26.6, 186.6, Z0 - 0.30),
        b(9, 44.5, 17.97, 26.6, ZT + 0.30, 204.10),
        b(15.95, 36.05, 17.97, 26.6, 190, 202.8),
        b(36.58, 44.5, -15, 20, 186.5, Z0 - 0.30),
        b(36.58, 44.5, -15, 20, ZT + 0.30, 204.10),
    ]
    # Bottom face of upper bridge supported at its far end by front rail.
    support += [b(42.05, 44.5, -15, 20, 189, 203)]
    p = plan(
        [
            (16.7, 18.15),
            (15.95, 18.15),
            (15.0, 21.1),
            (15.0, 22.0),
            (15.95, 23.65),
            (16.7, 23.65),
        ],
        192.10,
        200.40,
    )
    support += two(p)
    return join(support)


def chassis():
    # Interface taken from the 04 -> 06 measurement. Preserve original depth,
    # the counterbore, 7.795 mm pitch, baseline fore-aft length and neck axis.
    X = 44.5
    z = MOUNT_Z
    fork_half = 35.0
    inside = 32.02
    back = -26.547
    parts = [
        rnd(face, front, -5.10032, 5.09968, z, 102, 1.0),
        rnd(18.90, X, -fork_half, fork_half, 99.15, 106.92, 1.3),
        section(
            [
                (front - 0.5, 95.5),
                (front + 1.5, 95.5),
                (32, 99.8),
                (front - 0.5, 101.5),
            ],
            -4.7,
            4.7,
        ),
        rnd(36.58, X, -14, 24.4, 103, 188, 2.3),
        b(36.58, X, 17.97, 26.60, 156.8, 190),
        rnd(32.0, X, -12.5, 22, 104.5, 116.1, 1.25),
        section([(36.55, 105), (44.5, 105), (44.5, 125), (36.55, 117)], -13, 23),
        b(20.6, 39.8, 17.97, 26.60, 156.5, 185.6),
        b(13, 42, 17.97, 26.60, 182, 188),
        dock(),
    ]
    # Light-contact side walls follow the original 70 mm setup.
    # The underside of the toe rests clear of the yaw plates.
    for s in (1, -1):
        edge = inside if s == 1 else 32.40
        rail = rnd(back, X, edge, fork_half, 99.15, 121.5, 0.96)
        lip = rnd(back, 25, 29.52, fork_half, 99.15, 106.92, 1.0)
        parts.extend(
            [rail if s == 1 else rail.mirror("XZ"), lip if s == 1 else lip.mirror("XZ")]
        )
    # Narrow sagittal jaw along each servo case. Reference gap 0.58 mm.
    parts.extend(
        [
            rnd(36.49, X, -6.3, 6.3, 149.7, 159, 1.15),
            rnd(36.49, X, -6.3, 6.3, 174.7, 183, 1.15),
        ]
    )
    body = join(parts)
    cuts = []
    for y, h in HOLES:
        cuts.extend(
            [
                hole(face - 1, front + 2, y, h, 1.65),
                hole(front - 3, front + 2, y, h, 2.90),
            ]
        )
    for y in [-26.5, -8.5, 8.5, 26.5]:
        cuts.append(hole(17, 47, y, MOUNT_Z + 26.008, 2.1))
    # Clear both bearing crowns in the assembled and insertion positions.
    for y in [-17.5, 17.5]:
        cuts.append(hole(16, 24, y, 89.027, 11.52))
    cuts += [
        rnd(28, 47, -8.6, 16.7, 119.6, 142.2, 5.5),
        rnd(30, 47, -8.6, 12.3, 162.5, 171.6, 4.15),
        rnd(28, 47, -9.1, 9.1, 107.9, 114.3, 3.1),
        hole(24, 46, 0, 152.969, 2.35),
        hole(24, 46, 0, 177.969, 2.35),
        b(43.8, 46, -0.5, 0.5, 144.2, 149.4),
        b(43.8, 46, -0.5, 0.5, 156.4, 161.5),
    ]
    # Side sight window onto the joint for the old screw pattern.
    cuts.append(cq.Solid.makeCylinder(2, 16, (26, 16, 183), (0, 1, 0)))
    frame = clean(body.cut(*cuts))
    return clean(frame.cut(*rel(b(18.35, 19.60, 5.25, 29.52, 98.9, 107.2))))


def fork_core():
    # The shoulder on each tine bottoms at y=17.97. Arm bases keyed to the
    # pull bar, freedom to flex in X. Symmetry about x=26.
    bridge = rad(7.5, 44.5, -29, -18.02, Z0, ZT, 1.7)
    left = plan(
        [
            (10.2, -23),
            (15.55, -23),
            (15.55, 18.5),
            (14.72, 20.96),
            (14.72, 22.28),
            (15.55, 23.68),
            (15.55, 27.9),
            (14.55, 29.35),
            (12.9, 29.35),
            (11.95, 28),
            (11.95, -14),
            (10.2, -15.8),
        ],
        Z0,
        ZT,
    )
    return join([bridge] + two(left))


def clip():
    pad = fork_core()
    items = [
        pad,
        rad(-12, 68, -31.4, -22, Z0, 198.7, 2.2),
        rad(-11, 9.5, -41.6, 29.2, Z0, 198.7, 2.4),
        rad(43.3, 72, -49.95, -15.1, Z0, 198.7, 2.5),
        rad(46.0, 72, -20, 14.8, Z0, 198.7, 2.5),
        rad(-11, -4.55, -42.9, -37.55, 195, 215, 1.0),
        rad(58, 69, -50.3, -45.63, 195, 215, 1.4),
    ]
    # Guide shoulders and depth stops outside the spring arms.
    items += [
        b(5.0, 9.6, -24, 17.97, Z0, ZT),
        b(42.3, 48, -24, -15.0, Z0, ZT),
        b(45.35, 48, -19.5, 14.50, Z0, ZT),
    ]
    # Back two points support fixed lower shell. Forward two steps indicate
    # jaw height without using the mobile jaw as a structural clamp.
    for y in [-25, 6]:
        rear_y = -26.0 if y < 0 else 18.8
        items.append(rad(-9, 5.6, rear_y, rear_y + 8.5, 197, 205.02, 1.75))
        items.append(rad(55.4, 70, y, y + 8, 197, 204.18, 1.75))
    # Pull lip and raised grip stripes.
    items.append(rad(11, 41, -39, -24, Z0, 198.7, 2.4))
    for y in [-37.0, -34.5, -32.0]:
        items.append(rad(17.0, 35.0, y, y + 1.1, 198, 199.5, 0.5))
    a = join(items)
    cuts = [
        rad(-6, 5, -12, 1, 190, 202, 3),
        rad(50, 68, -12, 1, 190, 202, 3),
        rad(50, 66, -40.4, -30, 190, 202, 3),
        rad(19, 33, -28, -22, 190, 202, 2.9),
    ]
    return clean(a.cut(*cuts))


def coupons(items):
    # Same print directions, spring lengths, spacing, ribs, hard stop and channel.
    return {
        "T1": clean(items["A"].intersect(b(7, 48, -16, 28, 186.85, 205))),
        "T2": clean(items["B"].intersect(b(9.9, 44.75, -30, 31, 190, 202))),
    }
