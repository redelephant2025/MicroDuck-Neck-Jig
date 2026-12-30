# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 红象 Robot
"""Verify the three-part STEP, printable meshes, print orientation and 3MF contents."""

import sys
from itertools import combinations
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import cadquery as cq
import numpy as np
import trimesh
from build import NAMES, printed, solids
from lower import DEPTH, FACE, HOLES
from upper import front, hole


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def check_plate(f, codes, meshes):
    with ZipFile(f) as archive:
        check(archive.testzip() is None, "Broken 3MF")
        check(
            not any(p.lower().endswith(".gcode") for p in archive.namelist()),
            "Unexpected G-code",
        )
        model = ET.fromstring(archive.read("3D/3dmodel.model"))
    check(model.get("unit") == "millimeter", "Unexpected units")
    objects = {o.get("id"): o for o in model.findall("./{*}resources/{*}object")}
    parts = model.findall("./{*}build/{*}item")
    check(len(objects) == len(parts) == len(codes), "Incorrect count")
    bounds = []
    for key, item in zip(codes, parts):
        obj = objects[item.get("objectid")]
        check(obj.get("name") == NAMES[key], "Unexpected part")
        vertices = np.array(
            [[float(v.get(n)) for n in "xyz"] for v in obj.findall(".//{*}vertex")]
        )
        faces = np.array(
            [
                [int(t.get(n)) for n in ("v1", "v2", "v3")]
                for t in obj.findall(".//{*}triangle")
            ]
        )
        matrix = np.fromstring(item.get("transform"), sep=" ").reshape(4, 3)
        check(np.array_equal(matrix[:3], np.eye(3)), "Unexpected transform")
        check(
            np.allclose(vertices, meshes[key].vertices, atol=0.000001, rtol=0),
            key + " vertex mismatch",
        )
        check(np.array_equal(faces, meshes[key].faces), key + " triangle mismatch")
        placed = vertices + matrix[3]
        lo, hi = placed.min(0), placed.max(0)
        check(
            abs(lo[2]) < 0.0001 and min(lo[:2]) > 8 and max(hi[:2]) < 248,
            "Outside layout margins",
        )
        for a, b in bounds:
            check(np.max(np.maximum(a - hi, lo - b)) > 8, "Insufficient print spacing")
        bounds.append((lo, hi))
    print(f.name, "PASS", len(parts), "parts")


def main(root):
    cad = solids()
    step = cq.importers.importStep(str(root / "models/Jig70-assembly.step")).val()
    check(
        step.isValid() and len(step.Solids()) == 3, "Assembly must contain three solids"
    )
    for a, b in combinations(step.Solids(), 2):
        check(abs(a.intersect(b).Volume()) < 0.00001, "STEP solids overlap")
    meshes = {}
    for k, v in cad.items():
        if k in "ABC":
            loaded = min(
                step.Solids(), key=lambda part: abs(part.Volume() - v.Volume())
            )
            check(abs(v.Volume() - loaded.Volume()) < 0.001, "STEP volume mismatch")
            check(
                (v.Center() - loaded.Center()).Length < 0.00001,
                "STEP placement mismatch",
            )
        folder = "test-fit" if k.startswith("T") else "print"
        m = trimesh.load_mesh(root / folder / (NAMES[k] + ".stl"))
        check(
            m.is_volume
            and m.body_count == 1
            and m.nondegenerate_faces().all()
            and m.unique_faces().all(),
            k + " topology",
        )
        check(
            abs(v.Volume() - m.volume) / v.Volume() < 0.001,
            k + " unexpected STL volume",
        )
        nominal = printed(v, k)
        check(np.max(np.abs(m.bounds - nominal.bounds)) < 0.0001, k + " orientation")
        meshes[k] = m
    for file, keys in [
        ("print/Jig70.3mf", ("A", "B", "C")),
        ("test-fit/Clip.3mf", ("T1", "T2")),
        ("test-fit/Screws.3mf", ("T3", "T4")),
    ]:
        check_plate(root / file, keys, meshes)
    # Clearance through A and the unthreaded Ø2.50 pilot in C are checked
    # separately. This is not a thread or load simulation.
    check(
        abs(HOLES[1][1] - HOLES[0][1] - 7.7946432) < 0.00001,
        "Unexpected mounting pitch",
    )
    for y, z in HOLES:
        head = hole(front - 3, front, y, z, 2.75)
        shank = hole(front - 15, front - 3, y, z, 1.50)
        check(
            cad["A"].intersect(head.fuse(shank)).Volume() < 1e-6,
            "Head/shank obstruction",
        )
        bore = hole(FACE - DEPTH + 0.0001, FACE + 0.1, y, z, 1.2499)
        check(cad["C"].intersect(bore).Volume() < 1e-6, "Blind hole not clear")
        check(0 < 12 - (front - 3 - FACE) < DEPTH, "Check screw length")
    print("PASS: 3 STEP bodies, 7 STL meshes, 3 plates, 2 nominal screw paths")


if __name__ == "__main__":
    main(
        Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
    )
