# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 红象 Robot
"""Run python cad/build.py [new-output-directory]. Never overwrite a release."""

import sys
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import cadquery as cq
import trimesh
from lower import box, lower
from upper import chassis, clean, clip, coupons

NAMES = {
    "A": "A-fork-70",
    "B": "B-neck-clip",
    "C": "C1-base",
    "T1": "T1-guide",
    "T2": "T2-latch",
    "T3": "T3-fork-holes",
    "T4": "T4-pilot-block",
}


def solids():
    parts = {"A": chassis(), "B": clip(), "C": lower()}
    parts.update(coupons(parts))
    # Coupon for checking the actual screws and tapping workflow before
    # committing to a complete print. Two unmodified sides of the joint.
    parts["T3"] = clean(parts["A"].intersect(box(14, 28, -6, 6, 75, 92.3456)))
    parts["T4"] = clean(parts["C"].intersect(box(-3, 20, -6, 6, 75.53757, 93)))
    return parts


def mesh(part):
    vertices, faces = part.tessellate(0.020, 0.100)
    return trimesh.Trimesh([v.toTuple() for v in vertices], faces)


def printed(part, key):
    m = mesh(part)
    if key in ("A", "T1", "C", "T3", "T4"):
        # +X face down for A, C and corresponding samples
        m.vertices = m.vertices[:, [1, 2, 0]] * [1, -1, -1]
    m.apply_translation(-m.bounds.mean(axis=0))
    m.apply_translation([0, 0, -m.bounds[0, 2]])
    if not m.is_volume or m.body_count != 1:
        raise ValueError(f"Not a single solid: {key}")
    return m


def plate(dest, layout, meshes):
    """Portable geometry-only 3MF. No profile, serial number, or G-code."""
    model = ET.Element(
        "model",
        {
            "unit": "millimeter",
            "xml:lang": "en-US",
            "xmlns": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
        },
    )
    res = ET.SubElement(model, "resources")
    build = ET.SubElement(model, "build")
    for i, (code, x, y) in enumerate(layout, 1):
        m = meshes[code]
        obj = ET.SubElement(res, "object", id=str(i), type="model", name=NAMES[code])
        model_mesh = ET.SubElement(obj, "mesh")
        v = ET.SubElement(model_mesh, "vertices")
        f = ET.SubElement(model_mesh, "triangles")
        for p in m.vertices:
            ET.SubElement(v, "vertex", **dict(zip("xyz", (f"{r:.7f}" for r in p))))
        for t in m.faces:
            ET.SubElement(f, "triangle", **dict(zip(("v1", "v2", "v3"), map(str, t))))
        ET.SubElement(
            build, "item", objectid=str(i), transform=f"1 0 0 0 1 0 0 0 1 {x} {y} 0"
        )
    with ZipFile(dest, "w", ZIP_DEFLATED) as z:
        z.writestr(
            "[Content_Types].xml",
            '<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>',
        )
        z.writestr(
            "_rels/.rels",
            '<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        )
        z.writestr(
            "3D/3dmodel.model",
            ET.tostring(model, encoding="utf-8", xml_declaration=True),
        )


def export(out):
    parts = solids()
    out.mkdir(exist_ok=False, parents=True)
    for folder in ("models", "print", "test-fit"):
        (out / folder).mkdir()
    ass = cq.Assembly(name="Jig70")
    meshes = {}
    for k, p in parts.items():
        if k in "ABC":
            ass.add(p, name=NAMES[k], color=cq.Color(0.96, 0.96, 0.96))
        dest = (
            out / ("test-fit" if k.startswith("T") else "print") / (NAMES[k] + ".stl")
        )
        printed(p, k).export(dest)
        meshes[k] = trimesh.load_mesh(dest)
        print(k, meshes[k].extents.round(3), "mm")
    ass.export(str(out / "models/Jig70-assembly.step"))
    plate(
        out / "print/Jig70.3mf",
        [("A", 50, 80), ("B", 168, 73), ("C", 162, 192)],
        meshes,
    )
    plate(out / "test-fit/Clip.3mf", [("T1", 99, 128), ("T2", 156, 128)], meshes)
    plate(out / "test-fit/Screws.3mf", [("T3", 110, 128), ("T4", 146, 128)], meshes)


if __name__ == "__main__":
    export(Path(sys.argv[1]) if len(sys.argv) > 1 else Path("rebuilt"))
