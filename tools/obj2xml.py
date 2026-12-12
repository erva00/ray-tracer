#!/usr/bin/env python3
"""Converts a triangulated Wavefront OBJ (e.g. exported from Blender with
"Triangulate Faces", "Write Normals" and "Include UVs" checked) into a scene XML
for the ray tracer. Camera/lights/material are simple defaults; edit them after.

Usage: python3 tools/obj2xml.py model.obj scenes/model.xml
"""
import sys


def main(src, dst):
    v, vt, vn, faces = [], [], [], []
    for line in open(src):
        p = line.split()
        if not p:
            continue
        if p[0] == "v":
            v.append(p[1:4])
        elif p[0] == "vt":
            vt.append(p[1:3])
        elif p[0] == "vn":
            vn.append(p[1:4])
        elif p[0] == "f":
            toks = p[1:]
            for i in range(1, len(toks) - 1):  # fan-triangulate polygons
                faces.append(" ".join([toks[0], toks[i], toks[i + 1]]))
    xml = f"""<scene>
    <maxraytracedepth>3</maxraytracedepth>
    <background>0 0 0</background>
    <camera>
        <position>0 1 5</position>
        <gaze>0 -0.2 -1</gaze>
        <up>0 1 0</up>
        <nearplane>-1 1 -1 1</nearplane>
        <neardistance>1.5</neardistance>
        <imageresolution>800 800</imageresolution>
    </camera>
    <lights>
        <ambientlight>25 25 25</ambientlight>
        <pointlight id="1"><position>3 5 5</position><intensity>3000 3000 3000</intensity></pointlight>
    </lights>
    <materials>
        <material id="1">
            <ambient>0.2 0.2 0.2</ambient><diffuse>0.7 0.7 0.7</diffuse><specular>0.5 0.5 0.5</specular>
            <phongexponent>32</phongexponent><mirrorreflectance>0 0 0</mirrorreflectance>
            <texturefactor>0</texturefactor>
        </material>
    </materials>
    <vertexdata>
{chr(10).join("        " + " ".join(x) for x in v)}
    </vertexdata>
    <texturedata>
{chr(10).join("        " + " ".join(x) for x in vt)}
    </texturedata>
    <normaldata>
{chr(10).join("        " + " ".join(x) for x in vn)}
    </normaldata>
    <objects>
        <mesh id="1">
            <materialid>1</materialid>
            <faces>
{chr(10).join("                " + f for f in faces)}
            </faces>
        </mesh>
    </objects>
</scene>
"""
    open(dst, "w").write(xml)
    print(f"{len(v)} vertices, {len(faces)} triangles -> {dst}")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
