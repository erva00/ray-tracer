#!/usr/bin/env python3
"""Generates the test scenes and the texture used in the README.

All meshes are generated procedurally here (torus knot, floor, mirror wall),
so the mesh data is our own.

Usage: python3 tools/gen_scenes.py  (writes into scenes/)
"""
import math
import os
import struct
import zlib

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scenes")


# ------------------------------------------------------------------ texture (PNG, no dependencies)
def write_png(path, w, h, pixel):
    raw = bytearray()
    for y in range(h):
        raw.append(0)  # filter type: none
        for x in range(w):
            raw.extend(pixel(x, y))

    def chunk(tag, data):
        c = tag + data
        return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(bytes(raw), 9))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def texture_pixel(x, y):
    # 8x8 checkerboard, warm/cool tiles with a soft diagonal gradient
    n = 256 // 8
    checker = ((x // n) + (y // n)) % 2
    g = (x + y) / 510.0
    if checker:
        return (int(230 - 60 * g), int(170 - 40 * g), int(60 + 40 * g))
    return (int(40 + 40 * g), int(90 + 60 * g), int(160 + 60 * g))


# ------------------------------------------------------------------ mesh builder
class MeshData:
    """Collects global vertex/uv/normal arrays and per-mesh face lists."""

    def __init__(self):
        self.v, self.t, self.n = [], [], []

    def add(self, vs, ts, ns):
        base = (len(self.v), len(self.t), len(self.n))
        self.v += vs
        self.t += ts
        self.n += ns
        return base


def grid_faces(rows, cols, base, wrap_u, wrap_v):
    """Triangulates a (rows x cols) vertex grid. Every vertex has its own uv and normal
    (same index), so tokens are i/i/i (offset by the base indices)."""
    bv, bt, bn = base
    faces = []
    ur = rows if wrap_u else rows - 1
    vr = cols if wrap_v else cols - 1
    for i in range(ur):
        for j in range(vr):
            i2, j2 = (i + 1) % rows, (j + 1) % cols
            a, b, c, d = i * cols + j, i2 * cols + j, i2 * cols + j2, i * cols + j2

            def tok(k):
                return f"{bv + k + 1}/{bt + k + 1}/{bn + k + 1}"

            faces.append(f"{tok(a)} {tok(b)} {tok(c)}")
            faces.append(f"{tok(a)} {tok(c)} {tok(d)}")
    return faces


def torus_knot(md, p, q, seg_u, seg_v, R=1.0, r=0.3, tube=0.13, xf=None, nxf=None):
    """Generates TRIANGLE MESH data (vertices, normals, uvs, faces) for a (p,q) torus knot tube.
    Triangles = 2 * seg_u * seg_v.
    xf / nxf: optional functions to place the vertices / normals (baked into the mesh data)."""

    def curve(s):
        phi = s * 2 * math.pi
        rr = R + r * math.cos(q * phi)
        return (rr * math.cos(p * phi), rr * math.sin(p * phi), r * math.sin(q * phi))

    vs, ts, ns = [], [], []
    for i in range(seg_u):
        s = i / seg_u
        c0 = curve(s)
        c1 = curve(s + 1e-4)
        T = norm(sub(c1, c0))
        B = norm(cross(T, add(c0, c1)))
        N = cross(B, T)
        for j in range(seg_v):
            a = j / seg_v * 2 * math.pi
            nrm = add(scale(N, math.cos(a)), scale(B, math.sin(a)))
            vs.append(add(c0, scale(nrm, tube)))
            ns.append(nrm)
            ts.append((s * 8 % 1.0001, j / seg_v))
    if xf:
        vs = [xf(v) for v in vs]
    if nxf:
        ns = [nxf(n) for n in ns]
    base = md.add(vs, ts, ns)
    return grid_faces(seg_u, seg_v, base, True, True)


def rect_two_triangles(md, corners, normal, uv_repeat=1.0):
    """Rectangle made of TWO TRIANGLES (mesh data only). corners in CCW order seen from the normal side."""
    uvs = [(0, 0), (uv_repeat, 0), (uv_repeat, uv_repeat), (0, uv_repeat)]
    bv, bt, bn = md.add(corners, uvs, [normal] * 4)

    def tok(k):
        return f"{bv + k + 1}/{bt + k + 1}/{bn + k + 1}"

    return [f"{tok(0)} {tok(1)} {tok(2)}", f"{tok(0)} {tok(2)} {tok(3)}"]


def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def scale(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    l = math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)
    return (a[0] / l, a[1] / l, a[2] / l)


# ------------------------------------------------------------------ XML writer
def fmt3(v): return f"{v[0]:.6f} {v[1]:.6f} {v[2]:.6f}"


def write_scene(path, *, depth, bg, camera, lights, materials, transforms, md, meshes, instances):
    L = ["<scene>", f"    <maxraytracedepth>{depth}</maxraytracedepth>", f"    <background>{bg}</background>", ""]
    L += ["    <camera>"] + [f"        <{k}>{v}</{k}>" for k, v in camera] + ["    </camera>", ""]
    L += ["    <lights>"] + ["        " + l for l in lights] + ["    </lights>", ""]
    L += ["    <materials>"]
    for mid, m in materials.items():
        L.append(f'        <material id="{mid}">')
        for k in ("ambient", "diffuse", "specular", "phongexponent", "mirrorreflectance", "texturefactor"):
            L.append(f"            <{k}>{m[k]}</{k}>")
        L.append("        </material>")
    L += ["    </materials>", "", "    <transformations>"] + ["        " + t for t in transforms]
    L += ["    </transformations>", ""]
    L += ["    <vertexdata>"] + ["        " + fmt3(v) for v in md.v] + ["    </vertexdata>"]
    L += ["    <texturedata>"] + [f"        {t[0]:.6f} {t[1]:.6f}" for t in md.t] + ["    </texturedata>"]
    L += ["    <normaldata>"] + ["        " + fmt3(n) for n in md.n] + ["    </normaldata>"]
    L += ["    <textureimage>texture.png</textureimage>", "", "    <objects>"]
    for mid, (mat, faces) in meshes.items():
        L += [f'        <mesh id="{mid}">', f"            <materialid>{mat}</materialid>", "            <faces>"]
        L += ["                " + f for f in faces]
        L += ["            </faces>", "        </mesh>"]
    for iid, (base, mat, tr) in instances.items():
        L += [f'        <instance id="{iid}">', f"            <basemeshid>{base}</basemeshid>",
              f"            <materialid>{mat}</materialid>",
              f"            <transformations>{tr}</transformations>", "        </instance>"]
    L += ["    </objects>", "</scene>", ""]
    with open(path, "w") as f:
        f.write("\n".join(L))
    print("wrote", path)


def mat(a, d, s, p, m, t):
    return dict(ambient=a, diffuse=d, specular=s, phongexponent=p, mirrorreflectance=m, texturefactor=t)


def camera(pos, gaze, res, near="-1 1 -1 1", dist=1.5):
    return [("position", pos), ("gaze", gaze), ("up", "0 1 0"), ("nearplane", near),
            ("neardistance", dist), ("imageresolution", res)]


# ------------------------------------------------------------------ scenes
def showcase(res="1000 750"):
    """Textured floor, mirror wall, a smooth torus knot (~40k tris) + 2 instances."""
    md = MeshData()
    # The base knot stands at the origin (in the xy plane); the floor is below it.
    floor = rect_two_triangles(md, [(-6, -1.6, -6), (-6, -1.6, 6), (6, -1.6, 6), (6, -1.6, -6)], (0, 1, 0), uv_repeat=3)
    wall = rect_two_triangles(md, [(-6, -1.6, -5), (6, -1.6, -5), (6, 3.4, -5), (-6, 3.4, -5)], (0, 0, 1))
    knot = torus_knot(md, 2, 3, 400, 50)
    materials = {
        1: mat("0.3 0.3 0.3", "0.8 0.8 0.8", "0.2 0.2 0.2", 10, "0.15 0.15 0.15", 0.6),  # textured floor
        2: mat("0.05 0.05 0.05", "0.05 0.05 0.05", "0.6 0.6 0.6", 200, "0.85 0.85 0.85", 0.0),  # mirror
        3: mat("0.3 0.1 0.1", "0.85 0.2 0.15", "0.9 0.9 0.9", 64, "0.1 0.1 0.1", 0.0),  # red knot
        4: mat("0.1 0.2 0.3", "0.15 0.5 0.9", "0.9 0.9 0.9", 128, "0.25 0.25 0.25", 0.0),  # blue
        5: mat("0.2 0.2 0.1", "0.7 0.7 0.7", "0.5 0.5 0.5", 32, "0.0 0.0 0.0", 1.0),  # fully textured
    }
    transforms = [
        '<translation id="1">-2.7 -0.7 1.2</translation>',
        '<translation id="2">2.7 -0.7 1.2</translation>',
        '<scaling id="1">0.6 0.6 0.6</scaling>',
        '<rotation id="1">40 0 1 0</rotation>',
        '<rotation id="2">-30 0 0 1</rotation>',
    ]
    write_scene(
        os.path.join(OUT, "showcase.xml"), depth=5, bg="15 15 25",
        camera=camera("0 1.6 7", "0 -0.3 -1", res, near="-1 1 -0.75 0.75", dist=1.6),
        lights=['<ambientlight>30 30 30</ambientlight>',
                '<pointlight id="1"><position>3 4 4</position><intensity>2500 2500 2500</intensity></pointlight>',
                '<triangularlight id="2"><vertex1>0 6 0</vertex1><vertex2>1 6 0.3</vertex2>'
                '<vertex3>0.2 6 1</vertex3><intensity>90 85 80</intensity></triangularlight>'],
        materials=materials, transforms=transforms, md=md,
        meshes={1: (1, floor), 2: (2, wall), 3: (3, knot)},
        instances={4: (3, 4, "t1 r1 s1"), 5: (3, 5, "t2 r2 s1")},
    )


def benchmark(seg_u, seg_v, res="600 600"):
    md = MeshData()
    knot = torus_knot(md, 3, 5, seg_u, seg_v, tube=0.12)
    ntri = len(knot)
    write_scene(
        os.path.join(OUT, f"bench_{ntri}.xml"), depth=2, bg="0 0 0",
        camera=camera("0 0 4", "0 0 -1", res, dist=1.6),
        lights=['<ambientlight>25 25 25</ambientlight>',
                '<pointlight id="1"><position>2 3 4</position><intensity>2000 2000 2000</intensity></pointlight>',
                '<triangularlight id="2"><vertex1>0 5 0</vertex1><vertex2>2 5 0</vertex2>'
                '<vertex3>0 5 2</vertex3><intensity>120 120 120</intensity></triangularlight>'],
        materials={1: mat("0.2 0.2 0.2", "0.3 0.7 0.4", "0.8 0.8 0.8", 64, "0.2 0.2 0.2", 0.3)},
        transforms=[], md=md, meshes={1: (1, knot)}, instances={},
    )


def instancing(res="800 600"):
    """One 20k-triangle knot instanced 7x7 = 49 times (~1M triangles drawn)."""
    md = MeshData()
    floor = rect_two_triangles(md, [(-8, -0.6, -8), (-8, -0.6, 8), (8, -0.6, 8), (8, -0.6, -8)], (0, 1, 0), uv_repeat=6)
    # Base knot: generated lying flat (rotated 90 deg about x) and scaled by 0.45, at the origin.
    knot = torus_knot(md, 2, 5, 200, 50, tube=0.15,
                      xf=lambda p: (0.45 * p[0], -0.45 * p[2], 0.45 * p[1]),
                      nxf=lambda n: (n[0], -n[2], n[1]))
    materials = {
        1: mat("0.3 0.3 0.3", "0.8 0.8 0.8", "0.1 0.1 0.1", 8, "0.3 0.3 0.3", 0.5),
        2: mat("0.2 0.15 0.05", "0.9 0.6 0.2", "1 1 1", 100, "0.2 0.2 0.2", 0.0),
        3: mat("0.1 0.15 0.2", "0.3 0.6 0.9", "1 1 1", 100, "0.2 0.2 0.2", 0.0),
    }
    transforms = []
    instances = {}
    iid = 10
    for gx in range(7):
        for gz in range(7):
            if (gx, gz) == (3, 4):
                continue  # this grid cell is the origin: the base mesh itself is rendered there
            transforms.append(f'<translation id="{iid}">{(gx - 3) * 1.4:.2f} 0 {(gz - 4) * 1.4:.2f}</translation>')
            transforms.append(f'<rotation id="{iid}">{(gx * 7 + gz) * 23 % 360} 0 1 0</rotation>')
            instances[iid] = (2, 2 if (gx + gz) % 2 == 0 else 3, f"t{iid} r{iid}")
            iid += 1
    write_scene(
        os.path.join(OUT, "instancing.xml"), depth=3, bg="10 10 20",
        camera=camera("0 6 8", "0 -0.65 -1", res, near="-1 1 -0.75 0.75", dist=1.4),
        lights=['<ambientlight>25 25 25</ambientlight>',
                '<pointlight id="1"><position>4 8 6</position><intensity>6000 6000 6000</intensity></pointlight>',
                '<triangularlight id="2"><vertex1>0 9 0</vertex1><vertex2>1 9 0.5</vertex2>'
                '<vertex3>0.5 9 1</vertex3><intensity>80 80 80</intensity></triangularlight>'],
        materials=materials, transforms=transforms, md=md,
        meshes={1: (1, floor), 2: (3, knot)}, instances=instances,
    )


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    write_png(os.path.join(OUT, "texture.png"), 256, 256, texture_pixel)
    showcase()
    for su, sv in [(50, 10), (250, 20), (500, 50), (1000, 100)]:
        benchmark(su, sv)
    instancing()
