# CSE 461 – Programming Assignment 1: Recursive Ray Tracer

A multithreaded, BVH-accelerated recursive ray tracer in C++17 for triangle meshes. It supports
mesh instancing with transformations, Blinn-Phong shading, point lights and triangular
(directional) lights, mirror reflections and texture mapping.

![showcase](docs/showcase.png)

## 1. Build & Run

Requirements: a C++17 compiler (g++/clang++). Third-party code is limited to `external/`:
TinyXML-2 (XML parsing) and stb_image / stb_image_write (image read/write).

```bash
make                     # builds ./raytracer   (or: mkdir build && cd build && cmake .. && make)
./raytracer scenes/example.xml                 # writes example.png
./raytracer scenes/showcase.xml out.png        # custom output name
./raytracer scenes/bench_10000.xml --no-bvh    # brute force (no acceleration structure)
./raytracer scenes/bench_10000.xml --threads 1 # single thread
```

The program prints the parse, BVH build and render times. Texture paths in the XML are relative
to the XML file's folder.

Regenerating the test scenes and texture: `python3 tools/gen_scenes.py`.
Converting a Blender OBJ export (with triangulated faces): `python3 tools/obj2xml.py model.obj scenes/model.xml`.

## 2. Code Structure

| File | Contents |
|---|---|
| `src/math.h` | `Vec3`, `Ray` and `Mat4` (multiply, Gauss-Jordan inverse, transpose, translation/scaling/Rodrigues rotation). All of this is our own code; no math library is used. |
| `src/bvh.h/.cpp` | `AABB` (slab test), `BVH` build (binned SAH) and stack-based traversal |
| `src/scene.h/.cpp` | Scene structures, XML parsing, transformation composition, texture loading/sampling |
| `src/renderer.h/.cpp` | Camera rays, Möller-Trumbore intersection, instance ray transform, shading, recursion, threads |
| `src/main.cpp` | Command line, timing, PNG output |

## 3. Implementation Details

**Camera.** `w = -normalize(gaze)`, `u = normalize(up × w)`, `v = w × u`. The top-left corner of the
image plane is `q = e + gaze·d + l·u + t·v`. The ray for pixel (i, j) goes through
`q + (i+0.5)·pw·u − (j+0.5)·ph·v`, where `pw = (r−l)/nx` and `ph = (t−b)/ny`.

**Instancing and transformations.** `"t1 r1 s1"` is composed left to right as `M = T1·R1·S1`, so
`S1` is applied to points first. Each `<mesh>` is rendered once with the identity transform; an
`<instance>` reuses the mesh's triangles with its own `M` and an optional material override. For
every instance we store `M⁻¹` and `(M⁻¹)ᵀ`. A world ray is moved into local space as
`o_local = M⁻¹[o,1]` and `d_local = M⁻¹[d,0]`. `d_local` is **not** normalized, so the hit `t` is the
same in local and world space and can be compared directly between instances. The hit point is
`p = o + t·d`, and the normal is `normalize((M⁻¹)ᵀ n_local)`.

**Triangles.** Möller-Trumbore intersection gives `t` and the barycentric coordinates (b1, b2). We
use them to interpolate the vertex normals (smooth shading) and the texture coordinates. If a face
has no normal indices, the geometric normal `e1 × e2` (CCW order) is used. Face tokens can be
`v/t/n`, `v//n`, `v/t` or `v`.

**Shading** at hit point p, with normal n turned to face the incoming ray and `wo = −d`:

- `C = ka·Ia`, the ambient term, which is also present in shadow.
- For each point light: `E = I/d²`, `wi = normalize(Lpos − p)`.
- For each triangular light: `d_light = normalize((v1−v2)×(v1−v3))`, `wi = −d_light`, `E = I`
  (no attenuation).
- Each light that is not shadowed adds `kd·E·max(0,n·wi) + ks·E·max(0,n·h)^p`, with `h = normalize(wi + wo)`.
- Shadow rays start at `p + εn` (ε = 1e-4). They use an *any-hit* BVH query (the traversal stops at
  the first occluder) and are limited to the light distance for point lights.
- Texture: `C = (1−t)·C_shaded + t·C_texture`. `C_texture` is the bilinear-filtered texel (0–255,
  repeat wrapping, v = 0 is the bottom of the image). The blend is applied to the local shading
  before reflection is added.
- Reflection: if `km ≠ 0` and `depth < maxraytracedepth`, we trace `r = d − 2(d·n)n` from
  `p + εn` and add `km · trace(r, depth+1)`. Primary rays that miss return the background color.
  Reflected rays that miss contribute black.
- The final color is clamped to [0, 255].

## 4. BVH Structure and Traversal

**Two levels.** Each base mesh gets its own BVH over its triangles in local space (the bottom
level). A second BVH is built over the world-space AABBs of all instances (the top level); each
instance's box is made from the 8 transformed corners of its mesh's root box. A ray first walks the
top-level BVH. When it reaches an instance, the ray is transformed with `M⁻¹` and walks that mesh's
BVH. Instancing a 20k-triangle mesh 49 times therefore costs no extra memory and almost no extra
time (see `instancing.xml`).

**Build** (`BVH::buildRecursive`). The same code builds both levels, since the BVH only stores
primitive indices:
1. Compute the node AABB and the bounds of the primitive centroids.
2. Choose the **longest axis** of the centroid bounds.
3. **Binned SAH.** Put the primitives into 16 buckets by centroid position. Sweep from the left and
   from the right to evaluate `cost = 1 + (A_L·N_L + A_R·N_R)/A_parent` for the 15 possible split
   planes, and keep the cheapest. If that cost is not lower than making a leaf (cost = N) and
   N ≤ 8, make a leaf.
4. Partition the index array in place (`std::partition`). If one side would be empty, fall back to
   a **median split** (`std::nth_element`).
5. Recurse. Nodes with ≤ 2 primitives always become leaves; maximum depth is 60.

Nodes are stored in a flat array (`left`/`right` child indices, `first`/`count` for leaves, split
`axis`).

**Traversal** (`BVH::traverse`). An explicit stack is used instead of recursion:
- For each popped node, run the **Kay-Kajiya slab test** with the precomputed `1/d` against
  `[tMin, tMax]`. On a miss, the whole subtree is pruned.
- In a leaf, call the primitive callback (triangle test, or instance → bottom-level BVH). This
  shrinks `tMax` to the closest hit so far, so boxes behind it are culled.
- Inner nodes push the far child first so the **near child is visited first** (chosen by the sign
  of the ray direction on the split axis). Close hits are found early, which makes pruning stronger.
- Shadow rays use `anyHit = true` and return on the first intersection.

**How much work the BVH skips.** We measured this once with temporary counters, which are not part
of the submitted code. All rays are counted: primary, shadow and reflection.

| Triangles | Triangle tests / ray (no BVH) | Triangle tests / ray (BVH) | AABB tests / ray (BVH) |
|---:|---:|---:|---:|
| 1,000 | 958 | 4.7 | 18.0 |
| 10,000 | 9,634 | 2.5 | 24.5 |
| 50,000 | – | 2.9 | 28.1 |
| 200,000 | – | 2.9 | 31.3 |

With the BVH, a ray tests only about 3 triangles, however many triangles the mesh has. When a ray
misses a node's box, none of the triangles under that node are tested; about 45% of all box tests
end in such a miss. The number of box tests grows only by a constant for each doubling of the
triangle count (log n).

**Multithreading.** `std::thread`, one worker per hardware thread (`std::thread::hardware_concurrency()`,
or `--threads N`). The image is split into 16×16-pixel tiles, and the workers take the next tile
from an `std::atomic<int>` counter (dynamic scheduling):
- Small pieces handed out on demand balance the load. This matters because tiles differ a lot in
  cost (empty background vs. reflective geometry) and the CPU has both fast and slow cores.
- The pixels of a square tile send similar rays, which visit the same BVH nodes and triangles, so
  the data stays in that core's cache.
- Each pixel is written by exactly one thread, so no locks are needed.

Thread scaling, `showcase.xml` render, best of 3 runs:

| Threads | 1 | 2 | 4 | 6 | 8 | 10 | **12** | 16 | 24 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Time (s) | 1.143 | 0.568 | 0.291 | 0.225 | 0.184 | 0.168 | **0.156** | 0.155 | 0.156 |

Speed-up is almost linear up to the number of performance cores and reaches about 7.3× at 12
threads. That equals the number of hardware threads (4 P-cores with 2 threads each + 4 E-cores).
More threads than that bring no gain, so the default is one thread per hardware thread.

Scene parsing uses `strtod`/`strtol` on the raw XML text instead of `std::istringstream`. For the
200k-triangle scene this cut parse time from 0.44 s to 0.27 s; parsing was the largest part of the
total run time.

## 5. Running Time Measurements

Machine: Intel i5-12450H (4P+4E cores, 12 threads), g++ 13 `-O3`. The benchmark scenes are 600×600
torus knots, max depth 2, with 1 point light and 1 triangular light. Times are render only
(excluding parsing). BVH times are the best of 3 runs.

| Triangles | No BVH, 1 thread | No BVH, 12 threads | BVH, 1 thread | BVH, 12 threads |
|---:|---:|---:|---:|---:|
| 1,000 | 3.28 s | 0.589 s | 0.171 s | 0.039 s |
| 10,000 | 36.95 s | 5.70 s | 0.229 s | 0.042 s |
| 50,000 | not run (> 3 min) | 26.31 s | 0.299 s | 0.038 s |
| 200,000 | not run (> 12 min) | 129.80 s | 0.371 s | 0.045 s |

| Scene | Triangles rendered | Resolution | BVH build | Render (12 threads) |
|---|---:|---:|---:|---:|
| example.xml | 24 (base cube + 1 instance) | 800×800 | < 1 ms | 0.011 s |
| showcase.xml | 120,004 (40k-triangle base knot + 2 instances) | 1000×750 | 0.019 s | 0.156 s |
| instancing.xml | 980,002 (20k-triangle base knot + 48 instances) | 800×600 | 0.009 s | 0.212 s |

Observations:
- Without a BVH, render time grows **linearly** with the triangle count (12 threads, 1k → 200k:
  about 220× slower for 200× more triangles).
- With the BVH, the same 200× increase costs only about 2.2× on one thread, which is roughly
  **logarithmic** growth.
- The BVH is about 160× faster at 10k triangles (1 thread) and about 2900× faster at 200k
  triangles (12 threads).
- With the BVH and 12 threads, all benchmark scenes render in about 0.04 s. At this point the
  fixed costs (thread start-up, background pixels) dominate.

To reproduce: `./raytracer scenes/bench_10000.xml /dev/null --no-bvh --threads 1` (and so on).

## 6. Screenshots

| example.xml (the PDF's example scene) | instancing.xml (base mesh + 48 instances, ~1M triangles) |
|---|---|
| ![](docs/example.png) | ![](docs/instancing.png) |

| bench_200000.xml | showcase.xml |
|---|---|
| ![](docs/bench_200000.png) | ![](docs/showcase.png) |

`showcase.xml` shows a textured floor (texture factor 0.6), a fully textured knot (factor 1.0),
mirror reflections on the floor and on the back wall, smooth vertex normals, shadows from both
light types, and instances with rotation, translation and scaling.

## 7. Notes / Design Decisions

- Only triangle meshes are supported; there are no other primitive types.
- The input format is exactly the one in the assignment. Lights and materials are read both inside
  `<lights>`/`<materials>` (as in the complete example, §4) and directly under `<scene>` (as shown in
  §2.1). `<basemeshid>` must refer to a `<mesh>`; an instance without `<materialid>` uses the mesh's
  material.
- Base meshes are rendered untransformed; only `<instance>` elements carry `<transformations>`.
- The single scene-level `<textureimage>` is used by all meshes. Texturing is applied only when the
  material's texture factor is > 0 and the face has texture indices. If the image cannot be loaded,
  a warning is printed and texturing is disabled.
- All mesh data in `scenes/` is generated procedurally by `tools/gen_scenes.py`.
