// bvh.h - Axis-Aligned Bounding Box (AABB) and Bounding Volume Hierarchy (BVH).
//
// The same BVH class is used two times:
//   * bottom level: one BVH per mesh, over its triangles (local space)
//   * top level   : one BVH over all instances (world space)
// The BVH only stores primitive numbers. The callback given to traverse()
// decides what a primitive is (a triangle or an instance).
#pragma once

#include "math.h"
#include <vector>
#include <limits>

// A box with sides parallel to the x, y, z axes.
struct AABB {
    Vec3 mn, mx;  // min corner and max corner

    // Start "empty": min = +infinity, max = -infinity. The first expand() fixes it.
    AABB() : mn(std::numeric_limits<double>::infinity()),
             mx(-std::numeric_limits<double>::infinity()) {}

    void expand(const Vec3& p) { mn = vmin(mn, p); mx = vmax(mx, p); }       // grow to hold a point
    void expand(const AABB& b) { mn = vmin(mn, b.mn); mx = vmax(mx, b.mx); } // grow to hold a box
    bool valid() const { return mn.x <= mx.x && mn.y <= mx.y && mn.z <= mx.z; }
    Vec3 centroid() const { return (mn + mx) * 0.5; }  // center of the box
    Vec3 extent() const { return mx - mn; }            // size on each axis

    // Area of the 6 faces (used by SAH).
    double surfaceArea() const {
        if (!valid()) return 0.0;
        Vec3 e = extent();
        return 2.0 * (e.x * e.y + e.y * e.z + e.z * e.x);
    }

    // Axis with the biggest size: 0 = x, 1 = y, 2 = z.
    int longestAxis() const {
        Vec3 e = extent();
        if (e.x >= e.y && e.x >= e.z) return 0;
        return (e.y >= e.z) ? 1 : 2;
    }

    // Ray-box test with the slab method (Kay-Kajiya).
    // invDir = 1 / ray direction (computed once per ray, so we multiply instead of divide).
    // For each axis we find where the ray enters and leaves the two planes ("slab").
    // The ray hits the box if the latest entry is before the earliest exit.
    bool intersect(const Vec3& o, const Vec3& invDir, double tMin, double tMax) const {
        for (int a = 0; a < 3; ++a) {
            double t0 = (mn[a] - o[a]) * invDir[a];  // t at the min plane
            double t1 = (mx[a] - o[a]) * invDir[a];  // t at the max plane
            if (invDir[a] < 0.0) std::swap(t0, t1);  // negative direction: entry and exit swap
            tMin = t0 > tMin ? t0 : tMin;            // latest entry
            tMax = t1 < tMax ? t1 : tMax;            // earliest exit
            if (tMax < tMin) return false;           // no overlap: miss
        }
        return true;
    }
};

// One node of the tree. It is either an inner node (2 children) or a leaf (some primitives).
struct BVHNode {
    AABB box;                   // box around everything under this node
    int left = -1, right = -1;  // children (inner node)
    int first = 0, count = 0;   // primitives primIndices[first .. first+count) (leaf)
    int axis = 0;               // split axis, used to visit the nearer child first
    bool isLeaf() const { return count > 0; }
};

class BVH {
public:
    std::vector<BVHNode> nodes;    // all nodes in one array, nodes[0] is the root
    std::vector<int> primIndices;  // primitive numbers, sorted so each leaf is one block

    // Build the tree from the box of each primitive.
    void build(const std::vector<AABB>& primBoxes);

    bool empty() const { return nodes.empty(); }
    const AABB& bounds() const { return nodes[0].box; }  // box around everything

    // Walk the tree with our own stack (no recursion).
    //  - intersectPrim(primIndex, tMax) tests one primitive. On a closer hit it makes
    //    tMax smaller and returns true.
    //  - anyHit = true (shadow rays): stop at the first hit.
    // When tMax gets smaller, boxes behind the closest hit are skipped.
    template <class IntersectFn>
    bool traverse(const Ray& ray, double tMin, double& tMax, bool anyHit, IntersectFn intersectPrim) const {
        if (nodes.empty()) return false;
        Vec3 invDir(1.0 / ray.d.x, 1.0 / ray.d.y, 1.0 / ray.d.z);  // once per ray
        int stack[128];  // nodes still to visit
        int sp = 0;      // stack size
        stack[sp++] = 0; // start at the root
        bool hit = false;

        while (sp > 0) {
            const BVHNode& node = nodes[stack[--sp]];  // take the top node
            // The ray misses this box: skip the box and EVERYTHING inside it.
            if (!node.box.intersect(ray.o, invDir, tMin, tMax)) continue;

            if (node.isLeaf()) {
                // Leaf: test its primitives one by one.
                for (int i = 0; i < node.count; ++i) {
                    if (intersectPrim(primIndices[node.first + i], tMax)) {
                        hit = true;
                        if (anyHit) return true;  // shadow ray: one hit is enough
                    }
                }
            } else {
                // Inner node: push the far child first, so the near child is visited first.
                // Near hits found early make tMax small, so more boxes get skipped.
                if (ray.d[node.axis] > 0.0) {
                    stack[sp++] = node.right;
                    stack[sp++] = node.left;
                } else {
                    stack[sp++] = node.left;
                    stack[sp++] = node.right;
                }
            }
        }
        return hit;
    }

private:
    int buildRecursive(int start, int end, int depth,
                       const std::vector<AABB>& boxes, const std::vector<Vec3>& centroids);
};
