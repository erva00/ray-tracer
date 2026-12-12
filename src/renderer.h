// renderer.h - Makes camera rays, finds hits, computes colors, runs the threads.
#pragma once

#include "scene.h"
#include <vector>

struct RenderOptions {
    bool useBVH = true;   // false = test every triangle (to compare speed)
    int numThreads = 0;   // 0 = use all hardware threads
};

// Closest hit found so far. Colors are computed only for the final hit.
struct HitInfo {
    double t = 0;           // distance along the ray
    int instance = -1;      // which instance was hit
    int triangle = -1;      // which triangle of its mesh
    double b1 = 0, b2 = 0;  // barycentric coordinates of vertex 1 and vertex 2
};

class Renderer {
public:
    Renderer(const Scene& scene, const RenderOptions& opt);

    // Render the image. Returns RGB bytes, row 0 = top.
    std::vector<unsigned char> render();

private:
    const Scene& scene;
    RenderOptions opt;

    // Camera axes u, v, w, the top-left corner q of the image plane, and the pixel size.
    Vec3 u, v, w, q;
    double pixelW, pixelH;

    Ray primaryRay(int i, int j) const;                               // ray through pixel (i, j)
    Vec3 traceRay(const Ray& ray, int depth) const;                   // color seen along a ray
    Vec3 shade(const Ray& ray, const HitInfo& hit, int depth) const;  // color at a hit point

    // Find the closest hit in (tMin, tMax). anyHit = true: stop at the first hit (shadow rays).
    bool intersectScene(const Ray& ray, double tMin, double tMax, HitInfo& hit, bool anyHit) const;
    bool intersectInstance(int instIndex, const Ray& worldRay, double tMin, double& tMax,
                           HitInfo& hit, bool anyHit) const;
    bool isInShadow(const Vec3& origin, const Vec3& dir, double maxDist) const;
};
