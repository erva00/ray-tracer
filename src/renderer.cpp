// renderer.cpp - The ray tracer: camera rays, finding hits (BVH or brute force),
// Blinn-Phong shading with shadows, mirror reflection, texture, multithreading.
#include "renderer.h"

#include <atomic>
#include <cmath>
#include <iostream>
#include <thread>

namespace {
const double SHADOW_EPSILON = 1e-4;  // small move along the normal, so a ray does not hit its own surface
const double INF = 1e30;             // "no limit" distance

// Moller-Trumbore ray-triangle test (in the mesh's local space).
// Solves  o + t*d = v0 + b1*e1 + b2*e2  for t, b1, b2 (Cramer's rule).
// The point is inside the triangle if b1 >= 0, b2 >= 0 and b1 + b2 <= 1.
inline bool intersectTriangle(const Ray& r, const Triangle& tri, double tMin, double tMax,
                              double& t, double& b1, double& b2) {
    Vec3 p = cross(r.d, tri.e2);
    double det = dot(tri.e1, p);
    if (std::fabs(det) < 1e-12) return false;  // ray is parallel to the triangle
    double invDet = 1.0 / det;

    Vec3 s = r.o - tri.v0;
    b1 = dot(s, p) * invDet;
    if (b1 < 0.0 || b1 > 1.0) return false;  // outside the triangle

    Vec3 qv = cross(s, tri.e1);
    b2 = dot(r.d, qv) * invDet;
    if (b2 < 0.0 || b1 + b2 > 1.0) return false;  // outside the triangle

    t = dot(tri.e2, qv) * invDet;  // distance along the ray
    return t > tMin && t < tMax;   // only accept hits in the allowed range
}
}  // namespace

// Set up the camera once.
Renderer::Renderer(const Scene& s, const RenderOptions& o) : scene(s), opt(o) {
    const Camera& c = scene.camera;
    // Camera axes: w points backwards (opposite to gaze), u to the right, v up.
    w = normalize(-c.gaze);
    u = normalize(cross(c.up, w));
    v = cross(w, u);
    // m = center of the image plane, q = its top-left corner
    Vec3 m = c.position + normalize(c.gaze) * c.nearDistance;
    q = m + u * c.left + v * c.top;
    // size of one pixel on the image plane
    pixelW = (c.right - c.left) / c.width;
    pixelH = (c.top - c.bottom) / c.height;
}

// Ray from the eye through the center of pixel (i, j). j = 0 is the top row.
Ray Renderer::primaryRay(int i, int j) const {
    double su = (i + 0.5) * pixelW;  // +0.5 = center of the pixel
    double sv = (j + 0.5) * pixelH;
    Vec3 s = q + u * su - v * sv;    // go right by su and down by sv from the top-left corner
    return Ray(scene.camera.position, normalize(s - scene.camera.position));
}

// ---------------------------------------------------------------- intersection

// Move the world ray into the instance's local space and test its mesh there.
// d_local is NOT normalized, so t is the same in local and world space.
// That is why we can compare t with hits from other instances.
bool Renderer::intersectInstance(int instIndex, const Ray& worldRay, double tMin, double& tMax,
                                 HitInfo& hit, bool anyHit) const {
    const Instance& inst = scene.instances[instIndex];
    const Mesh& mesh = scene.meshes[inst.meshIndex];
    // o_local = M^-1 [o, 1],  d_local = M^-1 [d, 0]
    Ray local(inst.invM.transformPoint(worldRay.o), inst.invM.transformVector(worldRay.d));

    // Test one triangle. If it is the closest hit so far, save it and make tBest smaller.
    auto testTriangle = [&](int triIndex, double& tBest) {
        double t, b1, b2;
        if (!intersectTriangle(local, mesh.triangles[triIndex], tMin, tBest, t, b1, b2)) return false;
        tBest = t;
        hit.t = t;
        hit.instance = instIndex;
        hit.triangle = triIndex;
        hit.b1 = b1;
        hit.b2 = b2;
        return true;
    };

    // With BVH: only test triangles in boxes that the ray hits.
    if (opt.useBVH) return mesh.bvh.traverse(local, tMin, tMax, anyHit, testTriangle);

    // Without BVH (brute force): test every triangle of the mesh.
    bool found = false;
    for (int i = 0; i < (int)mesh.triangles.size(); ++i) {
        if (testTriangle(i, tMax)) {
            found = true;
            if (anyHit) return true;
        }
    }
    return found;
}

// Find the closest hit in the whole scene.
bool Renderer::intersectScene(const Ray& ray, double tMin, double tMax, HitInfo& hit, bool anyHit) const {
    if (opt.useBVH) {
        // Top-level BVH over instances; for each instance it reaches, run that mesh's BVH.
        return scene.topLevel.traverse(ray, tMin, tMax, anyHit, [&](int instIndex, double& tBest) {
            return intersectInstance(instIndex, ray, tMin, tBest, hit, anyHit);
        });
    }
    // Without BVH: try every instance.
    bool found = false;
    for (int i = 0; i < (int)scene.instances.size(); ++i) {
        if (intersectInstance(i, ray, tMin, tMax, hit, anyHit)) {
            found = true;
            if (anyHit) return true;
        }
    }
    return found;
}

// Is there anything between 'origin' and the light (closer than maxDist)?
bool Renderer::isInShadow(const Vec3& origin, const Vec3& dir, double maxDist) const {
    HitInfo tmp;
    return intersectScene(Ray(origin, dir), 0.0, maxDist, tmp, true);  // any hit is enough
}

// ---------------------------------------------------------------- shading

// Color seen along a ray. depth = how many reflections we already did (camera ray = 0).
Vec3 Renderer::traceRay(const Ray& ray, int depth) const {
    HitInfo hit;
    if (!intersectScene(ray, 0.0, INF, hit, false)) {
        // Nothing hit. Camera rays get the background color.
        // Reflected rays get black (no light comes from empty space).
        return depth == 0 ? scene.background : Vec3(0.0);
    }
    return shade(ray, hit, depth);
}

// Color at the hit point.
Vec3 Renderer::shade(const Ray& ray, const HitInfo& hit, int depth) const {
    const Instance& inst = scene.instances[hit.instance];
    const Mesh& mesh = scene.meshes[inst.meshIndex];
    const Triangle& tri = mesh.triangles[hit.triangle];
    const Material& mat = scene.materials[inst.materialIndex];
    double b0 = 1.0 - hit.b1 - hit.b2;  // weight of vertex 0 (the 3 weights sum to 1)

    // Hit point in world space: p = o + t*d (t is the same as in local space)
    Vec3 p = ray.at(hit.t);

    // Normal: mix the 3 vertex normals with the weights (smooth look),
    // or use the face normal if there are no vertex normals.
    Vec3 nLocal = tri.geomNormal;
    if (tri.n[0] >= 0)
        nLocal = scene.normals[tri.n[0]] * b0 + scene.normals[tri.n[1]] * hit.b1 + scene.normals[tri.n[2]] * hit.b2;
    // Normal to world space: n_world = normalize((M^-1)^T * n_local)
    Vec3 n = normalize(inst.normalMat.transformVector(nLocal));
    Vec3 d = normalize(ray.d);
    if (dot(n, d) > 0.0) n = -n;  // turn the normal towards the ray (both sides of a face can be seen)

    Vec3 wo = -d;                          // direction to the viewer
    Vec3 offsetP = p + n * SHADOW_EPSILON; // o' = p + eps*n: start point for shadow and reflection rays

    // ---- Blinn-Phong
    Vec3 color = mat.ambient * scene.ambientLight;  // ambient: always added, also in shadow

    // Add the diffuse and specular light from one light.
    // wi = direction to the light, irradiance = light arriving at the point.
    auto addLight = [&](const Vec3& wi, const Vec3& irradiance) {
        double cosTheta = dot(n, wi);
        if (cosTheta <= 0.0) return;                          // light is behind the surface
        Vec3 diffuse = mat.diffuse * irradiance * cosTheta;   // kd * E * cos(theta)
        Vec3 h = normalize(wi + wo);                          // half vector (between light and viewer)
        double spec = std::pow(std::max(0.0, dot(n, h)), mat.phongExponent);
        Vec3 specular = mat.specular * irradiance * spec;     // ks * E * (n.h)^p
        color += diffuse + specular;
    };

    // Point lights
    for (const PointLight& light : scene.pointLights) {
        Vec3 toLight = light.position - p;
        double dist = toLight.length();
        Vec3 wi = toLight / dist;
        if (dot(n, wi) <= 0.0) continue;                                       // light is behind
        if (isInShadow(offsetP, wi, dist - SHADOW_EPSILON)) continue;          // something blocks it
        addLight(wi, light.intensity / (dist * dist));  // E = I / d^2
    }

    // Triangular (directional) lights
    for (const TriangularLight& light : scene.triangularLights) {
        Vec3 wi = -light.direction;  // light travels along d_light, so the light is at -d_light
        if (dot(n, wi) <= 0.0) continue;
        if (isInShadow(offsetP, wi, INF)) continue;  // shadow ray has no length limit
        addLight(wi, light.intensity);  // directional light: no 1/d^2
    }

    // ---- Texture: C = (1 - t) * C_shaded + t * C_texture
    if (mat.textureFactor > 0.0 && mesh.textureIndex >= 0 && tri.t[0] >= 0) {
        // (u, v) at the hit point = mix of the 3 corners' (u, v) with the weights
        const std::vector<double>& tc = scene.texCoords;
        double tu = tc[2 * tri.t[0]] * b0 + tc[2 * tri.t[1]] * hit.b1 + tc[2 * tri.t[2]] * hit.b2;
        double tv = tc[2 * tri.t[0] + 1] * b0 + tc[2 * tri.t[1] + 1] * hit.b1 + tc[2 * tri.t[2] + 1] * hit.b2;
        Vec3 texColor = scene.textures[mesh.textureIndex].sample(tu, tv);
        color = color * (1.0 - mat.textureFactor) + texColor * mat.textureFactor;
    }

    // ---- Mirror reflection: r = d - 2 (d . n) n
    // Only if the material reflects and we have not reached the max depth.
    if (!mat.mirror.isZero() && depth < scene.maxRayTraceDepth) {
        Vec3 r = normalize(d - n * (2.0 * dot(d, n)));
        color += mat.mirror * traceRay(Ray(offsetP, r), depth + 1);  // recursive call
    }
    return color;
}

// ---------------------------------------------------------------- multithreaded render

std::vector<unsigned char> Renderer::render() {
    const int W = scene.camera.width, H = scene.camera.height;
    std::vector<unsigned char> image((size_t)W * H * 3, 0);  // RGB bytes

    // Number of threads: from --threads, or all hardware threads.
    int threads = opt.numThreads > 0 ? opt.numThreads : (int)std::thread::hardware_concurrency();
    if (threads <= 0) threads = 1;

    // Split the image into 16 x 16 pixel tiles.
    // Each thread takes the next free tile from a shared atomic counter (no locks needed).
    //  - Some tiles are slow (many objects), some are fast (background), and the CPU has
    //    fast and slow cores. Giving out small tiles one by one keeps all threads busy.
    //  - Pixels in one tile send similar rays, so the same BVH data stays in the cache.
    const int TILE = 16;
    const int tilesX = (W + TILE - 1) / TILE;  // round up
    const int tilesY = (H + TILE - 1) / TILE;
    const int numTiles = tilesX * tilesY;
    std::atomic<int> nextTile(0);

    // Work done by each thread.
    auto worker = [&]() {
        int k;
        while ((k = nextTile.fetch_add(1)) < numTiles) {  // take the next tile number
            // tile number -> pixel range of the tile (the last tiles can be smaller)
            int x0 = (k % tilesX) * TILE, y0 = (k / tilesX) * TILE;
            int x1 = std::min(x0 + TILE, W), y1 = std::min(y0 + TILE, H);
            for (int j = y0; j < y1; ++j) {
                for (int i = x0; i < x1; ++i) {
                    Vec3 c = traceRay(primaryRay(i, j), 0);
                    // Each pixel is written by only one thread, so this is safe.
                    unsigned char* px = &image[((size_t)j * W + i) * 3];
                    // clamp to [0, 255] and round
                    px[0] = (unsigned char)std::lround(std::min(255.0, std::max(0.0, c.x)));
                    px[1] = (unsigned char)std::lround(std::min(255.0, std::max(0.0, c.y)));
                    px[2] = (unsigned char)std::lround(std::min(255.0, std::max(0.0, c.z)));
                }
            }
        }
    };

    // Start the threads, then wait until all of them are done.
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) pool.emplace_back(worker);
    for (std::thread& t : pool) t.join();
    return image;
}
