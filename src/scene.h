// scene.h - Scene data: camera, lights, materials, meshes, instances, textures.
#pragma once

#include "math.h"
#include "bvh.h"
#include <string>
#include <vector>

struct Camera {
    Vec3 position, gaze, up;
    double left = -1, right = 1, bottom = -1, top = 1;  // image plane edges
    double nearDistance = 1;                            // distance from eye to image plane
    int width = 800, height = 800;                      // image size in pixels
};

struct PointLight {
    Vec3 position;
    Vec3 intensity;  // I (r, g, b)
};

// Directional light. direction = d_light = normalize((v1 - v2) x (v1 - v3)),
// the direction in which the light travels.
struct TriangularLight {
    Vec3 direction;
    Vec3 intensity;
};

struct Material {
    Vec3 ambient, diffuse, specular, mirror;  // ka, kd, ks, km
    double phongExponent = 1.0;               // p (shininess)
    double textureFactor = 0.0;               // t: 0 = no texture, 1 = only texture
};

// One triangle, in the local space of its mesh.
struct Triangle {
    Vec3 v0, e1, e2;     // vertex 0 and the edges (v1 - v0), (v2 - v0), stored for Moller-Trumbore
    Vec3 geomNormal;     // face normal, used when the face has no normal indices
    int n[3] = {-1, -1, -1};  // index into Scene::normals for each corner (-1 = none)
    int t[3] = {-1, -1, -1};  // index into Scene::texCoords for each corner (-1 = none)
};

// A base mesh: triangles + its own BVH.
struct Mesh {
    int id = 0;
    int materialIndex = 0;
    int textureIndex = -1;  // -1 = no texture
    std::vector<Triangle> triangles;
    BVH bvh;  // bottom-level BVH (local space)
};

// One object in the world: a base mesh + a transformation + a material.
// Every <mesh> also makes one instance (its own material, no transformation).
struct Instance {
    int id = 0;
    int meshIndex = 0;      // which mesh
    int materialIndex = 0;  // which material
    Mat4 M;          // local -> world
    Mat4 invM;       // world -> local (to move rays into local space)
    Mat4 normalMat;  // (M^-1)^T (to move normals local -> world)
    AABB worldBox;   // box in world space, used by the top-level BVH
};

struct Texture {
    int width = 0, height = 0;
    std::vector<unsigned char> data;  // RGB, 3 bytes per pixel, row 0 = top
    bool load(const std::string& path);
    Vec3 sample(double u, double v) const;  // color in [0, 255] at (u, v)
};

struct Scene {
    int maxRayTraceDepth = 0;
    Vec3 background;
    Camera camera;
    Vec3 ambientLight;
    std::vector<PointLight> pointLights;
    std::vector<TriangularLight> triangularLights;
    std::vector<Material> materials;

    // Vertex data shared by all meshes (1-based in the file, 0-based here).
    std::vector<Vec3> vertices;
    std::vector<Vec3> normals;
    std::vector<double> texCoords;  // u0 v0 u1 v1 ...

    std::vector<Texture> textures;
    std::vector<Mesh> meshes;
    std::vector<Instance> instances;
    BVH topLevel;  // BVH over the instances

    bool load(const std::string& xmlPath);  // read the XML file
    void buildAcceleration();  // build a BVH per mesh + the top-level BVH
    long long totalTriangles() const;  // triangles of all instances together
};
