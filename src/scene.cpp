// scene.cpp - Reads the XML scene (with tinyxml2), loads the texture, builds the BVHs.
#include "scene.h"
#include "tinyxml2.h"
#include "stb_image.h"

#include <cstdio>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <sstream>

using namespace tinyxml2;

// ---------------------------------------------------------------- helpers

// "1 2 3" -> Vec3(1, 2, 3)
static Vec3 parseVec3(const char* text) {
    Vec3 v;
    if (text) {
        std::istringstream ss(text);
        ss >> v.x >> v.y >> v.z;
    }
    return v;
}

// Read child <name> of e as a Vec3. If it is missing, return def.
static Vec3 childVec3(const XMLElement* e, const char* name, Vec3 def = Vec3()) {
    const XMLElement* c = e->FirstChildElement(name);
    return (c && c->GetText()) ? parseVec3(c->GetText()) : def;
}

// Read child <name> of e as a number. If it is missing, return def.
static double childDouble(const XMLElement* e, const char* name, double def) {
    const XMLElement* c = e->FirstChildElement(name);
    return (c && c->GetText()) ? std::atof(c->GetText()) : def;
}

// "scenes/example.xml" -> "scenes/" (to find the texture next to the XML file)
static std::string directoryOf(const std::string& path) {
    size_t p = path.find_last_of("/\\");
    return p == std::string::npos ? std::string("") : path.substr(0, p + 1);
}

// Read all numbers in a block of text (vertexdata, normaldata, texturedata).
// strtod is much faster than std::istringstream for big meshes.
static std::vector<double> parseNumbers(const char* s) {
    std::vector<double> out;
    if (!s) return out;
    while (*s) {
        char* end;
        double x = std::strtod(s, &end);  // also skips spaces before the number
        if (end == s) { ++s; continue; }  // not a number: skip one character
        out.push_back(x);
        s = end;                          // continue after the number
    }
    return out;
}

// Read one face corner like "v/t/n" (also "v//n", "v/t" or "v") and move p after it.
// Indices are returned 0-based; -1 means missing. Returns false at the end of the text.
static bool readFaceVertex(const char*& p, int& v, int& t, int& n) {
    while (*p && std::isspace((unsigned char)*p)) ++p;  // skip spaces
    if (!*p) return false;                              // end of text
    int vals[3] = {0, 0, 0};                            // v, t, n (0 = missing)
    for (int field = 0; field < 3; ++field) {
        if (std::isdigit((unsigned char)*p) || *p == '-' || *p == '+') {
            char* end;
            vals[field] = (int)std::strtol(p, &end, 10);
            p = end;
        }
        if (*p != '/') break;  // no more fields
        ++p;                   // skip '/'
    }
    while (*p && !std::isspace((unsigned char)*p)) ++p;  // skip anything else in this token
    // File indices start at 1, our arrays start at 0.
    v = vals[0] > 0 ? vals[0] - 1 : -1;
    t = vals[1] > 0 ? vals[1] - 1 : -1;
    n = vals[2] > 0 ? vals[2] - 1 : -1;
    return true;
}

// ---------------------------------------------------------------- texture

// Load an image file as RGB with stb_image.
bool Texture::load(const std::string& path) {
    int ch;
    unsigned char* img = stbi_load(path.c_str(), &width, &height, &ch, 3);  // 3 = force RGB
    if (!img) return false;
    data.assign(img, img + (size_t)width * height * 3);  // copy the pixels
    stbi_image_free(img);
    return true;
}

// Color at (u, v). u, v in [0, 1]; v = 0 is the bottom of the image.
// Values outside [0, 1] repeat the texture.
Vec3 Texture::sample(double u, double v) const {
    // keep only the fractional part (repeat)
    u -= std::floor(u);
    v -= std::floor(v);
    // texture coordinates -> pixel coordinates (-0.5 so we use pixel centers)
    double x = u * width - 0.5;
    double y = (1.0 - v) * height - 0.5;  // flip: image row 0 is the top
    int x0 = (int)std::floor(x), y0 = (int)std::floor(y);
    double fx = x - x0, fy = y - y0;      // position between the pixels (0..1)
    // read one pixel; wrap around at the edges
    auto texel = [&](int px, int py) {
        px = ((px % width) + width) % width;
        py = ((py % height) + height) % height;
        const unsigned char* p = &data[((size_t)py * width + px) * 3];
        return Vec3(p[0], p[1], p[2]);
    };
    // bilinear filtering: mix the 4 nearest pixels by distance
    Vec3 top = texel(x0, y0) * (1 - fx) + texel(x0 + 1, y0) * fx;
    Vec3 bottom = texel(x0, y0 + 1) * (1 - fx) + texel(x0 + 1, y0 + 1) * fx;
    return top * (1 - fy) + bottom * fy;
}

// ---------------------------------------------------------------- scene loading

bool Scene::load(const std::string& xmlPath) {
    // Open and parse the XML file.
    XMLDocument doc;
    if (doc.LoadFile(xmlPath.c_str()) != XML_SUCCESS) {
        std::cerr << "Error: cannot read XML file " << xmlPath << "\n";
        return false;
    }
    const XMLElement* root = doc.FirstChildElement("scene");
    if (!root) {
        std::cerr << "Error: <scene> element not found\n";
        return false;
    }
    const std::string baseDir = directoryOf(xmlPath);

    maxRayTraceDepth = (int)childDouble(root, "maxraytracedepth", 0);
    background = childVec3(root, "background");

    // ---- camera
    if (const XMLElement* c = root->FirstChildElement("camera")) {
        camera.position = childVec3(c, "position");
        camera.gaze = childVec3(c, "gaze", Vec3(0, 0, -1));
        camera.up = childVec3(c, "up", Vec3(0, 1, 0));
        if (const XMLElement* np = c->FirstChildElement("nearplane")) {
            std::istringstream ss(np->GetText());
            ss >> camera.left >> camera.right >> camera.bottom >> camera.top;
        }
        camera.nearDistance = childDouble(c, "neardistance", 1);
        if (const XMLElement* r = c->FirstChildElement("imageresolution")) {
            std::istringstream ss(r->GetText());
            ss >> camera.width >> camera.height;
        }
    }

    // ---- lights (can be inside <lights> or directly under <scene>)
    auto readLight = [&](const XMLElement* e) {
        std::string name = e->Name();
        if (name == "ambientlight") {
            ambientLight = parseVec3(e->GetText());
        } else if (name == "pointlight") {
            PointLight l;
            l.position = childVec3(e, "position");
            l.intensity = childVec3(e, "intensity");
            pointLights.push_back(l);
        } else if (name == "triangularlight") {
            Vec3 v1 = childVec3(e, "vertex1"), v2 = childVec3(e, "vertex2"), v3 = childVec3(e, "vertex3");
            TriangularLight l;
            l.direction = normalize(cross(v1 - v2, v1 - v3));  // d_light from the assignment
            l.intensity = childVec3(e, "intensity");
            triangularLights.push_back(l);
        }
    };
    for (const XMLElement* e = root->FirstChildElement(); e; e = e->NextSiblingElement()) {
        readLight(e);  // light directly under <scene>
        if (std::strcmp(e->Name(), "lights") == 0)
            for (const XMLElement* l = e->FirstChildElement(); l; l = l->NextSiblingElement()) readLight(l);
    }

    // ---- materials (can be inside <materials> or directly under <scene>)
    std::map<int, int> materialIdToIndex;  // material id in the file -> index in 'materials'
    auto readMaterial = [&](const XMLElement* e) {
        Material m;
        m.ambient = childVec3(e, "ambient");
        m.diffuse = childVec3(e, "diffuse");
        m.specular = childVec3(e, "specular");
        m.mirror = childVec3(e, "mirrorreflectance");
        m.phongExponent = childDouble(e, "phongexponent", 1);
        m.textureFactor = childDouble(e, "texturefactor", 0);
        materialIdToIndex[e->IntAttribute("id")] = (int)materials.size();
        materials.push_back(m);
    };
    for (const XMLElement* e = root->FirstChildElement(); e; e = e->NextSiblingElement()) {
        if (std::strcmp(e->Name(), "material") == 0) readMaterial(e);
        if (std::strcmp(e->Name(), "materials") == 0)
            for (const XMLElement* m = e->FirstChildElement("material"); m; m = m->NextSiblingElement("material"))
                readMaterial(m);
    }
    if (materials.empty()) materials.push_back(Material());  // a default, so index 0 always exists

    // ---- transformations: save each one as a matrix under a name like "t1", "r1", "s1"
    std::map<std::string, Mat4> transforms;
    if (const XMLElement* tr = root->FirstChildElement("transformations")) {
        for (const XMLElement* e = tr->FirstChildElement(); e; e = e->NextSiblingElement()) {
            std::string name = e->Name();
            std::string id = e->Attribute("id") ? e->Attribute("id") : "";
            std::istringstream ss(e->GetText() ? e->GetText() : "");
            if (name == "translation") {
                double x = 0, y = 0, z = 0; ss >> x >> y >> z;
                transforms["t" + id] = Mat4::translation(x, y, z);
            } else if (name == "scaling") {
                double x = 1, y = 1, z = 1; ss >> x >> y >> z;
                transforms["s" + id] = Mat4::scaling(x, y, z);
            } else if (name == "rotation") {
                double a = 0, x = 0, y = 1, z = 0; ss >> a >> x >> y >> z;  // angle, then axis
                transforms["r" + id] = Mat4::rotation(a, Vec3(x, y, z));
            }
        }
    }
    // Turn "t1 r1 s1" into one matrix M = T1 * R1 * S1.
    // Read left to right and multiply on the right. So S1 acts on the point first.
    auto composeTransforms = [&](const XMLElement* e) {
        Mat4 M;  // starts as identity
        const XMLElement* t = e->FirstChildElement("transformations");
        if (!t || !t->GetText()) return M;
        std::istringstream ss(t->GetText());
        std::string tok;
        while (ss >> tok) {
            auto it = transforms.find(tok);
            if (it == transforms.end()) {
                std::cerr << "Warning: unknown transformation '" << tok << "' ignored\n";
                continue;
            }
            M = M * it->second;
        }
        return M;
    };

    // ---- vertex positions, normals and texture coordinates (shared by all meshes)
    if (const XMLElement* e = root->FirstChildElement("vertexdata")) {
        std::vector<double> a = parseNumbers(e->GetText());
        for (size_t i = 0; i + 2 < a.size(); i += 3) vertices.push_back(Vec3(a[i], a[i + 1], a[i + 2]));
    }
    if (const XMLElement* e = root->FirstChildElement("normaldata")) {
        std::vector<double> a = parseNumbers(e->GetText());
        for (size_t i = 0; i + 2 < a.size(); i += 3) normals.push_back(normalize(Vec3(a[i], a[i + 1], a[i + 2])));
    }
    if (const XMLElement* e = root->FirstChildElement("texturedata")) {
        std::vector<double> a = parseNumbers(e->GetText());
        texCoords.assign(a.begin(), a.begin() + (a.size() / 2) * 2);  // keep full (u, v) pairs only
    }

    // ---- texture: the one <textureimage>, used by all meshes
    // Returns the texture's index, or -1 if there is none.
    auto loadTexture = [&](const XMLElement* e) -> int {
        if (!e || !e->GetText()) return -1;
        std::string file = e->GetText();
        file.erase(0, file.find_first_not_of(" \t\r\n"));  // trim spaces at the start
        file.erase(file.find_last_not_of(" \t\r\n") + 1);  // trim spaces at the end
        // a relative path is relative to the XML file's folder
        std::string path = (!file.empty() && file[0] == '/') ? file : baseDir + file;
        Texture tex;
        if (!tex.load(path)) {
            std::cerr << "Warning: cannot load texture '" << path << "', texturing disabled for it\n";
            return -1;
        }
        textures.push_back(tex);
        return (int)textures.size() - 1;
    };
    int globalTexture = loadTexture(root->FirstChildElement("textureimage"));

    // Read <materialid> of e and return the material's index (def if missing or unknown).
    auto materialIndexOf = [&](const XMLElement* e, int def) {
        const XMLElement* m = e->FirstChildElement("materialid");
        if (!m || !m->GetText()) return def;
        auto it = materialIdToIndex.find(std::atoi(m->GetText()));
        if (it == materialIdToIndex.end()) {
            std::cerr << "Warning: unknown material id " << m->GetText() << "\n";
            return def;
        }
        return it->second;
    };

    // ---- objects: meshes and instances, in file order
    std::map<int, int> meshIdToIndex;  // mesh id -> index in 'meshes'
    const XMLElement* objects = root->FirstChildElement("objects");
    for (const XMLElement* e = objects ? objects->FirstChildElement() : nullptr; e; e = e->NextSiblingElement()) {
        std::string name = e->Name();
        if (name == "mesh") {
            Mesh mesh;
            mesh.id = e->IntAttribute("id");
            mesh.materialIndex = materialIndexOf(e, 0);
            mesh.textureIndex = globalTexture;

            const XMLElement* faces = e->FirstChildElement("faces");
            const char* p = (faces && faces->GetText()) ? faces->GetText() : "";
            int vi[3], ti[3], ni[3];  // vertex / texture / normal index of the 3 corners
            // Every 3 corners make one triangle.
            while (readFaceVertex(p, vi[0], ti[0], ni[0]) && readFaceVertex(p, vi[1], ti[1], ni[1]) &&
                   readFaceVertex(p, vi[2], ti[2], ni[2])) {
                // Check the indices. A bad vertex index skips the face;
                // a bad texture or normal index is just treated as missing.
                bool ok = true;
                for (int k = 0; k < 3; ++k) {
                    ok = ok && vi[k] >= 0 && vi[k] < (int)vertices.size();
                    if (ti[k] >= (int)texCoords.size() / 2) ti[k] = -1;
                    if (ni[k] >= (int)normals.size()) ni[k] = -1;
                }
                if (!ok) {
                    std::cerr << "Warning: invalid face in mesh " << mesh.id << " skipped\n";
                    continue;
                }
                // Store the triangle as one vertex + two edges (ready for Moller-Trumbore).
                Triangle tri;
                tri.v0 = vertices[vi[0]];
                tri.e1 = vertices[vi[1]] - tri.v0;
                tri.e2 = vertices[vi[2]] - tri.v0;
                tri.geomNormal = normalize(cross(tri.e1, tri.e2));  // corners are counter-clockwise
                for (int k = 0; k < 3; ++k) { tri.n[k] = ni[k]; tri.t[k] = ti[k]; }
                // If one corner has no normal / uv, do not use normals / uvs for this face.
                if (ni[0] < 0 || ni[1] < 0 || ni[2] < 0) tri.n[0] = tri.n[1] = tri.n[2] = -1;
                if (ti[0] < 0 || ti[1] < 0 || ti[2] < 0) tri.t[0] = tri.t[1] = tri.t[2] = -1;
                mesh.triangles.push_back(tri);
            }
            meshIdToIndex[mesh.id] = (int)meshes.size();
            meshes.push_back(std::move(mesh));

            // The base mesh itself is also drawn once, with no transformation (M = identity).
            Instance inst;
            inst.id = meshes.back().id;
            inst.meshIndex = (int)meshes.size() - 1;
            inst.materialIndex = meshes.back().materialIndex;
            instances.push_back(inst);
        } else if (name == "instance") {
            // Find the base mesh.
            const XMLElement* b = e->FirstChildElement("basemeshid");
            int baseId = (b && b->GetText()) ? std::atoi(b->GetText()) : -1;
            auto it = meshIdToIndex.find(baseId);
            if (it == meshIdToIndex.end()) {
                std::cerr << "Warning: instance " << e->IntAttribute("id") << " refers to unknown mesh "
                          << baseId << ", skipped\n";
                continue;
            }
            // The instance reuses the mesh's triangles: only the matrix and material are new.
            Instance inst;
            inst.id = e->IntAttribute("id");
            inst.meshIndex = it->second;
            // <materialid> replaces the mesh's material; without it, the mesh's material is used.
            inst.materialIndex = materialIndexOf(e, meshes[it->second].materialIndex);
            inst.M = composeTransforms(e);  // e.g. "t1 r1 s1" -> M = T1 * R1 * S1
            instances.push_back(inst);
        }
    }

    // Remove instances whose mesh has no triangles (nothing to hit).
    std::vector<Instance> kept;
    for (const Instance& inst : instances)
        if (!meshes[inst.meshIndex].triangles.empty()) kept.push_back(inst);
    instances.swap(kept);

    // Compute M^-1 and (M^-1)^T once per instance (not once per ray).
    for (Instance& inst : instances) {
        inst.invM = inst.M.inverse();
        inst.normalMat = inst.invM.transpose();
    }
    return true;
}

void Scene::buildAcceleration() {
    // Bottom level: one BVH per mesh, over its triangles (local space).
    for (Mesh& mesh : meshes) {
        // the box of each triangle = box around its 3 corners
        std::vector<AABB> boxes(mesh.triangles.size());
        for (size_t i = 0; i < mesh.triangles.size(); ++i) {
            const Triangle& t = mesh.triangles[i];
            boxes[i].expand(t.v0);
            boxes[i].expand(t.v0 + t.e1);
            boxes[i].expand(t.v0 + t.e2);
        }
        mesh.bvh.build(boxes);
    }

    // Top level: one BVH over the instances' boxes in world space.
    // World box = box around the 8 corners of the mesh's box, moved with M.
    std::vector<AABB> boxes(instances.size());
    for (size_t i = 0; i < instances.size(); ++i) {
        Instance& inst = instances[i];
        const Mesh& mesh = meshes[inst.meshIndex];
        inst.worldBox = AABB();
        if (!mesh.bvh.empty()) {
            const AABB& lb = mesh.bvh.bounds();  // local box of the whole mesh
            for (int c = 0; c < 8; ++c) {
                // bits of c choose min or max on each axis -> the 8 corners
                Vec3 corner((c & 1) ? lb.mx.x : lb.mn.x, (c & 2) ? lb.mx.y : lb.mn.y, (c & 4) ? lb.mx.z : lb.mn.z);
                inst.worldBox.expand(inst.M.transformPoint(corner));
            }
        }
        boxes[i] = inst.worldBox;  // an empty mesh gets an empty box that no ray hits
    }
    topLevel.build(boxes);
}

// Count triangles of all instances (a mesh used 10 times counts 10 times).
long long Scene::totalTriangles() const {
    long long n = 0;
    for (const Instance& inst : instances) n += (long long)meshes[inst.meshIndex].triangles.size();
    return n;
}
