// main.cpp - Program start: reads the arguments, loads the scene, renders, saves a PNG.
//
// Usage: ./raytracer <scene.xml> [output.png] [--no-bvh] [--threads N]
#include "renderer.h"
#include "scene.h"
#include "stb_image_write.h"

#include <chrono>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

// Seconds passed since t0 (for the timings).
static double secondsSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

int main(int argc, char** argv) {
    std::string scenePath, outPath;
    RenderOptions opt;

    // Read the command line arguments.
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--no-bvh") == 0) opt.useBVH = false;  // brute force
        else if (std::strcmp(argv[i], "--threads") == 0 && i + 1 < argc) opt.numThreads = std::atoi(argv[++i]);
        else if (scenePath.empty()) scenePath = argv[i];  // first name = scene file
        else outPath = argv[i];                           // second name = output file
    }
    if (scenePath.empty()) {
        std::cerr << "Usage: " << argv[0] << " <scene.xml> [output.png] [--no-bvh] [--threads N]\n";
        return 1;
    }
    if (outPath.empty()) {  // no output name: "scenes/example.xml" -> "example.png"
        size_t slash = scenePath.find_last_of("/\\");
        std::string name = slash == std::string::npos ? scenePath : scenePath.substr(slash + 1);
        size_t dot = name.find_last_of('.');
        outPath = (dot == std::string::npos ? name : name.substr(0, dot)) + ".png";
    }

    // 1) Load the scene.
    auto t0 = std::chrono::steady_clock::now();
    Scene scene;
    if (!scene.load(scenePath)) return 1;
    double tLoad = secondsSince(t0);

    // 2) Build the BVHs (skipped with --no-bvh).
    t0 = std::chrono::steady_clock::now();
    if (opt.useBVH) scene.buildAcceleration();
    double tBuild = secondsSince(t0);

    // Print some information about the scene.
    int threads = opt.numThreads > 0 ? opt.numThreads : (int)std::thread::hardware_concurrency();
    std::cout << "Scene      : " << scenePath << "\n"
              << "Meshes     : " << scene.meshes.size() << ", instances: " << scene.instances.size()
              << ", triangles (with instances): " << scene.totalTriangles() << "\n"
              << "Resolution : " << scene.camera.width << "x" << scene.camera.height
              << ", max depth: " << scene.maxRayTraceDepth << "\n"
              << "BVH        : " << (opt.useBVH ? "on" : "off") << ", threads: " << threads << "\n";

    // 3) Render the image.
    t0 = std::chrono::steady_clock::now();
    Renderer renderer(scene, opt);
    std::vector<unsigned char> image = renderer.render();
    double tRender = secondsSince(t0);

    // 4) Save it as PNG (3 channels = RGB, one row = width * 3 bytes).
    if (!stbi_write_png(outPath.c_str(), scene.camera.width, scene.camera.height, 3, image.data(),
                        scene.camera.width * 3)) {
        std::cerr << "Error: cannot write " << outPath << "\n";
        return 1;
    }
    std::cout << "Parse: " << tLoad << " s | BVH build: " << tBuild << " s | Render: " << tRender << " s\n"
              << "Saved " << outPath << "\n";
    return 0;
}
