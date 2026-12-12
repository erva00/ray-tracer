// bvh.cpp - Building the BVH.
// Split on the longest axis, choose the split place with binned SAH
// (Surface Area Heuristic), use a median split if SAH cannot split.
#include "bvh.h"
#include <algorithm>

namespace {
const int LEAF_SIZE = 2;   // 2 or fewer primitives: always a leaf
const int MAX_LEAF = 8;    // a leaf can have up to 8 primitives if splitting does not pay off
const int MAX_DEPTH = 60;  // safety limit for the tree depth (traverse stack size is 128)
const int NUM_BINS = 16;   // number of buckets for SAH
}

void BVH::build(const std::vector<AABB>& primBoxes) {
    nodes.clear();
    primIndices.clear();
    if (primBoxes.empty()) return;

    // Start with primitives 0, 1, 2, ... and the center of each box.
    int n = (int)primBoxes.size();
    primIndices.resize(n);
    std::vector<Vec3> centroids(n);
    for (int i = 0; i < n; ++i) {
        primIndices[i] = i;
        centroids[i] = primBoxes[i].centroid();
    }
    nodes.reserve(2 * n);  // a binary tree with n leaves has at most 2n - 1 nodes
    buildRecursive(0, n, 0, primBoxes, centroids);
}

// Builds a node for primIndices[start, end) and returns its index in 'nodes'.
int BVH::buildRecursive(int start, int end, int depth,
                        const std::vector<AABB>& boxes, const std::vector<Vec3>& centroids) {
    int nodeIndex = (int)nodes.size();
    nodes.push_back(BVHNode());

    // 1) Box around all primitives of this node, and box around their centers.
    AABB box, centroidBox;
    for (int i = start; i < end; ++i) {
        box.expand(boxes[primIndices[i]]);
        centroidBox.expand(centroids[primIndices[i]]);
    }
    nodes[nodeIndex].box = box;

    int count = end - start;
    // Helper: turn this node into a leaf with all its primitives.
    auto makeLeaf = [&]() {
        nodes[nodeIndex].first = start;
        nodes[nodeIndex].count = count;
        return nodeIndex;
    };

    // Few primitives or too deep: stop here.
    if (count <= LEAF_SIZE || depth >= MAX_DEPTH) return makeLeaf();

    // 2) Split on the longest axis of the centers' box.
    int axis = centroidBox.longestAxis();
    double cmin = centroidBox.mn[axis];
    double cext = centroidBox.mx[axis] - cmin;
    if (cext <= 1e-12) return makeLeaf();  // all centers at the same place: cannot split

    // 3) Binned SAH: put each primitive in one of NUM_BINS buckets by its center.
    struct Bin { AABB box; int count = 0; };
    Bin bins[NUM_BINS];
    // Which bucket a primitive goes into (0 .. NUM_BINS-1).
    auto binOf = [&](int prim) {
        int b = (int)(NUM_BINS * (centroids[prim][axis] - cmin) / cext);
        return std::min(b, NUM_BINS - 1);
    };
    for (int i = start; i < end; ++i) {
        int b = binOf(primIndices[i]);
        bins[b].count++;
        bins[b].box.expand(boxes[primIndices[i]]);
    }

    // SAH cost of splitting after bucket i:
    //   cost = 1 + (Area(left) * N(left) + Area(right) * N(right)) / Area(parent)
    // A ray hits a child with chance (child area / parent area), then tests its N primitives.
    // Sweep once from the left and once from the right to get all costs fast.
    double leftArea[NUM_BINS - 1], rightArea[NUM_BINS - 1];
    int leftCount[NUM_BINS - 1], rightCount[NUM_BINS - 1];
    {
        // left side: buckets 0..i
        AABB acc; int c = 0;
        for (int i = 0; i < NUM_BINS - 1; ++i) {
            acc.expand(bins[i].box); c += bins[i].count;
            leftArea[i] = acc.surfaceArea(); leftCount[i] = c;
        }
        // right side: buckets i+1..end
        acc = AABB(); c = 0;
        for (int i = NUM_BINS - 1; i > 0; --i) {
            acc.expand(bins[i].box); c += bins[i].count;
            rightArea[i - 1] = acc.surfaceArea(); rightCount[i - 1] = c;
        }
    }
    // Find the cheapest split.
    double parentArea = box.surfaceArea();
    double bestCost = 1e30;
    int bestSplit = -1;
    for (int i = 0; i < NUM_BINS - 1; ++i) {
        if (leftCount[i] == 0 || rightCount[i] == 0) continue;  // one side empty: not a split
        double cost = 1.0 + (leftArea[i] * leftCount[i] + rightArea[i] * rightCount[i]) / parentArea;
        if (cost < bestCost) { bestCost = cost; bestSplit = i; }
    }

    // A leaf costs 'count' triangle tests. If splitting is not cheaper, make a leaf.
    double leafCost = (double)count;
    if (bestSplit >= 0 && bestCost >= leafCost && count <= MAX_LEAF) return makeLeaf();

    // 4) Reorder primIndices: buckets 0..bestSplit go left, the rest go right.
    int mid;
    if (bestSplit >= 0) {
        int* p = std::partition(primIndices.data() + start, primIndices.data() + end,
                                [&](int prim) { return binOf(prim) <= bestSplit; });
        mid = (int)(p - primIndices.data());
    } else {
        mid = start;
    }
    if (mid == start || mid == end) {
        // Backup plan: median split (half of the primitives on each side).
        mid = (start + end) / 2;
        std::nth_element(primIndices.begin() + start, primIndices.begin() + mid,
                         primIndices.begin() + end,
                         [&](int a, int b) { return centroids[a][axis] < centroids[b][axis]; });
    }

    // 5) Build the two children.
    // ('nodes' can move in memory when it grows, so we use indices, not references.)
    int left = buildRecursive(start, mid, depth + 1, boxes, centroids);
    int right = buildRecursive(mid, end, depth + 1, boxes, centroids);
    nodes[nodeIndex].left = left;
    nodes[nodeIndex].right = right;
    nodes[nodeIndex].axis = axis;
    nodes[nodeIndex].count = 0;  // count = 0 means inner node
    return nodeIndex;
}
