#pragma once
#include <boost/asio.hpp>
#include <iostream>
#include <fstream>
#include "DSTdata.h"
#include <cmath>
#include <mutex>
#include <chrono>
#include <ctime>
#include "DB_structure.h"

struct KdtreeNode;
using json = nlohmann::json;

std::int64_t readLocalSampleFile(int chunk_id, vector<SpatioTemporalData> &dataPoint);

class KDTreeBuilder {
private:
    int id_count = 0;
    KdtreeNode* root = nullptr;

    uint8_t findDivisionAxis(const std::vector<SpatioTemporalData>& points, int start, int end);
    KdtreeNode* buildRecursive(std::vector<SpatioTemporalData>& points, int start, int end, int depth);
    void deleteTree(KdtreeNode* node);
    void convert_to_db_type(const KdtreeNode* node, int depth, std::vector<DBKdtreeNode>& result);

public:
    KDTreeBuilder() = default;
    KDTreeBuilder(const KDTreeBuilder&) = delete;
    KDTreeBuilder& operator=(const KDTreeBuilder&) = delete;
    ~KDTreeBuilder();

    void buildKdTree(std::vector<SpatioTemporalData>& points);
    const KdtreeNode* getRoot() const;
    std::vector<DBKdtreeNode> convert();
};

void newcreateTreeWithLeafNode(const OctreeNode *node,
                                   const vector<SpatioTemporalData> &dataPoints, int chunk_id);

void para_createTreeWithLeafNode(int chunk_id, const vector<SpatioTemporalData> &dataPoints,
                                 const vector<OctreeNode *> &leafVector);

OctreeNode *buildOctree(const Bounds &bound,
                        const std::vector<SpatioTemporalData> &dataPoints,
                        const std::vector<int> &pointIndices,
                        size_t leafSizeLimit);

OctreeNode *buildOctree(const Bounds &bound,
                        const std::vector<SpatioTemporalData> &dataPoints,
                        size_t leafSizeLimit);

class OctreeBuilder
{
public:
    OctreeBuilder(size_t leafSizeLimit) : leafSizeLimit(leafSizeLimit) {}

    OctreeNode *buildOctree(const Bounds &bound)
    {
        std::vector<int> pointIndices(dataPoints.size());
        std::iota(pointIndices.begin(), pointIndices.end(), 0);
        return buildOctreeRecursive(bound, pointIndices);
    }

    std::vector<SpatioTemporalData> dataPoints;
    size_t leafSizeLimit;

private:
    OctreeNode *buildOctreeRecursive(const Bounds &bound, std::vector<int> &pointIndices)
    {
        if (pointIndices.size() <= leafSizeLimit)
        {
            auto *node = new OctreeNode(bound);
            node->is_leaf = true;
            node->points = std::move(pointIndices);
            return node;
        }
        auto *node = new OctreeNode(bound);
        node->is_leaf = false;
        const auto &min = bound.min;
        const auto &max = bound.max;
        SpatioTemporalData center = bound.getCenter();
        std::vector<int> childIndices[8];

        for (int idx : pointIndices)
        {
            const auto &point = dataPoints[idx];
            uint64_t childIndex = 0;
            if (point.x < center.x)
            {
            }
            else
            {
                childIndex |= 1;
            }
            if (point.y < center.y)
            {
            }
            else
            {
                childIndex |= 2;
            }
            if (point.z < center.z)
            {
            }
            else
            {
                childIndex |= 4;
            }
            childIndices[childIndex].push_back(idx);
        }

        for (int i = 0; i < 8; ++i)
        {
            {
                SpatioTemporalData childMin = min;
                SpatioTemporalData childMax = max;

                if (i & 1)
                    childMin.x = center.x;
                else
                    childMax.x = center.x;
                if (i & 2)
                    childMin.y = center.y;
                else
                    childMax.y = center.y;
                if (i & 4)
                    childMin.z = center.z;
                else
                    childMax.z = center.z;

                Bounds childBound = {childMin, childMax};
                node->children[i] = buildOctreeRecursive(childBound, childIndices[i]);
            }
        }
        return node;
    }
};

void encode_Octree(OctreeNode *node);

inline std::atomic<long long> index_loading_num(0);
inline std::atomic<long long> index_remain_num(0);
inline std::atomic<long long> finihsed_octree(0);

void doIndexing(Bounds bound, int chunk_id, std::vector<SpatioTemporalData> data, int octree_max_level, int max_point_per_leaf, int leaf_num);

void doIndexing(DBOctreeNode chunk_leaf, int octree_max_level, int max_point_per_leaf, int leaf_num);
void NestedIndexing();