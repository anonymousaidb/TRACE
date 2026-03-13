#ifndef QUERY_H
#define QUERY_H
#include <unordered_set>

#include "Trajectory.h"
#include "DB_structure.h"
#include "Range.h"
#include "kNN.h"
#include "Oktree-Index.h"
#include "similarity.h"

inline bool insert_kdtree(std::vector<DBKdtreeNode> &kd_tree_nodes,
                          const SpatioTemporalData &point)
{
    if (kd_tree_nodes.size() == 0)
    {
        DBKdtreeNode new_node;
        new_node.id = kd_tree_nodes.size();
        new_node.point = point;
        new_node.division_axis = 0;
        kd_tree_nodes.push_back(new_node);
        return true;
    }
    DBKdtreeNode *node = &kd_tree_nodes[0];
    auto add_new_node = [&kd_tree_nodes, &point](int &father_pointer, const int8_t father_axis)
    {
        DBKdtreeNode new_node;
        new_node.id = kd_tree_nodes.size();
        new_node.point = point;
        father_pointer = new_node.id;
        new_node.division_axis = (father_axis + 1) % 3;
        kd_tree_nodes.push_back(new_node);
    };
    while (true)
    {
        if (node->point == point)
        {
            return false;
        }
        switch (node->division_axis)
        {
        case 0:
        {
            if (point.x < node->point.x)
            {
                if (node->left_child == -1)
                {
                    add_new_node(node->left_child, node->division_axis);
                    return true;
                }
                node = &kd_tree_nodes[node->left_child];
            }
            else
            {
                if (node->right_child == -1)
                {
                    add_new_node(node->right_child, node->division_axis);
                    return true;
                }
                node = &kd_tree_nodes[node->right_child];
            }
            break;
        }
        case 1:
        {
            if (point.y < node->point.y)
            {
                if (node->left_child == -1)
                {
                    add_new_node(node->left_child, node->division_axis);
                    return true;
                }
                node = &kd_tree_nodes[node->left_child];
            }
            else
            {
                if (node->right_child == -1)
                {
                    add_new_node(node->right_child, node->division_axis);
                    return true;
                }
                node = &kd_tree_nodes[node->right_child];
            }
            break;
        }
        case 2:
        {
            if (point.z < node->point.z)
            {
                if (node->left_child == -1)
                {
                    add_new_node(node->left_child, node->division_axis);
                    return true;
                }
                node = &kd_tree_nodes[node->left_child];
            }
            else
            {
                if (node->right_child == -1)
                {
                    add_new_node(node->right_child, node->division_axis);
                    return true;
                }
                node = &kd_tree_nodes[node->right_child];
            }
            break;
        }
        default:
        {
            throw std::invalid_argument("Invalid division axis");
        }
        }
    }
}

inline bool delete_kdtree(std::vector<DBKdtreeNode> &kd_tree_nodes,
                          const SpatioTemporalData &point)
{
    if(kd_tree_nodes.empty()){
        return false;
    }
    DBKdtreeNode *node = &kd_tree_nodes[0];
    while (true)
    {
        if (node->point == point)
        {
            node->point.is_deleted = true;
            return true;
        }
        switch (node->division_axis)
        {
        case 0:
        {
            if (point.x < node->point.x)
            {
                if (node->left_child == -1)
                {
                    return false;
                }
                node = &kd_tree_nodes[node->left_child];
            }
            else
            {
                if (node->right_child == -1)
                {
                    return false;
                }
                node = &kd_tree_nodes[node->right_child];
            }
            break;
        }
        case 1:
        {
            if (point.y < node->point.y)
            {
                if (node->left_child == -1)
                {
                    return false;
                }
                node = &kd_tree_nodes[node->left_child];
            }
            else
            {
                if (node->right_child == -1)
                {
                    return false;
                }
                node = &kd_tree_nodes[node->right_child];
            }
            break;
        }
        case 2:
        {
            if (point.z < node->point.z)
            {
                if (node->left_child == -1)
                {
                    return false;
                }
                node = &kd_tree_nodes[node->left_child];
            }
            else
            {
                if (node->right_child == -1)
                {
                    return false;
                }
                node = &kd_tree_nodes[node->right_child];
            }
            break;
        }
        default:
        {
            throw std::invalid_argument("Invalid division axis");
        }
        }
    }
}

inline bool delete_kdtree2(std::vector<DBKdtreeNode> &kd_tree_nodes,
                           const SpatioTemporalData &point)
{
    if(kd_tree_nodes.empty()){return false;}

    std::queue<int> routes;
    routes.push(0);
    while(!routes.empty()){
        auto node_id  = routes.front();
        routes.pop();
        if(node_id == -1){
            continue;
        }
        DBKdtreeNode &node = kd_tree_nodes[node_id];
        if(node.point.x == point.x || node.point.y == point.y || node.point.z == point.z){
            routes.push(node.left_child);
            routes.push(node.right_child);
            continue;
        }
        if (node.point == point)
        {
            node.point.is_deleted = true;
            return true;
        }
        switch (node.division_axis)
        {
            case 0:
            {
                if (point.x < node.point.x)
                {
                    routes.push(node.left_child);
                }
                else
                {
                    routes.push(node.right_child);
                }
                break;
            }
            case 1:
            {
                if (point.y < node.point.y)
                {
                    routes.push(node.left_child);
                }
                else
                {
                    routes.push(node.right_child);
                }
                break;
            }
            case 2:
            {
                if (point.z < node.point.z)
                {
                    routes.push(node.left_child);
                }
                else
                {
                    routes.push(node.right_child);
                }
                break;
            }
            default:
            {
                throw std::invalid_argument("Invalid division axis");
            }
        }
    }
    
    return false;
}

inline auto rebuild_kdtree(std::vector<DBKdtreeNode> &kd_tree_nodes)
{
    std::vector<SpatioTemporalData> points;
    for (auto &i : kd_tree_nodes)
    {
        points.push_back(i.point);
    }
    KDTreeBuilder builder;
    builder.buildKdTree(points);
    return builder.convert();
}

template <typename T = float>
T random_range(T min = 0.0, T max = 1.0)
{
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<T> dis(min, max);
    return dis(gen);
}
class IndexFront
{
public:
    using result_type = PointSetObject;
    vector<uint32_t> sampleCells;
    vector<uint64_t> originalCells;
    SpatialBounds global_bound;
    std::unordered_map<int, std::unordered_map<int, std::int64_t>> block_size;
    std::unordered_map<int, std::unordered_map<int, std::int64_t>> changed_block_size;
    BinaryKVStorage bs;
    std::int64_t fetch_count = 0;
    IndexFront();

    auto insert(const SpatioTemporalData &point)
    {
        const DBOctreeNode leaf_node = point_query_on_octree(octree_nodes, point);
        auto original_data = OriginalDataManager::loadOriginalDataFromDatabase(leaf_node.oc_id, leaf_node.kd_id);
        original_data.push_back(point);
        OriginalDataManager::writeOriginalDataToDatabase(leaf_node.oc_id, leaf_node.kd_id, original_data);
        int64_t index = indexOfPoint(point.x, point.y, point.z, global_bound, chunk_max_level);
        originalCells[index]++;
        if (originalCells[index] * sample_ratio > sampleCells[index])
        {
            auto kdtree_nodes = KdTreeNodeManager::loadKdTreeNodesFromDatabase(leaf_node.oc_id, leaf_node.kd_id);
            insert_kdtree(kdtree_nodes, point);
            KdTreeNodeManager::writeKdTreeNodesToDatabase(leaf_node.oc_id, leaf_node.kd_id, kdtree_nodes);
            ++sampleCells[index];
        }
    }

    auto insert(const std::vector<SpatioTemporalData> &points)
    {
        TimerClock clock;
        db_time = 0;
        query_time = 0;
        std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> mapped_vectors;
        for (auto &point : points)
        {
            const DBOctreeNode leaf_node = point_query_on_octree(octree_nodes, point);
            mapped_vectors[leaf_node.oc_id][leaf_node.kd_id].push_back(point);
        }
        for (auto &[octree_id, octree] : mapped_vectors)
        {
            for (auto &[kdtree_id, points] : octree)
            {
                bool inserted = false;
                tc.tick();
                auto original_data = OriginalDataManager::loadOriginalDataFromDatabase(octree_id, kdtree_id);
                auto kdtree_nodes = bs.read<DBKdtreeNode>("kd_"+std::to_string(octree_id)+"_"+std::to_string(kdtree_id));
                db_time += tc.milliSec();
                original_data.insert(original_data.end(), points.begin(), points.end());
                std::sort(original_data.begin(), original_data.end(), [](const SpatioTemporalData &a, const SpatioTemporalData &b)
                          { return a.time < b.time; });
                for (auto &point : points)
                {
                    if (random_range() < sample_ratio)
                    {
                        if (!insert_kdtree(kdtree_nodes, point))
                        {
                            throw StringException("same point");
                        }
                    }
                }
                tc.tick();
                OriginalDataManager::updateOriginalDataInDatabase(octree_id, kdtree_id, original_data);
                bs.write<DBKdtreeNode>("kd_"+std::to_string(octree_id)+"_"+std::to_string(kdtree_id),kdtree_nodes);
                db_time += tc.milliSec();
            }
        }
        query_time = clock.milliSec() - db_time;
    }

    auto remove(const std::vector<SpatioTemporalData> &points)
    {
        std::int64_t deleted_original = 0;
        std::int64_t deleted_sample = 0;
        db_time = 0;
        query_time = 0;
        TimerClock clock;
        std::unordered_map<int, std::unordered_map<int, unordered_set<SpatioTemporalData>>> mapped_vectors;
        for (auto &point : points)
        {
            const DBOctreeNode leaf_node = point_query_on_octree(octree_nodes, point);
            mapped_vectors[leaf_node.oc_id][leaf_node.kd_id].insert(point);
        }
        for (auto &[octree_id, octree] : mapped_vectors)
        {
            for (auto &[kdtree_id, points] : octree)
            {
                tc.tick();
                auto original_data = OriginalDataManager::loadOriginalDataFromDatabase(octree_id, kdtree_id);
                auto kdtree_nodes = KdTreeNodeManager::loadKdTreeNodesFromDatabase(octree_id, kdtree_id);
                db_time += tc.milliSec();
                auto deleted_vec = std::vector<SpatioTemporalData>();
                deleted_vec.reserve(original_data.size());
                auto &finding_set = mapped_vectors.at(octree_id).at(kdtree_id);
                for (auto &point : original_data)
                {
                    if (finding_set.find(point) == finding_set.end())
                    {
                        deleted_vec.push_back(point);
                    }
                }
                deleted_original += points.size();
                for (auto &point : points)
                {
                    if (delete_kdtree(kdtree_nodes, point))
                    {
                        deleted_sample++;
                    }
                }
                tc.tick();
                OriginalDataManager::updateOriginalDataInDatabase(octree_id, kdtree_id, deleted_vec);
                KdTreeNodeManager::updateKdTreeNodesInDatabase(octree_id, kdtree_id, kdtree_nodes);
                db_time += tc.milliSec();
            }
        }
        query_time = clock.milliSec() - db_time;
        std::cout <<"deleted sample ratio:"<<double(deleted_sample)/deleted_original<< std::endl;
    }

    result_type range_query(SpatialBounds &bound, float min_time, float max_time, DataType type);

    result_type mesh_query(Polygon &polygon, float min_time, float max_time, DataType type);

    result_type buffer_query(SpatialBounds &bound, float buffer_size, float min_time, float max_time, DataType type);

    auto kNN_query_raw(SpatialPoint &center, int k, float min_time, float max_time, DataType type);

    result_type kNN_query(SpatialPoint &center, int k, float min_time, float max_time, DataType type);

    result_type user_query(user_id_t user_id, float min_time, float max_time, DataType type);

    result_type similarity_query(SpatialBounds &bound, std::vector<SpatioTemporalData> &center, int k, float min_time,
                                 float max_time, DataType type);

    double db_time;
    double query_time;
    double format_time;

private:
    std::function<float(const std::vector<SpatioTemporalData> &, const std::vector<SpatioTemporalData> &)>
        trajectory_distance =
            static_cast<float (*)(const std::vector<SpatioTemporalData> &, const std::vector<SpatioTemporalData> &)>(&calculateDTWDistance);

    std::function<float(const std::vector<SpatioTemporalData> &, const std::vector<SpatioTemporalData> &)>
        point_cloud_distance = hausdorffDistance;
    ThreadPoolWrapper thread_pool;
    std::vector<DBOctreeNode> octree_nodes;
    MetricTree trajectory_metric_index;
    TimerClock tc;
};

class GroundTruth
{
public:
    using result_type = PointSetObject;

    GroundTruth();

    result_type range_query(SpatialBounds &bound, float min_time, float max_time, DataType type);

    result_type mesh_query(Polygon &polygon, float min_time, float max_time, DataType type);

    result_type buffer_query(SpatialBounds &bound, float buffer_size, float min_time, float max_time, DataType type);

    auto kNN_query_raw(SpatialPoint &center, int k, float min_time, float max_time, DataType type);

    result_type kNN_query(SpatialPoint &center, int k, float min_time, float max_time, DataType type);

    result_type user_query(user_id_t user_id, float min_time, float max_time, DataType type);

    result_type similarity_query(SpatialBounds &bound, std::vector<SpatioTemporalData> &center, int k, float min_time,
                                 float max_time, DataType type);

private:
    std::function<float(const std::vector<SpatioTemporalData> &, const std::vector<SpatioTemporalData> &)>
        trajectory_distance;
    std::function<float(const std::vector<SpatioTemporalData> &, const std::vector<SpatioTemporalData> &)>
        point_cloud_distance;
    ThreadPoolWrapper thread_pool;
};

void split_data_to_db();
#endif
