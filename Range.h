#ifndef RANGE_H
#define RANGE_H
#include <boost/asio.hpp>
#include <iostream>
#include "parameter.h"
#include "OutOfCore.h"
#include "DB_structure.h"

std::unordered_map<int, std::unordered_map<int, std::int64_t>> load_map_from_file(const std::string &filename);
void save_map_to_file(const std::unordered_map<int, std::unordered_map<int, std::int64_t>> &map, const std::string &filename);

inline DBOctreeNode point_query_on_octree(const std::vector<DBOctreeNode> &chunk_tree, const SpatioTemporalData &point)
{
    DBOctreeNode node = chunk_tree[0];
    while (!node.is_leaf)
    {
        const auto center = node.bound.getCenter();
        int son_id = 0;
        if (point.x < center.x)
        {
        }
        else
        {
            son_id |= 1;
        }
        if (point.y < center.y)
        {
        }
        else
        {
            son_id |= 2;
        }
        if (point.z < center.z)
        {
        }
        else
        {
            son_id |= 4;
        }
        node = chunk_tree[node.children[son_id]];
    }
    return node;
}

class OctreePointQuery
{
public:
    std::vector<DBOctreeNode> chunk_tree = OctreeNodeManager::loadOctreeNodesFromDatabase(-1);
    DBOctreeNode point_query_octree(const SpatioTemporalData &point) const
    {
        return point_query_on_octree(chunk_tree, point);
    }
};

void chunk_original_data_to_db(DBOctreeNode leaf_node);
void chunk_original_data_to_db(int chunk_id, std::vector<SpatioTemporalData> all_data);
void para_data_to_db();
void split_data_to_db1();
void _range_query(SpatialBounds &bound, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time,std::int64_t &fetch_count);

void _range_query(SpatialBounds &bound, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time);

std::vector<SpatioTemporalData> para_range_query_file(const SpatialBounds &range, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool);

//////////////////////////////////////
void _mesh_query(Polygon &range, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time);

std::vector<SpatioTemporalData> para_range_query_file(Polygon &range, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool);

void range_query_intersect(Polygon &range1, Polygon &range2, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::vector<SpatioTemporalData> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time);

std::vector<SpatioTemporalData> range_query_intersect_groudtruth(Polygon &range1, Polygon &range2, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool);

void range_query_difference(Polygon &range1, SpatialBounds &range2, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::vector<SpatioTemporalData> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time);

std::vector<SpatioTemporalData> range_query_difference_groudtruth(Polygon &range1, SpatialBounds &range2, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool);

void _buffer_query(SpatialBounds &range, float buffer_size, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time);

std::vector<SpatioTemporalData> range_query_difference_groudtruth_new(SpatialBounds &range, float buffer_size, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool);


std::vector<SpatioTemporalData> query_one_user_groudtruth(int16_t user_id, DataType type, ThreadPoolWrapper &thread_pool);

class PointSetObject
{
public:
    // Trajectory
    // Trajectory
    std::unordered_map<int, PointCloud> point_cloud;
    std::unordered_map<int, Trajectory> trajectory;
    std::unordered_map<int, Mesh> mesh;
    std::int64_t key_size()
    {
        return point_cloud.size() + trajectory.size() + mesh.size();
    }
    std::int64_t size()
    {
        std::int64_t result = 0;
        for (auto &i : point_cloud)
        {
            result += i.second.points.size();
        }
        for (auto &i : trajectory)
        {
            result += i.second.points.size();
        }
        for (auto &i : mesh)
        {
            result += i.second.points.size();
        }
        return result;
    }
    void connecting_mesh()
    {
        for (auto &i : mesh)
        {
            thread_pool.post_task([&i]()
                                  {
                double db_time = 0;
                i.second.connections = MeshConnectionManager::loadDataFromDatabase(i.second.id,db_time); });
        }
        thread_pool.wait_for_all_tasks();
    }
    // mesh
    PointSetObject() {}
    PointSetObject(std::vector<SpatioTemporalData> &raw_data)
    {
        for (auto &point : raw_data)
        {
            switch (point.tid)
            {
                case PointCloudPoint:
                {
                    point_cloud[point.foreign_key].points.push_back(point);
                    break;
                }
                case MeshPoint:
                {
                    mesh[point.foreign_key].points.push_back(point);
                    break;
                }
                case TrajectoryPoint:
                {
                    trajectory[point.foreign_key].points.push_back(point);
                    break;
                }
                default:
                {
                    throw StringException("bad type !");
                }
            }
        }
        for (auto &i : trajectory)
        {
            i.second.sort_by_timestamp();
        }
    }
    PointSetObject(std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &raw_data)
    {
        for (auto &chunk : raw_data)
        {
            for (auto &octree : chunk.second)
            {
                for (auto &point : octree.second)
                {
                    switch (point.tid)
                    {
                        case PointCloudPoint:
                        {
                            point_cloud[point.fid].points.push_back(point);
                            break;
                        }
                        case MeshPoint:
                        {
                            mesh[point.fid].points.push_back(point);
                            break;
                        }
                        case TrajectoryPoint:
                        {
                            trajectory[point.fid].points.push_back(point);
                            break;
                        }
                        default:
                        {
                            throw StringException("bad type !");
                        }
                    }
                }
            }
        }
        for (auto &i : trajectory)
        {
            i.second.sort_by_timestamp();
        }

    }
    PointSetObject(std::vector<std::vector<SpatioTemporalData>> &raw_data)
    {
        for (auto &chunk : raw_data)
        {
            for (auto &point : chunk)
            {
                switch (point.tid)
                {
                case PointCloudPoint:
                {
                    auto it = point_cloud.find(point.foreign_key);
                    if (it == point_cloud.end())
                    {
                        point_cloud[point.foreign_key].id = point.foreign_key;
                        it = point_cloud.find(point.foreign_key);
                    }
                    it->second.points.push_back(point);
                    break;
                }
                case MeshPoint:
                {
                    auto it = mesh.find(point.foreign_key);
                    if (it == mesh.end())
                    {
                        mesh[point.foreign_key].id = point.foreign_key;
                        it = mesh.find(point.foreign_key);
                    }
                    it->second.points.push_back(point);
                    break;
                }
                case TrajectoryPoint:
                {
                    auto it = trajectory.find(point.foreign_key);
                    if (it == trajectory.end())
                    {
                        trajectory[point.foreign_key].id = point.foreign_key;
                        it = trajectory.find(point.foreign_key);
                    }
                    it->second.points.push_back(point);
                    break;
                }
                default:
                {
                    throw StringException("bad type !");
                }
                }
            }
        }
        for (auto &i : trajectory)
        {
            i.second.sort_by_timestamp();
        }
    }
};

inline bool is_equal(PointSetObject &first, PointSetObject &second)
{
    for (auto &i : first.point_cloud)
    {
        auto key = i.first;
        if (first.point_cloud[key].points.size() != second.point_cloud[key].points.size())
        {
            std::cout << "point_cloud size not equal !" << std::endl;
            return false;
        }
        auto &first_vec = first.point_cloud[key].points;
        auto &second_vec = second.point_cloud[key].points;
        std::vector<std::pair<std::int64_t, std::int64_t>> first_ids;

        std::vector<std::pair<std::int64_t, std::int64_t>> second_ids;
        std::int64_t offset = 0;
        for (auto &i : first_vec)
        {
            first_ids.push_back({i.unique_id(), offset++});
        }
        offset = 0;
        for (auto &i : second_vec)
        {
            second_ids.push_back({i.unique_id(), offset++});
        }
        std::sort(first_ids.begin(), first_ids.end());
        std::sort(second_ids.begin(), second_ids.end());
        for (std::int64_t j = 0; j < first_vec.size(); ++j)
        {
            if (first_ids[j].first != second_ids[j].first)
            {
                first_vec[first_ids[j].second].print_key_elements();
                second_vec[second_ids[j].second].print_key_elements();
                std::cout << "point_cloud unique_id not equal !" << std::endl;
                return false;
            }
        }
    }
    for (auto &i : first.trajectory)
    {
        auto key = i.first;
        if (first.trajectory[key].points.size() != second.trajectory[key].points.size())
        {
            std::cout << "trajectory size not equal !" << std::endl;
            return false;
        }
        auto &first_vec = first.point_cloud[key].points;
        auto &second_vec = second.point_cloud[key].points;
        std::vector<std::pair<std::int64_t, std::int64_t>> first_ids;

        std::vector<std::pair<std::int64_t, std::int64_t>> second_ids;
        std::int64_t offset = 0;
        for (auto &i : first_vec)
        {
            first_ids.push_back({i.unique_id(), offset++});
        }
        offset = 0;
        for (auto &i : second_vec)
        {
            second_ids.push_back({i.unique_id(), offset++});
        }
        std::sort(first_ids.begin(), first_ids.end());
        std::sort(second_ids.begin(), second_ids.end());
        for (std::int64_t j = 0; j < first_vec.size(); ++j)
        {
            if (first_ids[j].first != second_ids[j].first)
            {
                first_vec[first_ids[j].second].print_key_elements();
                second_vec[second_ids[j].second].print_key_elements();
                std::cout << "point_cloud unique_id not equal !" << std::endl;
                return false;
            }
        }
    }
    for (auto &i : first.mesh)
    {
        auto key = i.first;
        if (first.mesh[key].points.size() != second.mesh[key].points.size())
        {
            std::cout << "mesh size not equal !" << std::endl;
            return false;
        }
        auto &first_vec = first.point_cloud[key].points;
        auto &second_vec = second.point_cloud[key].points;
        std::vector<std::pair<std::int64_t, std::int64_t>> first_ids;

        std::vector<std::pair<std::int64_t, std::int64_t>> second_ids;
        std::int64_t offset = 0;
        for (auto &i : first_vec)
        {
            first_ids.push_back({i.unique_id(), offset++});
        }
        offset = 0;
        for (auto &i : second_vec)
        {
            second_ids.push_back({i.unique_id(), offset++});
        }
        std::sort(first_ids.begin(), first_ids.end());
        std::sort(second_ids.begin(), second_ids.end());
        for (std::int64_t j = 0; j < first_vec.size(); ++j)
        {
            if (first_ids[j].first != second_ids[j].first)
            {
                first_vec[first_ids[j].second].print_key_elements();
                second_vec[second_ids[j].second].print_key_elements();
                std::cout << "point_cloud unique_id not equal !" << std::endl;
                return false;
            }
        }
    }
    return true;
}

#endif