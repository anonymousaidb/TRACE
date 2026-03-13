#include "query.h"

#include "Range.h"

IndexFront::IndexFront()
    : thread_pool(thread_pool_size),
      octree_nodes(load_chunk_octree()),
      trajectory_metric_index(nullptr),
      db_time(0),
      query_time(0),bs(data_dir+"/kdtree") {
    {
        Bounds bounds;
        if (std::ifstream inputFile(data_dir + "/global_bound.txt"); inputFile)
        {
            inputFile >> bounds;
            std::cout << "Loaded bounds: " << bounds << std::endl;
        }
        global_bound = bounds.to_spatial_bound();
    }
    std::cout << "root range:" << octree_nodes[0].bound << std::endl;
    return;
    uint64_t sampleCellNums = (int64_t) 1 << (int64_t) chunk_max_level * 3, sampleDimension =
            (int64_t) 1 << (int64_t) chunk_max_level;
    {
        std::ifstream originalFile(data_dir + "/sample_data/originalCellNums.bin", std::ios::binary);
        originalFile.seekg(0, std::ios::end);
        std::streamsize fileSize = originalFile.tellg();
        originalFile.seekg(0, std::ios::beg);
        if (fileSize % sizeof(uint64_t) != 0) {
            throw StringException("数据文件大小异常");
        }
        std::size_t numElements = fileSize / sizeof(uint64_t);
        if (numElements != sampleCellNums) {
            throw StringException("数据文件大小异常");
        }
        originalCells.resize(numElements);
        originalFile.read(reinterpret_cast<char *>(originalCells.data()), fileSize);
        originalFile.close();
    } {
        std::ifstream sampleFile(data_dir + "/sample_data/sampleCellNums.bin", std::ios::binary);
        sampleFile.seekg(0, std::ios::end);
        std::streamsize fileSize = sampleFile.tellg();
        sampleFile.seekg(0, std::ios::beg);
        if (fileSize % sizeof(uint32_t) != 0) {
            throw StringException("数据文件大小异常");
        }
        std::size_t numElements = fileSize / sizeof(uint32_t);
        if (numElements != sampleCellNums) {
            throw StringException("数据文件大小异常");
        }
        sampleCells.resize(numElements);
        sampleFile.read(reinterpret_cast<char *>(sampleCells.data()), fileSize);
        sampleFile.close();
    }
}

IndexFront::result_type IndexFront::range_query(SpatialBounds &bound, float min_time, float max_time, DataType type) {
    db_time = 0;
    tc.tick();
    std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData> > > result_out;
    _range_query(bound, min_time, max_time, octree_nodes, result_out, type, thread_pool, db_time,fetch_count);
    query_time = tc.milliSec() - db_time;
    tc.tick();
    auto result = result_type(result_out);
    format_time = tc.milliSec();
    return result;
}

IndexFront::result_type IndexFront::mesh_query(Polygon &polygon, float min_time, float max_time, DataType type) {
    db_time = 0;
    tc.tick();
    std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData> > > result_out;
    _mesh_query(polygon, min_time, max_time, octree_nodes, result_out, type, thread_pool, db_time);
    query_time = tc.milliSec() - db_time;
    tc.tick();
    auto result = result_type(result_out);
    format_time = tc.milliSec();
    return result;
}

IndexFront::result_type IndexFront::buffer_query(SpatialBounds &bound, float buffer_size, float min_time,
                                                 float max_time, DataType type) {
    db_time = 0;
    tc.tick();
    std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData> > > loaded_data;
    _buffer_query(bound, buffer_size, min_time, max_time, octree_nodes, loaded_data, type, thread_pool, db_time);
    query_time = tc.milliSec() - db_time;
    tc.tick();
    auto result = result_type(loaded_data);
    format_time = tc.milliSec();
    return result;
}

auto IndexFront::kNN_query_raw(SpatialPoint &center, int k, float min_time, float max_time, DataType type) {
    db_time = 0;
    return OctreeKNN::kNN_octree(octree_nodes, center, k, min_time, max_time, type, db_time,bs);
}

IndexFront::result_type IndexFront::kNN_query(SpatialPoint &center, int k, float min_time, float max_time,
                                              DataType type) {
    db_time = 0;
    tc.tick();
    auto result_out = OctreeKNN::kNN_octree(octree_nodes, center, k, min_time, max_time, type, db_time,bs);
    query_time = tc.milliSec() - db_time;
    tc.tick();
    std::vector<SpatioTemporalData> result_convert;
    for (auto &i: result_out) {
        result_convert.emplace_back(i.second);
    }
    auto result = result_type(result_convert);
    format_time = tc.milliSec();
    return result;
}

IndexFront::result_type IndexFront::user_query(user_id_t user_id, float min_time, float max_time, DataType type) {
    db_time = 0;
    tc.tick();
    auto result_out = UserDataManager::loadDataFromDatabase(user_id);
    db_time = tc.milliSec();
    tc.tick();

    for (auto &vec: result_out) {
        std::int64_t result_count = 0;
        for (std::int64_t i = 0; i < vec.size(); ++i) {
            if (vec[i].time > max_time) {
            }
            if ((vec[i].tid & type)) {
                vec[result_count++] = vec[i];
            }
        }
        vec.resize(result_count);
    }
    query_time = tc.milliSec();
    tc.tick();
    auto result = result_type(result_out);
    format_time = tc.milliSec();
    return result;
}

IndexFront::result_type IndexFront::similarity_query(SpatialBounds &bound, std::vector<SpatioTemporalData> &center,
                                                     int k, float min_time, float max_time, DataType type) {
    db_time = 0;
    tc.tick();
    if (type != PointCloudPoint && type != MeshPoint && type != TrajectoryPoint) {
        throw StringException("Only one type is allowed");
    }

    if (type == TrajectoryPoint) {
        auto result = point_cloud_kNN(bound, center, k, min_time, max_time, octree_nodes, trajectory_distance, type,
                                      thread_pool, db_time);
        query_time = tc.milliSec() - db_time;
        return result;
    } else if (type == MeshPoint || type == PointCloudPoint) {
        auto result = point_cloud_kNN(bound, center, k, min_time, max_time, octree_nodes, point_cloud_distance, type,
                                      thread_pool, db_time);
        query_time = tc.milliSec() - db_time;
        return result;
    } else {
        throw StringException("bad type");
    }
}


GroundTruth::GroundTruth()
    : trajectory_distance(
          static_cast<float(*)(const std::vector<SpatioTemporalData> &, const std::vector<SpatioTemporalData> &)>(
              calculateDTWDistance)),
      point_cloud_distance(hausdorffDistance),
      thread_pool(2000) {
}

GroundTruth::result_type GroundTruth::range_query(SpatialBounds &bound, float min_time, float max_time, DataType type) {
    auto scan_result = para_range_query_file(bound, min_time, max_time, type, thread_pool);
    std::cout << "groundtruth random_query: " << scan_result.size() << std::endl;
    return result_type(scan_result);
}

GroundTruth::result_type GroundTruth::mesh_query(Polygon &polygon, float min_time, float max_time, DataType type) {
    auto result_out = para_range_query_file(polygon, min_time, max_time, type, thread_pool);
    return result_type(result_out);
}

GroundTruth::result_type GroundTruth::buffer_query(SpatialBounds &bound, float buffer_size, float min_time,
                                                   float max_time, DataType type) {
    auto raw_data = range_query_difference_groudtruth_new(bound, buffer_size, min_time, max_time, type, thread_pool);
    std::cout << "groundtruth buffer_query: " << raw_data.size() << std::endl;
    return result_type(raw_data);
}

auto GroundTruth::kNN_query_raw(SpatialPoint &center, int k, float min_time, float max_time, DataType type) {
    return OctreeKNN::para_kNN_groudtruth(center, k, min_time, max_time, type);
}

GroundTruth::result_type GroundTruth::kNN_query(SpatialPoint &center, int k, float min_time, float max_time,
                                                DataType type) {
    auto result_out = OctreeKNN::para_kNN_groudtruth(center, k, min_time, max_time, type);
    std::vector<SpatioTemporalData> result_convert;
    for (auto &i: result_out) {
        result_convert.emplace_back(i.second);
    }
    return result_type(result_convert);
}

GroundTruth::result_type GroundTruth::user_query(user_id_t user_id, float min_time, float max_time, DataType type) {
    std::vector<SpatioTemporalData> result;
    auto do_point = [&](const SpatioTemporalData &data) {
        if (data.user_id == user_id && (data.tid & type) && min_time <= data.time && max_time >= data.time) {
            result.push_back(data);
        }
    };
    std::ifstream infile("original_data/all_data.bin", std::ios::binary);
    std::vector<SpatioTemporalData> buffer(1024 * 1024);
    size_t buffer_size = buffer.size();
    size_t points_read;
    while (true) {
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        for (size_t i = 0; i < points_read; ++i) {
            do_point(buffer[i]);
        }
        if (points_read < buffer_size) {
            break;
        }
    }
    return result_type(result);
}

GroundTruth::result_type GroundTruth::similarity_query(SpatialBounds &bound, std::vector<SpatioTemporalData> &center,
                                                       int k, float min_time, float max_time, DataType type) {
    if (type == PointCloudPoint || type == MeshPoint || type == TrajectoryPoint) {
        // OK
    } else {
        throw StringException("Only one type is allowed");
    }
    if (type == TrajectoryPoint) {
        return point_cloud_kNN_groundtruth(bound, center, k, min_time, max_time, trajectory_distance, type,
                                           thread_pool);
    } else if (type == MeshPoint || type == PointCloudPoint) {
        return point_cloud_kNN_groundtruth(bound, center, k, min_time, max_time, point_cloud_distance, type,
                                           thread_pool);
    } else {
        throw StringException("bad type");
    }
}
