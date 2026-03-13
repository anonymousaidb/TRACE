#include "Range.h"


void save_map_to_file(const std::unordered_map<int, std::unordered_map<int, std::int64_t>>& map,
                      const std::string& filename) {
    std::ofstream out(filename, std::ios::binary);
    if (!out) {
        throw std::runtime_error("Failed to open file for writing: " + filename);
    }

    // Write outer map size
    size_t outer_size = map.size();
    out.write(reinterpret_cast<const char*>(&outer_size), sizeof(outer_size));

    for (const auto& [outer_key, inner_map] : map) {
        // Write outer key
        out.write(reinterpret_cast<const char*>(&outer_key), sizeof(outer_key));

        // Write inner map size
        size_t inner_size = inner_map.size();
        out.write(reinterpret_cast<const char*>(&inner_size), sizeof(inner_size));

        for (const auto& [inner_key, value] : inner_map) {
            // Write inner key and value
            out.write(reinterpret_cast<const char*>(&inner_key), sizeof(inner_key));
            out.write(reinterpret_cast<const char*>(&value), sizeof(value));
        }
    }
}


std::unordered_map<int, std::unordered_map<int, std::int64_t>> load_map_from_file(const std::string& filename) {
    std::ifstream in(filename, std::ios::binary);
    if (!in) {
        throw std::runtime_error("Failed to open file for reading: " + filename);
    }

    std::unordered_map<int, std::unordered_map<int, std::int64_t>> result;

    // Read outer map size
    size_t outer_size;
    in.read(reinterpret_cast<char*>(&outer_size), sizeof(outer_size));

    for (size_t i = 0; i < outer_size; ++i) {
        // Read outer key
        int outer_key;
        in.read(reinterpret_cast<char*>(&outer_key), sizeof(outer_key));

        // Read inner map size
        size_t inner_size;
        in.read(reinterpret_cast<char*>(&inner_size), sizeof(inner_size));

        std::unordered_map<int, std::int64_t> inner_map;
        for (size_t j = 0; j < inner_size; ++j) {
            // Read inner key and value
            int inner_key;
            std::int64_t value;
            in.read(reinterpret_cast<char*>(&inner_key), sizeof(inner_key));
            in.read(reinterpret_cast<char*>(&value), sizeof(value));
            inner_map[inner_key] = value;
        }

        result[outer_key] = std::move(inner_map);
    }

    return result;
}

bool compare_unordered_map(const std::unordered_map<int, std::vector<int>>& map1,
                           const std::unordered_map<int, std::vector<int>>& map2) {
    if (map1.size() != map2.size()) {
        return false;
    }

    for (const auto& [key, value1] : map1) {
        auto it = map2.find(key);
        if (it == map2.end()) {
            return false;
        }

        const auto& value2 = it->second;
        if (value1 != value2) {
            return false;
        }
    }

    return true;
}


void chunk_original_data_to_db(int chunk_id, std::vector<SpatioTemporalData> all_data)
{
    std::vector<DBOctreeNode> ocNodes = OctreeNodeManager::loadOctreeNodesFromDatabase(chunk_id);
    size_t data_count = 0;
    long long in_this_file_read_count = 0;
    std::unordered_map<int, std::vector<SpatioTemporalData>> to_db_data;
    auto write_points_to_db = [&](int octreeid, int kdtreeid, std::vector<SpatioTemporalData> &data)
    {
        std::sort(data.begin(), data.end(), [](const SpatioTemporalData &a, const SpatioTemporalData &b)
                  { return a.time < b.time; });
        OriginalDataManager::writeOriginalDataToDatabase(octreeid, kdtreeid, data);
    };

    split_data(0, ocNodes, all_data, to_db_data);

    for (auto &i : to_db_data)
    {
        in_this_file_read_count += i.second.size();
    }
    for (auto &i : to_db_data)
    {
        write_points_to_db(chunk_id, i.first, i.second);
    }
}

void chunk_original_data_to_db(DBOctreeNode leaf_node)
{
    std::vector<DBOctreeNode> ocNodes = OctreeNodeManager::loadOctreeNodesFromDatabase(leaf_node.id);
    size_t data_count = 0;
    std::vector<SpatioTemporalData> all_data;
    {
        auto original_file = std::ifstream(data_dir + "/chunk_original_data/" + std::to_string(leaf_node.id) + ".bin", std::ios::binary);
        if (!original_file.is_open()) {
            return;
        }
        original_file.seekg(0, std::ios::end);
        size_t file_size = original_file.tellg();
        original_file.seekg(0, std::ios::beg);
        data_count = file_size / sizeof(SpatioTemporalData);
        std::cout <<"leaf_node.id:"<<leaf_node.id<<"  data_count:"<<data_count<< std::endl;
        all_data.resize(data_count);
        original_file.read(reinterpret_cast<char *>(all_data.data()), file_size);
        original_file.close();
        if(delete_files)
        std::remove((data_dir + "/chunk_original_data/" + std::to_string(leaf_node.id) + ".bin").c_str());
    }
    long long in_this_file_read_count = 0;
    std::unordered_map<int, std::vector<SpatioTemporalData>> to_db_data;
    auto write_points_to_db = [&](int octreeid, int kdtreeid, std::vector<SpatioTemporalData> &data)
    {
        std::sort(data.begin(), data.end(), [](const SpatioTemporalData &a, const SpatioTemporalData &b)
                  { return a.time < b.time; });
        OriginalDataManager::writeOriginalDataToDatabase(octreeid, kdtreeid, data);
    };

    split_data(0, ocNodes, all_data, to_db_data);

    for (auto &i : to_db_data)
    {
        in_this_file_read_count += i.second.size();
    }
    for (auto &i : to_db_data)
    {
        write_points_to_db(leaf_node.id, i.first, i.second);
    }
}


void filter(SpatialBounds &bound, float min_time, float max_time, std::vector<SpatioTemporalData> &data, DataType type, bool need_spatial)
{
    std::int64_t result_count = 0;
    for (std::int64_t i = 0; i < data.size(); ++i)
        {
            if(data[i].time < min_time){
                continue;
            }
            if(data[i].time > max_time){
                break;
            }
            if ((data[i].tid & type) && bound.contains(data[i]))
            {
                data[result_count++] = data[i];
            }
        }
    return;
    auto start = std::lower_bound(data.begin(), data.end(), min_time, [](const SpatioTemporalData& d, long long time) {
        return d.time < time;
    }) - data.begin();
    if(start < data.size()){
        while(start > 0 && data[start].time>=min_time){
            --start;
        }
    }
    while(start <data.size() && data[start].time<min_time){
        ++start;
    }
    if(need_spatial){
        for (std::int64_t i = start; i < data.size(); ++i)
        {
            if(data[i].time > max_time){
                break;
            }
            if ((data[i].tid & type) && bound.contains(data[i]))
            {
                data[result_count++] = data[i];
            }
        }
    }else{
        for (long long i = start; i < data.size(); ++i)
        {
            if(data[i].time > max_time){
                break;
            }
            if ((data[i].tid & type))
            {
                data[result_count++] = data[i];
            }
        }
    }
    data.resize(result_count);
}

void filter(Polygon bound, float min_time, float max_time, std::vector<SpatioTemporalData> &data, DataType type)
{
    std::int64_t result_count = 0;
    for (std::int64_t i = 0; i < data.size(); ++i)
        {
            if(data[i].time < min_time){
                continue;
            }
            if(data[i].time > max_time){
                break;
            }
            if ((data[i].tid & type) && bound.contains(data[i]))
            {
                data[result_count++] = data[i];
            }
        }
    return;
    auto start = std::lower_bound(data.begin(), data.end(), min_time, [](const SpatioTemporalData& d, long long time) {
        return d.time < time;
    }) - data.begin();
    while(start > 0 && data[start].time>=min_time){
        --start;
    }
    while(start <data.size() && data[start].time<min_time){
        ++start;
    }
    for (std::int64_t i = start; i < data.size(); ++i)
    {
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type) && bound.contains(data[i]))
        {
            data[result_count++] = data[i];
        }
    }
    data.resize(result_count);
}

void filter(float min_time, float max_time, std::vector<SpatioTemporalData> &data, DataType type)
{
    //                                            [](const SpatioTemporalData &a, long long time)
    std::int64_t result_count = 0;
    for (std::int64_t i = 0; i < data.size(); ++i)
    {
        if(data[i].time < min_time){
            continue;
        }
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type))
        {
            data[result_count++] = data[i];
        }
    }
return;
    auto start = std::lower_bound(data.begin(), data.end(), min_time, [](const SpatioTemporalData& d, long long time) {
        return d.time < time;
    }) - data.begin();
    while(start > 0 && data[start].time>=min_time){
        --start;
    }
    while(start <data.size() && data[start].time<min_time){
        ++start;
    }
    for (std::int64_t i = start; i < data.size(); ++i)
    {
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type))
        {
            data[result_count++] = data[i];
        }
    }
    data.resize(result_count);
}

void filter(Polygon bound1, Polygon bound2, float min_time, float max_time, std::vector<SpatioTemporalData> &data, DataType type)
{
      std::int64_t result_count = 0;
      for (std::int64_t i = 0; i < data.size(); ++i)
      {
          if(data[i].time < min_time){
              continue;
          }
          if(data[i].time > max_time){
              break;
          }
          if ((data[i].tid & type)  && bound1.contains(data[i])&& bound2.contains(data[i]))
          {
              data[result_count++] = data[i];
          }
      }
  return;
    auto start = std::lower_bound(data.begin(), data.end(), min_time, [](const SpatioTemporalData& d, long long time) {
        return d.time < time;
    }) - data.begin();
    while(start > 0 && data[start].time>=min_time){
        --start;
    }
    while(start <data.size() && data[start].time<min_time){
        ++start;
    }
    for (std::int64_t i = start; i < data.size(); ++i)
    {
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type) && bound1.contains(data[i])&& bound2.contains(data[i]))
        {
            data[result_count++] = data[i];
        }
    }
    data.resize(result_count);
}

void inverted_filter(Polygon bound1, SpatialBounds bound2, float min_time, float max_time, std::vector<SpatioTemporalData> &data, DataType type)
{
    std::int64_t result_count = 0;
    for (std::int64_t i = 0; i < data.size(); ++i)
    {
        if(data[i].time < min_time){
            continue;
        }
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type) && !bound1.contains(data[i]) && bound2.contains(data[i]))
        {
            data[result_count++] = data[i];
        }
    }
return;
      
    auto start = std::lower_bound(data.begin(), data.end(), min_time, [](const SpatioTemporalData& d, long long time) {
        return d.time < time;
    }) - data.begin();
    while(start > 0 && data[start].time>=min_time){
        --start;
    }
    while(start <data.size() && data[start].time<min_time){
        ++start;
    }
    for (std::int64_t i = start; i < data.size(); ++i)
    {
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type) && !bound1.contains(data[i]) && bound2.contains(data[i]))
        {
            data[result_count++] = data[i];
        }
    }
    data.resize(result_count);
}

void inverted_filter(SpatialBounds bound1, SpatialBounds bound2, float min_time, float max_time, std::vector<SpatioTemporalData> &data, DataType type)
{
    std::int64_t result_count = 0;
    for (std::int64_t i = 0; i < data.size(); ++i)
    {
        if(data[i].time < min_time){
            continue;
        }
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type) && !bound1.contains(data[i]) && bound2.contains(data[i]))
        {
            data[result_count++] = data[i];
        }
    }
return;
    auto start = std::lower_bound(data.begin(), data.end(), min_time, [](const SpatioTemporalData& d, long long time) {
        return d.time < time;
    }) - data.begin();
    while(start > 0 && data[start].time>=min_time){
        --start;
    }
    while(start <data.size() && data[start].time<min_time){
        ++start;
    }
    for (std::int64_t i = start; i < data.size(); ++i)
    {
        if(data[i].time > max_time){
            break;
        }
        if ((data[i].tid & type) && !bound1.contains(data[i]) && bound2.contains(data[i]))
        {
            data[result_count++] = data[i];
        }
    }
    data.resize(result_count);
}

void _range_query(SpatialBounds &bound, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time,std::int64_t &fetch_count)
{
    TimerClock tc;
    std::vector<DBOctreeNode> leaves;
    range_qurey_octree(bound, nodes, leaves);
    
    #ifdef output_info
    std::cout << "get leaves time:" << tc.milliSec() << "ms leaves-size:"<< leaves.size() << std::endl;
    #endif
    tc.tick();
    std::vector<std::pair<DBOctreeNode, std::vector<SpatioTemporalData> *>> result_to_filter;
    for (const auto &leaf : leaves)
    {
        result_to_filter.push_back({leaf, &result_out[leaf.oc_id][leaf.kd_id]});
    }

    auto splited_tasks = split<std::int64_t>(0,result_to_filter.size(), std::min<std::int64_t>(result_to_filter.size(),thread_pool_size));
    std::atomic<std::int64_t> fetch_count_per_query = 0;
    for(auto task:splited_tasks){
        if(0){//single thread
            for (std::int64_t i = task.first; i < task.second; ++i)
            {
                auto &leaf = result_to_filter[i].first;
                *result_to_filter[i].second = std::move(OriginalDataManager::loadOriginalDataFromDatabase(leaf.oc_id, leaf.kd_id));
            }
            continue;
        }
        thread_pool.post_task(
        [&result_to_filter, &result_out, task,&fetch_count_per_query]()
        {
            for (std::int64_t i = task.first; i < task.second; ++i)
            {
                auto &leaf = result_to_filter[i].first;
                *result_to_filter[i].second = std::move(OriginalDataManager::loadOriginalDataFromDatabase(leaf.oc_id, leaf.kd_id));
                fetch_count_per_query += result_to_filter[i].second->size();
            }
        });
    }

    thread_pool.wait_for_all_tasks();
    db_time = tc.milliSec();
    #ifdef output_info
    std::cout << "query DB time:" << tc.milliSec() << "ms" << std::endl;
    #endif
    tc.tick();
    splited_tasks = split<std::int64_t>(0,result_to_filter.size(), std::min<std::int64_t>(std::sqrt(result_to_filter.size()),thread_pool_size));
    std::atomic<double> querfilter_time = 0;
    for(auto task:splited_tasks){
        thread_pool.post_task(
            [&,task]()
            {
                for (std::int64_t i = task.first; i < task.second; ++i)
                {
                    filter(bound, min_time, max_time, *result_to_filter[i].second, type, !bound.contains(result_to_filter[i].first.bound));
                }
            });
        }

    thread_pool.wait_for_all_tasks();

    #ifdef output_info
    std::cout << "filter time:" << tc.milliSec() << "ms" << std::endl;
    #endif
    fetch_count += fetch_count_per_query;
}

void _range_query(SpatialBounds &bound, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time){
    std::int64_t fetch_count = 0;
    _range_query(bound, min_time, max_time, nodes, result_out, type, thread_pool, db_time, fetch_count);
}

void _mesh_query(Polygon &range, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time)
{
    TimerClock tc;
    SpatialBounds spatial_bound = range.getBounds();
    std::vector<DBOctreeNode> leaves;
    range_qurey_octree(spatial_bound, nodes, leaves);
    if (0)
    {
        uint64_t intersect_count = 0;
        for (uint64_t i = 0; i < leaves.size(); ++i)
        {
            if (range.intersects(leaves[i].bound))
            {
                leaves[intersect_count++] = leaves[i];
            }
        }
        leaves.resize(intersect_count);
    }
    #ifdef output_info
    std::cout << "get leaves time:" << tc.milliSec() << "ms" << std::endl;
    #endif
    tc.tick();
    std::vector<std::pair<DBOctreeNode, std::vector<SpatioTemporalData> *>> result_to_filter;
    for (const auto &leaf : leaves)
    {
        result_to_filter.emplace_back(leaf,&result_out[leaf.oc_id][leaf.kd_id]);
    }

    auto splited_tasks = split<std::int64_t>(0,result_to_filter.size(), thread_pool_size);
    for(auto task:splited_tasks){
        thread_pool.post_task(
        [&result_to_filter, &result_out, task]()
        {
            for (std::int64_t i = task.first; i < task.second; ++i)
            {
                auto &leaf = result_to_filter[i].first;
                *result_to_filter[i].second = std::move(OriginalDataManager::loadOriginalDataFromDatabase(leaf.oc_id, leaf.kd_id));
            }
        });
    }

    thread_pool.wait_for_all_tasks();
    db_time = tc.milliSec();
    #ifdef output_info
    std::cout << "query DB time:" << tc.milliSec() << "ms" << std::endl;
    #endif
    tc.tick();
    std::atomic<double> querfilter_time = 0;
    splited_tasks = split<std::int64_t>(0,result_to_filter.size(), std::min<std::int64_t>(std::sqrt(result_to_filter.size()),thread_pool_size));
    for(auto task:splited_tasks){
        thread_pool.post_task(
            [&,task]()
            {
                for (std::int64_t i = task.first; i < task.second; ++i)
                {
                    filter(range, min_time, max_time, *result_to_filter[i].second, type);
                }
            });
        }
    thread_pool.wait_for_all_tasks();
}

std::vector<SpatioTemporalData> range_query_one_file(const string &filename, const Polygon &range, float min_time, float max_time, DataType type)
{
    TimerClock tc;
    ifstream file(filename);
    string line;
    const auto &extension = filename.substr(filename.size() - 3);
    std::vector<SpatioTemporalData> result;
    auto do_point = [&, type](SpatioTemporalData &data)
    {
        if (range.contains(data) && min_time <= data.time && max_time >= data.time)
        {
            if (data.tid & type)
                result.push_back(data);
        }
    };
    std::ifstream infile(filename, std::ios::binary);
    std::vector<SpatioTemporalData> buffer(1024);
    size_t buffer_size = buffer.size();
    size_t points_read;
    while (true)
    {
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        for (size_t i = 0; i < points_read; ++i)
        {
            do_point(buffer[i]);
        }
        if (points_read < buffer_size)
        {
            break;
        }
    }
    return result;
}

std::vector<SpatioTemporalData> range_query_one_file(const string &filename, const Polygon &range1, const Polygon &range2, float min_time, float max_time, DataType type)
{
    TimerClock tc;
    ifstream file(filename);
    string line;
    const auto &extension = filename.substr(filename.size() - 3);
    std::vector<SpatioTemporalData> result;
    auto do_point = [&, type](SpatioTemporalData &data)
    {
        if (range1.contains(data) && range2.contains(data) && min_time <= data.time && max_time >= data.time)
        {
            if (data.tid & type)
                result.push_back(data);
        }
    };
    std::ifstream infile(filename, std::ios::binary);
    std::vector<SpatioTemporalData> buffer(1024);
    size_t buffer_size = buffer.size();
    size_t points_read;
    while (true)
    {
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        for (size_t i = 0; i < points_read; ++i)
        {
            do_point(buffer[i]);
        }
        if (points_read < buffer_size)
        {
            break;
        }
    }
    return result;
}

std::pair<std::vector<SpatioTemporalData>,std::int64_t> range_query_one_file(const string &filename, const SpatialBounds &range, float min_time, float max_time, DataType type)
{
    std::int64_t scaned_size = 0;
    TimerClock tc;
    ifstream file(filename);
    string line;
    const auto &extension = filename.substr(filename.size() - 3);
    std::vector<SpatioTemporalData> result;
    result.reserve(15649692);
    auto do_point = [&](const SpatioTemporalData &data)
    {
        ++scaned_size;
        if ((data.tid & type) && range.contains(data) && min_time <= data.time && max_time >= data.time)
        {
            result.push_back(data);
        }
    };
    std::ifstream infile(filename, std::ios::binary);
    infile.seekg(0, std::ios::end);
    std::streamsize file_size = infile.tellg();
    infile.seekg(0, std::ios::beg);
    size_t num_records = file_size / sizeof(SpatioTemporalData);
    std::vector<SpatioTemporalData> buffer(64*1024);
    size_t buffer_size = buffer.size();
    size_t points_read;
    size_t points_processed = 0;
    while (true)
    {
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        points_processed += points_read;
        for (size_t i = 0; i < points_read; ++i)
        {
            do_point(buffer[i]);
        }
        if (points_read < buffer_size)
        {
            break;
        }
    }
    return {result,scaned_size};
}

std::vector<SpatioTemporalData> user_query_one_file(const string &filename, int16_t userid, DataType type)
{
    TimerClock tc;
    ifstream file(filename);
    string line;
    const auto &extension = filename.substr(filename.size() - 3);
    std::vector<SpatioTemporalData> result;
    auto do_point = [&](const SpatioTemporalData &data)
    {
        if (data.user_id == userid && (data.tid & type))
        {
            result.push_back(data);
        }
    };
    std::ifstream infile(filename, std::ios::binary);
    std::vector<SpatioTemporalData> buffer(1024);
    size_t buffer_size = buffer.size();
    size_t points_read;
    while (true)
    {
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        for (size_t i = 0; i < points_read; ++i)
        {
            do_point(buffer[i]);
        }
        if (points_read < buffer_size)
        {
            break;
        }
    }
    return result;
}

std::vector<SpatioTemporalData> para_range_query_file(Polygon &range, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool)
{
    return range_query_one_file("original_data/all_data.bin",range,min_time,max_time,type);
    std::vector<SpatioTemporalData> file_points_result;
    std::mutex mtx;
    std::vector<std::string> paths;
    for (auto fn : fs::directory_iterator("temp_bin_original_file"))
    {
        auto path = fn.path();
        paths.push_back(path);
    }
    for (auto &path : paths)
    {
        thread_pool.post_task([&file_points_result, &mtx, &range, path, min_time, max_time, type]()
                              {
        auto sub_result = range_query_one_file(path,range,min_time,max_time,type);
        {
            std::lock_guard<std::mutex> lock(mtx);
            file_points_result.insert(file_points_result.end(),sub_result.begin(),sub_result.end());
        } });
    }
    thread_pool.wait_for_all_tasks();
    return file_points_result;
}

std::vector<SpatioTemporalData> para_range_query_file(const SpatialBounds &range, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool)
{
    std::vector<SpatioTemporalData> file_points_result;
    std::vector<std::string> paths;
    std::cout <<data_dir + "/chunk_original_data"<<std::endl;
    for (auto fn : fs::directory_iterator(data_dir + "/chunk_original_data"))
    {
        auto path = fn.path();
        paths.push_back(path);
    }
    std::random_device rd;
    std::mt19937 g(rd());
    std::shuffle(paths.begin(), paths.end(), g);
    std::atomic<std::int64_t> scaned_size = 0;
    std::atomic<std::int64_t> in_count = 0;
    std::vector<std::vector<SpatioTemporalData>> buffer(paths.size());
    for (int i = 0;i<paths.size();++i)
    {
        auto task = [&in_count,&scaned_size,path = paths[i],&buffer, &range,min_time,max_time,type,i]()
        {
            auto [a,b] = range_query_one_file(path, range, min_time, max_time, type); 
            if(a.size() > 0){
                in_count ++;
            }
            buffer[i] = a;
            scaned_size += b;
        };
        thread_pool.post_task(task);
    }
    thread_pool.wait_for_all_tasks();
    std::cout <<"groudtruth in_count:"<<in_count<< std::endl;
    for(auto &i:buffer){
        file_points_result.insert(file_points_result.end(),i.begin(),i.end());
    }
    
    return file_points_result;
}


std::vector<SpatioTemporalData> query_one_user_groudtruth(int16_t user_id, DataType type, ThreadPoolWrapper &thread_pool)
{
    std::vector<SpatioTemporalData> file_points_result;
    std::mutex mtx;
    std::vector<std::string> paths;
    for (auto fn : fs::directory_iterator("original_data/all_data.bin"))
    {
        auto path = fn.path();
        paths.push_back(path);
    }
    for (auto &path : paths)
    {
        thread_pool.post_task([=, &file_points_result, &mtx]()
                              {
        auto sub_result = user_query_one_file(path,user_id,type);
        {
            std::lock_guard<std::mutex> lock(mtx);
            file_points_result.insert(file_points_result.end(),sub_result.begin(),sub_result.end());
        } });
    }
    thread_pool.wait_for_all_tasks();
    return file_points_result;
}

void range_query_intersect(Polygon &range1, Polygon &range2, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::vector<SpatioTemporalData> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time)
{
    auto spatial_bound = range1.getBounds() & range2.getBounds();
    TimerClock tc;
    std::vector<DBOctreeNode> leaves;
    range_qurey_octree(spatial_bound, nodes, leaves);
    if (0)
    {
        uint64_t intersect_count = 0;
        for (uint64_t i = 0; i < leaves.size(); ++i)
        {
            if (range1.intersects(leaves[i].bound) && range2.intersects(leaves[i].bound))
            {
                leaves[intersect_count++] = leaves[i];
            }
        }
        leaves.resize(intersect_count);
        // remove the leaves not intersect with SpatialMesh spatial range
    }
    std::cout << "get leaves time:" << tc.milliSec() << "ms" << std::endl;
    tc.tick();
    std::vector<std::vector<SpatioTemporalData>> result(leaves.size());
    std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> loaded_data;
    for (const auto &leaf : leaves)
    {
        loaded_data[leaf.oc_id][leaf.kd_id] = std::vector<SpatioTemporalData>();
    }
    tc.tick();
    {
        for (auto &leaf : leaves)
        {
            thread_pool.post_task(
                [&loaded_data, &leaf]()
                {
                    loaded_data[leaf.oc_id][leaf.kd_id] = std::move(OriginalDataManager::loadOriginalDataFromDatabase(leaf.oc_id, leaf.kd_id));
                });
        }
    }
    thread_pool.wait_for_all_tasks();
    db_time = tc.milliSec();
    std::cout << "query DB time:" << db_time << "ms" << std::endl;
    tc.tick();
    std::atomic<double> load_data_time_acc = 0;
    std::mutex mtx;
    for (int i = 0; i < leaves.size(); ++i)
    {
        thread_pool.post_task(
            [&, i, type]()
            {
                result[i] = loaded_data.at(leaves[i].oc_id).at(leaves[i].kd_id);
                filter(range1, range2, min_time, max_time, result[i], type);
                {
                    std::lock_guard<std::mutex> lock(mtx);
                    result_out.insert(result_out.end(), result[i].begin(), result[i].end());
                }
            });
    }
    thread_pool.wait_for_all_tasks();
    std::cout << "filter time:" << tc.milliSec() << "ms" << std::endl;
}

std::vector<SpatioTemporalData> range_query_intersect_groudtruth(Polygon &range1, Polygon &range2, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool)
{
    std::vector<SpatioTemporalData> file_points_result;
    std::mutex mtx;
    std::vector<std::string> paths;
    for (auto fn : fs::directory_iterator("temp_bin_original_file"))
    {
        auto path = fn.path();
        paths.push_back(path);
    }
    for (auto &path : paths)
    {
        thread_pool.post_task([&file_points_result, &mtx, &range1, &range2, type, path, min_time, max_time]()
                              {
        auto sub_result = range_query_one_file(path,range1,range2,min_time,max_time,type);
        {
            std::lock_guard<std::mutex> lock(mtx);
            file_points_result.insert(file_points_result.end(),sub_result.begin(),sub_result.end());
        } });
    }
    thread_pool.wait_for_all_tasks();
    return file_points_result;
}

void range_query_difference(Polygon &range1, SpatialBounds &range2, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::vector<SpatioTemporalData> &result_out, DataType type, ThreadPoolWrapper &thread_pool, double &db_time)
{
    TimerClock tc;
    std::vector<DBOctreeNode> leaves;
    range_qurey_octree(range2, nodes, leaves);
    if (1)
    {
        uint64_t intersect_count = 0;
        for (uint64_t i = 0; i < leaves.size(); ++i)
        {
            if (range2.intersects(leaves[i].bound))
            {
                leaves[intersect_count++] = leaves[i];
            }
        }
        leaves.resize(intersect_count);
        // remove the leaves not intersect with SpatialMesh spatial range
    }
    std::cout << "get leaves time:" << tc.milliSec() << "ms" << std::endl;
    tc.tick();
    std::vector<std::vector<SpatioTemporalData>> result(leaves.size());
    std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> loaded_data;
    for (const auto &leaf : leaves)
    {
        loaded_data[leaf.oc_id][leaf.kd_id] = std::vector<SpatioTemporalData>();
    }
    tc.tick();
    {
        for (auto &leaf : leaves)
        {
            thread_pool.post_task(
                [&loaded_data, &leaf]()
                {
                    loaded_data[leaf.oc_id][leaf.kd_id] = std::move(OriginalDataManager::loadOriginalDataFromDatabase(leaf.oc_id, leaf.kd_id));
                });
        }
    }
    thread_pool.wait_for_all_tasks();
    db_time = tc.milliSec();
    std::cout << "query DB time:" << db_time << "ms" << std::endl;
    tc.tick();
    std::atomic<double> load_data_time_acc = 0;
    for (int i = 0; i < leaves.size(); ++i)
    {
        thread_pool.post_task(
            [&, i, type]()
            {
                result[i] = loaded_data.at(leaves[i].oc_id).at(leaves[i].kd_id);
                inverted_filter(range1, range2, min_time, max_time, result[i], type);
            });
    }
    thread_pool.wait_for_all_tasks();
    std::cout << "filter time:" << tc.milliSec() << "ms" << std::endl;
}


void _buffer_query(SpatialBounds &range, float buffer_size, float min_time, float max_time, std::vector<DBOctreeNode> &nodes, std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> &loaded_data, DataType type, ThreadPoolWrapper &thread_pool, double &db_time)
{
    TimerClock tc;
    std::vector<DBOctreeNode> leaves;
    SpatialBounds expanded_range = range.expand(buffer_size);
    range_qurey_octree(expanded_range, nodes, leaves);
    if (1)
    {
        uint64_t intersect_count = 0;
        for (uint64_t i = 0; i < leaves.size(); ++i)
        {
            if (!range.contains(leaves[i].bound))
            {
                leaves[intersect_count++] = leaves[i];
            }
        }
        leaves.resize(intersect_count);
        // remove the leaves not intersect with SpatialMesh spatial range
    }
    #ifdef output_info
    std::cout << "get leaves time:" << tc.milliSec() << "ms leaves-size:"<<leaves.size() << std::endl;
    #endif
    tc.tick();
    std::vector<std::pair<DBOctreeNode, std::vector<SpatioTemporalData> *>> result_to_filter;
    for (const auto &leaf : leaves)
    {
        result_to_filter.emplace_back(leaf,&loaded_data[leaf.oc_id][leaf.kd_id]);
    }
    tc.tick();
    /////////////////////////////////////////////////
    auto splited_tasks = split<std::int64_t>(0,result_to_filter.size(), std::min<std::int64_t>(result_to_filter.size(),thread_pool_size));
    for(auto task:splited_tasks){
        thread_pool.post_task(
        [&result_to_filter, task]()
        {
            for (std::int64_t i = task.first; i < task.second; ++i)
            {
                auto &leaf = result_to_filter[i].first;
                *result_to_filter[i].second = std::move(OriginalDataManager::loadOriginalDataFromDatabase(leaf.oc_id, leaf.kd_id));
            }
        });
    }

    thread_pool.wait_for_all_tasks();
    db_time = tc.milliSec();
    
   #ifdef output_info
    std::cout << "query DB time:" << tc.milliSec() << "ms" << std::endl;
    #endif
    tc.tick();
    std::atomic<double> querfilter_time = 0;
    splited_tasks = split<std::int64_t>(0,result_to_filter.size(), std::min<std::int64_t>(std::sqrt(result_to_filter.size()),thread_pool_size));
    for(auto task:splited_tasks){
        thread_pool.post_task(
        [&,task]()
        {
            for (std::int64_t i = task.first; i < task.second; ++i)
            {
                inverted_filter(range, expanded_range, min_time, max_time, *result_to_filter[i].second, type);
            }
        });
    }
    thread_pool.wait_for_all_tasks();
   #ifdef output_info
    std::cout << "filter time:" << tc.milliSec() << "ms" << std::endl;
    #endif
}

std::vector<SpatioTemporalData> range_query_difference_groudtruth(Polygon &range1, SpatialBounds &range2, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool)
{
    std::vector<SpatioTemporalData> result2 = para_range_query_file(range2, min_time, max_time, type, thread_pool);
    int result_count = 0;
    for (int i = 0, end = result2.size(); i < end; ++i)
    {
        if (!range1.contains(result2[i]))
        {
            result2[result_count++] = result2[i];
        }
    }
    result2.resize(result_count);
    return result2;
}



std::vector<SpatioTemporalData> range_query_difference_groudtruth_new(SpatialBounds &range,float buffer_size, float min_time, float max_time, DataType type, ThreadPoolWrapper &thread_pool)
{
    SpatialBounds expanded_range = range.expand(buffer_size);
    std::vector<SpatioTemporalData> result2 = para_range_query_file(expanded_range, min_time, max_time, type, thread_pool);
    int result_count = 0;
    for (int i = 0, end = result2.size(); i < end; ++i)
    {
        if (!range.contains(result2[i]))
        {
            result2[result_count++] = result2[i];
        }
    }
    result2.resize(result_count);
    return result2;
}


void sort_original_file_by_octree(const string &filename, OctreePointQuery &query_utils,std::unordered_map<int,std::unordered_map<int,std::int64_t>> &block_size,std::mutex &mutex)
{
    std::ifstream infile(filename, std::ios::binary);
    std::vector<SpatioTemporalData> buffer(4 * 4 * 64 * 1024 * 32/max_concurrent_tasks_for_count_task);
    size_t buffer_size = buffer.size();
    size_t points_read;
    while (infile)
    {
        std::unordered_map<int64_t, std::vector<SpatioTemporalData>> cellPointCurrentFile;
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        original_sort_count += points_read;
        for (size_t i = 0; i < points_read; ++i)
        {
            auto &point = buffer[i];
            auto leaf_node = query_utils.point_query_octree(point);
            cellPointCurrentFile[leaf_node.id].emplace_back(point);
        }

        for (const auto &[key, vec] : cellPointCurrentFile)
        {
            files_lock.lock(to_string(key));
            std::ofstream outFile(data_dir + "/chunk_original_data/" + to_string(key) + ".bin", std::ios::app | std::ios::binary);
            outFile.write(reinterpret_cast<const char *>(vec.data()), vec.size() * sizeof(SpatioTemporalData));
            files_lock.unlock(to_string(key));
        }


        if (points_read < buffer_size)
        {
            break;
        }
    }
}

void para_sort_original_file_by_octree(const vector<string> &filenames, OctreePointQuery &query_utils,
    std::unordered_map<int,std::unordered_map<int,std::int64_t>> &block_size)
{
    boost::asio::thread_pool pool(max_concurrent_tasks_for_count_task);
    int file_id = 0;
    std::mutex mutex;
    for (const auto &filename : filenames)
    { 
        boost::asio::post(pool, [filename=filename,file_id,&query_utils,&block_size,&mutex]()
        {
            TimerClock tc;
            sort_original_file_by_octree(filename, query_utils,block_size,mutex);
            std::cout<<"sort original:"<<filename<<" time:"<<tc.second()/max_concurrent_tasks_for_count_task<<"s"<<std::endl; 
            if(delete_files)
            std::remove(filename.c_str()); 
        });
        ++file_id;
    }
    pool.join();
}

void split_data_to_db1()
{
    OctreePointQuery query_utils;
    LargeObjectCleaner::clearAllLargeObjects();
    TimerClock tc;
    Bounds bounds;
    {
        std::ifstream inputFile(data_dir +"/global_bound.txt");
        if (inputFile)
        {
            inputFile >> bounds;
            std::cout << "Loaded bounds: " << bounds << std::endl;
        }
    }

    std::vector<std::string> filenames;
    {
        for (const auto &entry : fs::directory_iterator(data_dir +"/temp_bin_original_file"))
        {
            const auto &path = entry.path();
            filenames.push_back(data_dir +"/temp_bin_original_file/" + path.filename().string());
        }
    }
    original_sort_count = 0;
    OriginalDataManager::clearTable();
    clear_folder(data_dir +"/chunk_original_data");
    tc.tick();
    std::unordered_map<int,std::unordered_map<int,std::int64_t>> block_size;
    para_sort_original_file_by_octree(filenames,query_utils,block_size);
    build_time["to_db_time->sort_by_octree"] = tc.second();
    std::cout <<"original_sort_count:"<<original_sort_count << std::endl;
    tc.tick();
    boost::asio::thread_pool index_pool(tran_data_to_db_thread_pool_size);
    for (auto node:query_utils.chunk_tree)
    {
        if (node.is_leaf)
        {
            boost::asio::post(index_pool, [node,total_size=query_utils.chunk_tree.size()]()
            {
                chunk_original_data_to_db(node);
                std::cout <<node.id<<":"<<total_size<< std::endl; 
            });
        }
    }
    index_pool.join();
 
    {
        OriginalDataManager::createIndex();
    }
    build_time["to_db_time->spatial_to_db"] = tc.second();
    std::cout <<"to db time:"<<tc.second()<< std::endl;
    tc.tick();
    {
        boost::asio::thread_pool pool(tran_data_to_db_thread_pool_size);
        std::atomic<int> file_id = 0;
        std::atomic<uint64_t> all_count = 0;
        std::vector<std::string> filenames;
        for (const auto &entry : fs::directory_iterator(data_dir + "/temp_bin_original_file"))
        {
            const auto &path = entry.path();
            filenames.push_back(data_dir + "/temp_bin_original_file/" + path.filename().string());
        }
        for (const auto &filename : filenames)
        {
            boost::asio::post(pool, [&,filename]()
            {
                TimerClock tc;
                std::ifstream infile(filename, std::ios::binary);
                std::vector<SpatioTemporalData> buffer(4 * 64 * 1024 * 32/max_concurrent_tasks_for_count_task);
                size_t buffer_size = buffer.size();
                size_t points_read;
                while (true)
                {
                    infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
                    points_read = infile.gcount() / sizeof(SpatioTemporalData);  
                    if(buffer.size() > points_read){
                        buffer.resize(points_read);
                    }
                    std::sort(buffer.begin(), buffer.end(), [](const SpatioTemporalData &a, const SpatioTemporalData &b)
                    { return a.time < b.time; });
                    if(buffer.size() == 0){
                    }
                    UserDataManager::writeDataToDatabase(buffer.front().user_id, buffer);
                    buffer.resize(buffer_size);
                    if (points_read < buffer_size)
                    {
                        break;
                    }
                }
                std::cout<<"to_db_user:"<<filename<<" progress:"<<file_id++<<":"<<filenames.size()<<" time:"<<tc.second()/max_concurrent_tasks_for_count_task<<"s"<<std::endl; 
                if(delete_files){
                    std::remove(filename.c_str());
                }
            });
        }
        pool.join();
    }
    build_time["to_db_time->user_to_db"] = tc.second();
    std::cout << "to_db_user time:" << tc.second() << std::endl;
}

