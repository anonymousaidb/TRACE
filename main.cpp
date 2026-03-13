

#include "parameter.h"
#include "OutOfCore.h"
#include <pqxx/pqxx>
#include <cstdlib>
#include <iostream>

#include <iostream>
#include <chrono>
#include "Trajectory.h"
#include "DB_structure.h"
#include "Range.h"
#include "kNN.h"
#include "similarity.h"
#include "query.h"
#include "Oktree-Index.h"

template <typename T>
bool saveVectorToFile(const std::vector<T> &data, const std::string &filename)
{
    std::ofstream outFile(filename, std::ios::binary);
    size_t size = data.size();
    outFile.write(reinterpret_cast<const char *>(&size), sizeof(size));
    outFile.write(reinterpret_cast<const char *>(data.data()), size * sizeof(T));
    outFile.close();
    return true;
}

template <typename T>
bool loadVectorFromFile(std::vector<T> &data, const std::string &filename)
{
    std::ifstream inFile(filename, std::ios::binary);
    size_t size;
    inFile.read(reinterpret_cast<char *>(&size), sizeof(size));
    data.resize(size);
    inFile.read(reinterpret_cast<char *>(data.data()), size * sizeof(T));
    inFile.close();
    return true;
}

template <typename Key, typename Value>
Value getRandomValue(const std::unordered_map<Key, Value> &map)
{
    if (map.empty())
    {
        throw std::out_of_range("Map is empty!");
    }
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dis(0, map.size() - 1);
    auto it = std::next(map.begin(), dis(gen));
    return it->second;
}

int create_index()
{
    TimerClock tc;
    std::cout << "clear index table" << std::endl;
    std::thread t2(&OctreeNodeManager::clearTable);
    std::thread t3(&KdTreeNodeManager::clearTable);
    std::thread t4(&UserDataManager::clearTable);
    std::thread t5(&MeshConnectionManager::clearTable);
    t2.join();
    t3.join();
    t4.join();
    t5.join();
    std::cout << "cleared index table" << std::endl;
    build_time["clear_table_time"] = tc.second();
    tc.tick();
    building();
    build_time["doIndexing_time"] = tc.second();
    return 0;
}
#include <atomic>

void generate_queries()
{
    std::vector<SpatioTemporalData> point_cloud_query;
    std::vector<SpatioTemporalData> trajectory_query;
    std::vector<SpatioTemporalData> mesh_query;
    {
        auto generate_query = [&point_cloud_query, &trajectory_query, &mesh_query](std::string filename)
        {
            int cccc = 0;
            {
                Bounds bounds;
                bool firstPoint = true;
                ifstream file(filename);
                std::vector<char> _buffer(1024 * 1024);
                file.rdbuf()->pubsetbuf(_buffer.data(), _buffer.size());
                string line;
                const auto &extension = filename.substr(filename.size() - 3);
                long long count = 0;
                TimerClock tc;

                string file_prefix = getFileNameFromPath(filename);
                std::regex number_pattern(R"(\d+)");
                std::sregex_iterator it(file_prefix.begin(), file_prefix.end(), number_pattern);
                unsigned int pid = 0;

                if (extension == "ply")
                {
                    while (getline(file, line))
                    {
                        if (line.substr(0, 3) == "end")
                            break; // Skip Header
                    }
                    while (getline(file, line))
                    {
                        if (count++ >= max_point_limit)
                        {
                            break;
                        }
                        if (count % int(1e7) == 0)
                        {
                            std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                            tc.tick();
                        }
                        uint8_t colorR, colorG, colorB;
                        stringstream ss(line);
                        float x, y, z;
                        float time, intensity;
                        ss >> x >> y >> z >> time >> intensity;
                        auto point = SpatioTemporalData(x, y, z, time);
                        point.tid = PointCloudPoint;
                        point.external_data.PointCloud.intensity = intensity;
                        point_cloud_query.push_back(point);
                        if(cccc++ > 4)
                        return;
                    }
                }
                else if (extension == "csv")
                {
                    getline(file, line); // Skip Header
                    while (getline(file, line))
                    {
                        if (count++ >= max_point_limit)
                        {
                            break;
                        }
                        if (count % int(1e7) == 0)
                        {
                            std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                            tc.tick();
                        }
                        stringstream ss(line);
                        vector<string> values;
                        string value;
                        while (getline(ss, value, ','))
                        {
                            values.push_back(value);
                        }
                        int id = stoi(values[1].substr(5));
                        float x = stof(values[2]);
                        float y = stof(values[3]);
                        float z = stof(values[4]);
                        float time = stof(values[0]);
                        float speed = stof(values[5]);
                        auto point = SpatioTemporalData(x, y, z, time);
                        point.tid = TrajectoryPoint;
                        point.external_data.Trajectoy.speed = speed;
                        point.foreign_key = id;

                        trajectory_query.push_back(point);
                        if(cccc++ > 4)
                        return;
                    }
                }
                else if (extension == "obj")
                {
                    std::vector<std::vector<int32_t>> connections;
                    while (getline(file, line))
                    {
                        if (count++ >= max_point_limit)
                        {
                            break;
                        }

                        if (count % int(1e7) == 0)
                        {
                            std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                            tc.tick();
                        }
                        stringstream ss(line);
                        string prefix;
                        ss >> prefix;
                        if (prefix == "v")
                        {
                            float x, y, z;
                            uint8_t colorR;
                            uint8_t colorG;
                            uint8_t colorB;
                            ss >> x >> y >> z >> colorR >> colorG >> colorB;
                            auto point = SpatioTemporalData(x, y, z, 0);
                            point.tid = MeshPoint;
                            point.external_data.Mesh.colorR = colorR;
                            point.external_data.Mesh.colorG = colorG;
                            point.external_data.Mesh.colorB = colorB;
                            mesh_query.push_back(point);
                            if(cccc++ > 4)
                            return;
                        }
                        else if (prefix == "f")
                        {
                            int32_t number;
                            std::vector<int32_t> connection;
                            while (ss >> number)
                            {
                                connection.push_back(number);
                            }
                            connections.emplace_back(std::move(connection));
                        }
                    }
                }
            }
        };
        std::vector<std::string> filenames = load_data_source_files();
        for (std::uint32_t i = 0; i < filenames.size(); ++i)
        {
            if ((trajectory_query.size() < 100 && filenames[i].substr(filenames[i].length() - 3) == "csv") ||
                (mesh_query.size() < 100 && filenames[i].substr(filenames[i].length() - 3) == "obj") ||
                (point_cloud_query.size() < 100 && filenames[i].substr(filenames[i].length() - 3) == "ply"))
                {
                    generate_query(filenames[i]);
                }
        }
        saveVectorToFile(point_cloud_query, data_dir +"/point_cloud_query.bin");
        saveVectorToFile(trajectory_query, data_dir +"/trajectory_query.bin");
        saveVectorToFile(mesh_query, data_dir +"/mesh_query.bin");
    }
}


Bounds generateSubRange(Bounds global_bound,double percentage) {

    double ratio = percentage;

    double x_range = (global_bound.max.x - global_bound.min.x) * ratio;
    double y_range = (global_bound.max.y - global_bound.min.y) * ratio;
    double z_range = (global_bound.max.z - global_bound.min.z) * ratio;
    double t_range = (global_bound.max.time - global_bound.min.time) * ratio;

    std::random_device rd;
    std::mt19937 gen(rd());
    
    std::uniform_real_distribution<> dis_x(global_bound.min.x, global_bound.max.x - x_range);
    std::uniform_real_distribution<> dis_y(global_bound.min.y, global_bound.max.y - y_range);
    std::uniform_real_distribution<> dis_z(global_bound.min.z, global_bound.max.z - z_range);
    std::uniform_real_distribution<> dis_t(global_bound.min.time, global_bound.max.time - t_range);

    double sub_minx = dis_x(gen);
    double sub_maxx = sub_minx + x_range;
    double sub_miny = dis_y(gen);
    double sub_maxy = sub_miny + y_range;
    double sub_minz = dis_z(gen);
    double sub_maxz = sub_minz + z_range;
    double sub_mint = dis_t(gen);
    double sub_maxt = sub_mint + t_range;
    Bounds result;
    result.min.x = sub_minx;
    result.max.x = sub_maxx;
    result.min.y = sub_miny;
    result.max.y = sub_maxy;
    result.min.z = sub_minz;
    result.max.z = sub_maxz;
    
    result.min.time = sub_mint;
    result.max.time = sub_maxt;
    return result;
}

void generate_to_insert_data(int target_count)
{
    int new_file_id = target_count;
    std::vector<SpatioTemporalData> result;
    Bounds global_bound;
    {
        if (std::ifstream inputFile(data_dir + "/global_bound.txt"); inputFile)
        {
            inputFile >> global_bound;
            std::cout << "Loaded bounds: " << global_bound << std::endl;
        }
    }
    float selectivity = 0.5;
        Bounds bound;
        long long point_count = 0;
        auto do_point = [&point_count,&bound,selectivity,&global_bound,&result](SpatioTemporalData &point){
            if(point_count++ % 1000 == 0){
                bound = Bounds::createBounds(point,
                    selectivity * (global_bound.max.x - global_bound.min.x),
                    selectivity * (global_bound.max.y - global_bound.min.y),
                       selectivity * (global_bound.max.z - global_bound.min.z));
            }
            if(bound.contains(point)){
                result.push_back(point);

            }
        };
        auto generate_query = [target_count,&do_point,selectivity,&result,global_bound,&new_file_id](std::string filename)
        {
            auto new_file_id_this_loop = new_file_id++;
            bool first_time = true;
            {
                Bounds bounds;
                bool firstPoint = true;
                ifstream file(filename);
                std::vector<char> _buffer(1024 * 1024);
                file.rdbuf()->pubsetbuf(_buffer.data(), _buffer.size());
                string line;
                const auto &extension = filename.substr(filename.size() - 3);
                long long count = 0;
                TimerClock tc;

                string file_prefix = getFileNameFromPath(filename);
                std::regex number_pattern(R"(\d+)");
                std::sregex_iterator it(file_prefix.begin(), file_prefix.end(), number_pattern);
                unsigned int pid = 0;

                if (extension == "ply")
                {
                    int cccc = 0;
                    int old_size = result.size();
                    while (getline(file, line))
                    {
                        if (line.substr(0, 3) == "end")
                            break; // Skip Header
                    }
                    while (getline(file, line))
                    {
                        if (count++ >= max_point_limit)
                        {
                            break;
                        }
                        if (count % int(1e7) == 0)
                        {
                            std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                            tc.tick();
                        }
                        uint8_t colorR, colorG, colorB;
                        stringstream ss(line);
                        float x, y, z;
                        float time, intensity;
                        ss >> x >> y >> z >> time >> intensity;
                        auto point = SpatioTemporalData(x, y, z, time);
                        point.tid = PointCloudPoint;
                        point.fid = new_file_id_this_loop;
                        point.foreign_key = new_file_id_this_loop;
                        point.pid = pid++;
                        point.external_data.PointCloud.intensity = intensity;
                        do_point(point);
                        if(result.size() > target_count){
                            break;
                        }
                    }
                }
                else if (extension == "csv")
                {
                    int cccc = 0;
                    int old_size = result.size();
                    getline(file, line); // Skip Header
                    while (getline(file, line))
                    {
                        if (count++ >= max_point_limit)
                        {
                            break;
                        }
                        if (count % int(1e7) == 0)
                        {
                            std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                            tc.tick();
                        }
                        stringstream ss(line);
                        vector<string> values;
                        string value;
                        while (getline(ss, value, ','))
                        {
                            values.push_back(value);
                        }
                        int id = stoi(values[1].substr(5));
                        float x = stof(values[2]);
                        float y = stof(values[3]);
                        float z = stof(values[4]);
                        float time = stof(values[0]);
                        float speed = stof(values[5]);
                        auto point = SpatioTemporalData(x, y, z, time);
                        point.tid = TrajectoryPoint;
                        point.fid = new_file_id_this_loop;
                        point.pid = pid++;
                        point.external_data.Trajectoy.speed = speed;
                        point.foreign_key = id;
                        
                        do_point(point);
                        if(result.size() > target_count){
                            break;
                        }
                    }
                }
                else if (extension == "obj")
                {
                    int cccc = 0;
                    int old_size = result.size();
                    std::vector<std::vector<int32_t>> connections;
                    while (getline(file, line))
                    {
                        if (count++ >= max_point_limit)
                        {
                            break;
                        }

                        if (count % int(1e7) == 0)
                        {
                            std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                            tc.tick();
                        }
                        stringstream ss(line);
                        string prefix;
                        ss >> prefix;
                        if (prefix == "v")
                        {
                            float x, y, z;
                            uint8_t colorR;
                            uint8_t colorG;
                            uint8_t colorB;
                            ss >> x >> y >> z >> colorR >> colorG >> colorB;
                            auto point = SpatioTemporalData(x, y, z, 0);
                            point.tid = MeshPoint;
                            point.fid = new_file_id_this_loop;
                            point.foreign_key = new_file_id_this_loop;
                            point.pid = pid++;
                            point.external_data.Mesh.colorR = colorR;
                            point.external_data.Mesh.colorG = colorG;
                            point.external_data.Mesh.colorB = colorB;
                            
                            do_point(point);
                            if(result.size() > target_count){
                                break;
                            }
                        }
                    }
                }
            }
        };
        std::srand(42);
        std::vector<std::string> filenames = load_data_source_files();
        while(result.size() < target_count){
            int randomIndex = std::rand() % filenames.size();
            generate_query(filenames[randomIndex]);
            std::cout <<"gen to insert data:"<<result.size()<< std::endl;
        }
        saveVectorToFile(result,data_dir+"/to_insert_data.bin");
}

void insert_files_to_json(std::vector<std::string> new_filenames) {
    json loaded_json;
    {
        std::ifstream in_file(data_dir + "/files_user.json");
        in_file >> loaded_json;
        in_file.close();
    }
    int max_file_id = -1;
    for (auto it = loaded_json.begin(); it != loaded_json.end(); ++it)
    {
        if (it.value().is_number_integer())
        {
            max_file_id = std::max(max_file_id,it.value().get<int>());
        }
    }
    for (int i = 0;i<new_filenames.size();++i) {
        loaded_json[new_filenames[i]] = i + max_file_id + 1;
    }
    {
        std::ofstream in_file(data_dir + "/files_user.json");
        in_file << loaded_json;
        in_file.close();
    }
}

void delete_files_from_json(std::vector<std::string> new_filenames) {
    json loaded_json;
    {
        std::ifstream in_file(data_dir + "/files_user.json");
        in_file >> loaded_json;
        in_file.close();
    }
    int max_file_id = -1;
    for (auto it = loaded_json.begin(); it != loaded_json.end(); ++it)
    {
        if (it.value().is_number_integer())
        {
            max_file_id = std::max(max_file_id,it.value().get<int>());
        }
    }
    for (int i = 0;i<new_filenames.size();++i) {
        if (loaded_json.find(new_filenames[i]) != loaded_json.end()) {
            loaded_json.erase(new_filenames[i]);
        }
    }
    {
        std::ofstream in_file(data_dir + "/files_user.json");
        in_file << loaded_json;
        in_file.close();
    }
}

double update_cpu_time = 0;
double update_io_time = 0;
std::int64_t update_point_count = 0;
void insert_one_file(const string &filename, file_id_t fid, user_id_t user_id,IndexFront &front)
{
    ifstream file(filename);
    std::vector<char> _buffer(1024 * 1024);
    file.rdbuf()->pubsetbuf(_buffer.data(), _buffer.size());
    string line;
    const auto &extension = filename.substr(filename.size() - 3);
    long long count = 0;
    TimerClock tc;

    unsigned int pid = 0;
    std::vector<SpatioTemporalData> buffer;
    auto do_point = [&](SpatioTemporalData &point)
    {
        point.user_id = user_id;
        point.fid = fid;
        point.pid = pid;
        ++pid;
        buffer.push_back(point);
        if (buffer.size() > 1024*1024) {
            front.insert(buffer);
            update_cpu_time += front.query_time;
            update_io_time += front.db_time;
            update_point_count += buffer.size();
            buffer.clear();
        }
    };

    if (extension == "ply")
    {
        auto point_cloud_id = fid;
        while (getline(file, line))
        {
            if (line.substr(0, 3) == "end")
                break; // Skip Header
        }
        while (getline(file, line))
        {
            if (count++ >= max_point_limit)
            {
                break;
            }
            if (count % int(1e7) == 0)
            {
                std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                tc.tick();
            }
            uint8_t colorR, colorG, colorB;
            stringstream ss(line);
            float x, y, z;
            float time, intensity;
            ss >> x >> y >> z >> time >> intensity;
            auto point = SpatioTemporalData(x, y, z, time);
            point.tid = PointCloudPoint;
            point.external_data.PointCloud.intensity = intensity;
            point.foreign_key = point_cloud_id;
            do_point(point);
        }
    }
    else if (extension == "csv")
    {
        getline(file, line); // Skip Header
        while (getline(file, line))
        {
            if (count++ >= max_point_limit)
            {
                break;
            }
            if (count % int(1e7) == 0)
            {
                std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                tc.tick();
            }
            stringstream ss(line);
            vector<string> values;
            string value;
            while (getline(ss, value, ','))
            {
                values.push_back(value);
            }
            int id = stoi(values[1].substr(5));
            float x = stof(values[2]);
            float y = stof(values[3]);
            float z = stof(values[4]);
            float time = stof(values[0]);
            float speed = stof(values[5]);
            auto point = SpatioTemporalData(x, y, z, time);
            point.tid = TrajectoryPoint;
            point.external_data.Trajectoy.speed = speed;
            point.foreign_key = id;
            do_point(point);
        }
    }
    else if (extension == "obj")
    {
        auto meshid = fid;
        std::vector<std::vector<int32_t>> connections;
        while (getline(file, line))
        {
            if (count++ >= max_point_limit)
            {
                break;
            }

            if (count % int(1e7) == 0)
            {
                std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                tc.tick();
            }
            stringstream ss(line);
            string prefix;
            ss >> prefix;
            if (prefix == "v")
            {
                float x, y, z;
                uint8_t colorR;
                uint8_t colorG;
                uint8_t colorB;
                ss >> x >> y >> z >> colorR >> colorG >> colorB;
                auto point = SpatioTemporalData(x, y, z, 0);
                point.tid = MeshPoint;
                point.external_data.Mesh.colorR = colorR;
                point.external_data.Mesh.colorG = colorG;
                point.external_data.Mesh.colorB = colorB;
                point.foreign_key = meshid;
                do_point(point);
            }
            else if (prefix == "f")
            {
                int32_t number;
                std::vector<int32_t> connection;
                while (ss >> number)
                {
                    connection.push_back(number);
                }
                connections.emplace_back(std::move(connection));
            }
        }
        MeshConnectionManager::writeDataToDatabase(meshid, connections);
    }
    if (buffer.size() > 0) {
        front.insert(buffer);
        update_cpu_time += front.query_time;
        update_io_time += front.db_time;
        update_point_count += buffer.size();
        buffer.clear();
    }
}

void delete_one_file(const string &filename, file_id_t fid, user_id_t user_id,IndexFront &front)
{
    ifstream file(filename);
    std::vector<char> _buffer(1024 * 1024);
    file.rdbuf()->pubsetbuf(_buffer.data(), _buffer.size());
    string line;
    const auto &extension = filename.substr(filename.size() - 3);
    long long count = 0;
    TimerClock tc;

    unsigned int pid = 0;
    std::vector<SpatioTemporalData> buffer;
    auto do_point = [&](SpatioTemporalData &point)
    {
        point.user_id = user_id;
        point.fid = fid;
        point.pid = pid;
        ++pid;
        buffer.push_back(point);
        if (buffer.size() > 1024*1024) {
            front.remove(buffer);
            update_cpu_time += front.query_time;
            update_io_time += front.db_time;
            update_point_count += buffer.size();
            buffer.clear();
        }
    };

    if (extension == "ply")
    {
        auto point_cloud_id = fid;
        while (getline(file, line))
        {
            if (line.substr(0, 3) == "end")
                break; // Skip Header
        }
        while (getline(file, line))
        {
            if (count++ >= max_point_limit)
            {
                break;
            }
            if (count % int(1e7) == 0)
            {
                std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                tc.tick();
            }
            uint8_t colorR, colorG, colorB;
            stringstream ss(line);
            float x, y, z;
            float time, intensity;
            ss >> x >> y >> z >> time >> intensity;
            auto point = SpatioTemporalData(x, y, z, time);
            point.tid = PointCloudPoint;
            point.external_data.PointCloud.intensity = intensity;
            point.foreign_key = point_cloud_id;
            do_point(point);
        }
    }
    else if (extension == "csv")
    {
        getline(file, line); // Skip Header
        while (getline(file, line))
        {
            if (count++ >= max_point_limit)
            {
                break;
            }
            if (count % int(1e7) == 0)
            {
                std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                tc.tick();
            }
            stringstream ss(line);
            vector<string> values;
            string value;
            while (getline(ss, value, ','))
            {
                values.push_back(value);
            }
            int id = stoi(values[1].substr(5));
            float x = stof(values[2]);
            float y = stof(values[3]);
            float z = stof(values[4]);
            float time = stof(values[0]);
            float speed = stof(values[5]);
            auto point = SpatioTemporalData(x, y, z, time);
            point.tid = TrajectoryPoint;
            point.external_data.Trajectoy.speed = speed;
            point.foreign_key = id;
            do_point(point);
        }
    }
    else if (extension == "obj")
    {
        auto meshid = fid;
        std::vector<std::vector<int32_t>> connections;
        while (getline(file, line))
        {
            if (count++ >= max_point_limit)
            {
                break;
            }

            if (count % int(1e7) == 0)
            {
                std::cout << "read bound:" << filename << ":" << count / int(1e7) << "x1e7 用时" << tc.second() << "秒" << std::endl;
                tc.tick();
            }
            stringstream ss(line);
            string prefix;
            ss >> prefix;
            if (prefix == "v")
            {
                float x, y, z;
                uint8_t colorR;
                uint8_t colorG;
                uint8_t colorB;
                ss >> x >> y >> z >> colorR >> colorG >> colorB;
                auto point = SpatioTemporalData(x, y, z, 0);
                point.tid = MeshPoint;
                point.external_data.Mesh.colorR = colorR;
                point.external_data.Mesh.colorG = colorG;
                point.external_data.Mesh.colorB = colorB;
                point.foreign_key = meshid;
                do_point(point);
            }
            else if (prefix == "f")
            {
                int32_t number;
                std::vector<int32_t> connection;
                while (ss >> number)
                {
                    connection.push_back(number);
                }
                connections.emplace_back(std::move(connection));
            }
        }
        MeshConnectionManager::writeDataToDatabase(meshid, connections);
    }
    if (buffer.size() > 0) {
        front.remove(buffer);
        update_cpu_time += front.query_time;
        update_io_time += front.db_time;
        update_point_count += buffer.size();
        buffer.clear();
    }
}

int main(int argc, char **argv)
{
    bool test_random_query = false;
    bool test_range_query = true; 
    bool test_polygon_query = false;
    bool test_buffer_query = false;
    bool test_kNN_query = false;
    bool test_user_query = false;
    bool test_similarity_query = false;
    for (int i = 1; i < argc; ++i)
    {
        if (strcmp(argv[i], "--test_random_query") == 0 && i + 1 < argc) {
            test_random_query = true;
            continue;
        }
        if (strcmp(argv[i], "--test_range_query") == 0 && i + 1 < argc) {
            test_range_query = true;
            continue;
        }
         if (strcmp(argv[i], "--test_polygon_query") == 0 && i + 1 < argc) {
            test_polygon_query = true;
            continue;
        }
         if (strcmp(argv[i], "--test_buffer_query") == 0 && i + 1 < argc) {
            test_buffer_query = true;
            continue;
        }
         if (strcmp(argv[i], "--test_kNN_query") == 0 && i + 1 < argc) {
            test_kNN_query = true;
            continue;
        }
         if (strcmp(argv[i], "--test_user_query") == 0 && i + 1 < argc) {
            test_user_query = true;
            continue;
        }
         if (strcmp(argv[i], "--test_similarity_query") == 0 && i + 1 < argc) {
            test_similarity_query = true;
            continue;
        }
        if (strcmp(argv[i], "--dbname") == 0 && i + 1 < argc)
        {
            db_name = std::string(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--password") == 0 && i + 1 < argc)
        {
            password = std::string(argv[++i]);
            continue;
        }
        else if (strcmp(argv[i], "--username") == 0 && i + 1 < argc)
        {
            database_username = std::string(argv[++i]);
            continue;
        }
        else if (strcmp(argv[i], "--host") == 0 && i + 1 < argc)
        {
            hostaddr = std::string(argv[++i]);
            continue;
        }
        else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc)
        {
            port = std::stoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--max_concurrent_tasks_for_read_bound_task") == 0 && i + 1 < argc)
        {
            max_concurrent_tasks_for_read_bound_task = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--thread-pool-size") == 0 && i + 1 < argc)
        {
            thread_pool_size = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--max-file-size") == 0 && i + 1 < argc)
        {
            max_point_limit = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--source-dir") == 0)
        {
            sourceDirs.clear();
            while (i + 1 < argc && argv[i + 1][0] != '-')
            {
                sourceDirs.emplace_back(argv[++i]);
            }
            continue;
        }
        if (strcmp(argv[i], "--connection-pool-size") == 0 && i + 1 < argc)
        {
            connection_pool_size = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--max_concurrent_task_across_chunk") == 0 && i + 1 < argc)
        {
            max_concurrent_task_across_chunk = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--max_concurrent_task_inside_chunk") == 0 && i + 1 < argc)
        {
            max_concurrent_task_inside_chunk = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--rebuild") == 0 && i + 1 < argc)
        {
            rebuild = std::atoi(argv[++i]);
            continue;
        }

        if (strcmp(argv[i], "--max-point-per-leaf") == 0 && i + 1 < argc)
        {
            max_point_per_leaf = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--chunk-max-level") == 0 && i + 1 < argc)
        {
            chunk_max_level = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--max-point-per-chunk") == 0 && i + 1 < argc)
        {
            max_point_per_chunk = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--octree-max-level") == 0 && i + 1 < argc)
        {
            octree_max_level = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--max_concurrent_tasks_for_count_task") == 0 && i + 1 < argc)
        {
            max_concurrent_tasks_for_count_task = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--tran_data_to_db_thread_pool_size") == 0 && i + 1 < argc)
        {
            tran_data_to_db_thread_pool_size = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--max_file_num") == 0 && i + 1 < argc)
        {
            max_file_num = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--delete_original_files") == 0 && i + 1 < argc)
        {
            delete_original_files = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--delete_files") == 0 && i + 1 < argc)
        {
            delete_files = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--do_queries") == 0 && i + 1 < argc)
        {
            do_queries = std::atoi(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--sample_ratio") == 0 && i + 1 < argc)
        {
            sample_ratio = std::stod(argv[++i]);
            continue;
        }
        if (strcmp(argv[i], "--data_dir") == 0 && i + 1 < argc)
        {
            data_dir = argv[++i];
            continue;
        }
        if (strcmp(argv[i], "--new_file_source") == 0 && i + 1 < argc)
        {
            new_file_source = argv[++i];
            continue;
        }
    }

    std::cout << "max_concurrent_tasks_for_count_task: " << max_concurrent_tasks_for_count_task << std::endl;
    std::cout << "max_concurrent_tasks_for_read_bound_task: " << max_concurrent_tasks_for_read_bound_task << std::endl;
    std::cout << "Thread pool size: " << thread_pool_size << std::endl;
    std::cout << "Connection pool size: " << connection_pool_size << std::endl;
    std::cout << "Max file size: " << max_point_limit << std::endl;
    std::cout << "Max concurrent task across chunk: " << max_concurrent_task_across_chunk << std::endl;
    std::cout << "Max concurrent task inside chunk: " << max_concurrent_task_inside_chunk << std::endl;
    std::cout << "Rebuild: " << rebuild << std::endl;
    std::cout << "Database name: " << db_name << std::endl;
    std::cout << "Chunk max level: " << chunk_max_level << std::endl;
    std::cout << "Max point per chunk: " << max_point_per_chunk << std::endl;
    std::cout << "Octree max level: " << octree_max_level << std::endl;
    std::cout << "Max point per leaf: " << max_point_per_leaf << std::endl;
    std::cout << "Source directories: ";
    for (const auto &dir : sourceDirs)
    {
        std::cout << dir << " ";
    }
    std::cout << std::endl;
    std::cout << "data_dir: " << data_dir << std::endl;
    thread_pool.resize(thread_pool_size);
    PG_pool = new ConnectionPool(connection_pool_size);

    generate_queries();
    if (rebuild)
    {
        {
            vector<string> filenames = load_data_source_files();
            json users_json;
            for (size_t i = 0; i < filenames.size(); i++)
            {
                users_json[filenames[i]] = i;
            }
            ofstream out_file(data_dir + "/files_user.json");
            out_file << users_json.dump(10);
            out_file.close();

            json loaded_json;
            ifstream in_file(data_dir + "/files_user.json");
            in_file >> loaded_json;
            in_file.close();
        }
        if (0)
        {
            DatabaseMap::initialize();
        }
        std::cout << "creating connection pool" << std::endl;
        std::cout << "created connection pool" << std::endl;
        std::cout << "creating index" << std::endl;
        TimerClock tc;
        create_index();// 
        std::cout << "created index" << std::endl;
        build_time["index_construction_time"] = tc.second();
        std::cout << "index_construction_time:" << tc.second() << "s" << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/build_time.json", build_time);
        std::cout << "tran data to db" << std::endl;
        tc.tick();
        split_data_to_db1();
        build_time["to_db_time"] = tc.second();
        std::cout << "traned data to db" << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/build_time.json", build_time);
    }
    if (!do_queries)
    {
        return 0;
    }

    Bounds global_bound;
    {
        if (std::ifstream inputFile(data_dir + "/global_bound.txt"); inputFile)
        {
            inputFile >> global_bound;
            std::cout << "Loaded bounds: " << global_bound << std::endl;
        }
    }
    puts("==================");
    TimerClock tc;
    int test_times = 100;


    ///////////////////////////////////////////
    bool range_query_groudtruth = false;
    bool polygon_query_groudtruth = false;
    bool buffer_query_groudtruth = false;
    bool kNN_query_groudtruth = false;
    bool user_query_groudtruth = false;
    bool similarity_query_groudtruth = false;

    auto time_ranges = generateRandomTimeRanges(global_bound.min.time, global_bound.max.time, 0.95 * (global_bound.max.time - global_bound.min.time), test_times);
#define default_workload
#ifdef default_workload
    std::vector<int> random_selectivities_list = {1500, 3500, 6500};
    std::vector<float> selectivities_list = {0.0001,0.0003,0.001,0.003, 0.01, 0.03};
    std::vector<float> buffer_qeury_selectivities_list = {0.001,0.003, 0.01, 0.03,0.1};
    std::vector<int> k_list({1,1, 3, 10, 20, 30, 50, 100, 200, 500, 1000});
    std::vector<int> similarity_query_k({1,1, 5});
    std::vector<int> random_selectivities_list = {20000, 1500, 3500, 6500};
    std::vector<int> selectivities_list = {300};
    std::vector<int> buffer_qeury_selectivities_list = {0.001,0.003, 0.01, 0.03,0.1};
    std::vector<int> k_list({1000});
    std::vector<int> similarity_query_k({1});
#endif
    GroundTruth ground_truth;
    IndexFront index_front;
    //     //do deleting


    if (test_random_query)
    {
        puts("random_range_query");
        json result;
        DataType type = PointCloudPoint | TrajectoryPoint;
        for (auto selectivity : random_selectivities_list)
        {
            std::vector<double> query_time_vec;
            double time_count = 0;
            double format_time_count = 0;
            double db_times_count = 0;
            double times_count = 0;
            double result_size_count = 0;
            double memory_size = 0;
            std::vector<SpatioTemporalData> index_result;
            std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> result_buffer;
            auto ranges = generateMultipleSubBounds(global_bound.to_spatial_bound(), 
             selectivity, selectivity,  0.5, test_times);
            for (int i = 0; i < test_times/10; i++)
            {
                SpatialBounds range = ranges[i];
                std::pair<float, float> time_range = time_ranges[i];
                time_range.first = -1e10;
                time_range.second = 1e10;
                std::cout << i << ":=======================" << std::endl;
                tc.tick();
                PointSetObject index_result = index_front.range_query(range, time_range.first, time_range.second, type);
                auto time = index_front.query_time;
                time_count += time;
                db_times_count += index_front.db_time;
                format_time_count += index_front.format_time;
                query_time_vec.push_back(time);
                std::int64_t result_size = index_result.size();
                result_size_count += result_size;
                ++times_count;
                memory_size += result_size * sizeof(SpatioTemporalData) / double(1024 * 1024 * 1024);
                if (range_query_groudtruth)
                {
                    std::cout << "index:" << time << "ms" << " format time:" << index_front.format_time << "ms" << " size:" << result_size << " " << result_size * sizeof(SpatioTemporalData) / double(1024 * 1024 * 1024) << "GB" << std::endl;
                    tc.tick();
                    auto groundtruth_result = ground_truth.range_query(range, time_range.first, time_range.second, type);
                    std::cout << "groundtruth:" << tc.milliSec() << "ms" << " size:" << groundtruth_result.size() << std::endl;
                    if (!is_equal(index_result, groundtruth_result))
                    {
                        std::cout << "result not match !" << index_result.size() << ":" << groundtruth_result.size() << std::endl;
                    }
                }
            }
            double avg_time = time_count / times_count;
            result[std::to_string(selectivity)]["time"] = avg_time;
            result[std::to_string(selectivity)]["fetch_count"] = index_front.fetch_count/times_count;
            result[std::to_string(selectivity)]["db_time"] = db_times_count / times_count;
            result[std::to_string(selectivity)]["format_time"] = format_time_count / times_count;
            result[std::to_string(selectivity)]["result_size"] = double(result_size_count) / times_count;
            result[std::to_string(selectivity)]["result_memory_size"] = memory_size / times_count;
        }
        std::cout << "range result:" << result.dump() << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/random_query_result.json", result);
    }
    if (test_range_query)
    {
        puts("test_range_query");
        json result;
        DataType type = PointCloudPoint | TrajectoryPoint | MeshPoint;
        for (auto selectivity : selectivities_list)
        {
            std::vector<double> query_time_vec;
            double time_count = 0;
            double format_time_count = 0;
            double db_times_count = 0;
            double times_count = 0;
            double result_size_count = 0;
            double memory_size = 0;
            std::vector<SpatioTemporalData> index_result;
            std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> result_buffer;
            auto ranges = generateMultipleSubBounds(global_bound.to_spatial_bound(), 
             selectivity, selectivity,  0.5, test_times);
            for (int i = 0; i < test_times; i++)
            {
                SpatialBounds range = ranges[i];
                std::pair<float, float> time_range = time_ranges[i];
                tc.tick();
                PointSetObject index_result = index_front.range_query(range, time_range.first, time_range.second, type);
                auto time = index_front.query_time;
                time_count += time;
                db_times_count += index_front.db_time;
                format_time_count += index_front.format_time;
                query_time_vec.push_back(time);
                std::int64_t result_size = index_result.size();
                std::cout << "index:" << time << "ms" << " format time:" << index_front.format_time << "ms size:"<<result_size << std::endl;
                result_size_count += result_size;
                ++times_count;
                memory_size += result_size * sizeof(SpatioTemporalData) / double(1024 * 1024 * 1024);
                if (range_query_groudtruth)
                {
                    std::cout << "index:" << time << "ms" << " format time:" << index_front.format_time << "ms" << std::endl;
                    tc.tick();
                    auto groundtruth_result = ground_truth.range_query(range, time_range.first, time_range.second, type);
                    std::cout << "groundtruth:" << tc.milliSec() << "ms" << " size:" << groundtruth_result.size() << std::endl;
                    if (!is_equal(index_result, groundtruth_result))
                    {
                        std::cout << "result not match !" << index_result.size() << ":" << groundtruth_result.size() << std::endl;
                    }
                }
            }
            double avg_time = time_count / times_count;
            result[std::to_string(selectivity)]["time"] = avg_time;
            result[std::to_string(selectivity)]["db_time"] = db_times_count / times_count;
            result[std::to_string(selectivity)]["format_time"] = format_time_count / times_count;
            result[std::to_string(selectivity)]["result_size"] = double(result_size_count) / times_count;
            result[std::to_string(selectivity)]["result_memory_size"] = memory_size / times_count;
        }
        std::cout << "range result:" << result.dump() << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/range_query_result.json", result);
    }
    if (test_polygon_query)
    {
        DataType type = PointCloudPoint | TrajectoryPoint | MeshPoint;
        puts("test_polygon_query");
        json result;
        for (auto selectivity : selectivities_list)
        {
            std::vector<double> query_time_vec;
            double time_count = 0;
            double format_time_count = 0;
            double db_times_count = 0;
            double times_count = 0;
            double result_size_count = 0;
            auto ranges = generateMultipleSubBounds(global_bound.to_spatial_bound(), 
             selectivity, selectivity,  0.5, test_times);
            for (int i = 0; i < test_times; i++)
            {
                Polygon range = Polygon::generateMesh(ranges[i], 2, ranges[i].max.z - ranges[i].min.z);
                auto time_range = time_ranges[i];
                tc.tick();
                PointSetObject index_result = index_front.mesh_query(range, time_range.first, time_range.second, type);
                auto time = index_front.query_time;
                time_count += time;
                db_times_count += index_front.db_time;
                format_time_count += index_front.format_time;
                query_time_vec.push_back(time);
                result_size_count += index_result.size();
                ++times_count;
                if (polygon_query_groudtruth)
                {
                    std::cout << "index:" << time << "ms" << " format time:" << index_front.format_time << "ms" << std::endl;
                    tc.tick();
                    PointSetObject groundtruth_result = ground_truth.mesh_query(range, time_range.first, time_range.second, type);
                    std::cout << "groundtruth:" << tc.milliSec() << "ms" << " size:" << groundtruth_result.size() << std::endl;
                    if (!is_equal(index_result, groundtruth_result))
                    {
                        std::cout << "result not match !" << index_result.size() << ":" << groundtruth_result.size() << std::endl;
                    }
                }
            }
            result[std::to_string(selectivity)]["db_time"] = db_times_count / times_count;
            result[std::to_string(selectivity)]["format_time"] = format_time_count / times_count;
            result[std::to_string(selectivity)]["time"] = double(time_count) / times_count;
            result[std::to_string(selectivity)]["result_size"] = double(result_size_count) / times_count;
            result[std::to_string(selectivity)]["avg_trimmed_time"] = trimmed_mean(query_time_vec, 3);
        }
        std::cout << "polygon range result:" << result.dump() << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/polygon_query_result.json", result);
    }

    if (test_buffer_query)
    {
        DataType type = PointCloudPoint | TrajectoryPoint;
        puts("test_buffer_query");
        json result;
        for (auto selectivity : buffer_qeury_selectivities_list)
        {
            double format_time_count = 0;
            double db_times_count = 0;
            double time_count = 0;
            double times_count = 0;
            double result_size_count = 0;
            selectivity /= 3;
            auto ranges = generateMultipleSubBounds(global_bound.to_spatial_bound(), 
             selectivity, selectivity, 0.5, test_times);
             float buffer_length = selectivity * (global_bound.max.x - global_bound.min.x);
            for (int i = 0; i < test_times; i++)
            {
                auto time_range = time_ranges[i];
                tc.tick();
                PointSetObject index_result = index_front.buffer_query(ranges[i], selectivity, time_range.first, time_range.second, type);
                auto time = index_front.query_time;
                time_count += time;
                db_times_count += index_front.db_time;
                format_time_count += index_front.format_time;
                result_size_count += index_result.size();
                times_count += 1;
                if (buffer_query_groudtruth)
                {
                    std::cout << "index:" << time << "ms" << " format time:" << index_front.format_time << "ms" << std::endl;
                    tc.tick();
                    PointSetObject groundtruth_result = ground_truth.buffer_query(ranges[i], selectivity, time_range.first, time_range.second, type);
                    std::cout << "groundtruth:" << tc.milliSec() << "ms" << " size:" << groundtruth_result.size() << std::endl;
                    if (!is_equal(index_result, groundtruth_result))
                    {
                        std::cout << "result not match !" << index_result.size() << ":" << groundtruth_result.size() << std::endl;
                    }
                }
            }
            result[std::to_string(selectivity)]["db_time"] = db_times_count / times_count;
            result[std::to_string(selectivity)]["format_time"] = format_time_count / times_count;
            double avg_time = time_count / times_count;
            double avg_size = result_size_count / times_count;
            result[to_string(selectivity)]["time"] = avg_time;
            result[to_string(selectivity)]["size"] = avg_size;
        }
        std::cout << "buffer query:" << result.dump() << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/buffer_query_result.json", result);
    }

    if (test_kNN_query)
    {
        DataType type = PointCloudPoint | TrajectoryPoint | MeshPoint;
        OctreeKNN::load_from_db = 0;
        auto ranges = generateMultipleSubBounds(global_bound.to_spatial_bound(), 
             0.1, 0.1,  0.1, test_times);
        json result;
        puts("test_kNN_query");
        for (int k : k_list)
        {
            double format_time_count = 0;
            double db_times_count = 0;
            double time_count = 0;
            double times_count = 0;
            std::cout << "k:" << k << std::endl;
            for (int i = 0; i < test_times; i++)
            {
                auto center = ranges[i].getCenter();
                auto time_range = time_ranges[i];
                time_range.first = -1e20;
                time_range.second = 1e20;
                tc.tick();
                PointSetObject index_result = index_front.kNN_query(center, k, time_range.first, time_range.second, type);
                auto index_time = index_front.query_time;
                time_count += index_time;
                db_times_count += index_front.db_time;
                format_time_count += index_front.format_time;
                times_count += 1;
                if (kNN_query_groudtruth) // check the result
                {
                    std::cout << "index:" << index_time << "ms" << " db time:" << index_front.db_time << "ms" << " format time:" << index_front.format_time << "ms result-size:"  <<index_result.size()<< std::endl;
                    tc.tick();
                    PointSetObject groundtruth_result = ground_truth.kNN_query(center, k, time_range.first, time_range.second, type);
                    std::cout << "groundtruth:" << tc.milliSec() << "ms" << " size:" << groundtruth_result.size() << std::endl;
                    if (!is_equal(index_result, groundtruth_result))
                    {
                        std::cout << "result not match !" << index_result.size() << ":" << groundtruth_result.size() << std::endl;
                    }
                }
            }
            double avg_time = time_count / times_count;
            result[to_string(k)]["time"] = avg_time;
            result[std::to_string(k)]["db_time"] = db_times_count / times_count;
            result[std::to_string(k)]["format_time"] = format_time_count / times_count;
            std::cout << "kNN query: k:" << k << result[to_string(k)].dump() << std::endl;
        }
        std::cout << "kNN query:" << result.dump() << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/kNN_query_result.json", result);
    }
    //////////////////////////////////////////////////////////////////
    if (test_user_query)
    {
        std::vector<int> int_values;
        {
            json user_json;
            ifstream in_file("files_user.json");
            in_file >> user_json;
            in_file.close();
            for (auto it = user_json.begin(); it != user_json.end(); ++it)
            {
                if (it.value().is_number_integer())
                {
                    int_values.push_back(it.value().get<int>());
                }
            }
        }

        std::cout << "test_user_query" << std::endl;
        DataType type = PointCloudPoint | TrajectoryPoint | MeshPoint;
        json result;
        for (int i = 0; i < test_times && i < int_values.size(); i++)
        {
            int user_id = int_values[i];
            tc.tick();
            auto time_range = time_ranges[user_id];
            PointSetObject index_result = index_front.user_query(user_id, time_range.first, time_range.second, type);
            auto time = index_front.query_time;
            result[to_string(user_id)]["time"] = time;
            result[to_string(user_id)]["db_time"] = index_front.db_time;
            result[to_string(user_id)]["format_time"] = index_front.format_time;
            result[to_string(user_id)]["size"] = index_result.size();
            tc.tick();
            if (user_query_groudtruth)
            {
                std::cout << "index:" << time << "ms" << " db time:" << index_front.db_time << "ms" << " format time:" << index_front.format_time << "ms" << std::endl;
                std::cout << "data:" << index_result.size() << std::endl;
                tc.tick();
                PointSetObject groundtruth_result = ground_truth.user_query(user_id, time_range.first, time_range.second, type);
                std::cout << "groundtruth:" << tc.milliSec() << "ms" << " size:" << groundtruth_result.size() << std::endl;
                if (!is_equal(index_result, groundtruth_result))
                {
                    std::cout << "result not match !" << index_result.size() << ":" << groundtruth_result.size() << std::endl;
                }
            }
        }
        std::cout << "user query:" << result.dump() << std::endl;
        writeJsonToFile(data_dir + "/query_experiment_result/user_query_result.json", result);
    }

    if (test_similarity_query)
    {
        for (DataType type : {PointCloudPoint,TrajectoryPoint, MeshPoint,})
        {
            std::vector<SpatioTemporalData> centers;
            if (type == TrajectoryPoint)
            {
                loadVectorFromFile(centers, data_dir +"/trajectory_query.bin");
            }
            else if (type == PointCloudPoint)
            {
                loadVectorFromFile(centers, data_dir +"/point_cloud_query.bin");
            }
            else if (type == MeshPoint)
            {
                loadVectorFromFile(centers, data_dir +"/mesh_query.bin");
            }
            std::cout << type << " similarity query" << std::endl;
            json result;

            for (auto selectivity : selectivities_list)
            {
                for (auto k : similarity_query_k)
                {
                    double format_time_count = 0;
                    double db_times_count = 0;
                    double time_count = 0;
                    double times_count = 0;
                    for (int i = 0; i < test_times && i < centers.size(); i++)
                    {
                        std::cout <<i<< " ==================" <<" selectivity:"<<selectivity<< std::endl;
                        tc.tick();
                        auto time_range = time_ranges[i];
                        time_range.first = -1e20;
                        time_range.second = 1e20;
             
                        auto generate_bound = Bounds::createBounds(
                            centers[i], 
                            (global_bound.max.x - global_bound.min.x) * selectivity,
                            (global_bound.max.y - global_bound.min.y) * selectivity,
                            (global_bound.max.z - global_bound.min.z) * 0.5
                            );
                        
                        std::vector<SpatioTemporalData> center;
                        for (int ii = 0; ii < 20; ii++)
                        {
                            center.push_back(generate_bound.generateRandomPoint(type));
                        }
                        auto query_bound = generate_bound.to_spatial_bound();
                        PointSetObject index_result = index_front.similarity_query(query_bound, center, k, time_range.first, time_range.second, type);
                        db_times_count += index_front.db_time;
                        format_time_count += index_front.format_time;
                        auto time = index_front.query_time;
                        time_count += time;
                        ++times_count;
                        tc.tick();
                        if (similarity_query_groudtruth)
                        {
                            std::cout << "similarity_query time:" << time << "ms   result-size:" << index_result.size() << std::endl;
                            tc.tick();
                            PointSetObject groundtruth_result = ground_truth.similarity_query(query_bound, center, k, time_range.first, time_range.second, type);
                            std::cout << "groundtruth:" << tc.milliSec() << "ms" << " size:" << groundtruth_result.size() << std::endl;
                            if (!is_equal(index_result, groundtruth_result))
                            {
                                std::cout << "result not match !" << index_result.size() << ":" << groundtruth_result.size() << std::endl;
                            }
                        }
                    }
                    double avg_time = time_count / times_count;
                    result[std::to_string(selectivity)][std::to_string(k)]["time"] = avg_time;
                    result[std::to_string(selectivity)][std::to_string(k)]["db_time"] = db_times_count / times_count;
                    result[std::to_string(selectivity)][std::to_string(k)]["format_time"] = format_time_count / times_count;
                }
            }
            
            std::cout << "similarity query:" << result.dump() << std::endl;
            if (type == PointCloudPoint)
            {
                writeJsonToFile(data_dir + "/query_experiment_result/PointCloudPoint_similarity_query_result.json", result);
            }
            else if (type == MeshPoint)
            {
                writeJsonToFile(data_dir + "/query_experiment_result/TrajectoryPoint_similarity_query_result.json", result);
            }
            else if (type == TrajectoryPoint)
            {
                writeJsonToFile(data_dir + "/query_experiment_result/MeshPoint_similarity_query_result.json", result);
            }
        }
    }
    return 0;
    json insert_result;
    for(int target_count:std::vector<int>({int(1e6),int(2e6),int(3e6),int(4e6),int(5e6),int(7e6),int(10e6)})){
        puts("========================");
        generate_to_insert_data(target_count);
        std::vector<SpatioTemporalData> to_insert_data;
        loadVectorFromFile(to_insert_data,data_dir+"/to_insert_data.bin");
        if(to_insert_data.size() >= target_count){
            to_insert_data.resize(target_count);
        }
        std::cout <<"loaded to insert data"<< std::endl;
        index_front.query_time = 0;
        index_front.db_time = 0;
        std::cout <<"inserting data"<< std::endl;
        index_front.insert(to_insert_data);
        std::cout <<"inserted data"<< std::endl;

        std::cout <<"point count:"<<to_insert_data.size()<< std::endl;
        std::cout <<"update_cpu_time:"<<index_front.query_time/1e3<<"s"<< std::endl;
        std::cout <<"update_io_time:"<<index_front.db_time/1e3<<"s"<< std::endl;
        std::cout <<"avg update_cpu_time:"<<index_front.query_time/to_insert_data.size()<<"ms"<< std::endl;
        std::cout <<"avg update_io_time:"<<index_front.db_time/to_insert_data.size()<<"ms"<< std::endl;
        insert_result[std::to_string(to_insert_data.size())]["cpu_time"] = index_front.query_time/1e3;
        insert_result[std::to_string(to_insert_data.size())]["io_time"] = index_front.db_time/1e3;
    }
    writeJsonToFile(data_dir + "/query_experiment_result/"+std::to_string(max_file_num)+"insertion_result.json", insert_result);
    return 0;
}
