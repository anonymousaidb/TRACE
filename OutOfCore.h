
#include <iostream>
#include "parameter.h"
#include <chrono>
#include <memory>
#include <thread>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <random>
#include <mutex>
#include <future>
#include <vector>
#include <filesystem>
#include <boost/thread/thread.hpp>
#include <boost/asio.hpp>
#include <unordered_map>
#include <pqxx/pqxx>
#include <chrono>
#include <regex>
#include <filesystem>
#include "json.hpp"
#include "DSTdata.h"
#include "OctreeNode.h"
#include "DB_structure.h"
namespace fs = std::filesystem;
using json = nlohmann::json;
#ifndef OUTOFCORE_H
#define OUTOFCORE_H


class ContinuousRandomGenerator {
public:
    ContinuousRandomGenerator(float min, float max);

    float generate();

private:
    std::random_device rd;
    std::mt19937 gen;
    std::uniform_real_distribution<float> dist;
};

inline std::mutex file_id_mutex;
inline std::mutex count_in_cell_mutex;
inline FileLockManager files_lock;
inline std::int64_t original_sorted_file_count = 0;
inline std::int64_t sample_sorted_file_count = 0;
inline std::atomic<long long> bounded_data_size(0);


inline std::atomic<std::int64_t> sample_sort_count = 0;
inline std::atomic<std::int64_t> original_sort_count = 0;

inline std::mutex sampleRecordMtx;

inline std::int64_t sample_file_count = 0;

Bounds calculateBound(const std::string &filename, file_id_t fid, user_id_t user_id = -1);
std::vector<std::string> findFilesWithPrefix(const std::string &folderPath, const std::string &prefix);
std::uint64_t indexOfPoint(float x, float y, float z, SpatialBounds bound, int level);

void write_sample_to_file(std::unordered_map<int64_t, vector<SpatioTemporalData>> &cellSamplePoint, int file_id);

inline void preSampleAndSave(int out_file_id, const string &filename, const Bounds &bounds, double sample_ratio, vector<uint32_t> &sampleCells, vector<uint64_t> &originalCells)
{
    auto spatial_bounds = bounds.to_spatial_bound();
    const auto &extension = filename.substr(filename.size() - 3);
    std::string line;
    std::unordered_map<std::int64_t, std::vector<SpatioTemporalData>> cellSamplePointCurrentFile;
    long long sample_size = 0;
    TimerClock tc;
    auto flush_sample_buffer = [&]()
    {
        {
            std::lock_guard<std::mutex> lock(sampleRecordMtx);
            for (auto &[key, value] : cellSamplePointCurrentFile)
            {
                auto sample_num_in_current_cell = std::max<std::int64_t>(std::ceil((originalCells[key] * sample_ratio)), 1);
                if (value.size() + sampleCells[key] > sample_num_in_current_cell)
                {
                    value.erase(value.end() - (value.size() + sampleCells[key] - sample_num_in_current_cell), value.end());
                }
                if (!value.empty())
                {
                    sampleCells[key] += value.size();
                }
            }
        }
        if (cellSamplePointCurrentFile.empty())
        {
            return;
        }
        int sample_file_id = 0;
        {
            lock_guard<mutex> lock(sampleRecordMtx);
            sample_file_id = sample_file_count++;
        }
        write_sample_to_file(cellSamplePointCurrentFile, sample_file_id);
        cellSamplePointCurrentFile = {};
        sample_size = 0;
    };
    auto do_point = [&](SpatioTemporalData &point)
    {
        int64_t index = indexOfPoint(point.x, point.y, point.z, spatial_bounds, chunk_max_level);
        auto sample_num_in_current_cell = std::max(static_cast<uint64_t>(originalCells[index] * sample_ratio), static_cast<uint64_t>(1));
        if (sampleCells[index] < sample_num_in_current_cell)
        {
            if (cellSamplePointCurrentFile[index].size() + sampleCells[index] < sample_num_in_current_cell)
            {
                cellSamplePointCurrentFile[index].emplace_back(point);
                ++sample_size;
                if (sample_size >= 256 * 1024)
                {
                    flush_sample_buffer();
                }
            }
        }
    };
    std::ifstream infile(filename, std::ios::binary);
    std::vector<SpatioTemporalData> buffer(64 * 1024);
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
    {
        if (sample_size > 0)
        {
            flush_sample_buffer();
        }
    }
}

inline void Para_preSampleAndSave(const vector<string> &filenames, const Bounds &bounds, double sample_ratio, std::vector<std::uint32_t> &sampleCells, std::vector<std::uint64_t> &originalCells)
{
    boost::asio::thread_pool pool(max_concurrent_tasks_for_count_task);
    int file_id = 0;
    for (const auto &filename : filenames)
    {
        boost::asio::post(pool, [=, &bounds, &sampleCells, &originalCells]()
                          {
                            TimerClock tc;
                            preSampleAndSave(file_id, filename, bounds, sample_ratio, sampleCells, originalCells);
                            std::cout<<"sample:"<<filename<<" time:"<<tc.second()/max_concurrent_tasks_for_count_task<<"s"<<std::endl;
                        });
        ++file_id;
    }
    pool.join();
    puts("采样完成");
}

inline uint64_t preCount(int out_file_id, int file_block_level, const string &filename, const Bounds &bounds, std::vector<uint64_t> &originalCells)
{
    auto spatial_bound = bounds.to_spatial_bound();
    const auto &extension = filename.substr(filename.size() - 3);
    std::string line;
    std::unordered_map<int64_t, __uint64_t> curfilecount;
    std::unordered_map<int64_t, std::vector<SpatioTemporalData>> filePointCurrentFile;
    uint64_t pid = 0;
    TimerClock tc;
    file_block_level *= 3; // dim of data
    std::ifstream infile(filename, std::ios::binary);
    std::vector<SpatioTemporalData> buffer(64 * 1024);
    size_t buffer_size = buffer.size();
    size_t points_read;
    while (true)
    {
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer_size);
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        for (size_t i = 0; i < points_read; ++i)
        {
            auto &point = buffer[i];
            int64_t index = indexOfPoint(point.x, point.y, point.z, spatial_bound, sample_max_level);
            curfilecount[index] += 1;
            filePointCurrentFile[index >> file_block_level].push_back(point);
            ++pid;
        }
        {
            lock_guard<mutex> lock(sampleRecordMtx);
            for (auto &countPair : curfilecount)
            {
                originalCells[countPair.first] += countPair.second;
            }
        }
        for (auto &[key, vec] : filePointCurrentFile)
        {
            files_lock.lock("reorganize_data/" + to_string(key) + ".bin");
            std::ofstream outFile("reorganize_data/" + to_string(key) + ".bin", std::ios::app | std::ios::binary);
            outFile.write(reinterpret_cast<const char *>(vec.data()), vec.size() * sizeof(SpatioTemporalData));
            files_lock.unlock("reorganize_data/" + to_string(key) + ".bin");
        }
        curfilecount = {};
        filePointCurrentFile = {};
        if (points_read == 0 || points_read < buffer_size)
        {
            break;
        }
    }
    return pid;
}

inline void Para_preCount(const vector<string> &filenames, int file_block_level, const Bounds &bounds, std::vector<uint64_t> &originalCells)
{
    boost::asio::thread_pool pool(max_concurrent_tasks_for_count_task);
    int file_id = 0;
    std::atomic<uint64_t> all_count = 0;
    for (const auto &filename : filenames)
    {
        boost::asio::post(pool, [&,filename,file_id,file_block_level]()
        {
            TimerClock tc;
            auto size = preCount(file_id, file_block_level, filename, bounds, originalCells);
            std::cout << "pre-count:" << filename << "  size:" << size <<"  "<<double(tc.second()/max_concurrent_tasks_for_count_task)<<"s  avg:"<<tc.second()/max_concurrent_tasks_for_count_task<<std::endl;
            all_count += size;
            if(delete_files)
            remove(filename.c_str());
        });
        ++file_id;
    }

    pool.join();
    thread_pool.wait_for_all_tasks();//writing to files
    std::cout << "pre-count scaned size:" << all_count << std::endl;
    puts("统计完成");
}



void write_sample_to_file(map<int64_t, vector<SpatioTemporalData>> &cellSamplePoint, int file_id);
void write_to_file(map<int64_t, vector<SpatioTemporalData>> &cellSamplePoint, int file_id);
uint64_t Para_domerge(uint64_t cur_iter_id, bool sample_or_original);
class BuildChunk
{
public:
ThreadPoolWrapper do_indexing_thread_pool;
    BuildChunk(int thread_num):do_indexing_thread_pool(thread_num){
        
    }
    std::int64_t sample_all_size;
    std::int64_t original_all_size;
    std::ifstream sample_file;
    std::ifstream original_file;
    std::vector<__uint32_t> sample_data_index;
    std::vector<std::vector<__uint64_t>> cell_num_in_diff_level;
    std::vector<std::vector<__uint32_t>> sample_cell_num_in_diff_level;
    vector<uint32_t> sampleCells;
    vector<uint64_t> originalCells;
    int node_count = 0;
    long long split_sample_count = 0;
    long long split_original_count = 0;
    void load_sample_size();
    OctreeNode *build_chunk_node_sample(Bounds bounds, uint64_t level, uint64_t x, uint64_t y, uint64_t z);
    void split_original_data(Bounds bounds, uint64_t level, uint64_t x, uint64_t y, uint64_t z);
    void load_original_and_sample_size();
};

OctreeNode *building_octree_bottom_up_top_down(Bounds bounds);

std::vector<string> load_data_source_files();
void building();
void para_sort_original_file(const vector<string> &filenames, const Bounds &bounds);
#endif