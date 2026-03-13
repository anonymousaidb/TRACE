
#ifndef PARAMETERS_H  
#define PARAMETERS_H  
using namespace std;

#include <map>
#include <condition_variable>
#include <atomic>
#include <boost/asio.hpp>
#include <boost/asio/thread_pool.hpp>
#include <memory>

long long MemoryInfo();

class ThreadPoolWrapper {
public:
    explicit ThreadPoolWrapper(std::size_t num_threads);

    template <typename F>
    void post_task(F&& f);

    void wait_for_all_tasks(std::int64_t remain=0);

    void resize(std::size_t new_num_threads);

private:
    void create_thread_pool(std::size_t num_threads);

    void on_task_done();

private:
    std::unique_ptr<boost::asio::thread_pool> thread_pool;
    std::mutex mtx;
    std::condition_variable cv;
    int tasks_pending;
};

template <typename F>
void ThreadPoolWrapper::post_task(F&& f) {
    {
        std::lock_guard lock(mtx);
        ++tasks_pending;
    }
    boost::asio::post(*thread_pool, [this, f = std::forward<F>(f)]() {
        f();
        on_task_done();
    });
}

inline ThreadPoolWrapper thread_pool(200);

inline std::string data_dir = "./data_buffer";
typedef std::int16_t user_id_t;
typedef std::int32_t file_id_t;
typedef std::int32_t point_id_t;
typedef std::int16_t foreign_key_id_t;
typedef float point_time_t;


inline int do_queries = false;
inline int rebuild = true;

inline int delete_files = false;
inline int max_file_num = 200;

inline int sub_trajectory_size = 15;
inline int delete_original_files = 0;
inline int max_point_limit = 1000e6;
inline int tran_data_to_db_thread_pool_size = 25;
inline int thread_pool_size = 32;
inline std::string new_file_source;
inline int connection_pool_size = 160;
inline double sample_ratio = 0.1;

inline int max_concurrent_tasks_for_read_bound_task = 80;
inline int max_concurrent_tasks_for_count_task = 80;
inline int max_concurrent_tasks_distribute_read = 80;
inline int max_concurrent_task_across_chunk = 40;
inline int max_concurrent_task_inside_chunk = 4;
inline int max_concurrent_task_octree = 10;

inline std::vector<std::string> sourceDirs = {"./plydata"};

inline int chunk_max_level = 6;
inline int sample_max_level = 8;
inline int file_block_level = 4;

inline int max_point_per_chunk = 100000;
inline int octree_max_level = 12;
inline int max_point_per_leaf = 400;

#endif // PARAMETERS_H