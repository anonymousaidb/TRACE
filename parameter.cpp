#include<string>
#include<vector>
#include <fstream>
#include "parameter.h"

long long MemoryInfo() {
    std::ifstream status_file("/proc/self/status");
    long long memory = -1;
    if (status_file.is_open()) {
        std::string line;
        while (std::getline(status_file, line)) {
            if (line.find("VmRSS:") == 0) {
                std::istringstream iss(line.substr(6));
                std::string memStr;
                iss >> memStr;
                try {
                    memory = std::stoll(memStr);
                } catch (const std::invalid_argument& e) {
                    memory = -1;
                }
                break;
            }
        }
        status_file.close();
    }
    return memory >= 0 ? memory * 1024 : memory;
}


ThreadPoolWrapper::ThreadPoolWrapper(std::size_t num_threads)
    : tasks_pending(0) {
    create_thread_pool(num_threads);
}

void ThreadPoolWrapper::wait_for_all_tasks(std::int64_t remain) {
    std::unique_lock<std::mutex> lock(mtx);
    cv.wait(lock, [this,remain]() { return tasks_pending <= remain; });
}

void ThreadPoolWrapper::resize(std::size_t new_num_threads) {
    wait_for_all_tasks();
    create_thread_pool(new_num_threads);
}

void ThreadPoolWrapper::create_thread_pool(std::size_t num_threads) {
    thread_pool = std::make_unique<boost::asio::thread_pool>(num_threads);
}

void ThreadPoolWrapper::on_task_done() {
    std::lock_guard<std::mutex> lock(mtx);
    --tasks_pending;
    if (tasks_pending == 0) {
        cv.notify_all();
    }
}




