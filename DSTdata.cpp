#include "DSTdata.h"


#include <boost/beast/core/detail/base64.hpp>
#include <string>
#include <iostream>

std::string base64_encode(const std::string& input) {
    std::string output;
    output.resize(boost::beast::detail::base64::encoded_size(input.size()));
    boost::beast::detail::base64::encode(output.data(), input.data(), input.size());
    return output;
}

std::string base64_decode(const std::string& input) {
    std::string output;
    output.resize(boost::beast::detail::base64::decoded_size(input.size()));
    auto result = boost::beast::detail::base64::decode(output.data(), input.data(), input.size());
    output.resize(result.first); // Resize to the actual size after decoding
    return output;
}

template <typename T>
std::vector<std::pair<T, T>> split(T start, T end, std::int64_t parts) {
    if (parts < 1) {
        parts = 1;
    }
    std::vector<std::pair<T, T>> result;
    double range = static_cast<double>(end - start);
    double step = range / parts;

    for (std::int64_t i = 0; i < parts; ++i) {
        T sub_start = static_cast<T>(start + i * step);
        T sub_end = (i == parts - 1) ? end : static_cast<T>(start + (i + 1) * step);
        result.emplace_back(sub_start, sub_end);
    }

    return result;
}
template std::vector<std::pair<double, double>> split(double start, double end, std::int64_t parts);
template std::vector<std::pair<float, float>> split(float start, float end, std::int64_t parts);
template std::vector<std::pair<std::int64_t, std::int64_t>> split(std::int64_t start, std::int64_t end, std::int64_t parts);


 void writeJsonToFile(const std::string& filename, const json& sub_result) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        throw std::ios_base::failure("Failed to open file for writing");
    }
    file << sub_result.dump(4);
    file.close();
    std::cout << "Data written to " << filename << " successfully." << std::endl;
}

json readJsonFromFile(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        throw std::ios_base::failure("Failed to open file for reading");
    }
    json sub_result;
    file >> sub_result;
    file.close();
    std::cout << "Data read from " << filename << " successfully." << std::endl;
    return sub_result;
}

 std::string getFileNameFromPath(const std::string &filePath)
{
    size_t lastSlashIndex = filePath.find_last_of("/\\");
    return (lastSlashIndex != std::string::npos && lastSlashIndex < filePath.length() - 1) ? filePath.substr(lastSlashIndex + 1) : filePath;
}


float calculateAverageDistance(const Trajectory& traj1, const Trajectory& traj2) {
    int m = traj1.points.size();
    int n = traj2.points.size();

    float totalDistance = 0.0;

    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < n; ++j) {
            float dx = traj1.points[i].x - traj2.points[j].x;
            float dy = traj1.points[i].y - traj2.points[j].y;
            float distance = std::sqrt(dx * dx + dy * dy);
            totalDistance += distance;
        }
    }

    return totalDistance / (m * n);
}


#include <iostream>
void SpatioTemporalData::print() {
    std::cout << x << " / " << y << " / " << z << " / " << " / " << pid
         << " / " << (tid) << " / " << (fid) << std::endl;
}

uint32_t SpatioTemporalData::normalizeCoordinate(float coord, float minCoord, float maxCoord) const {
    const uint32_t maxRange = 0xFFFFFFFF; // 2^32 - 1
    return static_cast<uint32_t>((coord - minCoord) / (maxCoord - minCoord) * maxRange);
}


void swap(SpatioTemporalData& a, SpatioTemporalData& b) noexcept {
    static_assert(std::is_trivially_copyable_v<SpatioTemporalData>,
                  "SpatioTemporalData must be trivially copyable for memcpy-based swap.");
    static_assert(std::is_trivially_destructible_v<SpatioTemporalData>,
                  "SpatioTemporalData must be trivially destructible for memcpy-based swap.");

    char temp[sizeof(SpatioTemporalData)];
    std::memcpy(temp, &a, sizeof(SpatioTemporalData));
    std::memcpy(&a, &b, sizeof(SpatioTemporalData));
    std::memcpy(&b, temp, sizeof(SpatioTemporalData));
}

#include <iostream>
#include <string>
#include <boost/asio.hpp>
#include <boost/thread.hpp>
#include <boost/filesystem.hpp>
bool clear_folder(std::string folderPath) {
    std::cout << "Clear folder: " << folderPath << std::endl;

    namespace fs = std::filesystem;
    if (!fs::exists(folderPath)) {
        throw std::runtime_error("Error: Folder does not exist: " + folderPath);
        return false;
    }

    boost::asio::thread_pool pool;

    for (const auto& entry : fs::directory_iterator(folderPath)) {
        boost::asio::post(pool, [entry] {
            try {
                fs::remove_all(entry.path());
            } catch (const std::exception& e) {
                std::cerr << "Error removing: " << entry.path() << " - " << e.what() << std::endl;
            }
        });
    }
    pool.join();

    std::cout << "Cleared folder" << std::endl;
    return true;
}

Bounds Bounds::getChildBounds(int index, const SpatioTemporalData& center) const {
    SpatioTemporalData childMin = min, childMax = max;

    if (index & 1) childMin.x = center.x; else childMax.x = center.x;
    if (index & 2) childMin.y = center.y; else childMax.y = center.y;
    if (index & 4) childMin.z = center.z; else childMax.z = center.z;

    return {childMin, childMax};
}



bool isPointInTriangle(const Triangle& triangle, const SpatialPoint& point, float height) {
    SpatialPoint normal = triangle.normal();

    float d = (point - triangle.p1).dot(normal);
    if (d < 0 || d > height) {
        return false;
    }

    SpatialPoint projection = point - normal * d;

    SpatialPoint edge1 = triangle.p2 - triangle.p1;
    SpatialPoint edge2 = triangle.p3 - triangle.p2;
    SpatialPoint edge3 = triangle.p1 - triangle.p3;

    SpatialPoint edge1Normal = edge1.cross(point - triangle.p1).normalize();
    SpatialPoint edge2Normal = edge2.cross(point - triangle.p2).normalize();
    SpatialPoint edge3Normal = edge3.cross(point - triangle.p3).normalize();

    float direc1 = edge1Normal.dot(normal);
    float direc2 = edge2Normal.dot(normal);
    float direc3 = edge3Normal.dot(normal);

    if (direc1 >= 0 && direc2 >= 0 && direc3 >= 0) {
        return true;
    }
    if (direc1 <= 0 && direc2 <= 0 && direc3 <= 0) {
        return true;
    }
    return false;
}



bool isTriangleIntesectBound(const Triangle& triangle, const SpatialBounds& bound, float height){
    std::vector<SpatialPoint> points = bound.getVertices();
    for(auto &point:points){
        if(isPointInTriangle(triangle,point,height)){
            return true;
        }
    }
    return false;
}


bool isTriangleContainBound(const Triangle& triangle, const SpatialBounds& bound, float height){
    std::vector<SpatialPoint> points = bound.getVertices();
    for(auto &point:points){
        if(!isPointInTriangle(triangle,point,height)){
            return false;
        }
    }
    return true;
}


uint64_t interleaveBits(uint64_t x, uint64_t y, uint64_t z, uint64_t level) {
    uint64_t result = 0;
    for (uint64_t i = 0; i < level; i++) {
        result |= ((x & 1) << (3 * i)) |
                 ((y & 1) << (3 * i + 1)) |
                 ((z & 1) << (3 * i + 2));
        x >>= 1;
        y >>= 1;
        z >>= 1;
    }
    return result;
}



std::ostream& operator<<(std::ostream& os, const SpatialBounds& bounds) {
    os << "Min: (" << bounds.min.x << ", " << bounds.min.y << ", " << bounds.min.z << "), "
       << "Max: (" << bounds.max.x << ", " << bounds.max.y << ", " << bounds.max.z << ")";
    return os;
}

std::istream& operator>>(std::istream& is, SpatialBounds& bounds) {
    std::cout << "Enter min (x y z): ";
    is >> bounds.min.x >> bounds.min.y >> bounds.min.z;
    if (is) { // Check if the input operation was successful.
        std::cout << "Enter max (x y z): ";
        is >> bounds.max.x >> bounds.max.y >> bounds.max.z;
    }
    return is;
}




std::vector<SpatialBounds> generateMultipleSubBounds(
    const SpatialBounds& bounds,
    float x_selectivity, 
    float y_selectivity, 
    float z_selectivity,   
    int num_sub_bounds)
{

    const float x_range = (bounds.max.x - bounds.min.x) * x_selectivity;
    const float y_range = (bounds.max.x - bounds.min.x) * y_selectivity;
    const float z_range = (bounds.max.z - bounds.min.z) * z_selectivity;

    std::mt19937 gen(42);
    std::uniform_real_distribution<float> dis_x(
        bounds.min.x, bounds.max.x - x_range);
        std::uniform_real_distribution<float> dis_y(
            bounds.min.x, bounds.max.x - y_range);
    std::uniform_real_distribution<float> dis_z(
        bounds.min.z, bounds.max.z - z_range);

    std::vector<SpatialBounds> sub_bounds;
    sub_bounds.reserve(num_sub_bounds);

    for (int i = 0; i < num_sub_bounds; ++i) {
        SpatialBounds sub;
        const float x_start = dis_x(gen);
        const float y_start = dis_y(gen);
        sub.min.x = dis_x(gen);
        sub.min.y = dis_y(gen); 
        sub.min.z = dis_z(gen);
        
        sub.max.x = sub.min.x + x_range;
        sub.max.y = sub.min.y + y_range;
        sub.max.z = sub.min.z + z_range;

        sub_bounds.push_back(sub);
    }

    return sub_bounds;
}


std::vector<SpatialBounds> generateRandomMultipleSubBounds(const SpatialBounds &bounds, float selectivity_xy,float selectivity_z,  int num_sub_bounds)
{
    std::vector<SpatialBounds> sub_bounds_list;
    sub_bounds_list.reserve(num_sub_bounds);

    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<float> dis_z(bounds.min.z, bounds.max.z - selectivity_z);

    for (int i = 0; i < num_sub_bounds; ++i)
    {
        std::uniform_real_distribution<float> dis_x(bounds.min.x, bounds.max.x - selectivity_xy);
        std::uniform_real_distribution<float> dis_y(bounds.min.y, bounds.max.y - selectivity_xy);

        float x_start = dis_x(gen);
        float y_start = dis_y(gen);

        float z_start = dis_z(gen);

        SpatialBounds subBounds;
        subBounds.min.x = x_start;
        subBounds.min.y = y_start;
        subBounds.min.z = z_start;

        subBounds.max.x = subBounds.min.x + selectivity_xy;
        subBounds.max.y = subBounds.min.y + selectivity_xy;
        subBounds.max.z = subBounds.min.z + selectivity_z;

        sub_bounds_list.push_back(subBounds);
    }

    return sub_bounds_list;
}

std::vector<std::pair<float, float>> generateRandomTimeRanges(float start_time, float end_time, float duration, size_t num_ranges)
{
    if (start_time >= end_time)
    {
        std::cout <<"start_time:"<<start_time<<"  end_time:"<<end_time << std::endl;
        throw std::invalid_argument("Start time must be less than end time.");
    }

    if (duration <= 0)
    {
        throw std::invalid_argument("Duration must be greater than zero.");
    }

    if (num_ranges == 0)
    {
        throw std::invalid_argument("Number of ranges must be greater than zero.");
    }

    std::mt19937 gen(0);
    std::uniform_real_distribution<float> dis(start_time, end_time - duration);

    std::vector<std::pair<float, float>> time_ranges;
    time_ranges.reserve(num_ranges);

    for (size_t i = 0; i < num_ranges; ++i)
    {
        float start = dis(gen);
        float end = start + duration;
        time_ranges.emplace_back(start, end);
    }

    return time_ranges;
}


double trimmed_mean(const std::vector<double>& data, size_t k) {
    if (data.empty()) {
        throw std::invalid_argument("Data vector is empty");
    }

    std::vector<double> sorted_data = data;
    std::sort(sorted_data.begin(), sorted_data.end());

    size_t total_count = sorted_data.size();

    if (2 * k >= total_count) {
        throw std::invalid_argument("Too many elements to trim, not enough data left to compute mean");
    }

    if (k == 0) {
        return std::accumulate(sorted_data.begin(), sorted_data.end(), 0.0) / total_count;
    }

    auto start_itr = sorted_data.begin() + k;
    auto end_itr = sorted_data.end() - k;

    double sum = std::accumulate(start_itr, end_itr, 0.0);
    size_t remaining_count = std::distance(start_itr, end_itr);

    return sum / remaining_count;
}