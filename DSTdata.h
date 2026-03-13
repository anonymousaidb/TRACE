#ifndef DSTDATA_H
#define DSTDATA_H
#include <string>
#include <vector>
#include <cmath>
#include <iostream>
#include <fstream>
#include <mutex>
#include "json.hpp"
#include "parameter.h"

using json = nlohmann::json;
inline json build_time;
template <typename T>
std::vector<std::pair<T, T>> split(T start, T end, std::int64_t parts);

void writeJsonToFile(const std::string& filename, const json& sub_result);
json readJsonFromFile(const std::string& filename);
std::string getFileNameFromPath(const std::string &filePath);

    std::cout << "File: " << __FILE__ << ", Line: " << __LINE__ << std::endl;

#include <cstdint>  // For uint64_t

uint64_t interleaveBits(uint64_t x, uint64_t y, uint64_t z, uint64_t level);

struct SpatialPoint {
    float x, y, z;

    SpatialPoint() : x(0), y(0), z(0) {}

    SpatialPoint(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    SpatialPoint operator+(const SpatialPoint& other) const {
        return {x + other.x, y + other.y, z + other.z};
    }

    SpatialPoint operator-(const SpatialPoint& other) const {
        return {x - other.x, y - other.y, z - other.z};
    }

    SpatialPoint operator*(float scalar) const {
        return {x * scalar, y * scalar, z * scalar};
    }

    float dot(const SpatialPoint& other) const {
        return x * other.x + y * other.y + z * other.z;
    }

    SpatialPoint cross(const SpatialPoint& other) const {
        return {
            y * other.z - z * other.y,
            z * other.x - x * other.z,
            x * other.y - y * other.x
        };
    }

    float length() const {
        return std::sqrt(x * x + y * y + z * z);
    }

    SpatialPoint normalize() const {
        float len = length();
        return {x / len, y / len, z / len};
    }
};
enum DataType : uint8_t {
    PointCloudPoint = 0b1,
    MeshPoint = 0b10,
    TrajectoryPoint = 0b100
};

constexpr DataType operator|(DataType lhs, DataType rhs) {
    using UnderlyingType = std::underlying_type_t<DataType>;
    return static_cast<DataType>(
        static_cast<UnderlyingType>(lhs) | static_cast<UnderlyingType>(rhs)
    );
}

inline DataType& operator|=(DataType& lhs, DataType rhs) {
    lhs = lhs | rhs;
    return lhs;
}

constexpr DataType operator&(DataType lhs, DataType rhs) {
    using UnderlyingType = std::underlying_type_t<DataType>;
    return static_cast<DataType>(
        static_cast<UnderlyingType>(lhs) & static_cast<UnderlyingType>(rhs)
    );
}

inline DataType& operator&=(DataType& lhs, DataType rhs) {
    lhs = lhs & rhs;
    return lhs;
}

std::string base64_encode(const std::string& binary);
std::string base64_decode(const std::string& encoded);

struct SpatioTemporalData : public SpatialPoint {
    union DataUnion {
        struct {
            float intensity;
        } PointCloud;
        struct {
            float speed;
        } Trajectoy;
        struct {
            uint8_t colorR;
            uint8_t colorG;
            uint8_t colorB;
        } Mesh;
    };

    DataType tid;
    file_id_t fid;
    point_id_t pid;
    foreign_key_id_t foreign_key;
    user_id_t user_id = -1;
    float time;
    DataUnion external_data;
    bool is_deleted = false;

    std::string to_binary() const {
        return std::string(reinterpret_cast<const char*>(this), sizeof(*this));
    }

    static SpatioTemporalData from_binary(const std::string& binary) {
        if (binary.size() != sizeof(SpatioTemporalData)) {
            throw std::runtime_error("Binary data size mismatch");
        }
        SpatioTemporalData result;
        std::memcpy(&result, binary.data(), sizeof(SpatioTemporalData));
        return result;
    }

    bool match(std::uint8_t type){
        return type & tid;
    }

    uint64_t unique_id() const {
        uint64_t result = 0;
        result |= static_cast<uint64_t>(foreign_key) << 48;
        result |= static_cast<uint64_t>(tid) << (32+13);
        result |= static_cast<uint64_t>(fid) << 32;
        result |= static_cast<uint64_t>(pid) << 0;
        return result;
    }

    bool operator==(const SpatioTemporalData& other) const {
        return foreign_key == other.foreign_key && tid == other.tid && fid == other.fid && pid == other.pid;
    }

    bool operator<(const SpatioTemporalData& other) const {
        if (tid < other.tid) {return true;}
        if (foreign_key < other.foreign_key) {return true;}
        if (fid < other.fid) {return true;}
        if (pid < other.pid) {return true;}
        return false;
    }

    void print_key_elements() const {
        std::cout << "tid: " << tid << std::endl;
        std::cout << "fid: " << fid << std::endl;
        std::cout << "foreign_key: " << foreign_key << std::endl;
        std::cout << "pid: " << pid << std::endl;
    }

    std::string toString() const {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(6);

        oss << "POINT(" << x << " " << y << " " << z << ")";
        // time
        oss << "," << time;
        // tid
        oss << "," << static_cast<int>(tid);
        // fid
        oss << "," << fid;
        // pid
        oss << "," << pid;
        // foreign_key
        oss << "," << foreign_key;
        // userid
        oss << "," << user_id;
        // intensity
        oss << "," << (tid == DataType::PointCloudPoint ? external_data.PointCloud.intensity : 0.0f);
        // speed
        oss << "," << (tid == DataType::TrajectoryPoint ? external_data.Trajectoy.speed : 0.0f);
        // r
        oss << "," << (tid == DataType::MeshPoint ? static_cast<int>(external_data.Mesh.colorR) : 0);
        // g
        oss << "," << (tid == DataType::MeshPoint ? static_cast<int>(external_data.Mesh.colorG) : 0);
        // b
        oss << "," << (tid == DataType::MeshPoint ? static_cast<int>(external_data.Mesh.colorB) : 0);

        return oss.str();
    }

    SpatioTemporalData() : SpatialPoint(),pid(0), fid(0),time(0) {}

    SpatioTemporalData(float x, float y, float z) : SpatialPoint(x, y, z), pid(0), fid(0),time(0) {}
    SpatioTemporalData(float x, float y, float z,float time) : SpatialPoint(x, y, z),time(time), pid(0), fid(0) {}

    void print();

    friend void swap(SpatioTemporalData& a, SpatioTemporalData& b) noexcept;


private:
    uint32_t normalizeCoordinate(float coord, float minCoord, float maxCoord) const;
};

namespace std {
    template<>
    struct hash<SpatioTemporalData> {
        size_t operator()(const SpatioTemporalData& obj) const {
            return hash<std::int64_t>()(obj.tid) ^ hash<std::int64_t>()(obj.fid) && hash<std::int64_t>()(obj.foreign_key) ^ hash<std::int64_t>()(obj.pid);
        }
    };
}

class Trajectory{
    public:
    int id;
    std::vector<SpatioTemporalData> points;

    nlohmann::json to_json() const {
        nlohmann::json json_obj;
        json_obj["id"] = id;
        std::vector<std::string> serialized_points;
        for (const auto& point : points) {
            serialized_points.push_back(base64_encode(point.to_binary()));
        }
        json_obj["points"] = serialized_points;
        return json_obj;
    }

    static Trajectory from_json(const nlohmann::json& json_obj) {
        Trajectory traj;
        traj.id = json_obj.at("id").get<int>();
        for (const auto& point_str : json_obj.at("points")) {
            traj.points.push_back(SpatioTemporalData::from_binary(base64_decode(point_str.get<std::string>())));
        }
        return traj;
    }

    void sort_by_timestamp(){
        std::sort(points.begin(), points.end(), [](const SpatioTemporalData& a, const SpatioTemporalData& b) {
            return a.time < b.time;
        });
    }
    void cut_by_time(float min_time,float max_time){
        points.erase(std::remove_if(points.begin(), points.end(),
            [min_time, max_time](const SpatioTemporalData& data) {
                return data.time < min_time || data.time > max_time;
            }),
            points.end());
    }
};


class Mesh{
    public:
    int id;
    std::vector<SpatioTemporalData> points;
    std::vector<std::vector<int>> connections;
};


class PointCloud{
    public:
    int id;
    std::vector<SpatioTemporalData> points;
};

struct SpatialBounds {
    public:
 
    SpatialPoint min;
    SpatialPoint max;
    SpatialBounds()
        : min(std::numeric_limits<float>::max(),
              std::numeric_limits<float>::max(),
              std::numeric_limits<float>::max()),
          max(std::numeric_limits<float>::lowest(),
              std::numeric_limits<float>::lowest(),
              std::numeric_limits<float>::lowest()) {}
    SpatialBounds expand(float delta) const {
        SpatialBounds expandedBounds = *this;
        expandedBounds.min.x -= delta;
        expandedBounds.min.y -= delta;
        expandedBounds.min.z -= delta;

        expandedBounds.max.x += delta;
        expandedBounds.max.y += delta;
        expandedBounds.max.z += delta;

        return expandedBounds;
    }
    SpatialBounds(const SpatialPoint& min_, const SpatialPoint& max_)
        : min(min_), max(max_) {}
    SpatialBounds generateOverlap90() {
            SpatialBounds newBound;
            float overlapFactor = 0.9f;
            float minDistX = max.x - min.x;
            float minDistY = max.y - min.y;
            float minDistZ = max.z - min.z;

            // Ensure new bounds are 90% overlapping but not identical
            // Apply the overlapFactor and shift boundaries to avoid exact overlap
            newBound.min.x = min.x + (minDistX * (1 - overlapFactor)) / 2;
            newBound.max.x = max.x - (minDistX * (1 - overlapFactor)) / 2;

            newBound.min.y = min.y + (minDistY * (1 - overlapFactor)) / 2;
            newBound.max.y = max.y - (minDistY * (1 - overlapFactor)) / 2;

            newBound.min.z = min.z + (minDistZ * (1 - overlapFactor)) / 2;
            newBound.max.z = max.z - (minDistZ * (1 - overlapFactor)) / 2;

            return newBound;
        }
    static SpatialBounds limit_max(){
        SpatialBounds result;
        result.min.x = result.min.y = result.min.z = -std::numeric_limits<float>::max();
        result.max.x = result.max.y = result.max.z = std::numeric_limits<float>::max();
        return result;
    }

    void updateBounds(const SpatialPoint& point) {
        min.x = std::min(min.x, point.x);
        min.y = std::min(min.y, point.y);
        min.z = std::min(min.z, point.z);
        max.x = std::max(max.x, point.x);
        max.y = std::max(max.y, point.y);
        max.z = std::max(max.z, point.z);
    }

     SpatialBounds operator&(const SpatialBounds& other) const {
        SpatialBounds result = *this;
        result.min.x = std::max(min.x, other.min.x);
        result.min.y = std::max(min.y, other.min.y);
        result.min.z = std::max(min.z, other.min.z);
        result.max.x = std::min(max.x, other.max.x);
        result.max.y = std::min(max.y, other.max.y);
        result.max.z = std::min(max.z, other.max.z);
        return result;
    }

    static SpatialBounds createBounds(const SpatialPoint& center, float lengthX, float lengthY, float lengthZ) {
        SpatialBounds bounds;

        bounds.min.x = center.x - lengthX / 2.0f;
        bounds.min.y = center.y - lengthY / 2.0f;
        bounds.min.z = center.z - lengthZ / 2.0f;

        bounds.max.x = center.x + lengthX / 2.0f;
        bounds.max.y = center.y + lengthY / 2.0f;
        bounds.max.z = center.z + lengthZ / 2.0f;

        return bounds;
    }

    SpatialBounds operator|(const SpatialBounds& other) const {
        SpatialBounds result = *this;
        result.min.x = std::min(min.x, other.min.x);
        result.min.y = std::min(min.y, other.min.y);
        result.min.z = std::min(min.z, other.min.z);
        result.max.x = std::max(max.x, other.max.x);
        result.max.y = std::max(max.y, other.max.y);
        result.max.z = std::max(max.z, other.max.z);
        return result;
    }

    SpatialBounds operator|(const SpatialPoint& point) const {
        SpatialBounds result = *this;
        result.min.x = std::min(min.x, point.x);
        result.min.y = std::min(min.y, point.y);
        result.min.z = std::min(min.z, point.z);
        result.max.x = std::max(max.x, point.x);
        result.max.y = std::max(max.y, point.y);
        result.max.z = std::max(max.z, point.z);
        return result;
    }


    SpatialPoint getCenter() const {
        return SpatialPoint(
            (min.x + max.x) / 2.0f,
            (min.y + max.y) / 2.0f,
            (min.z + max.z) / 2.0f
        );
    }
    bool contains(const SpatialPoint& point) const {
        return (point.x >= min.x && point.x <= max.x) &&
               (point.y >= min.y && point.y <= max.y) &&
               (point.z >= min.z && point.z <= max.z);
    }

    bool contains(const SpatialBounds& other) const {
        return (other.min.x >= min.x && other.max.x <= max.x) &&
               (other.min.y >= min.y && other.max.y <= max.y) &&
               (other.min.z >= min.z && other.max.z <= max.z);
    }

    bool intersects(const SpatialBounds& other) const {
        return !(max.x < other.min.x || min.x > other.max.x ||
                 max.y < other.min.y || min.y > other.max.y ||
                 max.z < other.min.z || min.z > other.max.z);
    }

    std::vector<SpatialPoint> getVertices() const {
        std::vector<SpatialPoint> vertices;

        for (int i = 0; i < 8; ++i) {
            float x = (i & 1) ? max.x : min.x;
            float y = (i & 2) ? max.y : min.y;
            float z = (i & 4) ? max.z : min.z;
            vertices.push_back(SpatialPoint(x, y, z));
        }

        return vertices;
    }

    bool isBoundsValid() {
    return (max.x >= min.x &&
            max.y >= min.y &&
            max.z >= min.z);
    }

};

std::ostream& operator<<(std::ostream& os, const SpatialBounds& bounds);

std::istream& operator>>(std::istream& is, SpatialBounds& bounds);


struct Triangle {
    SpatialPoint p1, p2, p3;

    Triangle(const SpatialPoint& point1, const SpatialPoint& point2, const SpatialPoint& point3)
        : p1(point1), p2(point2), p3(point3) {}

    SpatialPoint normal() const {
        return ((p2 - p1).cross(p3 - p1)).normalize();
    }
};

bool isPointInTriangle(const Triangle& triangle, const SpatialPoint& point, float height);
bool isTriangleIntesectBound(const Triangle& triangle, const SpatialBounds& bound, float height);
bool isTriangleContainBound(const Triangle& triangle, const SpatialBounds& bound, float height);

struct Polygon {
    std::vector<Triangle> triangles;
    float height;
public:
    bool contains(const SpatialPoint& point) const{
        for(const Triangle &triangle:triangles){
            if(isPointInTriangle(triangle, point, height)){
                return true;
            }
        }
        return false;
    }
    bool intersects(const SpatialBounds& bound) const{
        for(const Triangle &triangle:triangles){
            if(isTriangleIntesectBound(triangle, bound, height)){
                return true;
            }
        }
        return false;
    }
    // Generate a random triangle within the given bounds
    static Triangle generateRandomTriangle(const SpatialBounds& bounds) {
        SpatialPoint p1(
            bounds.min.x + static_cast<float>(rand()) / RAND_MAX * (bounds.max.x - bounds.min.x),
            bounds.min.y + static_cast<float>(rand()) / RAND_MAX * (bounds.max.y - bounds.min.y),
            bounds.min.z + static_cast<float>(rand()) / RAND_MAX * (bounds.max.z - bounds.min.z)
        );

        SpatialPoint p2(
            bounds.min.x + static_cast<float>(rand()) / RAND_MAX * (bounds.max.x - bounds.min.x),
            bounds.min.y + static_cast<float>(rand()) / RAND_MAX * (bounds.max.y - bounds.min.y),
            bounds.min.z + static_cast<float>(rand()) / RAND_MAX * (bounds.max.z - bounds.min.z)
        );

        SpatialPoint p3(
            bounds.min.x + static_cast<float>(rand()) / RAND_MAX * (bounds.max.x - bounds.min.x),
            bounds.min.y + static_cast<float>(rand()) / RAND_MAX * (bounds.max.y - bounds.min.y),
            bounds.min.z + static_cast<float>(rand()) / RAND_MAX * (bounds.max.z - bounds.min.z)
        );

        return Triangle(p1, p2, p3);
    }

    // Generate a new triangle that maintains the plane orientation of the previous triangle
    static Triangle generateNextTriangle(const SpatialBounds& bounds, const Triangle& previous) {
        // Get the normal of the previous triangle
        SpatialPoint normal = previous.normal();

        // Generate a random point within the bounds
        SpatialPoint randomPoint(
            bounds.min.x + static_cast<float>(rand()) / RAND_MAX * (bounds.max.x - bounds.min.x),
            bounds.min.y + static_cast<float>(rand()) / RAND_MAX * (bounds.max.y - bounds.min.y),
            bounds.min.z + static_cast<float>(rand()) / RAND_MAX * (bounds.max.z - bounds.min.z)
        );

        // Adjust the random point to lie on the same plane as the previous triangle
        SpatialPoint p3 = randomPoint + normal * (previous.p1 - randomPoint).dot(normal);
        return Triangle(previous.p1, previous.p2, p3);
    }

    // Generate a mesh of triangles with the specified count within the given bounds
    static Polygon generateMesh(const SpatialBounds& bounds, int triangleCount,float height) {
        Polygon mesh;
        mesh.height = height;

        // Start with a random triangle
        Triangle first = generateRandomTriangle(bounds);
        mesh.triangles.push_back(first);

        // Generate subsequent triangles
        for (int i = 1; i < triangleCount; ++i) {
            Triangle next = generateNextTriangle(bounds, mesh.triangles.back());
            mesh.triangles.push_back(next);
        }

        return mesh;
    }

    static Triangle generateRandomXyTriangle(const SpatialBounds& bounds) {
        float z = bounds.min.z;
        SpatialPoint p1(
            bounds.min.x,
            bounds.min.y,
            z
        );

        SpatialPoint p2(
            bounds.max.x,
            bounds.max.y,
            z
        );

        SpatialPoint p3(
            bounds.min.x,
            bounds.max.y,
            z
        );

        return Triangle(p1, p2, p3);
    }

    static Triangle generateNextXyTriangle(const SpatialBounds& bounds, const Triangle& previous) {
        // Generate a random point within the bounds
        SpatialPoint p3(
            bounds.min.x + static_cast<float>(rand()) / RAND_MAX * (bounds.max.x - bounds.min.x),
            bounds.min.y + static_cast<float>(rand()) / RAND_MAX * (bounds.max.y - bounds.min.y),
            previous.p1.z
        );
        return Triangle(previous.p1, previous.p2, p3);
    }

    static Polygon generateXyMesh(const SpatialBounds& bounds, int triangleCount, float height) {
        Polygon mesh;
        mesh.height = height;

        // Start with a random triangle
        Triangle first = generateRandomXyTriangle(bounds);
        mesh.triangles.push_back(first);

        // Generate subsequent triangles
        for (int i = 1; i < triangleCount; ++i) {
            Triangle next = generateNextXyTriangle(bounds, mesh.triangles.back());
            mesh.triangles.push_back(next);
        }

        return mesh;
    }

    // Calculate the bounding box for each triangle when extended along the normal's direction by `height`
    SpatialBounds getBounds() const {
        if (triangles.empty()) {
            return SpatialBounds(); // Return an empty bounding box if no triangles are present
        }

        SpatialBounds bounds;
        bool first = true;
        for (const Triangle& triangle : triangles) {
            // Original triangle vertices
            SpatialPoint p1 = triangle.p1;
            SpatialPoint p2 = triangle.p2;
            SpatialPoint p3 = triangle.p3;

            // Extend the vertices along the normal direction by the height
            SpatialPoint p1_ext = p1 + triangle.normal() * height;
            SpatialPoint p2_ext = p2 + triangle.normal() * height;
            SpatialPoint p3_ext = p3 + triangle.normal() * height;

            // Extend the bounding box to include the original and the extended vertices
            if(first){
                bounds.min = p1;
                bounds.max = p1;
                first = false;
            }else{
                bounds.updateBounds(p1);
            }
            bounds.updateBounds(p1);
            bounds.updateBounds(p2);
            bounds.updateBounds(p3);
            bounds.updateBounds(p1_ext);
            bounds.updateBounds(p2_ext);
            bounds.updateBounds(p3_ext);
        }

        return bounds;
    }
};

#include<limits>
struct Bounds {
     static Bounds createBounds(const SpatioTemporalData& center, double width, double height, double depth) {
        Bounds bounds;
        bounds.min.x = center.x - width / 2;
        bounds.min.y = center.y - height / 2;
        bounds.min.z = center.z - depth / 2;
        bounds.max.x = center.x + width / 2;
        bounds.max.y = center.y + height / 2;
        bounds.max.z = center.z + depth / 2;
        return bounds;
    }
    SpatioTemporalData min;
    SpatioTemporalData max;
    SpatioTemporalData generateRandomPoint(DataType type = PointCloudPoint) const {
        SpatioTemporalData randomPoint;
        randomPoint.tid = type;
        randomPoint.x = min.x + static_cast<float>(rand()) / RAND_MAX * (max.x - min.x);
        randomPoint.y = min.y + static_cast<float>(rand()) / RAND_MAX * (max.y - min.y);
        randomPoint.z = min.z + static_cast<float>(rand()) / RAND_MAX * (max.z - min.z);
        randomPoint.time = min.time + static_cast<float>(rand()) / RAND_MAX * (max.time - min.time);
        return randomPoint;
    }

    SpatialBounds to_spatial_bound()const{
        SpatialBounds result;
        result.min = min;
        result.max = max;
        return result;
    }
    Bounds(SpatioTemporalData &p):min(p),max(p){

    }

    friend std::istream& operator>>(std::istream& is, Bounds& bounds) {
        is >> bounds.min.x >> bounds.min.y >> bounds.min.z >> bounds.min.time;
        is >> bounds.max.x >> bounds.max.y >> bounds.max.z >> bounds.max.time;
        return is;
    }

    friend std::ostream& operator<<(std::ostream& os, const Bounds& bounds) {
        os << bounds.min.x << " " << bounds.min.y << " " << bounds.min.z << " " << bounds.min.time << " ";
        os << bounds.max.x << " " << bounds.max.y << " " << bounds.max.z << " " << bounds.max.time;
        return os;
    }
    bool isBoundsValid() {
    return (max.x >= min.x &&
            max.y >= min.y &&
            max.z >= min.z);
    }
    bool contains(const Bounds& other) const {
        return (min.x <= other.min.x && max.x >= other.max.x &&
                min.y <= other.min.y && max.y >= other.max.y &&
                min.z <= other.min.z && max.z >= other.max.z);
    }
    char getLargestRangeAxis() const {
        float xRange = std::abs(max.x - min.x);
        float yRange = std::abs(max.y - min.y);
        float zRange = std::abs(max.z - min.z);

        if (xRange >= yRange && xRange >= zRange) {
            return 0;
        } else if (yRange >= xRange && yRange >= zRange) {
            return 1;
        } else {
            return 2;
        }
    }
    static Bounds limit_max(){
        Bounds result;
        result.min.x = result.min.y = result.min.z = -std::numeric_limits<float>::max();
        result.max.x = result.max.y = result.max.z = std::numeric_limits<float>::max();
        return result;
    }
     void expand(double factor) {
        float width = max.x - min.x;
        float height = max.y - min.y;
        float depth = max.z - min.z;

        float newWidth = width * factor / 2.0f;
        float newHeight = height * factor/ 2.0f;
        float newDepth = depth * factor/ 2.0f;

        min.x = min.x - newWidth;
        min.y = min.y - newHeight;
        min.z = min.z - newDepth;

        max.x = max.x + newWidth;
        max.y = max.y + newHeight;
        max.z = max.z + newDepth;
    }
    bool flag;
    Bounds getChildBounds(int index, const SpatioTemporalData& center) const;
    Bounds() : min(SpatioTemporalData()), max(SpatioTemporalData()), flag(true) {}
    Bounds(const SpatioTemporalData& minimum, const SpatioTemporalData& maximum) : min(minimum), max(maximum), flag(false) {}
    void update(const SpatioTemporalData& point, bool first_flag = false) {
        flag = false;
        if(first_flag){
            min.x = point.x;
            min.y = point.y;
            min.z = point.z;
            max.x = point.x;
            max.y = point.y;
            max.z = point.z;
            min.time = point.time;
            max.time = point.time;
            return;
        }
        min.x = std::min(min.x, point.x);
        min.y = std::min(min.y, point.y);
        min.z = std::min(min.z, point.z);
        min.time = std::min(min.time, point.time);

        max.x = std::max(max.x, point.x);
        max.y = std::max(max.y, point.y);
        max.z = std::max(max.z, point.z);
        max.time = std::max(max.time, point.time);
    }
    void update(json boundJson){
        min.x = boundJson["min_x"];
        min.y = boundJson["min_y"];
        min.z = boundJson["min_z"];
        min.time = boundJson["min_time"];
        max.x = boundJson["max_x"];
        max.y = boundJson["max_y"];
        max.z = boundJson["max_z"];
        max.time = boundJson["max_time"];

    }

    void updateViaIkdtree(const float min_value[3], const float max_value[3]){
        min.x = min_value[0];
        min.y = min_value[1];
        min.z = min_value[2];
        max.x = max_value[0];
        max.y = max_value[1];
        max.z = max_value[2];
    }

    SpatioTemporalData getCenter() const {
        return SpatioTemporalData(
            (min.x + max.x) / 2.0f,
            (min.y + max.y) / 2.0f,
            (min.z + max.z) / 2.0f
        );
    }

    float getSize() {
        float maxX = max.x - min.x;
        float maxY = max.y - min.y;
        float maxZ = max.z - min.z;

        return std::max(std::max(maxX, maxY), maxZ);
    }

    bool intersects(const Bounds& other) const {
        return (min.x <= other.max.x && max.x >= other.min.x) &&
               (min.y <= other.max.y && max.y >= other.min.y) &&
               (min.z <= other.max.z && max.z >= other.min.z);
    }


    bool intersects2(const Bounds& other) const {
        return (min.x <= other.max.x && max.x > other.min.x) &&
               (min.y <= other.max.y && max.y > other.min.y) &&
               (min.z <= other.max.z && max.z > other.min.z);
    }

    bool operator==(const Bounds& other) const {
    return (min.x == other.min.x && min.y == other.min.y && min.z == other.min.z &&
            max.x == other.max.x && max.y == other.max.y && max.z == other.max.z);
    }

    Bounds operator&(const Bounds& other) const {
        Bounds result = *this;
        result.min.x = std::max(min.x, other.min.x);
        result.min.y = std::max(min.y, other.min.y);
        result.min.z = std::max(min.z, other.min.z);
        result.max.x = std::min(max.x, other.max.x);
        result.max.y = std::min(max.y, other.max.y);
        result.max.z = std::min(max.z, other.max.z);
        return result;
    }

    Bounds operator|(const Bounds& other) const {
        Bounds result = *this;
        result.min.x = std::min(min.x, other.min.x);
        result.min.y = std::min(min.y, other.min.y);
        result.min.z = std::min(min.z, other.min.z);
        result.max.x = std::max(max.x, other.max.x);
        result.max.y = std::max(max.y, other.max.y);
        result.max.z = std::max(max.z, other.max.z);
        return result;
    }

    Bounds operator|(const SpatioTemporalData& point) const {
        Bounds result = *this;
        result.min.x = std::min(min.x, point.x);
        result.min.y = std::min(min.y, point.y);
        result.min.z = std::min(min.z, point.z);
        result.max.x = std::max(max.x, point.x);
        result.max.y = std::max(max.y, point.y);
        result.max.z = std::max(max.z, point.z);
        return result;
    }


    bool operator!=(const Bounds& other) const {
    return !(other == *this);
    }

    bool contains(const SpatioTemporalData& point) const {
        return (point.x >= min.x && point.x <= max.x) &&
               (point.y >= min.y && point.y <= max.y) &&
               (point.z >= min.z && point.z <= max.z);
    }

    bool contains2(const float x, const float y, const float z, const Bounds& maximum) const {
        bool xjudge, yjudge, zjudge;
        if(abs(x - maximum.max.x) < 1e-6) xjudge = (x >= min.x && x <= max.x);
        else xjudge = (x >= min.x && x < max.x);
        if(abs(y - maximum.max.y) < 1e-6) yjudge = (y >= min.y && y <= max.y);
        else yjudge = (y >= min.y && y < max.y);
        if(abs(z - maximum.max.z) < 1e-6) zjudge = (z >= min.z && z <= max.z);
        else zjudge = (z >= min.z && z < max.z);
        return xjudge && yjudge && zjudge;
    }


    bool contains(const float x, const float y, const float z, const Bounds& maximum) const {
        bool xjudge, yjudge, zjudge;
        xjudge = (x >= min.x && x <= max.x);
         yjudge = (y >= min.y && y <= max.y);
         zjudge = (z >= min.z && z <= max.z);
        return xjudge && yjudge && zjudge;
    }

    void print(){
        std::cout<<min.x<<" "<<max.x<<" / "<<min.y<<" "<<max.y<<" / "<<min.z<<" "<<max.z<<std::endl;
    }
};





inline float pointToPointDistance(const SpatialPoint& point1, const SpatialPoint& point2) {
    float dx = point1.x - point2.x;
    float dy = point1.y - point2.y;
    float dz = point1.z - point2.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}


inline float pointToPointDistance(const SpatioTemporalData& point1, const SpatioTemporalData& point2) {
    float dx = point1.x - point2.x;
    float dy = point1.y - point2.y;
    float dz = point1.z - point2.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

template <typename T>
inline T max3(T a, T b, T c) {
    return std::max(a, std::max(b, c));
}

inline float pointToBoundsDistance(const SpatialPoint& point, const SpatialBounds& bounds) {
    float dx = max3(bounds.min.x - point.x, 0.0f, point.x - bounds.max.x);
    float dy = max3(bounds.min.y - point.y, 0.0f, point.y - bounds.max.y);
    float dz = max3(bounds.min.z - point.z, 0.0f, point.z - bounds.max.z);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

inline float pointToBoundsMaxDistance(const SpatialPoint& point, const SpatialBounds& bounds) {
    float dx = std::max(std::abs(point.x - bounds.min.x), std::abs(point.x - bounds.max.x));
    float dy = std::max(std::abs(point.y - bounds.min.y), std::abs(point.y - bounds.max.y));
    float dz = std::max(std::abs(point.z - bounds.min.z), std::abs(point.z - bounds.max.z));
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}


inline float pointToBoundsDistance(const SpatioTemporalData& point, const SpatialBounds& bounds) {
    float dx = max3(bounds.min.x - point.x, 0.0f, point.x - bounds.max.x);
    float dy = max3(bounds.min.y - point.y, 0.0f, point.y - bounds.max.y);
    float dz = max3(bounds.min.z - point.z, 0.0f, point.z - bounds.max.z);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}


inline float pointToBoundsDistance(const SpatialPoint& point, const Bounds& bounds) {
    float dx = max3(bounds.min.x - point.x, 0.0f, point.x - bounds.max.x);
    float dy = max3(bounds.min.y - point.y, 0.0f, point.y - bounds.max.y);
    float dz = max3(bounds.min.z - point.z, 0.0f, point.z - bounds.max.z);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

inline float pointToBoundsDistance(const SpatioTemporalData& point, const Bounds& bounds) {
    float dx = max3(bounds.min.x - point.x, 0.0f, point.x - bounds.max.x);
    float dy = max3(bounds.min.y - point.y, 0.0f, point.y - bounds.max.y);
    float dz = max3(bounds.min.z - point.z, 0.0f, point.z - bounds.max.z);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}


inline float calculateDTWDistance(const std::vector<SpatioTemporalData>& traj1, const std::vector<SpatioTemporalData>& traj2) {
    int m = traj1.size();
    int n = traj2.size();
    std::vector<std::vector<float>> dtw(m + 1, std::vector<float>(n + 1, std::numeric_limits<float>::infinity()));
    dtw[0][0] = 0;
    for (int i = 1; i <= m; ++i) {
        for (int j = 1; j <= n; ++j) {
            float cost = pointToPointDistance(traj1[i - 1], traj2[j - 1]);
            dtw[i][j] = cost + std::min({dtw[i - 1][j],
                                         dtw[i][j - 1],
                                         dtw[i - 1][j - 1]});
        }
    }
    return dtw[m][n];
}


inline float calculateDTWDistance(const Trajectory& traj1, const Trajectory& traj2) {
    return calculateDTWDistance(traj1.points,traj2.points);
}


inline float calculateCumulativeNearestNeighborDistance(const Trajectory& traj1, const Trajectory& traj2) {
    int m = traj1.points.size();
    int n = traj2.points.size();

    float totalDistance = 0.0;

    for (int i = 0; i < m; ++i) {
        float minDistance = std::numeric_limits<float>::infinity();

        for (int j = 0; j < n; ++j) {
            float dx = traj1.points[i].x - traj2.points[j].x;
            float dy = traj1.points[i].y - traj2.points[j].y;
            float distance = std::sqrt(dx * dx + dy * dy);

            if (distance < minDistance) {
                minDistance = distance;
            }
        }

        totalDistance += minDistance;
    }

    return totalDistance / m;
}

float calculateAverageDistance(const Trajectory& traj1, const Trajectory& traj2);

#include <condition_variable>






#include <iostream>
#include <string>
#include <map>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <vector>
#include <functional>
#include <unordered_map>
#include <iostream>
#include <string>
#include <vector>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <unordered_map>
#include <functional>

class FileLockManager {
public:
    explicit FileLockManager(size_t lock_count = 2000) : lock_pool_(lock_count) {}

    void lock(const std::string& file_name) {
        size_t lock_index = hash(file_name) % lock_pool_.size();
        lock_pool_[lock_index].lock();
    }

    void unlock(const std::string& file_name) {
        size_t lock_index = hash(file_name) % lock_pool_.size();
        lock_pool_[lock_index].unlock();
    }

private:
    size_t hash(const std::string& file_name) const {
        return std::hash<std::string>{}(file_name);
    }
    std::vector<std::mutex> lock_pool_;
};

#include <queue>
#include <mutex>
#include <condition_variable>
#include <pqxx/pqxx>
inline std::string db_name = "mydb";
inline std::string database_username = "myuser";
inline std::string hostaddr = "127.0.0.1";
inline int port = 12367;
inline std::string password = "mypassword";











class ConnectionPool {
    public:
    explicit ConnectionPool(size_t pool_size) {
        database_connection_ = "dbname=" + db_name +
                                " user=" + database_username +
                                " hostaddr=" + hostaddr +
                                " port=" + std::to_string(port) +
                                " password=" + password;
        std::cout << "Connection string: " << database_connection_ << std::endl;

        for (size_t i = 0; i < pool_size; ++i) {
            pqxx::connection* conn = new pqxx::connection(database_connection_);
            free_connections_.push(conn);
        }
        std::cout << "connection pool created!" << std::endl;
    }

    ~ConnectionPool() {
        std::lock_guard<std::mutex> lock(mutex_);
        while (!free_connections_.empty()) {
            pqxx::connection* conn = free_connections_.front();
            conn->disconnect();
            free_connections_.pop();
            delete conn;
        }
    }

    pqxx::connection* acquire() {
        std::unique_lock<std::mutex> lock(mutex_);

        cv_.wait(lock, [this]() { return !free_connections_.empty(); });

        pqxx::connection* conn = free_connections_.front();
        free_connections_.pop();
        return conn;
    }

    void release(pqxx::connection* conn) {
        std::lock_guard<std::mutex> lock(mutex_);
        free_connections_.push(conn);
        cv_.notify_one();
    }

private:
    std::string database_connection_;
    std::queue<pqxx::connection*> free_connections_;
    std::mutex mutex_;
    std::condition_variable cv_;
};

class PooledConnection {
public:
    explicit PooledConnection(ConnectionPool* pool) : pool_(pool), conn_(nullptr) {
        if (pool_) {
            conn_ = pool_->acquire();
        }
    }

    PooledConnection(const PooledConnection&) = delete;
    PooledConnection& operator=(const PooledConnection&) = delete;

    PooledConnection(PooledConnection&& other) noexcept : pool_(other.pool_), conn_(other.conn_) {
        other.pool_ = nullptr;
        other.conn_ = nullptr;
    }

    PooledConnection& operator=(PooledConnection&& other) noexcept {
        if (this != &other) {
            if (pool_ && conn_) {
                pool_->release(conn_);
            }
            pool_ = other.pool_;
            conn_ = other.conn_;
            other.pool_ = nullptr;
            other.conn_ = nullptr;
        }
        return *this;
    }

    ~PooledConnection() {
        if (pool_ && conn_) {
            pool_->release(conn_);
        }
    }

    pqxx::connection* get() const {
        return conn_;
    }

    pqxx::connection* operator->() const {
        return conn_;
    }

    pqxx::connection& operator*() const {
        return *conn_;
    }

private:
    ConnectionPool* pool_;
    pqxx::connection* conn_;
};

inline ConnectionPool* PG_pool;


#include <chrono>

class TimerClock {
private:
    std::chrono::time_point<std::chrono::high_resolution_clock> _ticker;
public:
    TimerClock() {
        tick();
    }

    ~TimerClock() = default;

    void tick() {
        _ticker = std::chrono::high_resolution_clock::now();
    }

    [[nodiscard]] double second() const {
        return static_cast<double>(nanoSec()) * 1e-9;
    }

    [[nodiscard]] double milliSec() const {
        return static_cast<double>(nanoSec()) * 1e-6;
    }

    [[nodiscard]] double microSec() const {
        return static_cast<double>(nanoSec()) * 1e-3;
    }
    [[nodiscard]] long long nanoSec() const {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::high_resolution_clock::now() - _ticker).count();
    }

};


class StringException final : public std::runtime_error {
public:
    explicit StringException(const std::string &message) : std::runtime_error(message) { }
};
#include <boost/asio/io_service.hpp>
#include <boost/asio/thread_pool.hpp>
#include <boost/asio/post.hpp>
#include <map>
#include <set>
class UserBucketManager {
public:
    std::map<int, std::set<std::pair<int, int>>> users_bucket;
    static void mergeUserBuckets(UserBucketManager& target, const UserBucketManager& source) {
        for (auto it = source.users_bucket.begin(); it != source.users_bucket.end(); ++it) {
            int key = it->first;
            const auto& source_set = it->second;

            auto target_it = target.users_bucket.find(key);

            if (target_it == target.users_bucket.end()) {
                target.users_bucket.insert({key, source_set});
            } else {
                target_it->second.insert(source_set.begin(), source_set.end());
            }
        }
    }


    static UserBucketManager mergeUserBucketsInParallel(std::vector<UserBucketManager>& managers) {
        while (managers.size() > 1) {
            boost::asio::io_service io_service;
            boost::asio::thread_pool pool(thread_pool_size);

            for (size_t i = 0; i < managers.size(); i += 2) {
                if (i + 1 < managers.size()) {
                    boost::asio::post(pool, [&managers, i]() {
                        mergeUserBuckets(managers[i], managers[i + 1]);
                    });
                }
            }
            pool.join();
            std::vector<UserBucketManager> new_managers;
            for (size_t i = 0; i < managers.size(); i += 2) {
                if (i + 1 < managers.size()) {
                    new_managers.push_back(std::move(managers[i]));
                } else {
                    new_managers.push_back(std::move(managers[i]));
                }
            }

            managers = std::move(new_managers);
        }

        return managers[0];
    }
    void writeToDatabase() {
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::work txn(C);
        txn.exec0("DROP TABLE IF EXISTS user_buckets;");
        txn.exec0(
            "CREATE TABLE user_buckets ("
            "key INT, "
            "value1 INT, "
            "value2 INT);"
        );
        for (const auto &bucket : users_bucket) {
            int key = bucket.first;
            for (const auto &pair : bucket.second) {
                int value1 = pair.first;
                int value2 = pair.second;

                txn.exec0(
                    "INSERT INTO user_buckets (key, value1, value2) "
                    "VALUES (" + txn.quote(key) + ", " +
                    txn.quote(value1) + ", " + txn.quote(value2) + ");"
                );
            }
        }
        txn.exec0(
            "CREATE INDEX idx_user_buckets_key ON user_buckets(key);"
        );
        txn.commit();
        PG_pool->release(connection);
    }

    static void initializeTable() {
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::work txn(C);

        txn.exec0("DROP TABLE IF EXISTS user_buckets;");

        txn.exec0(
            "CREATE TABLE user_buckets ("
            "key INT, "
            "value1 INT, "
            "value2 INT"
            ");"
        );

        txn.commit();

        PG_pool->release(connection);
    }


    static void create_index() {
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::work txn(C);

        txn.exec0("DROP INDEX IF EXISTS idx_user_buckets_key;");

        txn.exec0(
            "CREATE INDEX idx_user_buckets_key ON user_buckets(key);"
        );

        txn.commit();

        PG_pool->release(connection);
    }

    static std::vector<std::pair<int, int>> queryFromDatabase(int key) {
        std::vector<std::pair<int, int>> result;

        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        try {
            pqxx::work txn(C);

            pqxx::result db_result = txn.exec(
                "SELECT value1, value2 FROM user_buckets WHERE key = " +
                txn.quote(key) + ";"
            );

            for (const auto &row : db_result) {
                int value1 = row[0].as<int>();
                int value2 = row[1].as<int>();
                result.emplace_back(value1, value2);
            }
        } catch (const std::exception &e) {
            std::cerr << "Error querying database: " << e.what() << std::endl;
        }

        PG_pool->release(connection);
        return result;
    }

    static void writeToDatabase(const std::vector<int>& keys, int value1, int value2) {
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::work txn(C);

        for (int key : keys) {
            txn.exec0(
                "INSERT INTO user_buckets (key, value1, value2) "
                "VALUES (" + txn.quote(key) + ", " + txn.quote(value1) + ", " + txn.quote(value2) + ");"
            );
        }

        txn.commit();

        PG_pool->release(connection);
    }

    void insert(int key, int value1, int value2) {
        users_bucket[key].insert({value1, value2});
    }
};



#include <iostream>
#include <filesystem>
#include <string>

bool clear_folder(std::string folderPath);

#include <vector>
#include <algorithm>
#include <numeric>
#include <random>
#include <stdexcept>
template <typename T>
T random_choice(const std::vector<T>& vec) {
    if (vec.empty()) {
        throw std::out_of_range("Cannot choose from an empty vector");
    }
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dis(0, vec.size() - 1);
    return vec[dis(gen)];
}


std::vector<SpatialBounds> generateMultipleSubBounds(
    const SpatialBounds& bounds,
    float x_selectivity =  0.5, 
    float y_selectivity= 0.5, 
    float z_selectivity = 0.5,   
    int num_sub_bounds=5);
std::vector<SpatialBounds> generateRandomMultipleSubBounds(const SpatialBounds &bounds, float selectivity_xy= 5000,float selectivity_z = 10,  int num_sub_bounds = 5);

std::vector<std::pair<float, float>> generateRandomTimeRanges(float start_time, float end_time, float duration, size_t num_ranges);

double trimmed_mean(const std::vector<double>& data, size_t k);

#endif