#ifndef DB_STRUCTURE_H
#define DB_STRUCTURE_H
#include "DSTdata.h"
#include "OctreeNode.h"

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <filesystem>

namespace fs = std::filesystem;

class BinaryKVStorage {
private:
    fs::path base_dir;

    void ensure_directory_exists(const fs::path& dir) {
        if (!fs::exists(dir)) {
            fs::create_directories(dir);
        }
    }

    fs::path get_file_path(const std::string& key) const {
        return base_dir / (key + ".bin");
    }

public:
    explicit BinaryKVStorage(const std::string& base_path) 
        : base_dir(base_path) {
        ensure_directory_exists(base_dir);
    }

    template<typename T>
    bool write(const std::string& key, const std::vector<T>& data) {
        fs::path file_path = get_file_path(key);
        
        std::ofstream out(file_path, std::ios::binary);
        if (!out.is_open()) {
            return false;
        }

        out.write(reinterpret_cast<const char*>(data.data()), 
                    data.size() * sizeof(T));
        
        return out.good();
    }
    template<typename T>
    std::vector<T> read(const std::string& key) {
        fs::path file_path = get_file_path(key);
        std::vector<T> result;

        std::ifstream in(file_path, std::ios::binary | std::ios::ate);
        if (!in.is_open()) {
            return result;
        }

        std::streamsize size = in.tellg();
        in.seekg(0, std::ios::beg);

        size_t count = size / sizeof(T);
        if (count == 0) {
            return result;
        }

        result.resize(count);
        in.read(reinterpret_cast<char*>(result.data()), size);
        
        return result;
    }

    bool exists(const std::string& key) const {
        return fs::exists(get_file_path(key));
    }

    bool remove(const std::string& key) {
        
        return fs::remove(get_file_path(key));
    }
};

static std::atomic<pqxx::oid> global_loid(1000);
struct DBOctreeNode {
    SpatialBounds bound;                             
    int children[8] = {-1,-1,-1,-1,-1,-1,-1,-1,};     
    int id;
    int oc_id;
    int kd_id;
    bool is_leaf;
};


 void split_data(int id,std::vector<DBOctreeNode> &nodes, std::vector<SpatioTemporalData> &data,std::unordered_map<int,std::vector<SpatioTemporalData>> &result);


struct DBKdtreeNode {
    SpatioTemporalData point;                            
    int id = -1;
    int left_child = -1;
    int right_child = -1;
    uint8_t division_axis = -1;
};



bool check_kdtree(int id, std::vector<DBKdtreeNode> &kdnodes);


 std::vector<DBKdtreeNode> buildKdTree(std::vector<SpatioTemporalData>& points);
 void get_leaf_nodes(std::vector<DBOctreeNode> &nodes, std::vector<DBOctreeNode> &result);

 void join_octree(std::vector<DBOctreeNode>& chunk_tree,int chunk_size,DBOctreeNode &leaf_node,std::vector<DBOctreeNode>& oc_tree);

void get_leaves_octree(int input_id, std::vector<DBOctreeNode> &nodes,std::vector<DBOctreeNode> &leaves);

void range_qurey_octree(SpatialBounds &bound,std::vector<DBOctreeNode> &nodes,std::vector<DBOctreeNode> &leaves);

void range_qurey_octree(SpatialPoint &center, float radius,std::vector<DBOctreeNode> &nodes,std::vector<DBOctreeNode> &leaves);

 bool validateConversion(const OctreeNode* originalNode, const std::vector<DBOctreeNode>& dbNodes, int dbIndex);
 void getAllNodes(OctreeNode* node, std::vector< OctreeNode*>& nodes);

 std::vector<DBOctreeNode> convertOctreeToDB(OctreeNode* root,int chunk_id=-1);



class LargeObjectCleaner {
public:
    static void clearAllLargeObjects() {
        const char* script = "cd db_scripts && ./clean_blog.sh";
        int result = std::system(script);
    }
};

 class OctreeNodeManager {
public:
    static void clearTable();

    static void writeOctreeNodesToDatabase(int key, const std::vector<DBOctreeNode>& dbNodes);

    static std::vector<DBOctreeNode> loadOctreeNodesFromDatabase(int key);

    static std::unordered_map<int, std::vector<DBOctreeNode>> loadAllOctreeNodesFromDatabase();

private:
    OctreeNodeManager() = delete;
};

struct pair_hash {
    template <typename T1, typename T2>
    std::size_t operator()(const std::pair<T1, T2>& pair) const {
        std::size_t h1 = std::hash<T1>{}(pair.first);
        std::size_t h2 = std::hash<T2>{}(pair.second);
        return h1 ^ (h2 << 1);
    }
};

class KdTreeNodeManager {
public:
    static void clearTable();

    static void writeKdTreeNodesToDatabase(int key1, int key2, const std::vector<DBKdtreeNode>& dbNodes);
    static void updateKdTreeNodesInDatabase(int key1, int key2, const std::vector<DBKdtreeNode>& updatedNodes);

    static std::vector<DBKdtreeNode> loadKdTreeNodesFromDatabase(int key1, int key2);

    static std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> loadAllKdTreeNodes();

    static std::unordered_map<int, std::vector<DBKdtreeNode>> loadKdTreeNodesFromDatabase(int key1);
    static std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> loadKdTreeNodesFromDatabase(const std::vector<std::pair<int, int>>& keyPairs);

private:
    KdTreeNodeManager() = delete;
};


pqxx::binarystring serialize_leaf_userid(const std::unordered_map<int, std::vector<int>>& data);
std::unordered_map<int, std::vector<int>> deserialize_leaf_userid(const pqxx::binarystring& bin_data);

class OriginalDataManager {
public:
    static BinaryKVStorage bs;
    static void clearTable();
    static void writeOriginalDataToDatabase(int key1, int key2, const std::vector<SpatioTemporalData>& data);
    static void updateOriginalDataInDatabase(int key1, int key2, const std::vector<SpatioTemporalData>& newData);
    static std::vector<SpatioTemporalData> loadOriginalDataFromDatabase(int key1, int key2);
    static std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> loadAllOriginalData();
    static std::int64_t size();
    static std::unordered_map<int, std::vector<SpatioTemporalData>> loadOriginalDataFromDatabase(int key1);
    static void createIndex();
    static std::vector<std::pair<int, int>> loadAllKeysFromDatabase();
private:
    OriginalDataManager() = delete;
};


std::vector<DBOctreeNode> load_chunk_octree();


class TrajectoryManager {
public:
    static void clearTable();
    static void writeTrajectoryToDatabase(int id, const std::vector<SpatioTemporalData>& points);
    static void bulkInsertTrajectories(const std::unordered_map<int, std::vector<SpatioTemporalData>>& trajectoryMap);
    static Trajectory loadTrajectoryFromDatabase(int id);
      static std::unordered_map<int, Trajectory> loadTrajectoriesFromDatabase(const std::vector<int>& ids);
    static std::unordered_map<int, Trajectory> loadAllTrajectoriesFromDatabase();
    static std::vector<int> getAllTrajectoryIdsFromDatabase();
};


class DatabaseMap {
public:
    static void initialize();
    static bool in(const std::string& key);
    static std::string get(const std::string& key);
    static size_t set(const std::string& key, const std::string& value);
    static size_t insert(const std::string& key, const std::string& value);
    static size_t erase(const std::string& key);
};


class TrajectoryMetricIndex {
public:
    static void initialize();
    static void refresh(const std::unordered_map<int, nlohmann::json>& data);
    static std::unordered_map<int, nlohmann::json> getAll();
};


class UserDataManager {
private:
    static constexpr const char* TABLE_NAME = "data_user";

public:
    static void clearTable();
    static void writeDataToDatabase(int key, const std::vector<SpatioTemporalData>& data);
    static std::vector<std::vector<SpatioTemporalData>> loadDataFromDatabase(
        int key);
};

class MeshConnectionManager {
private:
    static constexpr const char* TABLE_NAME = "mesh_connections_table";

public:
    static void clearTable() {
        auto connection = PG_pool->acquire();
        pqxx::connection& C = *connection;

        pqxx::work txn(C);

        txn.exec0("DROP TABLE IF EXISTS " + std::string(TABLE_NAME) + ";");


        txn.exec0(
            "CREATE TABLE " + std::string(TABLE_NAME) + " ("
            "key INT, "
            "data BYTEA);"
        );

        txn.commit();

        PG_pool->release(connection);
    }

    static void writeDataToDatabase(int key, const std::vector<std::vector<int32_t>>& connections) {
        auto connection = PG_pool->acquire();
        pqxx::connection& C = *connection;

        pqxx::work txn(C);

        std::string serialized_data = serialize(connections);
        pqxx::binarystring binary_string(serialized_data.data(), serialized_data.size());

        txn.exec0(
            "INSERT INTO " +std::string(TABLE_NAME) + " (key, data) VALUES (" + txn.quote(key) + ", " + txn.quote(binary_string) + ");"
        );

        txn.commit();

        PG_pool->release(connection);
    }

    static std::vector<std::vector<int32_t>> loadDataFromDatabase(int key, double& db_time) {
        std::vector<std::vector<int32_t>> connections;

        auto connection = PG_pool->acquire();
        pqxx::connection& C = *connection;

        pqxx::nontransaction txn(C);

        TimerClock tc;
        pqxx::result db_result = txn.exec(
            "SELECT data FROM " + std::string(TABLE_NAME) + " WHERE key = " + txn.quote(key) + ";"
        );
        db_time = tc.milliSec();

        if (!db_result.empty()) {
            pqxx::binarystring bin(db_result[0][0]);

            std::string serialized_data(reinterpret_cast<const char*>(bin.data()), bin.size());
            connections = deserialize(serialized_data);
        } else {
            throw StringException("Connections load empty for key " + std::to_string(key));
        }

        txn.commit();

        PG_pool->release(connection);
        return connections;
    }

private:
    static std::string serialize(const std::vector<std::vector<int32_t>>& connections) {
        json j = connections;
        return j.dump();
    }

    static std::vector<std::vector<int32_t>> deserialize(const std::string& json_str) {
        json j = json::parse(json_str);
        return j.get<std::vector<std::vector<int32_t>>>();
    }
};

#endif