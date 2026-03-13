
#include "DB_structure.h"



 std::vector<DBKdtreeNode> buildKdTree(std::vector<SpatioTemporalData>& points) {
    std::vector<DBKdtreeNode> nodes(points.size());
    int kdtree_id_step = 0;
    auto findDivisionAxis = [](std::vector<SpatioTemporalData>& pts, int start, int end) -> uint8_t {
        float min_x = pts[start].x, max_x = pts[start].x;
        float min_y = pts[start].y, max_y = pts[start].y;
        float min_z = pts[start].z, max_z = pts[start].z;

        for (int i = start; i < end; ++i) {
            min_x = std::min(min_x, pts[i].x);
            max_x = std::max(max_x, pts[i].x);
            min_y = std::min(min_y, pts[i].y);
            max_y = std::max(max_y, pts[i].y);
            min_z = std::min(min_z, pts[i].z);
            max_z = std::max(max_z, pts[i].z);
        }

        float range_x = max_x - min_x;
        float range_y = max_y - min_y;
        float range_z = max_z - min_z;

        if (range_x >= range_y && range_x >= range_z) return 0; 
        if (range_y >= range_x && range_y >= range_z) return 1; 
        return 2; 
    };
    std::function<int(int, int, int)> build = [&](int start, int end, int depth) -> int {
        if (start >= end) {
            throw StringException("此时已经判断过无数据的情况了，这里不应该出现");
        }

        uint8_t axis = findDivisionAxis(points, start, end);
        int mid = start + (end - start) / 2;

        std::nth_element(points.begin() + start, points.begin() + mid + 1, points.begin() + end, 
            [axis](const SpatioTemporalData& a, const SpatioTemporalData& b) {
                return (axis == 0 ? a.x : (axis == 1 ? a.y : a.z)) < 
                       (axis == 0 ? b.x : (axis == 1 ? b.y : b.z));
            });

        DBKdtreeNode node = { points[mid], -1, -1, -1, axis };
        if(start < mid){
            node.left_child = build(start, mid, depth + 1);
        }
        if(mid + 1 < end){
            node.right_child = build(mid + 1, end, depth + 1);
        }
        node.id = kdtree_id_step++;
        nodes[node.id] = node;
        return node.id;
    };
    build(0, points.size(), 0);
    return nodes;
}


 void split_data(int id,std::vector<DBOctreeNode> &nodes, std::vector<SpatioTemporalData> &data,std::unordered_map<int,std::vector<SpatioTemporalData>> &result) {
    auto &node = nodes[id];
    if(node.is_leaf){
        result[node.id] = std::move(data);
        return;
    }
    auto center = node.bound.getCenter();
    std::vector<SpatioTemporalData> sub_data[8];
    for(auto &point:data){
        uint64_t childIndex = 0;
        if (point.x < center.x){childIndex |= 0;} 
        else{childIndex |= 1;}
        if (point.y < center.y) {childIndex |= 0;}
        else{childIndex |= 2;}
        if (point.z < center.z) {childIndex |= 0;}
        else{childIndex |= 4;}
        sub_data[childIndex].push_back(point);
    }
    for(int i = 0;i<8;++i){
        if(node.children[i] == -1){
            if(sub_data[i].size() > 0){
                std::cerr<<"这里出现的原因是采样点没有，但是原始数据有"<<std::endl;
            }
            continue;
        }
        split_data(node.children[i],nodes,sub_data[i],result);
    }
}

 void get_leaf_nodes(std::vector<DBOctreeNode> &nodes, std::vector<DBOctreeNode> &result) {
    std::queue<int> q;
    q.push(0);
    while (!q.empty()) {
        int current_id = q.front();
        q.pop();
        auto &node = nodes[current_id];
        if (node.is_leaf) {
            result.push_back(node);
        }
        for (int i = 0; i < 8; ++i) {
            if (node.children[i] != -1) {
                q.push(node.children[i]);
            }
        }
    }
}

 void join_octree(std::vector<DBOctreeNode>& chunk_tree,int chunk_size,DBOctreeNode &leaf_node,std::vector<DBOctreeNode>& oc_tree){
    if(chunk_tree.size() == 1){
        chunk_tree = std::move(oc_tree);
    }
    if(oc_tree.empty())
    {
        return;
    }
    int old_size = chunk_tree.size();
    for(auto &i:oc_tree){
        i.id += old_size;
        for(int ii = 0;ii<8;ii++){
            if(i.children[ii] != -1){
                i.children[ii] += old_size;
            }
        }
    }
    int find_count = 0;
    for(int i = 0;i<chunk_size;++i){
        DBOctreeNode &inner_chunk = chunk_tree[i];
        if(!inner_chunk.is_leaf){
            for(int ii = 0;ii<8;++ii){
                if(inner_chunk.children[ii] == leaf_node.id){
                    inner_chunk.children[ii] = oc_tree.front().id;
                    ++find_count;
                }
            }
        }
    }
    for(auto &i:oc_tree){
        chunk_tree.push_back(i);
    }
    if(find_count != 1){
        puts("合并八叉树出现错误");
    }
}

 bool validateConversion(const OctreeNode* originalNode, const std::vector<DBOctreeNode>& dbNodes, int dbIndex) {
    if (!originalNode && dbIndex == -1) return true;
    if (!originalNode || dbIndex == -1) return false;
    const DBOctreeNode& dbNode = dbNodes[dbIndex];

    // Check basic properties
    if (dbNode.id != originalNode->id ||
        dbNode.is_leaf != originalNode->is_leaf) {
        return false;
    }

    // Check children
    for (int i = 0; i < 8; ++i) {
        if (!validateConversion(originalNode->children[i], dbNodes, dbNode.children[i])) {
            return false;
        }
    }

    return true;
}

 void getAllNodes(OctreeNode* node, std::vector< OctreeNode*>& nodes) {
    if (!node) return;
    nodes.push_back(node); // Add current node to the list
    for (int i = 0; i < 8; ++i) {
        getAllNodes(node->children[i], nodes); // Recursively add children
    }
}

 std::vector<DBOctreeNode> convertOctreeToDB(OctreeNode* root,int chunk_id) {
    std::vector<OctreeNode*> all_nodes;
    getAllNodes(root,all_nodes);
    std::vector<DBOctreeNode> dbNodes;
    dbNodes.resize(all_nodes.size());
    for(auto node:all_nodes){
        DBOctreeNode dbNode;
        dbNode.bound.min.x = node->bound.min.x;
        dbNode.bound.min.y = node->bound.min.y;
        dbNode.bound.min.z = node->bound.min.z;
        dbNode.bound.max.x = node->bound.max.x;
        dbNode.bound.max.y = node->bound.max.y;
        dbNode.bound.max.z = node->bound.max.z;
        dbNode.id = node->id;
        dbNode.is_leaf = node->is_leaf;
        if(dbNode.is_leaf){
            dbNode.oc_id = chunk_id;
            dbNode.kd_id = node->id;
        }
        for(int i = 0;i<8;++i){
            if(node->children[i] != nullptr){
                dbNode.children[i] = node->children[i]->id;
            }
        }
        dbNodes[dbNode.id] = dbNode;
    }
    return dbNodes;
}


void OctreeNodeManager::clearTable() {
    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

    try {
        pqxx::work txn(C);

        txn.exec0(
            "CREATE TABLE IF NOT EXISTS all_octree_table ("
            "key INT PRIMARY KEY, "
            "data BYTEA);"
        );

        txn.exec0("TRUNCATE TABLE all_octree_table;");

        txn.commit();
    } catch (const std::exception &e) {
        std::cerr << "Error clearing table: " << e.what() << std::endl;
    }

    PG_pool->release(connection);
}

void OctreeNodeManager::writeOctreeNodesToDatabase(int key, const std::vector<DBOctreeNode>& dbNodes) {
    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

        pqxx::work txn(C);

        pqxx::binarystring binary_string(reinterpret_cast<const char*>(dbNodes.data()), dbNodes.size() * sizeof(DBOctreeNode));
        txn.exec0(
            "INSERT INTO all_octree_table (key, data) VALUES (" + txn.quote(key) + ", " + txn.quote(binary_string) + ");"
        );

        txn.commit();

    PG_pool->release(connection);
}

std::vector<DBOctreeNode> OctreeNodeManager::loadOctreeNodesFromDatabase(int key) {
    std::vector<DBOctreeNode> dbNodes;

    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

        pqxx::nontransaction txn(C);

        pqxx::result db_result = txn.exec("SELECT data FROM all_octree_table WHERE key = " + txn.quote(key) + ";");

        if (!db_result.empty()) {
            pqxx::binarystring bin(db_result[0][0]);
            int num_nodes = bin.size() / sizeof(DBOctreeNode);
            const DBOctreeNode* buffer = reinterpret_cast<const DBOctreeNode*>(bin.data());

            size_t node_size = sizeof(DBOctreeNode);
            size_t total_size = bin.size();

            if (total_size % node_size != 0) {
                std::cerr << "Error: The binary data size does not match the expected size for DBOctreeNode." << std::endl;
                return dbNodes;
            }

            dbNodes.resize(num_nodes);
            std::memcpy(dbNodes.data(), bin.data(), total_size);
        } else {
            throw StringException("Octree load key empty");
        }
        txn.commit();
    PG_pool->release(connection);
    return dbNodes;
}


std::unordered_map<int, std::vector<DBOctreeNode>> OctreeNodeManager::loadAllOctreeNodesFromDatabase() {
    std::unordered_map<int, std::vector<DBOctreeNode>> nodeMap;

    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

    pqxx::nontransaction txn(C);

    pqxx::result db_result = txn.exec("SELECT key, data FROM all_octree_table;");
    
    txn.commit();
    PG_pool->release(connection);
    for (const auto &row : db_result) {
        int key = row[0].as<int>();
        if(nodeMap.find(key) == nodeMap.end()){
            nodeMap[key] = {};
        }
    }
    auto sub_tasks = split<std::int64_t>(0,db_result.size(),thread_pool_size);
    auto do_task = [&](std::int64_t begin,std::int64_t end){
        for(std::int64_t i = begin;i<end;++i){
            auto const &row = db_result[i];
            int key = row[0].as<int>();

            pqxx::binarystring bin(row[1]);
            size_t total_size = bin.size();
            size_t node_size = sizeof(DBOctreeNode);

            if (total_size % node_size != 0) {
                std::cerr << "Error: The binary data size does not match the expected size for DBOctreeNode. Key: " << key << std::endl;
                continue;
            }
            int num_nodes = total_size / node_size;
            const DBOctreeNode* buffer = reinterpret_cast<const DBOctreeNode*>(bin.data());
            nodeMap[key].assign(buffer, buffer + num_nodes);
        }
    };
    for(auto task:sub_tasks){
        thread_pool.post_task(
            [&,task](){
                do_task(task.first,task.second);
            }
        );
    }
    thread_pool.wait_for_all_tasks();




    return nodeMap;
}


void KdTreeNodeManager::clearTable() {
    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

        pqxx::work txn(C);

        txn.exec0(
            "CREATE TABLE IF NOT EXISTS all_kdtree ("
            "key1 INT, "
            "key2 INT, "
            "data BYTEA, "
            "PRIMARY KEY (key1, key2));"
        );

        txn.exec0("TRUNCATE TABLE all_kdtree;");

        txn.commit();


    PG_pool->release(connection);
}

void KdTreeNodeManager::writeKdTreeNodesToDatabase(int key1, int key2, const std::vector<DBKdtreeNode>& dbNodes) {
    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

  
        pqxx::work txn(C);

        pqxx::binarystring binary_string(reinterpret_cast<const char*>(dbNodes.data()), dbNodes.size() * sizeof(DBKdtreeNode));

        txn.exec0(
            "INSERT INTO all_kdtree (key1, key2, data) VALUES (" + txn.quote(key1) + ", " + txn.quote(key2) + ", " + txn.quote(binary_string) + ");"
        );

        txn.commit();

    PG_pool->release(connection);
}

void KdTreeNodeManager::updateKdTreeNodesInDatabase(int key1, int key2, const std::vector<DBKdtreeNode>& updatedNodes) {
     auto connection = PG_pool->acquire();  // Acquire connection from pool
     pqxx::connection& C = *connection;

     try {
         pqxx::work txn(C);

         // Serialize the updated nodes to binary
         pqxx::binarystring binary_data(reinterpret_cast<const char*>(updatedNodes.data()),
                                     updatedNodes.size() * sizeof(DBKdtreeNode));

         // Check if record exists first
         pqxx::result res = txn.exec_params(
             "SELECT 1 FROM all_kdtree WHERE key1 = $1 AND key2 = $2",
             key1,
             key2
         );

         if (res.empty()) {
             txn.exec_params(
                "INSERT INTO all_kdtree (key1, key2, data) VALUES ($1, $2, $3) "
                "ON CONFLICT (key1, key2) DO UPDATE SET data = $3",
                key1,
                key2,
                binary_data
            );
         } else {
             // Update existing record
             txn.exec_params(
                 "UPDATE all_kdtree SET data = $3 "
                 "WHERE key1 = $1 AND key2 = $2",
                 key1,
                 key2,
                 binary_data
             );
         }

         txn.commit();
     } catch (const std::exception& e) {
         // Rollback happens automatically when work goes out of scope
         PG_pool->release(connection);
         throw;  // Re-throw the exception
     }

     PG_pool->release(connection);
 }


std::vector<DBKdtreeNode> KdTreeNodeManager::loadKdTreeNodesFromDatabase(int key1, int key2) {
    std::vector<DBKdtreeNode> dbNodes;

    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

    pqxx::nontransaction txn(C);

    pqxx::result db_result = txn.exec(
        "SELECT data FROM all_kdtree WHERE key1 = " + txn.quote(key1) + " AND key2 = " + txn.quote(key2) + ";"
    );

    if (!db_result.empty()) {
        pqxx::binarystring bin(db_result[0][0]);
        size_t node_size = sizeof(DBKdtreeNode);
        size_t total_size = bin.size();

        if (total_size % node_size != 0) {
            std::cerr << "Error: The binary data size does not match the expected size for DBKdtreeNode." << std::endl;
            return dbNodes;
        }

        int num_nodes = total_size / node_size;
        const DBKdtreeNode* buffer = reinterpret_cast<const DBKdtreeNode*>(bin.data());
        dbNodes.assign(buffer,buffer+num_nodes);
    } else {
        throw StringException("Kdtree load two key empty");
    }
    txn.commit();
    PG_pool->release(connection);
    return dbNodes;
}

std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> KdTreeNodeManager::loadKdTreeNodesFromDatabase(
    const std::vector<std::pair<int, int>>& keyPairs) {

    std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> keyPairNodeMap;

    if (keyPairs.empty()) {
        throw StringException("Key pairs list is empty");
    }

    // Define batch size
    const size_t batch_size = 1000;  // Adjust this number based on your system's limits
    size_t total_batches = (keyPairs.size() + batch_size - 1) / batch_size;

    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::nontransaction txn(C);

    for (size_t batch_idx = 0; batch_idx < total_batches; ++batch_idx) {
        // Prepare the current batch
        size_t start_idx = batch_idx * batch_size;
        size_t end_idx = std::min((batch_idx + 1) * batch_size, keyPairs.size());
        std::string inClause;
        for (size_t i = start_idx; i < end_idx; ++i) {
            const auto& keyPair = keyPairs[i];
            inClause += "(" + txn.quote(keyPair.first) + "," + txn.quote(keyPair.second) + "),";
        }
        inClause.pop_back();

        // Execute query for the current batch
        pqxx::result db_result = txn.exec(
            "SELECT key1, key2, data FROM all_kdtree WHERE (key1, key2) IN (" + inClause + ");"
        );

        if (!db_result.empty()) {
            for (const auto& row : db_result) {
                int key1 = row[0].as<int>();
                int key2 = row[1].as<int>();

                pqxx::binarystring bin(row[2]);
                size_t node_size = sizeof(DBKdtreeNode);
                size_t total_size = bin.size();

                if (total_size % node_size != 0) {
                    std::cerr << "Error: The binary data size does not match the expected size for DBKdtreeNode." << std::endl;
                    continue;
                }

                int num_nodes = total_size / node_size;
                const DBKdtreeNode* buffer = reinterpret_cast<const DBKdtreeNode*>(bin.data());

                std::vector<DBKdtreeNode> dbNodes(num_nodes);
                std::memcpy(dbNodes.data(), bin.data(), total_size);

                keyPairNodeMap[key1][key2] = std::move(dbNodes);
            }
        } else {
            std::cerr << "Warning: No data found for the given key pairs in batch " << batch_idx + 1 << std::endl;
        }
    }

    txn.commit();
    PG_pool->release(connection);
    return keyPairNodeMap;
}


std::unordered_map<int, std::vector<DBKdtreeNode>> KdTreeNodeManager::loadKdTreeNodesFromDatabase(int key1) {
    std::unordered_map<int, std::vector<DBKdtreeNode>> key2NodeMap;

    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

    pqxx::nontransaction txn(C);

    pqxx::result db_result = txn.exec(
        "SELECT key2, data FROM all_kdtree WHERE key1 = " + txn.quote(key1) + ";"
    );
    if (!db_result.empty()) {
        for (const auto &row : db_result) {
            int key2 = row[0].as<int>();
            key2NodeMap[key2] = {};
        }
        auto splited_task = split<std::int64_t>(0,db_result.size(),thread_pool_size);
        for(auto sub_task:splited_task){
            thread_pool.post_task([begin = sub_task.first,end = sub_task.second,&db_result,&key2NodeMap](){
                for(std::int64_t i = begin;i<end;++i){
                    auto const &row = db_result[i];
                    int key2 = row[0].as<int>();
                    pqxx::binarystring bin(row[1]);
                    size_t node_size = sizeof(DBKdtreeNode);
                    size_t total_size = bin.size();

                    if (total_size % node_size != 0) {
                        std::cerr << "Error: The binary data size does not match the expected size for DBKdtreeNode." << std::endl;
                        continue;
                    }
                    int num_nodes = total_size / node_size;
                    const DBKdtreeNode* buffer = reinterpret_cast<const DBKdtreeNode*>(bin.data());
                    key2NodeMap[key2].assign(buffer,buffer+num_nodes);
                }
            });
        }
        thread_pool.wait_for_all_tasks();
        





    } else {
        throw StringException("Kdtree load one key empty");
    }
    txn.commit();
    PG_pool->release(connection);
    return key2NodeMap;
}

#include <unordered_map>
#include <vector>
#include <future>
#include <mutex>

std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> KdTreeNodeManager::loadAllKdTreeNodes() {
    std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> all_kd_nodes;
    long long size_count = 0;

        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::nontransaction txn(C);

        pqxx::result db_result = txn.exec("SELECT key1, key2, data FROM all_kdtree;");

        for (const auto &row : db_result) {
            int key1 = row[0].as<int>();
            int key2 = row[1].as<int>();
            pqxx::binarystring bin(row[2]);
            size_t node_size = sizeof(DBKdtreeNode);
            size_t total_size = bin.size();
            int num_nodes = total_size / node_size;
            const DBKdtreeNode* buffer = reinterpret_cast<const DBKdtreeNode*>(bin.data());

            std::vector<DBKdtreeNode> nodes(num_nodes);
            size_count += nodes.size();
            std::memcpy(nodes.data(), bin.data(), total_size);
            all_kd_nodes[key1][key2] = std::move(nodes);
            
        }
    std::cout <<"all_kd_nodes size_count:"<<size_count<< std::endl;
    txn.commit();
        PG_pool->release(connection);
    return all_kd_nodes;
}


pqxx::binarystring serialize_leaf_userid(const std::unordered_map<int, std::vector<int>>& data) {
    size_t total_size = 0;
    for (const auto& p : data) {
        total_size += sizeof(p.first);
        total_size += sizeof(uint64_t);
        total_size += p.second.size() * sizeof(int);
    }

    std::vector<char> buffer(total_size);
    size_t pos = 0;

    for (const auto& p : data) {
        std::memcpy(&buffer[pos], &p.first, sizeof(p.first));
        pos += sizeof(p.first);

        uint64_t vec_size = static_cast<uint64_t>(p.second.size());
        std::memcpy(&buffer[pos], &vec_size, sizeof(vec_size));
        pos += sizeof(vec_size);

        if (vec_size > 0) {
            std::memcpy(&buffer[pos], p.second.data(), vec_size * sizeof(int));
            pos += vec_size * sizeof(int);
        }
    }

    return pqxx::binarystring(std::string(buffer.begin(), buffer.end()));
}


std::unordered_map<int, std::vector<int>> deserialize_leaf_userid(const pqxx::binarystring& bin_data) {
    std::unordered_map<int, std::vector<int>> data;
    size_t pos = 0;

    while (pos < bin_data.size()) {
        if (bin_data.size() - pos < sizeof(int)) {
            throw std::runtime_error("Corrupted data: insufficient bytes for key");
        }

        int key;
        std::memcpy(&key, &bin_data[pos], sizeof(key));
        pos += sizeof(key);

        if (bin_data.size() - pos < sizeof(uint64_t)) {
            throw std::runtime_error("Corrupted data: insufficient bytes for vector size");
        }

        uint64_t vec_size;
        std::memcpy(&vec_size, &bin_data[pos], sizeof(vec_size));
        pos += sizeof(vec_size);

        if (bin_data.size() - pos < vec_size * sizeof(int)) {
            throw std::runtime_error("Corrupted data: insufficient bytes for vector data");
        }

        std::vector<int> values(vec_size);
        if (vec_size > 0) {
            std::memcpy(values.data(), &bin_data[pos], vec_size * sizeof(int));
            pos += vec_size * sizeof(int);
        }

        data.emplace(key, std::move(values));
    }

    return data;
}



void OriginalDataManager::clearTable() {
    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

    pqxx::work txn(C);

    txn.exec0("DROP TABLE IF EXISTS original_data;");

    txn.exec0(
        "CREATE TABLE original_data ("
        "key1 INT, "
        "key2 INT, "
        "lo_oid OID, "
        "userid_ivf_index BYTEA"
        ");"
    );

    txn.commit();

    PG_pool->release(connection);
}



void OriginalDataManager::createIndex() {
    auto connection = PG_pool->acquire();  
    pqxx::connection &C = *connection;

    pqxx::work txn(C); 
    txn.exec0("DROP INDEX IF EXISTS original_data_idx;");
    txn.exec0(
        "ALTER TABLE original_data ADD CONSTRAINT original_data_pk PRIMARY KEY (key1, key2);"
    );

    txn.commit();  

    PG_pool->release(connection);
}

void OriginalDataManager::writeOriginalDataToDatabase(int key1, int key2, const std::vector<SpatioTemporalData>& data) {
    bs.write<SpatioTemporalData>("raw_data_"+std::to_string(key1)+"_"+std::to_string(key2),data);
    return;
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);
    pqxx::oid oid = global_loid.fetch_add(1);
    txn.exec_params("SELECT lo_create($1);", oid);
    {
        pqxx::largeobjectaccess lo_access(txn, oid, std::ios_base::out);
        lo_access.write(reinterpret_cast<const char*>(data.data()), data.size() * sizeof(SpatioTemporalData));
    }

    txn.exec_params(
        "INSERT INTO original_data (key1, key2, lo_oid) VALUES ($1, $2, $3);",
        key1,
        key2,
        oid
    );

    txn.commit();
    PG_pool->release(connection);
}

void OriginalDataManager::updateOriginalDataInDatabase(int key1, int key2, const std::vector<SpatioTemporalData>& newData) {
    bs.write<SpatioTemporalData>("raw_data_"+std::to_string(key1)+"_"+std::to_string(key2),newData);
    return;
     auto connection = PG_pool->acquire();  // Acquire connection from pool
     pqxx::connection& C = *connection;
     pqxx::work txn(C);

     // First check if the record exists
     pqxx::result res = txn.exec_params(
         "SELECT lo_oid FROM original_data WHERE key1 = $1 AND key2 = $2;",
         key1,
         key2
     );
     pqxx::oid oid;
     if (res.empty()) {
        oid = global_loid.fetch_add(1);
     }else{
        oid = res[0][0].as<pqxx::oid>();
     }

     // Get the existing OID

     // Update the large object
     {
         pqxx::largeobjectaccess lo_access(txn, oid, std::ios_base::out | std::ios_base::trunc);
         lo_access.write(reinterpret_cast<const char*>(newData.data()), newData.size() * sizeof(SpatioTemporalData));
     }

     txn.commit();  // Commit transaction
     PG_pool->release(connection);  // Release connection
 }




BinaryKVStorage OriginalDataManager::bs("/home/cache/original");

std::vector<SpatioTemporalData> OriginalDataManager::loadOriginalDataFromDatabase(int key1, int key2) {
    return bs.read<SpatioTemporalData>("raw_data_"+std::to_string(key1)+"_"+std::to_string(key2));
    std::vector<SpatioTemporalData> data;
    auto connection = PG_pool->acquire(); 
    pqxx::connection& C = *connection;
    pqxx::work txn(C);
    pqxx::result result = txn.exec_params(
        "SELECT lo_oid FROM original_data WHERE key1 = $1 AND key2 = $2;",
        key1,
        key2
    );
    txn.commit();
    if (result.empty()) {
        return std::vector<SpatioTemporalData>();
        throw std::runtime_error("No data found for the specified keys.");
    }
    pqxx::oid oid = result[0]["lo_oid"].as<pqxx::oid>();
    pqxx::work txn1(C);
    std::vector<SpatioTemporalData> tempData;
    {
        pqxx::largeobjectaccess lo_access(txn1, oid, std::ios_base::in);
        lo_access.seek(0, std::ios_base::end); 
        std::streamoff size = lo_access.tell();
        lo_access.seek(0, std::ios_base::beg);

        if (size % sizeof(SpatioTemporalData) != 0) {
            throw std::runtime_error("Invalid data size for SpatioTemporalData.");
        }
        tempData.resize(size / sizeof(SpatioTemporalData));
        lo_access.read(reinterpret_cast<char*>(tempData.data()), size);
    }
    txn1.commit();
    PG_pool->release(connection);
    return tempData;
}

std::vector<std::pair<int, int>> OriginalDataManager::loadAllKeysFromDatabase() {
    std::vector<std::pair<int, int>> all_keys;
    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;
    pqxx::nontransaction txn(C);

    pqxx::result keys_result = txn.exec(
        "SELECT DISTINCT key1, key2 FROM original_data;"
    );

    for (const auto& row : keys_result) {
        int key1 = row[0].as<int>();
        int key2 = row[1].as<int>();

        all_keys.push_back(std::make_pair(key1, key2));
    }

    txn.commit();
    PG_pool->release(connection);

    return all_keys;
}

std::int64_t OriginalDataManager::size() {
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::nontransaction txn(C);

        pqxx::result db_result = txn.exec("SELECT SUM(pg_column_size(data)) AS total_size FROM original_data;");

        std::int64_t total_size = 0;

        if (!db_result.empty()) {
            const auto &row = db_result[0];
            if (!row["total_size"].is_null()) {
                total_size = row["total_size"].as<std::int64_t>();
            }
        }

        std::cout << "Total size of data field: " << total_size << " bytes." << std::endl;

        txn.commit();
        PG_pool->release(connection);

        return total_size/sizeof(SpatioTemporalData);
    }

std::unordered_map<int, std::vector<SpatioTemporalData>> OriginalDataManager::loadOriginalDataFromDatabase(int key1) {
    std::unordered_map<int, std::vector<SpatioTemporalData>> key2DataMap;
    key2DataMap.reserve(3000);

    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

    pqxx::nontransaction txn(C);

    TimerClock tc;
    pqxx::result db_result = txn.exec(
        "SELECT key2, data FROM original_data WHERE key1 = " + txn.quote(key1) + ";"
    );
    std::cout <<"query DB data time:"<<tc.milliSec()<<"ms"<< std::endl;

    if (!db_result.empty()) {
        for (const auto &row : db_result) {
            int key2 = row[0].as<int>();

            pqxx::binarystring bin(row[1]);
            size_t data_size = sizeof(SpatioTemporalData);
            size_t total_size = bin.size();

            if (total_size % data_size != 0) {
                std::cerr << "Error: The binary data size does not match the expected size for SpatioTemporalData." << std::endl;
                continue;
            }

            int num_data = total_size / data_size;
            const SpatioTemporalData* buffer = reinterpret_cast<const SpatioTemporalData*>(bin.data());

            std::vector<SpatioTemporalData> data(num_data);
            std::memcpy(data.data(), bin.data(), total_size);

            key2DataMap[key2] = std::move(data);
        }
    } else {
        throw StringException("Original data load one key empty");
    }

    txn.commit();  
    PG_pool->release(connection);
    return key2DataMap;
}

std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> OriginalDataManager::loadAllOriginalData() {
    std::unordered_map<int, std::unordered_map<int, std::vector<SpatioTemporalData>>> all_data;
    long long size_count = 0;

    auto connection = PG_pool->acquire();
    pqxx::connection &C = *connection;

    pqxx::nontransaction txn(C);
    pqxx::result db_result = txn.exec("SELECT key1, key2, data FROM original_data;");
    txn.commit();  
    PG_pool->release(connection); 
    for (const auto &row : db_result) {
        int key1 = row[0].as<int>();
        int key2 = row[1].as<int>();
        pqxx::binarystring bin(row[2]);
        size_t data_size = sizeof(SpatioTemporalData);
        size_t total_size = bin.size();
        int num_data = total_size / data_size;
        const SpatioTemporalData* buffer = reinterpret_cast<const SpatioTemporalData*>(bin.data());

        std::vector<SpatioTemporalData> data(num_data);
        size_count += data.size();
        std::memcpy(data.data(), bin.data(), total_size);
        all_data[key1][key2] = std::move(data);
    }

    std::cout << "all_data size_count: " << size_count << std::endl;

    return all_data;
}

 
//     query << R"(
//         SELECT key1, key2, data, userid_ivf_index
//         FROM original_data
//             SELECT value1, value2
//             FROM user_buckets

void get_leaves_octree(int input_id, std::vector<DBOctreeNode> &nodes,std::vector<DBOctreeNode> &leaves){
    std::queue<int> node_ids;
    node_ids.push(input_id);
    while(!node_ids.empty()){
        auto node_id = node_ids.front();
        node_ids.pop();
        auto &node = nodes[node_id];
        if(node.is_leaf){
            leaves.push_back(node);
            continue;
        }
        for(int i = 0;i<8;++i){
            if(node.children[i]!=-1){
                node_ids.push(node.children[i]);
            }
        }
    }
}




void range_qurey_octree(SpatialBounds &bound,std::vector<DBOctreeNode> &nodes,std::vector<DBOctreeNode> &leaves){
    std::queue<int> node_ids;
    node_ids.push(0);
    while(!node_ids.empty()){
        auto node_id = node_ids.front();
        node_ids.pop();
        auto &node = nodes[node_id];
        if(node.bound.intersects(bound)){
            if(node.is_leaf){
                leaves.push_back(node);
                continue;
            }
            if(bound.contains(node.bound)){
                get_leaves_octree(node.id,nodes,leaves);
                continue;
            }
            for(int i = 0;i<8;++i){
                if(node.children[i]!=-1){
                    node_ids.push(node.children[i]);
                }
            }
        }
    }
}


void range_qurey_octree(SpatialPoint &center, float radius,std::vector<DBOctreeNode> &nodes,std::vector<DBOctreeNode> &leaves){
    std::queue<int> node_ids;
    node_ids.push(0);
    while(!node_ids.empty()){
        auto node_id = node_ids.front();
        node_ids.pop();
        auto &node = nodes[node_id];
        if(pointToBoundsDistance(center,node.bound) <= radius){
            if(node.is_leaf){
                leaves.push_back(node);
                continue;
            }
            if(pointToBoundsMaxDistance(center,node.bound)<=radius){
                get_leaves_octree(node.id,nodes,leaves);
                continue;
            }
            for(int i = 0;i<8;++i){
                if(node.children[i]!=-1){
                    node_ids.push(node.children[i]);
                }
            }
        }
    }
}

std::vector<DBOctreeNode> load_chunk_octree(){
    std::vector<DBOctreeNode> chunk_nodes = OctreeNodeManager::loadOctreeNodesFromDatabase(-1);
    int chunk_size = chunk_nodes.size();
    TimerClock tc;
    std::unordered_map<int, std::vector<DBOctreeNode>> octrees = OctreeNodeManager::loadAllOctreeNodesFromDatabase();
    std::cout <<"load time:"<<tc.second()<< std::endl;
    for(int i = 0;i<chunk_size;++i){
        auto &chunk_node = chunk_nodes[i];
        if(chunk_node.is_leaf){
            join_octree(chunk_nodes,chunk_size,chunk_node,octrees[chunk_node.id]);
        }
    }
    std::cout <<"all node size:"<<chunk_nodes.size()<< std::endl;
    return chunk_nodes;
}



bool check_kdtree(int id, std::vector<DBKdtreeNode> &kdnodes) {
    if (id == -1) {
        return true;
    }

    DBKdtreeNode &node = kdnodes[id];

    std::function<float(int, bool, int)> get_bound = [&](int axis, bool min_or_max, int id) -> float {
        if (id == -1) {
            return min_or_max ? std::numeric_limits<float>::max() : std::numeric_limits<float>::lowest();
        }

        DBKdtreeNode &node = kdnodes[id];
        float value = 0;

        if (axis == 0) {
            value = node.point.x;
        } else if (axis == 1) {
            value = node.point.y;
        } else {
            value = node.point.z;
        }

        if (node.left_child != -1) {
            auto temp = get_bound(axis, min_or_max, node.left_child);
            if (min_or_max) {
                value = std::min(value, temp);
            } else {
                value = std::max(value, temp);
            }
        }

        if (node.right_child != -1) {
            auto temp = get_bound(axis, min_or_max, node.right_child);
            if (min_or_max) {
                value = std::min(value, temp);
            } else {
                value = std::max(value, temp);
            }
        }

        return value;
    };

    float left_bound = get_bound(node.division_axis, false, node.left_child);
    float right_bound = get_bound(node.division_axis, true, node.right_child);

    if (node.division_axis == 0) {
        if (!(left_bound <= node.point.x && node.point.x <= right_bound)) {
            return false;
        }
    } else if (node.division_axis == 1) {
        if (!(left_bound <= node.point.y && node.point.y <= right_bound)) {
            return false;
        }
    } else {
        if (!(left_bound <= node.point.z && node.point.z <= right_bound)) {
            return false;
        }
    }

    if (!check_kdtree(node.left_child, kdnodes)) {
        return false;
    }
    if (!check_kdtree(node.right_child, kdnodes)) {
        return false;
    }

    return true;
}






void TrajectoryManager::clearTable() {
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::work txn(C);

        txn.exec0(
            "CREATE TABLE IF NOT EXISTS trajectory_table ("
            "id INT PRIMARY KEY, "
            "data BYTEA);"
        );

        txn.exec0("TRUNCATE TABLE trajectory_table;");

        txn.commit();

        PG_pool->release(connection);
    }

    void TrajectoryManager::writeTrajectoryToDatabase(int id, const std::vector<SpatioTemporalData>& points) {
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::work txn(C);

        pqxx::binarystring binary_string(reinterpret_cast<const char*>(points.data()), points.size() * sizeof(SpatioTemporalData));

        txn.exec0(
            "INSERT INTO trajectory_table (id, data) VALUES (" + txn.quote(id) + ", " + txn.quote(binary_string) + ") "
            "ON CONFLICT (id) DO UPDATE SET data = EXCLUDED.data;"
        );

        txn.commit();
        PG_pool->release(connection);
    }

    void TrajectoryManager::bulkInsertTrajectories(const std::unordered_map<int, std::vector<SpatioTemporalData>>& trajectoryMap) {

        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::work txn(C);

        for (const auto& [id, points] : trajectoryMap) {
            pqxx::binarystring binary_string(reinterpret_cast<const char*>(points.data()), points.size() * sizeof(SpatioTemporalData));

            txn.exec0(
                "INSERT INTO trajectory_table (id, data) VALUES (" + txn.quote(id) + ", " + txn.quote(binary_string) + ");"
            );

        }

        txn.commit();

        PG_pool->release(connection);
    }

    Trajectory TrajectoryManager::loadTrajectoryFromDatabase(int id) {
        Trajectory result;
        result.id = id;
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::nontransaction txn(C);
        pqxx::result db_result = txn.exec("SELECT data FROM trajectory_table WHERE id = " + txn.quote(id) + ";");
        txn.commit();
        if (!db_result.empty()) {
            pqxx::binarystring bin(db_result[0][0]);

            size_t total_size = bin.size();
            size_t point_size = sizeof(SpatioTemporalData);

            if (total_size % point_size != 0) {
                throw StringException("Error: The binary data size does not match the expected size for SpatioTemporalData.");
            }

            int num_points = total_size / point_size;
            result.points.resize(num_points);
            std::memcpy(result.points.data(), bin.data(), total_size);
        } else {
            throw std::runtime_error("No trajectory found for the given ID.");
        }
        PG_pool->release(connection);
        return result;
    }

      std::unordered_map<int, Trajectory> TrajectoryManager::loadTrajectoriesFromDatabase(const std::vector<int>& ids) {
        std::unordered_map<int, Trajectory> trajectoryMap;

        if (ids.empty()) {
            return trajectoryMap;
        }

        std::string query = "SELECT id, data FROM trajectory_table WHERE id IN (";
        for (size_t i = 0; i < ids.size(); ++i) {
            query += std::to_string(ids[i]);
            if (i != ids.size() - 1) {
                query += ", ";
            }
        }
        query += ");";

        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        pqxx::nontransaction txn(C);
        pqxx::result db_result = txn.exec(query);

        for (const auto &row : db_result) {
            int id = row[0].as<int>();
            pqxx::binarystring bin(row[1]);

            size_t total_size = bin.size();
            size_t point_size = sizeof(SpatioTemporalData);

            if (total_size % point_size != 0) {
                throw std::runtime_error("Error: The binary data size does not match the expected size for SpatioTemporalData.");
            }

            int num_points = total_size / point_size;
            Trajectory traj;
            traj.id = id;
            traj.points.resize(num_points);
            std::memcpy(traj.points.data(), bin.data(), total_size);

            trajectoryMap[id] = std::move(traj);
        }

        txn.commit();



        PG_pool->release(connection);

        return trajectoryMap;
    }

    std::unordered_map<int, Trajectory> TrajectoryManager::loadAllTrajectoriesFromDatabase() {
        std::unordered_map<int, Trajectory> trajectoryMap;

        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

         pqxx::nontransaction txn(C);

            pqxx::result db_result = txn.exec("SELECT id, data FROM trajectory_table;");
            txn.commit();
            for (const auto &row : db_result) {
                int id = row[0].as<int>();

                pqxx::binarystring bin(row[1]);

                size_t total_size = bin.size();
                size_t point_size = sizeof(SpatioTemporalData);

                if (total_size % point_size != 0) {
                    std::cerr << "Error: The binary data size does not match the expected size for SpatioTemporalData. ID: " << id << std::endl;
                    continue;
                }

                int num_points = total_size / point_size;
                std::vector<SpatioTemporalData> points(num_points);
                std::memcpy(points.data(), bin.data(), total_size);
                Trajectory &traj = trajectoryMap[id];
                traj.id = id;
                traj.points = std::move(points);
            }

        PG_pool->release(connection);
        return trajectoryMap;
    }
    
    std::vector<int> TrajectoryManager::getAllTrajectoryIdsFromDatabase() {
        std::vector<int> trajectoryIds;
        
        auto connection = PG_pool->acquire();
        pqxx::connection &C = *connection;

        try {
            pqxx::nontransaction txn(C);

            pqxx::result db_result = txn.exec("SELECT id FROM trajectory_table;");

            for (const auto &row : db_result) {
                int id = row[0].as<int>();
                trajectoryIds.push_back(id);
            }
        } catch (const std::exception &e) {
            std::cerr << "Error loading trajectory ids: " << e.what() << std::endl;
        }

        PG_pool->release(connection);
        return trajectoryIds;
    }




void DatabaseMap::initialize() {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    try {
        txn.exec(R"(
            CREATE TABLE IF NOT EXISTS map_data (
                key TEXT PRIMARY KEY,
                value TEXT NOT NULL
            );
        )");
        txn.commit();
        std::cout << "Table 'map_data' initialized successfully." << std::endl;
    } catch (const std::exception& e) {
        PG_pool->release(connection);
        throw std::runtime_error("Failed to initialize table: " + std::string(e.what()));
    }

    PG_pool->release(connection);
}

bool DatabaseMap::in(const std::string& key) {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    auto result = txn.exec_params("SELECT 1 FROM map_data WHERE key = $1;", key);
    txn.commit();
    PG_pool->release(connection);

    return !result.empty();
}

std::string DatabaseMap::get(const std::string& key) {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    auto result = txn.exec_params("SELECT value FROM map_data WHERE key = $1;", key);
    txn.commit();
    PG_pool->release(connection);

    if (result.empty()) {
        throw std::runtime_error("Key not found: " + key);
    }

    return result[0][0].as<std::string>();
}

size_t DatabaseMap::set(const std::string& key, const std::string& value) {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    auto result = txn.exec_params("UPDATE map_data SET value = $1 WHERE key = $2;", value, key);
    txn.commit();
    PG_pool->release(connection);

    if (result.affected_rows() == 0) {
        throw std::runtime_error("Key not found: " + key);
    }

    return result.affected_rows();
}

size_t DatabaseMap::insert(const std::string& key, const std::string& value) {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    try {
        auto result = txn.exec_params("INSERT INTO map_data (key, value) VALUES ($1, $2);", key, value);
        txn.commit();
        PG_pool->release(connection);
        return result.affected_rows();
    } catch (const pqxx::unique_violation& e) {
        PG_pool->release(connection);
        throw std::runtime_error("Duplicate key: " + key);
    }
}

size_t DatabaseMap::erase(const std::string& key) {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    auto result = txn.exec_params("DELETE FROM map_data WHERE key = $1;", key);
    txn.commit();
    PG_pool->release(connection);

    if (result.affected_rows() == 0) {
        throw std::runtime_error("Key not found: " + key);
    }

    return result.affected_rows();
}



void TrajectoryMetricIndex::initialize() {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    txn.exec(R"(
        DROP TABLE IF EXISTS trajectory_metric_index;
        CREATE TABLE trajectory_metric_index (
            key INT PRIMARY KEY,
            value BYTEA NOT NULL
        );
    )");
    txn.commit();
    PG_pool->release(connection);
}

void TrajectoryMetricIndex::refresh(const std::unordered_map<int, nlohmann::json>& data) {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    // Drop and recreate the table
    txn.exec(R"(
        DROP TABLE IF EXISTS trajectory_metric_index;
        CREATE TABLE trajectory_metric_index (
            key INT PRIMARY KEY,
            value BYTEA NOT NULL
        );
    )");

    // Insert new data into the table
    for (const auto& [key, value] : data) {
        std::string serialized_value = value.dump();
        txn.exec_params(
            "INSERT INTO trajectory_metric_index (key, value) VALUES ($1, $2);",
            key,
            pqxx::binarystring(serialized_value)
        );
    }

    txn.commit();
    PG_pool->release(connection);
}

std::unordered_map<int, nlohmann::json> TrajectoryMetricIndex::getAll() {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;
    pqxx::work txn(C);

    auto result = txn.exec("SELECT key, value FROM trajectory_metric_index;");
    std::unordered_map<int, nlohmann::json> data;

    for (const auto& row : result) {
        int key = row["key"].as<int>();
        pqxx::binarystring binary_value(row["value"]);
        std::string serialized_value(reinterpret_cast<const char*>(binary_value.data()), binary_value.size());
        nlohmann::json value = nlohmann::json::parse(serialized_value);
        data[key] = value;
    }

    PG_pool->release(connection);
    return data;
}



void UserDataManager::clearTable() {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;

    pqxx::work txn(C);
    txn.exec0("DROP TABLE IF EXISTS " + std::string(TABLE_NAME) + ";");

    txn.exec0(
        "CREATE TABLE " + std::string(TABLE_NAME) + " ("
        "key INT, "
        "lo_oid OID);"
    );

    txn.exec0(
        "CREATE INDEX idx_key"+std::string(TABLE_NAME)+" ON " + std::string(TABLE_NAME) + " (key);"
    );

    txn.commit();
    PG_pool->release(connection);
}

void UserDataManager::writeDataToDatabase(int key, const std::vector<SpatioTemporalData>& data) {
    auto connection = PG_pool->acquire();
    pqxx::connection& C = *connection;

    pqxx::work txn(C);
    pqxx::oid oid = global_loid.fetch_add(1);
    txn.exec_params("SELECT lo_create($1);", oid);
    {
        pqxx::largeobjectaccess lo_access(txn, oid, std::ios_base::out);
        lo_access.write(reinterpret_cast<const char*>(data.data()), data.size() * sizeof(SpatioTemporalData));
    }
    txn.exec_params(
        "INSERT INTO " + std::string(TABLE_NAME) + " (key, lo_oid) VALUES ($1, $2);",
        key,
        oid);
    txn.commit();
    PG_pool->release(connection);
}



std::vector<std::vector<SpatioTemporalData>> UserDataManager::loadDataFromDatabase(
    int key) {
    std::vector<std::vector<SpatioTemporalData>> data;




    
    //             buffer, buffer + num_items, min_time,


        auto connection = PG_pool->acquire();
        pqxx::connection& C = *connection;
        pqxx::work txn(C);
        pqxx::result result = txn.exec_params(
            "SELECT lo_oid FROM " + std::string(TABLE_NAME) + " WHERE key = $1;", key);
        if (result.empty()) {
            return data;
            throw std::runtime_error("No data found for the specified key.");
        }
        data.reserve(result.size());
        for (const auto& row : result) {
            pqxx::oid oid = row["lo_oid"].as<pqxx::oid>();
            pqxx::largeobjectaccess lo_access(txn, oid, std::ios_base::in);
            lo_access.seek(0, std::ios_base::end);
            std::streamoff size = lo_access.tell();
            lo_access.seek(0, std::ios_base::beg);

            if (size % sizeof(SpatioTemporalData) != 0) {
                throw std::runtime_error("Invalid data size for SpatioTemporalData.");
            }

            data.emplace_back();
            data.back().resize(size / sizeof(SpatioTemporalData));
            lo_access.read(reinterpret_cast<char*>(data.back().data()), size);
        }
        txn.commit();
        PG_pool->release(connection);
    return data;
}
