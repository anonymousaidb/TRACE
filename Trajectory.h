#include <regex>
#include "DSTdata.h"
#include "DB_structure.h"
#ifndef TRAJECTORY_H
#define TRAJECTORY_H
namespace fs = std::filesystem;

inline void load_trajectory_one_file(std::string filename)
{
    const auto &extension = filename.substr(filename.size() - 3);
    std::ifstream file(filename);
    std::string line;
    std::string file_prefix = getFileNameFromPath(filename);
    std::regex number_pattern(R"(\d+)");
    std::sregex_iterator it(file_prefix.begin(), file_prefix.end(), number_pattern);
    std::uint16_t fid = std::stoll(it->str());
    std::uint32_t pid = 0;
    int count = 0;
    getline(file, line); // Skip Header
    std::unordered_map<int,std::vector<SpatioTemporalData>> trajectories;
    std::vector<std::pair<int,SpatioTemporalData>> this_trajectory;
    while (getline(file, line))
    {
        if (count++ >= max_point_limit)
        {
            break;
        }
        std::stringstream ss(line);
        std::vector<std::string> values;
        std::string value;
        while (getline(ss, value, ','))
        {
            values.push_back(value);
        }
        int id = std::stoi(values[1].substr(5));
        float x = std::stof(values[2]);
        float y = std::stof(values[3]);
        float z = std::stof(values[4]);
        float speed = std::stof(values[5]);
        float time = std::stof(values[0]);
        auto point = SpatioTemporalData(x, y, z, time);
        point.tid = TrajectoryPoint;
        point.pid = pid;
        point.external_data.Trajectoy.speed = speed;
        if(this_trajectory.empty()){
            this_trajectory.push_back({id,point});
        }else{
            if(this_trajectory.back().first == id){
                this_trajectory.push_back({id,point});
            }else{
                auto &vec = trajectories[this_trajectory.back().first];
                for(auto &i:this_trajectory){
                    vec.push_back(i.second);
                }
                this_trajectory.clear();
                this_trajectory.push_back({id,point});
            }
        }
        if(this_trajectory.size() > 100){
            TrajectoryManager::bulkInsertTrajectories(trajectories);
            trajectories.clear();
        }
    }
    if(!this_trajectory.empty()){
        auto &vec = trajectories[this_trajectory.back().first];
        for(auto &i:this_trajectory){
            vec.push_back(i.second);
        }
        this_trajectory.clear();
    }
    if(!this_trajectory.empty()){
        TrajectoryManager::bulkInsertTrajectories(trajectories);
        trajectories.clear();
    }
}

inline void load_trajectory(){
    std::vector<std::string> filenames;
    for (const auto &sourceDir : sourceDirs)
    {
        if (!fs::exists(sourceDir) || !fs::is_directory(sourceDir))
        {
            continue;
        }
        for (const auto &entry : fs::directory_iterator(sourceDir))
        {
            const auto &path = entry.path();
            // Check if the file has a ".csv" extension before adding
            if (path.extension() == ".csv")
            {
                filenames.push_back(sourceDir + "/" + path.filename().string());
            }
        }
    }
    TrajectoryManager::clearTable();
    boost::asio::thread_pool thread_pool(thread_pool_size);
    for (size_t i = 0; i < filenames.size(); ++i) {
        boost::asio::post(thread_pool, [&, i] {
            load_trajectory_one_file(filenames[i]);
            std::cout <<filenames[i]<< std::endl;
        });
    }
    thread_pool.join();
}


using TrajectoryDistance = float (*)(const Trajectory&, const Trajectory&);
inline TrajectoryDistance trajectoryDistance = calculateDTWDistance;

Trajectory getCentroid(const std::vector<Trajectory>& cluster);


inline std::unordered_map<int, Trajectory> all_traj;
inline auto load_tracj(int id){
    return all_traj[id];
    return TrajectoryManager::loadTrajectoryFromDatabase(id);
}
class MetricTreeNode{
    public:
    int node_type = -1;
    int id;
    virtual ~MetricTreeNode() = default;

    virtual nlohmann::json to_json() const {
        return nlohmann::json{{"node_type", node_type}, {"id", id}};
    }

    static MetricTreeNode* from_json(const nlohmann::json& j);
};

class MetricTreeLeafNode:public MetricTreeNode{
    public:
    std::vector<int> ids;
    MetricTreeLeafNode(){
        MetricTreeNode::node_type = 0;
    }
    nlohmann::json to_json() const override {
        auto j = MetricTreeNode::to_json();
        j["ids"] = ids;
        return j;
    }

    static MetricTreeLeafNode* from_json(const nlohmann::json& j) {
        auto* node = new MetricTreeLeafNode();
        node->id = j.at("id").get<int>();
        node->node_type = j.at("node_type").get<int>();
        node->ids = j.at("ids").get<std::vector<int>>();
        return node;
    }
};

class MetricTreeInnerNode:public MetricTreeNode {
public:
    Trajectory pivot;
    float radius;
    MetricTreeNode* left;
    MetricTreeNode* right;
    MetricTreeInnerNode(Trajectory &pivot) : pivot(pivot), radius(0), left(nullptr), right(nullptr) {
        MetricTreeNode::node_type = 1;
    }
    
    MetricTreeInnerNode() : radius(0), left(nullptr), right(nullptr) {
        MetricTreeNode::node_type = 1;
    }

    nlohmann::json to_json() const override {
        auto j = MetricTreeNode::to_json();
        j["pivot"] = pivot.to_json();
        j["radius"] = radius;
        j["left_id"] = left ? left->id : -1;
        j["right_id"] = right ? right->id : -1;
        return j;
    }

    std::pair<float,float> calculate_distance(Trajectory &query){
        std::pair<float,float> result;
        float dist = trajectoryDistance(pivot, query);
        if(dist > radius){
            result.first = dist - radius;
            result.second = 0;
        }else{
            result.first = 0;
            result.second = radius - dist;
        }
        return result;
    }

    static MetricTreeInnerNode* from_json(const nlohmann::json& j) {
        auto* node = new MetricTreeInnerNode();
        node->id = j.at("id").get<int>();
        node->node_type = j.at("node_type").get<int>();
        node->pivot = Trajectory::from_json(j.at("pivot"));
        node->radius = j.at("radius").get<float>();
        int left_id = j.at("left_id").get<int>();
        int right_id = j.at("right_id").get<int>();
        return node;
    }
};

bool compareTrees(MetricTreeNode* node1, MetricTreeNode* node2);

std::string encodeMapToJSONString(const std::unordered_map<int, nlohmann::json>& map);

std::unordered_map<int, nlohmann::json> decodeJSONStringToMap(const std::string& jsonString);


class MetricTree {
    public:
    MetricTreeNode* root;
    int id_count = 0;
    ThreadPoolWrapper thread_pool_wrapper;
    ~MetricTree(){
        deleteTree(root);
    }
    
    void deleteTree(MetricTreeNode* node) {
        if (node == nullptr) {
            return;
        }

        if (node->node_type == 0) { 
            auto* leafNode = static_cast<MetricTreeLeafNode*>(node);
            delete leafNode;
        } 
        else if (node->node_type == 1) { 
            auto* innerNode = static_cast<MetricTreeInnerNode*>(node);

            if (innerNode->left != nullptr) {
                deleteTree(innerNode->left);
            }
            if (innerNode->right != nullptr) {
                deleteTree(innerNode->right);
            }

            delete innerNode;
        } 
        else {
            std::cerr << "Error: Unknown node type!" << std::endl;
        }
    }

    MetricTree(MetricTreeNode* root):root(root),thread_pool_wrapper(thread_pool_size){

    }
    void saveAllNodes(MetricTreeNode* node, std::unordered_map<int, MetricTreeNode*>& node_map) const {
        if (node == nullptr) {
            return;
        }

        if (node->node_type == 0) {
            MetricTreeLeafNode* leafNode = static_cast<MetricTreeLeafNode*>(node);
            node_map[leafNode->id] = leafNode;
        }
        else if (node->node_type == 1) {
            MetricTreeInnerNode* innerNode = static_cast<MetricTreeInnerNode*>(node);
            node_map[innerNode->id] = innerNode;

            if (innerNode->left != nullptr) {
                saveAllNodes(innerNode->left, node_map);
            }
            if (innerNode->right != nullptr) {
                saveAllNodes(innerNode->right, node_map);
            }
        }
        else {
            std::cerr << "Error: Unknown node type!" << std::endl;
        }
    }
    
    std::string serialize_to_string() const {
        return encodeMapToJSONString(serialize_to_map());
    }
    std::unordered_map<int, nlohmann::json> serialize_to_map() const {
        std::unordered_map<int, nlohmann::json> result;
        std::unordered_map<int, MetricTreeNode*> node_map;
        saveAllNodes(root, node_map);
        for (const auto& [id, node] : node_map) {
            result[id] = node->to_json();
        }
        return result;
    }

    static MetricTreeNode* deserialize_from_string(std::string data) {
        auto map_json = decodeJSONStringToMap(data);
        return deserialize_from_map(map_json);
    }
    static MetricTreeNode* deserialize_from_map(std::unordered_map<int, nlohmann::json> &data) {
        std::unordered_map<int, MetricTreeNode*> node_map;
        std::unordered_map<int, std::pair<int,int>> routes;
        for (const auto& [id, json] : data) {
            if(json["node_type"].get<int>()){//innernode
                node_map[id] = MetricTreeInnerNode::from_json(json);
                int left_id = json.at("left_id").get<int>();
                int right_id = json.at("right_id").get<int>();
                routes[id] = {left_id,right_id};
            }else{
                node_map[id] = MetricTreeLeafNode::from_json(json);
            }
        }
        std::queue<MetricTreeNode*> connecting_queue;
        connecting_queue.push(node_map[0]);//root
        while(!connecting_queue.empty()){
            auto *node = connecting_queue.front();
            connecting_queue.pop();
            if(node->node_type == 0){
                continue;
            }
            auto *inner_node = static_cast<MetricTreeInnerNode*>(node);
            std::pair<int,int> children = routes.at(inner_node->id);
            inner_node->left = node_map.at(children.first);
            inner_node->right = node_map.at(children.second);
            connecting_queue.push(inner_node->left);
            connecting_queue.push(inner_node->right);
        }
        return node_map[0];
    }

    bool checkTree(MetricTreeNode* node) {
        if (node == nullptr) {
            std::cout << "Error: Found an empty node!" << std::endl;
            return false;
        }

        if (MetricTreeLeafNode* leafNode = static_cast<MetricTreeLeafNode*>(node)) {
            if (leafNode->ids.empty()) {
                std::cout << "Error: Leaf node with empty ids!" << std::endl;
                return false;
            }
            return true;
        }

        if (MetricTreeInnerNode* innerNode = static_cast<MetricTreeInnerNode*>(node)) {
            if (innerNode->left == nullptr || innerNode->right == nullptr) {
                std::cout << "Error: Inner node with empty child!" << std::endl;
                return false;
            }

            bool leftValid = checkTree(innerNode->left);
            bool rightValid = checkTree(innerNode->right);

            return leftValid && rightValid;
        }

        std::cout << "Error: Unknown node type!" << std::endl;
        return false;
    }

    MetricTreeNode* buildTree(std::vector<int> &ids,int layer = 0) {
        std::cout <<"ids:"<<ids.size()<< std::endl;
        if(ids.size() < 10){
            MetricTreeLeafNode *leaf = new MetricTreeLeafNode();
            leaf->id = id_count++;
            leaf->ids = ids;
            return leaf;
        }
        size_t middle_size = ids.size() / 2;
        Trajectory pivot = load_tracj(ids[middle_size]);

        {
            boost::asio::thread_pool thread_pool(100);
            std::vector<std::pair<int, float>> id_distances(ids.size());
            std::vector<std::pair<std::int64_t, std::int64_t>> task_assigned = split<std::int64_t>(0,ids.size(),100);

            for (size_t task_id = 0; task_id < task_assigned.size(); ++task_id) {
                boost::asio::post(thread_pool,[task_id, &id_distances,&task_assigned, &pivot,&ids]() {
                for (size_t i = task_assigned[task_id].first; i < task_assigned[task_id].second; ++i) {
                        id_distances[i] = {ids[i], trajectoryDistance(pivot, load_tracj(ids[i]))};
                    }
                });
            }
            thread_pool.join();
            std::nth_element(id_distances.begin(), id_distances.begin() + middle_size, id_distances.end(),
                            [](const std::pair<long long, double>& p1, const std::pair<long long, double>& p2) {
                                return p1.second < p2.second;
                            });

            for (size_t i = 0; i < ids.size(); ++i) {
                ids[i] = id_distances[i].first;
            }
        }

        MetricTreeInnerNode* inner = new MetricTreeInnerNode(pivot);
        inner->id = id_count++;
        inner->radius = (trajectoryDistance(pivot, load_tracj(ids[middle_size])) + trajectoryDistance(pivot, load_tracj(ids[middle_size-1])))/2;

        std::vector<int> left_ids(ids.begin(), ids.begin() + middle_size);
        std::vector<int> right_ids(ids.begin() + middle_size, ids.end());


        if(layer <= 2){
            auto left_future = std::async(std::launch::async, [this, &left_ids, layer]() {
                return this->buildTree(left_ids, layer + 1);
            });

            auto right_future = std::async(std::launch::async, [this, &right_ids, layer]() {
                return this->buildTree(right_ids, layer + 1);
            });
            inner->left = left_future.get();
            inner->right = right_future.get();
        }else{
            inner->left = buildTree(left_ids,layer+1);
            inner->right = buildTree(right_ids,layer+1);
        }
        return inner;
    }

public:
    MetricTree() :thread_pool_wrapper(100){
        std::vector<int> ids = TrajectoryManager::getAllTrajectoryIdsFromDatabase();
        root = buildTree(ids);
    }

    std::vector<std::pair<float,Trajectory>> kNearestNeighbors(Trajectory& query, int k, float approximate_ratio,float min_time,float max_time,double &db_time) const {
        if(approximate_ratio < 1){
            throw StringException("approximate_ratio mast be greater than 1"); 
        }
        std::vector<std::pair<float,Trajectory>> result;
        std::priority_queue<std::pair<float, MetricTreeNode*>,std::vector<std::pair<float, MetricTreeNode*>>,std::greater<std::pair<float, MetricTreeNode*>>> searchQueue;
        std::priority_queue<std::pair<float, int>> resultQueue;
       
        searchQueue.push({0,root});
        while(!searchQueue.empty())
        {
            if(resultQueue.size() >= k && searchQueue.top().first * approximate_ratio> resultQueue.top().first){
                break;
            }   
            auto *node = searchQueue.top().second;
            searchQueue.pop();
            if(node->node_type == 0)
            {
                MetricTreeLeafNode *leaf_node = static_cast<MetricTreeLeafNode*>(node);
                TimerClock tc;
                auto tracj_map = TrajectoryManager::loadTrajectoriesFromDatabase(leaf_node->ids);
                db_time += tc.milliSec();
                for(auto i:leaf_node->ids){
                    auto traj = tracj_map.at(i);
                    traj.cut_by_time(min_time,max_time);
                    resultQueue.push({trajectoryDistance(query,traj),i});
                    if(resultQueue.size() > k){
                        resultQueue.pop();
                    }
                }
            }else if(node->node_type == 1){
                MetricTreeInnerNode *inner_node = static_cast<MetricTreeInnerNode*>(node);
                auto distance_pair = inner_node->calculate_distance(query);
                searchQueue.push({distance_pair.first,static_cast<MetricTreeNode*>(inner_node->left)});
                searchQueue.push({distance_pair.second,static_cast<MetricTreeNode*>(inner_node->right)});
            }else{
                throw StringException("bad node type!");
            }
        }
        while (!resultQueue.empty()) {
            result.push_back({resultQueue.top().first, load_tracj(resultQueue.top().second)});
            resultQueue.pop();
        }
        std::reverse(result.begin(), result.end());
        return result;
    }
};


inline std::vector<std::pair<float, Trajectory>> trajectory_kNN_query_bruteforce(Trajectory &query_center,int k,float min_time,float max_time,std::unordered_map<int, Trajectory> &data){
    std::vector<std::pair<float, Trajectory>> dataVector;
    dataVector.reserve(data.size());
    for (auto &[id, trajectory] : data) {
        dataVector.push_back({0, trajectory});
    }

    std::vector<std::future<void>> futures;
    size_t chunk_size = dataVector.size() / thread_pool_size;
    
    for (int i = 0; i < thread_pool_size; ++i) {
        futures.push_back(std::async(std::launch::async, [&, i] {
            size_t start = i * chunk_size;
            size_t end = (i == thread_pool_size - 1) ? dataVector.size() : (i + 1) * chunk_size;
            for (size_t j = start; j < end; ++j) {
                dataVector[j].second.cut_by_time(min_time, max_time);
                dataVector[j].first = trajectoryDistance(query_center, dataVector[j].second);
            }
        }));
    }

    for (auto &fut : futures) {
        fut.get();
    }

    std::sort(dataVector.begin(), dataVector.end(),
        [](const std::pair<float, Trajectory> &a, const std::pair<float, Trajectory> &b) {
            return a.first < b.first; 
        });
    dataVector.resize(k);

    return dataVector;
}

#endif