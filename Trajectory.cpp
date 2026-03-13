#include "Trajectory.h"

std::string encodeMapToJSONString(const std::unordered_map<int, nlohmann::json>& map) {
    nlohmann::json jsonObject;

    for (const auto& [key, value] : map) {
        jsonObject[std::to_string(key)] = value;
    }

    return jsonObject.dump();
}


std::unordered_map<int, nlohmann::json> decodeJSONStringToMap(const std::string& jsonString) {
    std::unordered_map<int, nlohmann::json> map;

    nlohmann::json jsonObject;
    try {
        jsonObject = nlohmann::json::parse(jsonString);
    } catch (const nlohmann::json::parse_error& e) {
        throw std::runtime_error("Failed to parse JSON string: " + std::string(e.what()));
    }

    for (auto it = jsonObject.begin(); it != jsonObject.end(); ++it) {
        int key;
        try {
            key = std::stoi(it.key());
        } catch (const std::invalid_argument& e) {
            throw std::runtime_error("Invalid key format in JSON (expected an integer): " + std::string(e.what()));
        }

        map[key] = it.value();
    }

    return map;
}


bool compareTrees(MetricTreeNode* node1, MetricTreeNode* node2) {
    if (node1 == nullptr && node2 == nullptr) {
        return true;
    }

    if (node1 == nullptr || node2 == nullptr) {
        return false;
    }

    if (node1->id != node2->id) {
        return false;
    }

    if (node1->node_type == 0 && node2->node_type == 0) {
        return true;
    }

    if (node1->node_type == 1 && node2->node_type == 1) {
        MetricTreeInnerNode* innerNode1 = static_cast<MetricTreeInnerNode*>(node1);
        MetricTreeInnerNode* innerNode2 = static_cast<MetricTreeInnerNode*>(node2);

        bool leftSame = compareTrees(innerNode1->left, innerNode2->left);
        bool rightSame = compareTrees(innerNode1->right, innerNode2->right);

        return leftSame && rightSame;
    }

    return false;
}


Trajectory getCentroid(const std::vector<Trajectory>& cluster) {
    Trajectory centroid = cluster[0];
    int it_times = 1;
    for (int it = 0;it <it_times;++it) {
        std::vector<SpatioTemporalData> new_centroid_points;
        for (size_t i = 0; i < centroid.points.size(); ++i) {
            float new_x = 0.0f;
            float new_y = 0.0f;
            float new_z = 0.0f;
            float new_time = 0.0f;
            float new_speed = 0.0f;
            float total_weight = 0.0f;
            
            for (const auto& traj : cluster) {
                float weight = trajectoryDistance(centroid, traj);
                if (weight == 0.0f) {
                    weight = 1e-6f;
                } else {
                    weight = 1.0f / weight;
                }
                new_x += traj.points[i].x * weight;
                new_y += traj.points[i].y * weight;
                new_z += traj.points[i].z * weight;
                new_time += traj.points[i].time * weight;
                new_speed += traj.points[i].external_data.Trajectoy.speed * weight;
                total_weight += weight;
            }
            if (total_weight > 0) {
                auto new_point = SpatioTemporalData(new_x / total_weight, new_y / total_weight, 
                                new_z / total_weight, new_time / total_weight);
                new_point.external_data.Trajectoy.speed = new_speed / total_weight;
                new_centroid_points.push_back(
                    new_point
                );
            } else {
                new_centroid_points.push_back(centroid.points[i]);
            }
        }
        centroid.points = new_centroid_points;
    }
    return centroid;
}

