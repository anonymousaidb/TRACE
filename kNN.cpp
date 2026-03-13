#include "kNN.h"


bool collectPointsInSubtree(const std::vector<DBKdtreeNode>& kdtree_nodes, int current_node_id, std::vector<SpatioTemporalData>& points) {
    if (current_node_id == -1) {
        return true;
    }

    const DBKdtreeNode& node = kdtree_nodes[current_node_id];

    points.push_back(node.point);

    collectPointsInSubtree(kdtree_nodes, node.left_child, points);
    collectPointsInSubtree(kdtree_nodes, node.right_child, points);

    return true;
}

bool checkKdtreeBounds(const std::vector<DBKdtreeNode>& kdtree_nodes, int current_node_id, const SpatialBounds& expected_bound) {
    if (current_node_id == -1) {
        return true;
    }

    const DBKdtreeNode& node = kdtree_nodes[current_node_id];

    std::vector<SpatioTemporalData> subtree_points;
    collectPointsInSubtree(kdtree_nodes, current_node_id, subtree_points);

    for (const auto& point : subtree_points) {
        if (!expected_bound.contains(point)) {
            std::cerr << "Point is outside its bound in subtree rooted at node: " << current_node_id << std::endl;
            return false;
        }
    }

    SpatialBounds left_bound = expected_bound;
    SpatialBounds right_bound = expected_bound;

    switch (node.division_axis) {
        case 0:
            left_bound.max.x = std::min(left_bound.max.x, node.point.x);
            right_bound.min.x = std::max(right_bound.min.x, node.point.x);
            break;
        case 1:
            left_bound.max.y = std::min(left_bound.max.y, node.point.y);
            right_bound.min.y = std::max(right_bound.min.y, node.point.y);
            break;
        case 2:
            left_bound.max.z = std::min(left_bound.max.z, node.point.z);
            right_bound.min.z = std::max(right_bound.min.z, node.point.z);
            break;
        default:
            std::cerr << "Invalid division axis at node: " << current_node_id << std::endl;
            return false;
    }

    bool left_check = checkKdtreeBounds(kdtree_nodes, node.left_child, left_bound);
    bool right_check = checkKdtreeBounds(kdtree_nodes, node.right_child, right_bound);

    return left_check && right_check;
}

bool validateKdtree(const std::vector<DBKdtreeNode>& kdtree_nodes, const SpatialBounds& root_bound) {
    if (kdtree_nodes.empty()) {
        return true;
    }

    int root_id = 0;

    return checkKdtreeBounds(kdtree_nodes, root_id, root_bound);
}


std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> KdtreeKNN::all_kd_nodes;

bool OctreeKNN::approximate = false;
int OctreeKNN::load_from_db = 4;

bool KdtreeKNN::cmp_data(const DataItem &first, const DataItem &second) {
    return first.dis < second.dis;
}
    
void KdtreeKNN::kNN_kdtree(std::vector<DBKdtreeNode> &kdtree_nodes,SpatialPoint center,int k,float min_time,float max_time,std::priority_queue<DataItem, std::vector<DataItem>, std::function<bool(const DataItem&, const DataItem&)>> &dataPQ,SpatialBounds &octree_leaf_bound,DataType type)
{
    if(kdtree_nodes.empty()){
        return;
    }
    auto cmp_node_kd = [&](const NodeItem &first, const NodeItem &second)
    { return first.dis > second.dis; };
    std::priority_queue<NodeItem, std::vector<NodeItem>, decltype(cmp_node_kd)> nodePQKd(cmp_node_kd);
    {
        NodeItem root_kd_item;
        root_kd_item.id = 0;//root_node of kdtree
        root_kd_item.bound = octree_leaf_bound;
        root_kd_item.dis = pointToBoundsDistance(center,octree_leaf_bound);
        nodePQKd.push(root_kd_item);
    }
    while (!nodePQKd.empty())
    {
        if(dataPQ.size() >= k && nodePQKd.top().dis > dataPQ.top().dis){
            break;
        }
        NodeItem this_kd_item = nodePQKd.top();
        nodePQKd.pop();
        DBKdtreeNode &node = kdtree_nodes[this_kd_item.id];
        if((node.point.tid & type) && min_time <= node.point.time && max_time >= node.point.time){
            DataItem new_item;
            new_item.dis = pointToPointDistance(center,node.point);
            new_item.point = node.point;
            dataPQ.push(new_item);
            if(dataPQ.size() > k){
                dataPQ.pop();
            }
        }
        NodeItem left_item = this_kd_item,right_item = this_kd_item;
        switch (node.division_axis)
        {
            case 0:
            {
                left_item.bound.max.x = std::min(node.point.x,left_item.bound.max.x);
                right_item.bound.min.x = std::max(node.point.x,left_item.bound.min.x);
                break;
            }
            case 1:
            {
                left_item.bound.max.y = std::min(node.point.y,left_item.bound.max.y);
                right_item.bound.min.y = std::max(node.point.y,left_item.bound.min.y);
                break;
            }
            case 2:
            {
                left_item.bound.max.z = std::min(node.point.z,left_item.bound.max.z);
                right_item.bound.min.z = std::max(node.point.z,left_item.bound.min.z);
                break;
            }
        }
        if(node.left_child != -1 ){
            left_item.id = node.left_child;
            left_item.dis = pointToBoundsDistance(center,left_item.bound);
            nodePQKd.push(left_item);
        }
        if(node.right_child != -1){
            right_item.id = node.right_child;
            right_item.dis = pointToBoundsDistance(center,right_item.bound);
            nodePQKd.push(right_item);
        }
    }
}



void KdtreeKNN::kNN_kdtree_(std::vector<DBKdtreeNode> &kdtree_nodes,SpatialPoint &center,int k,float min_time,float max_time,std::priority_queue<DataItem, std::vector<DataItem>, std::function<bool(const DataItem&, const DataItem&)>> &dataPQ,SpatialBounds &octree_leaf_bound, DataType type)
{   
    auto do_point = [&](SpatioTemporalData &point){
        DataItem new_item;
        new_item.dis = pointToPointDistance(center,point);
        new_item.point = point;
        dataPQ.push(new_item);
        if(dataPQ.size() > k){
            dataPQ.pop();
        }
    };
    for(auto &node:kdtree_nodes){
        if((node.point.tid & type) && min_time <= node.point.time && max_time >= node.point.time){
            do_point(node.point);
        }
    }
}

std::vector<std::pair<float,SpatioTemporalData>> OctreeKNN::kNN_groudtruth(std::vector<DBOctreeNode> &nodes,SpatialPoint &center,int k,float min_time,float max_time,DataType type){
    long long point_num = 0;
    std::vector<DBOctreeNode> leafves;
    get_leaf_nodes(nodes, leafves);
    std::priority_queue<DataItem, std::vector<DataItem>, std::function<bool(const DataItem&, const DataItem&)>> dataPQ(KdtreeKNN::cmp_data);
    auto do_point = [&](SpatioTemporalData &point){
        DataItem new_item;
        new_item.dis = pointToPointDistance(center,point);
        new_item.point = point;
        dataPQ.push(new_item);
        if(dataPQ.size() > k){
            dataPQ.pop();
        }
    };
    for(auto &node:leafves){
        std::vector<DBKdtreeNode> &kdtree_nodes = KdtreeKNN::all_kd_nodes[node.oc_id][node.kd_id];
        point_num += kdtree_nodes.size();
        //change to find kNN scan
        for(auto node:kdtree_nodes){
            auto &point = node.point;
            if(node.point.tid & type){
                switch (node.point.tid)
                {
                    case PointCloudPoint:
                    {
                        if(min_time <= node.point.time && max_time >= node.point.time){
                            do_point(node.point);
                        }
                        break;
                    }
                    case TrajectoryPoint:
                    {
                        if(min_time <= node.point.time && max_time >= node.point.time){
                            do_point(node.point);
                        }
                        break;
                    }
                    case MeshPoint:
                    {
                        do_point(node.point);
                        break;
                    }
                    
                    default:{
                        throw StringException("bad type");
                        break;
                    }
                }
            }
        }
    }

    std::vector<std::pair<float,SpatioTemporalData>> result;
    while(!dataPQ.empty()){
        result.emplace_back(dataPQ.top().dis,dataPQ.top().point);
        dataPQ.pop();
    }
    return result;
}



//     SpatialPoint &center,
//     int k,


            

//             //             case PointCloudPoint:
//             //             case TrajectoryPoint:
//             //             case MeshPoint:
                        








std::vector<std::pair<float,SpatioTemporalData>> OctreeKNN::para_kNN_groudtruth(
    SpatialPoint &center,
    int k,
    float min_time,float max_time,DataType type) {
    std::string path = "sample_data/all_sampled_data.bin";
    std::priority_queue<DataItem, std::vector<DataItem>, std::function<bool(const DataItem&, const DataItem&)>> globalDataPQ(KdtreeKNN::cmp_data);
    auto do_point = [&](const SpatioTemporalData &point){
        DataItem new_item;
        new_item.dis = pointToPointDistance(center,point);
        new_item.point = point;
        globalDataPQ.push(new_item);
        if(globalDataPQ.size() > k){
            globalDataPQ.pop();
        }
    };
    std::ifstream infile(path, std::ios::binary);
    std::vector<SpatioTemporalData> buffer(1024*1024);
    size_t points_read;
    while (true)
    {
        infile.read(reinterpret_cast<char *>(buffer.data()), sizeof(SpatioTemporalData) * buffer.size());
        points_read = infile.gcount() / sizeof(SpatioTemporalData);
        for (size_t i = 0; i < points_read; ++i)
        {
            if(buffer[i].tid & type && buffer[i].time >= min_time && buffer[i].time <= max_time){
                do_point(buffer[i]);
            }
        }
        if (points_read < buffer.size())
        {
            break;
        }
    }
    std::vector<std::pair<float,SpatioTemporalData>> result;
    while (!globalDataPQ.empty()) {
        result.emplace_back(globalDataPQ.top().dis,globalDataPQ.top().point);
        globalDataPQ.pop();
    }
    return result;
}

std::vector<std::pair<float,SpatioTemporalData>> OctreeKNN:: kNN_octree(std::vector<DBOctreeNode> &nodes,SpatialPoint &center,int k,float min_time,float max_time,DataType type, double &db_time,BinaryKVStorage &bs)
{
    auto cmp_node_kd = [&](const NodeItem &first, const NodeItem &second)
    { return first.dis > second.dis; };
    std::priority_queue<NodeItem, std::vector<NodeItem>, decltype(cmp_node_kd)> nodePQ(cmp_node_kd);
    
    std::priority_queue<DataItem, std::vector<DataItem>, std::function<bool(const DataItem&, const DataItem&)>> dataPQ(KdtreeKNN::cmp_data);
    std::unordered_map<int, std::unordered_map<int, std::vector<DBKdtreeNode>>> temp_kd_nodes;
    {
        NodeItem root_kd_item;
        root_kd_item.id = 0;
        root_kd_item.dis = pointToBoundsDistance(center,nodes[root_kd_item.id].bound);
        nodePQ.push(root_kd_item);
    }
    bool load_kdtree = false;
    TimerClock tc;
    while (!nodePQ.empty())
    {
        if(dataPQ.size() >= k && nodePQ.top().dis> dataPQ.top().dis){
            break;
        }
        auto &node = nodes[nodePQ.top().id];
        nodePQ.pop();
        if(node.is_leaf){
            if(load_from_db == 0){ 
                tc.tick();
                
                auto kd_nodes = bs.read<DBKdtreeNode>("kd_"+std::to_string(node.oc_id)+"_"+std::to_string(node.kd_id));
                db_time += tc.milliSec();
                {
                    KdtreeKNN::kNN_kdtree(kd_nodes,center,k,min_time,max_time,dataPQ,node.bound,type);
                }
            }else if(load_from_db == 2){
                if(!load_kdtree){
                    load_kdtree = true;
                    if(temp_kd_nodes.find(node.oc_id) == temp_kd_nodes.end()){
                        temp_kd_nodes[node.oc_id] = KdTreeNodeManager::loadKdTreeNodesFromDatabase(node.oc_id);
                    }
                }
                auto octree_it = temp_kd_nodes.find(node.oc_id);
                if(octree_it == temp_kd_nodes.end()){
                    continue;
                }
                KdtreeKNN::kNN_kdtree_(octree_it->second.at(node.kd_id),center,k,min_time,max_time,dataPQ,node.bound,type);
            }else if(load_from_db == 3){
                KdtreeKNN::kNN_kdtree(KdtreeKNN::all_kd_nodes.at(node.oc_id).at(node.kd_id),center,k,min_time,max_time,dataPQ,node.bound,type);
            }else if(load_from_db == 4){//normal optimized mode
                auto chunk = temp_kd_nodes.find(node.oc_id);
                if(chunk == temp_kd_nodes.end()){
                    tc.tick();
                    temp_kd_nodes[node.oc_id] = KdTreeNodeManager::loadKdTreeNodesFromDatabase(node.oc_id);
                    db_time += tc.milliSec();
                    chunk = temp_kd_nodes.find(node.oc_id);
                }
                KdtreeKNN::kNN_kdtree_(chunk->second.at(node.kd_id),center,k,min_time,max_time,dataPQ,node.bound,type);
            }
            continue;
        }
        for(int i = 0;i<8;++i){
            if(node.children[i]==-1){
                continue;
            }
            auto &child_node = nodes[node.children[i]];
            NodeItem sub_item;
            sub_item.id = node.children[i];
            sub_item.dis = pointToBoundsDistance(center,nodes[sub_item.id].bound);
            nodePQ.push(sub_item);
        }
    }
    std::vector<std::pair<float,SpatioTemporalData>> result;
    while(!dataPQ.empty()){
        result.emplace_back(dataPQ.top().dis,dataPQ.top().point);
        dataPQ.pop();
    }
    return result;
}


int kNN_validation(SpatioTemporalData center, int k, std::vector<SpatioTemporalData> array1, std::vector<SpatioTemporalData> array2) {
    auto cmp_data = [&](SpatioTemporalData &point1, SpatioTemporalData &point2) {
        return pointToPointDistance(point1, center) < pointToPointDistance(point2, center);
    };

    std::sort(array1.begin(), array1.end(), cmp_data);
    std::sort(array2.begin(), array2.end(), cmp_data);

    int count = 0;
    size_t i = 0, j = 0;

    while (i < array1.size() && j < array2.size()) {
        double dist1 = pointToPointDistance(array1[i], center);
        double dist2 = pointToPointDistance(array2[j], center);

        if (dist1 == dist2) {
            ++count;
            ++i;
            ++j;
        } else if (dist1 < dist2) {
            ++i;
        } else {
            ++j;
        }
    }

    return count;
}