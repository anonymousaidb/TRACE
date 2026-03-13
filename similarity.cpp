
#include "similarity.h"
float chamferDistance(const std::vector<SpatioTemporalData>& points1, const std::vector<SpatioTemporalData>& points2) {
    auto avgMinDist = [&](const std::vector<SpatioTemporalData>& source, const std::vector<SpatioTemporalData>& target) {
        float totalDist = 0.0f;
        for (const auto& p1 : source) {
            float minDist = std::numeric_limits<float>::max();
            for (const auto& p2 : target) {
                float dist = pointToPointDistance(p1, p2);
                if (dist < minDist) {
                    minDist = dist;
                }
            }
            totalDist += minDist;
        }
        return totalDist / source.size();
    };

    float dist1 = avgMinDist(points1, points2);
    float dist2 = avgMinDist(points2, points1);
    return dist1 + dist2;
}

float hausdorffDistance(const std::vector<SpatioTemporalData>& points1, const std::vector<SpatioTemporalData>& points2) {
    auto maxMinDist = [&](const std::vector<SpatioTemporalData>& source, const std::vector<SpatioTemporalData>& target) {
        float maxDist = 0.0f;
        for (const auto& p1 : source) {
            float minDist = std::numeric_limits<float>::max();
            for (const auto& p2 : target) {
                float dist = pointToPointDistance(p1, p2);
                if (dist < minDist) {
                    minDist = dist;
                }
            }
            if (minDist > maxDist) {
                maxDist = minDist;
            }
        }
        return maxDist;
    };

    float dist1 = maxMinDist(points1, points2);
    float dist2 = maxMinDist(points2, points1);
    return std::max(dist1, dist2);
}

#include <thread>


float point_cloud_similar_query(SpatialBounds &range1, SpatialBounds &range2,float min_time,float max_time,std::vector<DBOctreeNode> &nodes, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool)
{
    std::vector<SpatioTemporalData> result_out0;
    std::vector<SpatioTemporalData> result_out1;
    std::unordered_map<int,std::unordered_map<int, std::vector<SpatioTemporalData>>> result_buffer0;
    std::unordered_map<int,std::unordered_map<int, std::vector<SpatioTemporalData>>> result_buffer1;
    double db_time;
    auto future1 = std::async(std::launch::async, [&]() {
        _range_query(range1,min_time,max_time,nodes,result_buffer0,type, thread_pool,db_time);
        for(auto &ii:result_buffer0){
            for(auto &jj:ii.second){
                result_out0.insert(result_out0.end(),jj.second.begin(),jj.second.end());
            }
        }
    });

    auto future2 = std::async(std::launch::async, [&]() {
        _range_query(range2,min_time,max_time,nodes, result_buffer1,type,thread_pool,db_time);
        for(auto &ii:result_buffer1){
            for(auto &jj:ii.second){
                result_out1.insert(result_out1.end(),jj.second.begin(),jj.second.end());
            }
        }
    });

    future1.get();
    future2.get();
    return distance_function(result_out0,result_out1);
}

float point_cloud_similar_query_groudtruth(SpatialBounds &range1, SpatialBounds &range2,float min_time,float max_time,std::vector<DBOctreeNode> &nodes, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool)
{
    std::vector<SpatioTemporalData> result_out0 = para_range_query_file(range1,min_time,max_time,type, thread_pool);
    std::vector<SpatioTemporalData> result_out1= para_range_query_file(range2,min_time,max_time,type, thread_pool);
    return distance_function(result_out0,result_out1);
}


PointSetObject point_cloud_kNN(SpatialBounds &range, std::vector<SpatioTemporalData> &center,int k,float min_time,float max_time,std::vector<DBOctreeNode> &nodes, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool,double &db_time)
{
    std::unordered_map<int,std::unordered_map<int, std::vector<SpatioTemporalData>>> result_out;
    std::int64_t fetch_count;
    _range_query(range,min_time,max_time,nodes,result_out,type, thread_pool,db_time,fetch_count);
    TimerClock tc;
    PointSetObject formatted_result(result_out);
    std::cout <<"similarity query format time:"<<tc.milliSec()<< std::endl;
    std::cout <<"key size:"<<formatted_result.key_size()<< std::endl;
    tc.tick();
    std::vector<std::tuple<int,int,float>> sorted_vec;//type id distance

    std::mutex vec_mutex;

    auto process_point_cloud = [&](const std::unordered_map<int, PointCloud>& data_map) {
        for (auto &[key,value] : data_map) {
            float distance = distance_function(value.points, center);
            sorted_vec.emplace_back(PointCloudPoint, key, distance);
        }
    };

    auto process_trajectory = [&](const std::unordered_map<int, Trajectory>& data_map) {
        for (auto &[key,value] : data_map) {
            float distance = distance_function(value.points, center);
            sorted_vec.emplace_back(TrajectoryPoint, key, distance);
        }
    };

    auto process_mesh = [&](const std::unordered_map<int, Mesh>& data_map) {
        for (auto &[key,value] : data_map) {
            float distance = distance_function(value.points, center);
            sorted_vec.emplace_back(MeshPoint, key, distance);
        }
    };

    process_point_cloud(formatted_result.point_cloud);
    process_trajectory(formatted_result.trajectory);
    process_mesh(formatted_result.mesh);
    thread_pool.wait_for_all_tasks();
    std::cout <<"similarity distance calculation time:"<<tc.milliSec()<< std::endl;   
    tc.tick();
    std::sort(sorted_vec.begin(), sorted_vec.end(),
    [](const std::tuple<int, int, float>& a, const std::tuple<int, int, float>& b) {
        return std::get<2>(a) > std::get<2>(b);
    });
    if(sorted_vec.size() > k){
        sorted_vec.resize(k);
    } 
    std::cout <<"similarity sorting time:"<<tc.milliSec()<< std::endl;
    tc.tick();
    PointSetObject result;
    for(auto i:sorted_vec){
        switch(std::get<0>(i)){
            case PointCloudPoint:{
                result.point_cloud[std::get<1>(i)] = std::move(formatted_result.point_cloud[std::get<1>(i)]);
                break;
            }
            case MeshPoint:{
                result.mesh[std::get<1>(i)] = std::move(formatted_result.mesh[std::get<1>(i)]);
                break;
            }
            case TrajectoryPoint:{
                result.trajectory[std::get<1>(i)] = std::move(formatted_result.trajectory[std::get<1>(i)]);
                break;
            }
            default:{
                throw StringException("bad type !");
            }
        }
    }
    std::cout <<"result coping time:"<<tc.milliSec()<< std::endl;
    tc.tick();
    return result;
}


PointSetObject point_cloud_kNN_groundtruth(SpatialBounds &range, std::vector<SpatioTemporalData> &center,int k,float min_time,float max_time, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool)
{
    std::vector<SpatioTemporalData> result_out0 = para_range_query_file(range,min_time,max_time,type, thread_pool);
    PointSetObject formatted_result(result_out0);
    std::vector<std::tuple<int,int,float>> sorted_vec;//type id distance

    for(auto &i:formatted_result.point_cloud){
        sorted_vec.push_back({PointCloudPoint,i.first,distance_function(i.second.points,center)});
    }
    for(auto &i:formatted_result.trajectory){
        sorted_vec.push_back({TrajectoryPoint,i.first,distance_function(i.second.points,center)});
    }
    for(auto &i:formatted_result.mesh){
        sorted_vec.push_back({MeshPoint,i.first,distance_function(i.second.points,center)});
    }
    std::sort(sorted_vec.begin(), sorted_vec.end(),
    [](const std::tuple<int, int, float>& a, const std::tuple<int, int, float>& b) {
        return std::get<2>(a) > std::get<2>(b);
    });
    if(sorted_vec.size() > k){
        sorted_vec.resize(k);
    }
    PointSetObject result;
    for(auto i:sorted_vec){
        switch(std::get<0>(i)){
            case PointCloudPoint:{
                    result.point_cloud[std::get<1>(i)] = formatted_result.point_cloud[std::get<1>(i)];
                    break;
                }
                case MeshPoint:{
                    result.mesh[std::get<1>(i)] = formatted_result.mesh[std::get<1>(i)];
                    break;
                }
                case TrajectoryPoint:{
                    result.trajectory[std::get<1>(i)] = formatted_result.trajectory[std::get<1>(i)];
                    break;
                }
                default:{
                    throw StringException("bad type !");
                }
        }
    }
    return result;
}


float trajectory_similarity_query(int id1,int id2,std::function<float(const Trajectory&, const Trajectory&)> distance_function){
    auto trajs = TrajectoryManager::loadTrajectoriesFromDatabase({id1,id2});
    return distance_function(trajs.at(id1),trajs.at(id2));
}
