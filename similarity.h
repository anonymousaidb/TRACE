#ifndef SIMILARITY_H
#define SIMILARITY_H


#include "DB_structure.h"
#include "Range.h"
float chamferDistance(const std::vector<SpatioTemporalData>& points1, const std::vector<SpatioTemporalData>& points2);

float hausdorffDistance(const std::vector<SpatioTemporalData>& points1, const std::vector<SpatioTemporalData>& points2);

float point_cloud_similar_query(SpatialBounds &range1, SpatialBounds &range2,float min_time,float max_time,std::vector<DBOctreeNode> &nodes, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool);

float point_cloud_similar_query_groudtruth(SpatialBounds &range1, SpatialBounds &range2,float min_time,float max_time,std::vector<DBOctreeNode> &nodes, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool);

float trajectory_similarity_query(int id1,int id2,std::function<float(const Trajectory&, const Trajectory&)> distance_function);

PointSetObject point_cloud_kNN(SpatialBounds &range, std::vector<SpatioTemporalData> &center,int k,float min_time,float max_time,std::vector<DBOctreeNode> &nodes, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool);

PointSetObject point_cloud_kNN(SpatialBounds &range, std::vector<SpatioTemporalData> &center,int k,float min_time,float max_time,std::vector<DBOctreeNode> &nodes, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool,double &db_time);

PointSetObject point_cloud_kNN_groundtruth(SpatialBounds &range, std::vector<SpatioTemporalData> &center,int k,float min_time,float max_time, std::function<float(const std::vector<SpatioTemporalData>&, const std::vector<SpatioTemporalData>&)> distance_function,DataType type,ThreadPoolWrapper &thread_pool);
#endif