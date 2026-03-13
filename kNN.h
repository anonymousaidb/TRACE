#include "DB_structure.h"
#ifndef kNN_H
#define kNN_H
class KdtreeKNN{
    public:
 
    struct NodeItem{
        SpatialBounds bound;
        int id;
        float dis;
    };
    struct DataItem{
        float dis;
        SpatioTemporalData point;
    };
    static bool cmp_data(const DataItem &first, const DataItem &second);

    static std::unordered_map<int,std::unordered_map<int,std::vector<DBKdtreeNode> >> all_kd_nodes;
    
    static void kNN_kdtree(std::vector<DBKdtreeNode> &kdtree_nodes,SpatialPoint center,int k,float min_time,float max_time,std::priority_queue<DataItem, std::vector<DataItem>, std::function<bool(const DataItem&, const DataItem&)>> &dataPQ,SpatialBounds &octree_leaf_bound,DataType type);




    static void kNN_kdtree_(std::vector<DBKdtreeNode> &kdtree_nodes,SpatialPoint &center,int k,float min_time,float max_time,std::priority_queue<DataItem, std::vector<DataItem>, std::function<bool(const DataItem&, const DataItem&)>> &dataPQ,SpatialBounds &octree_leaf_bound,DataType type);
};


class OctreeKNN{
    public:
    struct NodeItem{
        int id;
        float dis;
    };
    static int load_from_db;
    static bool approximate; 
    using DataItem = KdtreeKNN::DataItem;
    static std::vector<std::pair<float,SpatioTemporalData>> kNN_octree(std::vector<DBOctreeNode> &nodes,SpatialPoint &center,int k,float min_time,float max_time,DataType type,double &db_time,BinaryKVStorage &bs);
    static std::vector<std::pair<float,SpatioTemporalData>> kNN_groudtruth(std::vector<DBOctreeNode> &nodes,SpatialPoint &center,int k,float min_time,float max_time,DataType type);
    static std::vector<std::pair<float,SpatioTemporalData>> para_kNN_groudtruth(SpatialPoint &center, int k, float min_time,float max_time,DataType type);
};

int kNN_validation(SpatioTemporalData center, int k, std::vector<SpatioTemporalData> array1, std::vector<SpatioTemporalData> array2);
#endif