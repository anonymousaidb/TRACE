#include <boost/asio.hpp>
#include <boost/asio/thread_pool.hpp>
#include "Oktree-Index.h"

std::int64_t readLocalSampleFile(int chunk_id, vector<SpatioTemporalData> &dataPoint)
{
    std::ifstream file(data_dir + "/chunk_data/chunk_data_" + std::to_string(chunk_id) + ".bin", std::ios::binary);
    if (!file)
    {
        std::cerr << "readLocalSampleFile Error opening file for reading." << std::endl;
        return -1;
    }

    file.seekg(0, std::ios::end);
    std::streamsize file_size = file.tellg();
    file.seekg(0, std::ios::beg);

    std::size_t num_elements = file_size / sizeof(SpatioTemporalData);
    if (file_size % sizeof(SpatioTemporalData) != 0)
    {
        std::cerr << "File size is not a multiple of the element size. Data might be corrupted." << std::endl;
        return -1;
    }

    std::vector<SpatioTemporalData> buffer(num_elements);
    file.read(reinterpret_cast<char *>(buffer.data()), file_size);

    if (!file)
    {
        std::cerr << "Error reading file. Only " << file.gcount() << " bytes were read." << std::endl;
        return -1;
    }

    dataPoint = std::move(buffer);
    file.close();
    return 0;
}



struct KdtreeNode {
    SpatioTemporalData point;
    KdtreeNode* left;
    KdtreeNode* right;
    uint8_t axis;
    int id;

    KdtreeNode(const SpatioTemporalData& pt, uint8_t split_axis, int node_id)
        : point(pt), left(nullptr), right(nullptr), axis(split_axis), id(node_id) {}
};

//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//


uint8_t KDTreeBuilder::findDivisionAxis(const std::vector<SpatioTemporalData>& points, int start, int end) {
    float min_x = points[start].x, max_x = points[start].x;
    float min_y = points[start].y, max_y = points[start].y;
    float min_z = points[start].z, max_z = points[start].z;

    for (int i = start + 1; i < end; ++i) {
        min_x = std::min(min_x, points[i].x);
        max_x = std::max(max_x, points[i].x);
        min_y = std::min(min_y, points[i].y);
        max_y = std::max(max_y, points[i].y);
        min_z = std::min(min_z, points[i].z);
        max_z = std::max(max_z, points[i].z);
    }

    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;

    if (range_x >= range_y && range_x >= range_z) return 0;
    if (range_y >= range_x && range_y >= range_z) return 1;
    return 2;
}

KdtreeNode* KDTreeBuilder::buildRecursive(std::vector<SpatioTemporalData>& points, int start, int end, int depth) {
    if (start >= end) {
        return nullptr;
    }
    if (start + 1 == end) {
        return new KdtreeNode(points[start], findDivisionAxis(points, start, end), id_count++);
    }

    uint8_t axis = findDivisionAxis(points, start, end);
    int mid = start + (end - start) / 2;

    std::nth_element(points.begin() + start, points.begin() + mid, points.begin() + end,
        [axis](const SpatioTemporalData& a, const SpatioTemporalData& b) {
            return (axis == 0 ? a.x : (axis == 1 ? a.y : a.z)) <
                   (axis == 0 ? b.x : (axis == 1 ? b.y : b.z));
        });

    KdtreeNode* node = new KdtreeNode(points[mid], axis, id_count++);
    if (start < mid) {
        node->left = buildRecursive(points, start, mid, depth + 1);
    }
    if (mid + 1 < end) {
        node->right = buildRecursive(points, mid + 1, end, depth + 1);
    }
    return node;
}

void KDTreeBuilder::deleteTree(KdtreeNode* node) {
    if (!node) return;
    deleteTree(node->left);
    deleteTree(node->right);
    delete node;
}

KDTreeBuilder::~KDTreeBuilder() {
    deleteTree(root);
}

void KDTreeBuilder::buildKdTree(std::vector<SpatioTemporalData>& points) {
    if (points.empty()) {
        root = nullptr;
        return;
    }
    root = buildRecursive(points, 0, points.size(), 0);
    if (root->id != 0) {
        deleteTree(root);
        root = nullptr;
        throw StringException("root id != 0");
    }
}

const KdtreeNode* KDTreeBuilder::getRoot() const {
    return root;
}

std::vector<DBKdtreeNode> KDTreeBuilder::convert() {
    std::vector<DBKdtreeNode> result;
    if (!root) return result;
    result.resize(id_count);
    convert_to_db_type(root, 0, result);
    return result;
}

void KDTreeBuilder::convert_to_db_type(const KdtreeNode* node, int depth, std::vector<DBKdtreeNode>& result) {
    if (!node) return;
    DBKdtreeNode& db_node = result[node->id];
    db_node.division_axis = node->axis;
    db_node.id = node->id;
    db_node.left_child = (node->left != nullptr) ? node->left->id : -1;
    db_node.right_child = (node->right != nullptr) ? node->right->id : -1;
    db_node.point = node->point;
    convert_to_db_type(node->left, depth + 1, result);
    convert_to_db_type(node->right, depth + 1, result);
}


void newcreateTreeWithLeafNode(const OctreeNode *node,
                               const vector<SpatioTemporalData> &dataPoints, int chunk_id)
{

    std::vector<SpatioTemporalData> points;
    for (auto p_idx : node->points)
    {
        points.push_back(dataPoints[p_idx]);
    }
    if (points.size() == 0)
    {
        BinaryKVStorage bs(data_dir+"/kdtree");
        bs.write("kd_"+std::to_string(chunk_id)+"_"+std::to_string(node->id),std::vector<DBKdtreeNode>());
        return;
    }
    KDTreeBuilder builder;
    builder.buildKdTree(points);
    auto tree = builder.convert();
    BinaryKVStorage bs(data_dir+"/kdtree");
    bs.write("kd_"+std::to_string(chunk_id)+"_"+std::to_string(node->id),tree);
}

void para_createTreeWithLeafNode(int chunk_id, const vector<SpatioTemporalData> &dataPoints,
                                 const vector<OctreeNode *> &leafVector)
{
    boost::asio::thread_pool pool(max_concurrent_task_inside_chunk);
    for (int i = 0; i < leafVector.size(); i++)
    {
        OctreeNode *node = leafVector[i];
        boost::asio::post(pool, [&, node, chunk_id]()
                          { newcreateTreeWithLeafNode(node, dataPoints, chunk_id); });
    }
    pool.join();
}

OctreeNode *buildOctree(const Bounds &bound,
                        const std::vector<SpatioTemporalData> &dataPoints,
                        const std::vector<int> &pointIndices,
                        size_t leafSizeLimit)
{
    if (pointIndices.size() <= leafSizeLimit)
    {
        auto *node = new OctreeNode(bound);
        node->is_leaf = true;
        node->points = pointIndices;
        node->pointCount = pointIndices.size();
        return node;
    }

    auto *node = new OctreeNode(bound);
    node->is_leaf = false;
    node->pointCount = pointIndices.size();

    const auto &min = bound.min;
    const auto &max = bound.max;
    SpatioTemporalData center = {(min.x + max.x) / float(2.0),
                                 (min.y + max.y) / float(2.0),
                                 (min.z + max.z) / float(2.0)};

    Bounds childBounds[8];
    for (int i = 0; i < 8; ++i)
    {
        childBounds[i] = bound.getChildBounds(i, center);
    }

    std::vector<int> childIndices[8];
    for (int idx : pointIndices)
    {
        const auto &point = dataPoints[idx];
        for (int i = 0; i < 8; ++i)
        {
            if (childBounds[i].contains(point))
            {
                childIndices[i].push_back(idx);
                break;
            }
        }
    }

    for (int i = 0; i < 8; ++i)
    {
        if (!childIndices[i].empty())
        {
            node->children[i] = buildOctree(childBounds[i], dataPoints, childIndices[i], leafSizeLimit);
        }
    }

    return node;
}

OctreeNode *buildOctree(const Bounds &bound,
                        const std::vector<SpatioTemporalData> &dataPoints,
                        size_t leafSizeLimit)
{
    std::vector<int> pointIndices(dataPoints.size());
    std::iota(pointIndices.begin(), pointIndices.end(), 0);

    return buildOctree(bound, dataPoints, pointIndices, leafSizeLimit);
}

void encode_Octree(OctreeNode *node)
{
    int node_count = 0;
    std::queue<OctreeNode *> routes;
    routes.push(node);
    while (!routes.empty())
    {
        node = routes.front();
        routes.pop();
        node->id = node_count++;
        for (auto &child : node->children)
        {
            if (child)
            {
                routes.push(child);
            }
        }
    }
}
void doIndexing(Bounds bound, int chunk_id, std::vector<SpatioTemporalData> data, int octree_max_level, int max_point_per_leaf, int leaf_num)
{
    TimerClock tc;
    OctreeBuilder octree_builder(max_point_per_leaf);
    octree_builder.dataPoints = std::move(data);
    if (octree_builder.dataPoints.size() == 0)
    {
        std::vector<DBOctreeNode> dbNodes(1);
        dbNodes[0].bound = bound.to_spatial_bound();
        dbNodes[0].is_leaf = true;
        dbNodes[0].id = 0;
        dbNodes[0].oc_id = chunk_id;
        dbNodes[0].kd_id = 0;
        OctreeNodeManager::writeOctreeNodesToDatabase(chunk_id, dbNodes);
        auto tree = std::vector<DBKdtreeNode>(0);
        BinaryKVStorage bs(data_dir+"/kdtree");
        bs.write("kd_"+std::to_string(chunk_id)+"_"+std::to_string(dbNodes[0].id),tree);
        return;
    }
    index_loading_num += octree_builder.dataPoints.size();
    tc.tick();
    OctreeNode *octree_root = octree_builder.buildOctree(bound);//memory pointer
    encode_Octree(octree_root);
    std::vector<DBOctreeNode> dbNodes = convertOctreeToDB(octree_root, chunk_id);//pointer to vector
    OctreeNodeManager::writeOctreeNodesToDatabase(chunk_id, dbNodes);
    tc.tick();
    vector<OctreeNode *> leafVector;
    getLeafNodes(octree_root, leafVector);
    tc.tick();
    para_createTreeWithLeafNode(chunk_id, octree_builder.dataPoints, leafVector);
    ++finihsed_octree;
    delete octree_root;
}
void doIndexing(DBOctreeNode chunk_leaf, int octree_max_level, int max_point_per_leaf, int leaf_num)
{
    Bounds bound;
    int chunk_id = chunk_leaf.id;
    TimerClock tc;
    OctreeBuilder octree_builder(max_point_per_leaf);
    int readStatus = readLocalSampleFile(chunk_leaf.id, octree_builder.dataPoints);
    if (delete_files)
        std::remove((data_dir + "/chunk_data/chunk_data_" + std::to_string(chunk_id) + ".bin").c_str());
    if (readStatus == -1 || octree_builder.dataPoints.size() == 0)
    {
        std::vector<DBOctreeNode> dbNodes(1);
        dbNodes[0].bound = chunk_leaf.bound;
        dbNodes[0].is_leaf = true;
        dbNodes[0].id = 0;
        dbNodes[0].oc_id = chunk_leaf.id;
        dbNodes[0].kd_id = 0;
        OctreeNodeManager::writeOctreeNodesToDatabase(chunk_id, dbNodes);
        auto tree = std::vector<DBKdtreeNode>(0);
        KdTreeNodeManager::writeKdTreeNodesToDatabase(chunk_id, dbNodes[0].id, tree);
        return;
        throw StringException("空的节点应该已经被排除了,不应该还需要建立octree id:" + to_string(chunk_leaf.id));
    }
    index_loading_num += octree_builder.dataPoints.size();
    bound.min.x = chunk_leaf.bound.min.x;
    bound.min.y = chunk_leaf.bound.min.y;
    bound.min.z = chunk_leaf.bound.min.z;
    bound.max.x = chunk_leaf.bound.max.x;
    bound.max.y = chunk_leaf.bound.max.y;
    bound.max.z = chunk_leaf.bound.max.z;
    tc.tick();
    OctreeNode *octree_root = octree_builder.buildOctree(bound);
    encode_Octree(octree_root);
    std::vector<DBOctreeNode> dbNodes = convertOctreeToDB(octree_root, chunk_id);
    OctreeNodeManager::writeOctreeNodesToDatabase(chunk_id, dbNodes);
    tc.tick();
    vector<OctreeNode *> leafVector;
    getLeafNodes(octree_root, leafVector);
    tc.tick();
    para_createTreeWithLeafNode(chunk_id, octree_builder.dataPoints, leafVector);
    ++finihsed_octree;
    std::cout << "build in chunk:" << finihsed_octree << ":" << leaf_num << "\r";
}
void NestedIndexing()
{
    auto start = chrono::high_resolution_clock::now();
    boost::asio::thread_pool index_pool(max_concurrent_task_across_chunk);
    std::vector<DBOctreeNode> dbNodes = OctreeNodeManager::loadOctreeNodesFromDatabase(-1);
    int leaf_num = 0;
    {
        std::vector<DBOctreeNode> leaves;
        get_leaf_nodes(dbNodes, leaves);
        leaf_num = leaves.size();
    }
    for (int i = 0; i < dbNodes.size(); ++i)
    {
        if (dbNodes[i].is_leaf)
        {
            boost::asio::post(index_pool,[&dbNodes,i,leaf_num](){
                doIndexing(dbNodes[i], octree_max_level, max_point_per_leaf, leaf_num);
            });
        }
    }
    index_pool.join();
    std::cout << "所有索引构建完成" << std::endl;
}