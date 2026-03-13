#ifndef OCTREENODE_H
#define OCTREENODE_H
#include "DSTdata.h"
#include <string>
#include <vector>
#include <cstddef>

struct OctreeNode {
    Bounds bound;                              // Bounding box of the node
    std::vector<int> points;                   // Indices of Points contained in this node
    OctreeNode* children[8] = {nullptr};       // Pointers to octants
    int id;                                    // Node ID
    int64_t pointCount;                        // Number of points in this node
    int level;                                 // Level of the node in the octree
    bool is_leaf;                              // Flag indicating whether this node is a leaf

    OctreeNode();                              // Default constructor
    OctreeNode(const Bounds& b, int level = 0); // Parameterized constructor
    ~OctreeNode();                             // Destructor

    bool isLeaf() const;                       // Check if the node is a leaf
    void convertToLeaf();                      // Convert to leaf node

    // Static functions
    static void saveNode(const OctreeNode* node, std::ofstream& out); // Save a node to a file
    static OctreeNode* loadNode(std::ifstream& in);                   // Load a node from a file
    static void saveOctree(const OctreeNode* root, const std::string& filename); // Save octree to a file
    static OctreeNode* loadOctree(const std::string& filename);      // Load octree from a file
};



 void AddIdForOctreeNode(OctreeNode* node,long long &id_count);

 OctreeNode* copyOctreeNode(const OctreeNode* source);

 bool compareOctrees(const OctreeNode* node1, const OctreeNode* node2) ;


// Function to recursively collect all leaf nodes
 void getLeafNodes(OctreeNode* node, std::vector< OctreeNode*>& leaves);


#endif // OCTREENODE_H
