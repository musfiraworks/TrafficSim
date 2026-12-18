#ifndef CONGESTION_AVL_TREE_H
#define CONGESTION_AVL_TREE_H

#include <string>

// Live congestion state of one road.
struct RoadCongestionRecord {
    int roadId = -1;               // stable road id from RoadGraph (tie-breaker)
    int fromId = -1;               // one endpoint vertex
    int toId = -1;                 // other endpoint vertex
    std::string roadName;          // display name
    float congestionScore = 0.0f;  // multiplier, or 9.9 when blocked
};

// AVL tree ordered by the composite key (congestionScore, roadId), so roads with
// equal scores never overwrite each other.
class CongestionAVLTree {
public:
    // Creates an empty tree. Time: O(1)
    CongestionAVLTree();
    // Frees every node. Time: O(n)
    ~CongestionAVLTree();
    // Copying is disabled: the tree owns raw nodes. Time: O(1)
    CongestionAVLTree(const CongestionAVLTree&) = delete;
    // Copy assignment is disabled for the same reason. Time: O(1)
    CongestionAVLTree& operator=(const CongestionAVLTree&) = delete;

    // Inserts and rebalances; an identical key is updated in place. Time: O(log n)
    void insert(const RoadCongestionRecord& record);
    // Removes the exact (score, roadId) key and rebalances. Time: O(log n)
    bool remove(float congestionScore, int roadId);
    // Fills outList with up to maxCount roads, most congested first. Time: O(k + log n)
    int getTopCongestedRoads(RoadCongestionRecord* outList, int maxCount) const;
    // Number of records. Time: O(1)
    int size() const;
    // Height of the root (0 when empty). Time: O(1)
    int getHeight() const;
    // Verifies the AVL balance and stored heights at every node. Time: O(n)
    bool isBalanced() const;
    // Deletes all nodes. Time: O(n)
    void clear();

private:
    struct AVLNode {
        RoadCongestionRecord data;
        int height;     // leaf = 1
        AVLNode* left;  // smaller keys, owned
        AVLNode* right; // larger keys, owned
    };
    AVLNode* root;  // owned; nullptr when empty
    int nodeCount; // number of nodes

    // -1, 0 or 1 comparing (scoreA, idA) with (scoreB, idB). Time: O(1)
    static int compareKeys(float scoreA, int idA, float scoreB, int idB);
    // Stored height, 0 for nullptr. Time: O(1)
    static int height(const AVLNode* node);
    // height(left) - height(right). Time: O(1)
    static int balanceFactor(const AVLNode* node);
    // Recomputes a node's height from its children. Time: O(1)
    static void updateHeight(AVLNode* node);
    // Left rotation; returns the new subtree root. Time: O(1)
    static AVLNode* rotateLeft(AVLNode* node);
    // Right rotation; returns the new subtree root. Time: O(1)
    static AVLNode* rotateRight(AVLNode* node);
    // Applies the LL, LR, RR or RL case if needed. Time: O(1)
    static AVLNode* rebalance(AVLNode* node);
    // Recursive insert. Time: O(log n)
    AVLNode* insertNode(AVLNode* node, const RoadCongestionRecord& record);
    // Recursive remove. Time: O(log n)
    AVLNode* removeNode(AVLNode* node, float score, int roadId, bool& removed);
    // Reverse in-order walk that stops after maxCount. Time: O(k + log n)
    static void collectTop(const AVLNode* node, RoadCongestionRecord* out, int maxCount, int& written);
    // Post-order deletion. Time: O(n)
    static void destroy(AVLNode* node);
    // Real height, or -1 if any AVL invariant is broken. Time: O(n)
    static int checkedHeight(const AVLNode* node);
};

#endif
