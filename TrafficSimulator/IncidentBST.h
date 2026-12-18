#ifndef INCIDENT_BST_H
#define INCIDENT_BST_H

#include <iostream>
#include <string>

// One logged traffic or dispatch event.
struct IncidentRecord {
    long long timestamp = 0; // logical tick (primary key)
    int incidentId = -1;     // unique id (tie-breaker)
    int locationId = -1;     // RoadGraph vertex id
    std::string type;        // "ACCIDENT", "SPIKE", "DISPATCH", ...
    std::string notes;       // free text
};

// Unbalanced BST ordered by (timestamp, incidentId).
// Honest worst case: live events arrive with increasing timestamps, so appends
// build a right-leaning chain (O(n) each). rebalance() restores O(log n) height.
class IncidentBST {
public:
    // Creates an empty tree. Time: O(1)
    IncidentBST();
    // Frees every node. Time: O(n)
    ~IncidentBST();
    // Copying is disabled: the tree owns raw nodes. Time: O(1)
    IncidentBST(const IncidentBST&) = delete;
    // Copy assignment is disabled for the same reason. Time: O(1)
    IncidentBST& operator=(const IncidentBST&) = delete;

    // Inserts a record; an identical key is updated. Time: O(log n) average, O(n) worst
    void insert(const IncidentRecord& record);
    // Finds the lowest-id record at a timestamp. Time: O(log n) average, O(n) worst
    bool searchByTimestamp(long long timestamp, IncidentRecord& outRec) const;
    // Removes the exact (timestamp, incidentId) key. Time: O(log n) average, O(n) worst
    bool remove(long long timestamp, int incidentId);
    // Copies records with startTime <= t <= endTime in chronological order. Time: O(n) worst
    int queryRange(long long startTime, long long endTime, IncidentRecord* outArray, int maxItems) const;
    // Replaces contents from a pre-order file, skipping bad lines.
    // Time: O(n log n) average, O(n^2) if the saved shape is a chain
    bool loadFromFile(const std::string& filename);
    // Writes records in pre-order so reloading rebuilds the same shape. Time: O(n)
    bool saveToFile(const std::string& filename) const;
    // Relinks the existing nodes into a height-balanced BST. Time: O(n)
    void rebalance();
    // Number of levels (0 when empty). Time: O(n)
    int getHeight() const;
    // Deletes all nodes. Time: O(n)
    void clear();
    // Number of records. Time: O(1)
    int size() const;

private:
    struct BSTNode {
        IncidentRecord data;
        BSTNode* left;  // earlier keys, owned
        BSTNode* right; // later keys, owned
    };
    BSTNode* root;  // owned; nullptr when empty
    int nodeCount; // number of nodes

    // -1, 0 or 1 comparing two composite keys. Time: O(1)
    static int compareKeys(long long timeA, int idA, long long timeB, int idB);
    // Recursive insert. Time: O(h)
    BSTNode* insertNode(BSTNode* node, const IncidentRecord& record);
    // Recursive remove. Time: O(h)
    BSTNode* removeNode(BSTNode* node, long long timestamp, int incidentId, bool& removed);
    // Pruned in-order walk. Time: O(n) worst
    static void collectRange(const BSTNode* node, long long startTime, long long endTime,
                             IncidentRecord* out, int maxItems, int& written);
    // Recursive pre-order writer. Time: O(n)
    static void writePreOrder(const BSTNode* node, std::ostream& out);
    // Fills an array with node pointers in key order. Time: O(n)
    static void collectNodes(BSTNode* node, BSTNode** nodes, int& index);
    // Builds a balanced subtree from nodes[low..high]. Time: O(high - low + 1)
    static BSTNode* buildBalanced(BSTNode** nodes, int low, int high);
    // Subtree height. Time: O(n)
    static int heightOf(const BSTNode* node);
    // Post-order deletion. Time: O(n)
    static void destroy(BSTNode* node);
};

#endif
