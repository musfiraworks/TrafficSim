#include "IncidentBST.h"
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace {
// Replaces characters that would corrupt the one-record-per-line format. Time: O(length)
std::string cleanField(std::string text, bool stripPipes) {
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '\n' || text[i] == '\r') text[i] = ' ';
        else if (stripPipes && text[i] == '|') text[i] = '/';
    }
    return text;
}
// Strict integer parse: the whole field must be a number. Time: O(length)
bool parseNumber(const std::string& text, long long& out) {
    if (text.empty()) return false;
    char* end = nullptr;
    out = std::strtoll(text.c_str(), &end, 10);
    return *end == '\0';
}
}

IncidentBST::IncidentBST() : root(nullptr), nodeCount(0) {}

IncidentBST::~IncidentBST() { clear(); }

int IncidentBST::compareKeys(long long timeA, int idA, long long timeB, int idB) {
    if (timeA < timeB) return -1;
    if (timeA > timeB) return 1;
    if (idA < idB) return -1;
    if (idA > idB) return 1;
    return 0;
}

void IncidentBST::insert(const IncidentRecord& record) { root = insertNode(root, record); }

IncidentBST::BSTNode* IncidentBST::insertNode(BSTNode* node, const IncidentRecord& record) {
    if (node == nullptr) {
        ++nodeCount;
        return new BSTNode{record, nullptr, nullptr};
    }
    const int order = compareKeys(record.timestamp, record.incidentId,
                                  node->data.timestamp, node->data.incidentId);
    if (order < 0) node->left = insertNode(node->left, record);
    else if (order > 0) node->right = insertNode(node->right, record);
    else node->data = record;
    return node;
}

bool IncidentBST::searchByTimestamp(long long timestamp, IncidentRecord& outRec) const {
    const BSTNode* node = root;
    bool found = false;
    while (node != nullptr) {
        if (timestamp < node->data.timestamp) {
            node = node->left;
        } else if (timestamp > node->data.timestamp) {
            node = node->right;
        } else {
            outRec = node->data;
            found = true;
            node = node->left; // an equal timestamp with a smaller id can only be left
        }
    }
    return found;
}

bool IncidentBST::remove(long long timestamp, int incidentId) {
    bool removed = false;
    root = removeNode(root, timestamp, incidentId, removed);
    return removed;
}

IncidentBST::BSTNode* IncidentBST::removeNode(BSTNode* node, long long timestamp, int incidentId, bool& removed) {
    if (node == nullptr) return nullptr;
    const int order = compareKeys(timestamp, incidentId, node->data.timestamp, node->data.incidentId);
    if (order < 0) {
        node->left = removeNode(node->left, timestamp, incidentId, removed);
    } else if (order > 0) {
        node->right = removeNode(node->right, timestamp, incidentId, removed);
    } else {
        removed = true;
        if (node->left == nullptr || node->right == nullptr) {
            BSTNode* child = node->left != nullptr ? node->left : node->right;
            delete node;
            --nodeCount;
            return child;
        }
        const BSTNode* successor = node->right; // smallest key in the right subtree
        while (successor->left != nullptr) successor = successor->left;
        node->data = successor->data;
        bool ignored = false;
        node->right = removeNode(node->right, node->data.timestamp, node->data.incidentId, ignored);
    }
    return node;
}

void IncidentBST::collectRange(const BSTNode* node, long long startTime, long long endTime,
                               IncidentRecord* out, int maxItems, int& written) {
    if (node == nullptr || written >= maxItems) return;
    const long long t = node->data.timestamp;
    // Prune: the left side can only match if this node is not already too early.
    if (t >= startTime) collectRange(node->left, startTime, endTime, out, maxItems, written);
    if (written < maxItems && t >= startTime && t <= endTime) out[written++] = node->data;
    if (t <= endTime) collectRange(node->right, startTime, endTime, out, maxItems, written);
}

int IncidentBST::queryRange(long long startTime, long long endTime, IncidentRecord* outArray, int maxItems) const {
    if (outArray == nullptr || maxItems <= 0 || startTime > endTime) return 0;
    int written = 0;
    collectRange(root, startTime, endTime, outArray, maxItems, written);
    return written;
}

bool IncidentBST::loadFromFile(const std::string& filename) {
    std::ifstream in(filename);
    if (!in) return false;
    clear();
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line[line.size() - 1] == '\r') line.erase(line.size() - 1);
        std::istringstream fields(line);
        std::string timeText, idText, locationText, type, notes;
        if (!std::getline(fields, timeText, '|') || !std::getline(fields, idText, '|') ||
            !std::getline(fields, locationText, '|') || !std::getline(fields, type, '|')) continue;
        std::getline(fields, notes); // last field may be empty or contain '|'
        long long time = 0, id = 0, location = 0;
        if (!parseNumber(timeText, time) || !parseNumber(idText, id) ||
            !parseNumber(locationText, location)) continue;
        insert(IncidentRecord{time, static_cast<int>(id), static_cast<int>(location), type, notes});
    }
    return true;
}

void IncidentBST::writePreOrder(const BSTNode* node, std::ostream& out) {
    if (node == nullptr) return;
    const IncidentRecord& r = node->data;
    out << r.timestamp << '|' << r.incidentId << '|' << r.locationId << '|'
        << cleanField(r.type, true) << '|' << cleanField(r.notes, false) << '\n';
    writePreOrder(node->left, out);
    writePreOrder(node->right, out);
}

bool IncidentBST::saveToFile(const std::string& filename) const {
    std::ofstream out(filename);
    if (!out) return false;
    writePreOrder(root, out);
    return static_cast<bool>(out);
}

void IncidentBST::collectNodes(BSTNode* node, BSTNode** nodes, int& index) {
    if (node == nullptr) return;
    collectNodes(node->left, nodes, index);
    nodes[index++] = node;
    collectNodes(node->right, nodes, index);
}

IncidentBST::BSTNode* IncidentBST::buildBalanced(BSTNode** nodes, int low, int high) {
    if (low > high) return nullptr;
    const int mid = low + (high - low) / 2;
    nodes[mid]->left = buildBalanced(nodes, low, mid - 1);
    nodes[mid]->right = buildBalanced(nodes, mid + 1, high);
    return nodes[mid];
}

void IncidentBST::rebalance() {
    if (nodeCount < 3) return;
    BSTNode** nodes = new BSTNode*[nodeCount]; // temporary; does not own the nodes
    int index = 0;
    collectNodes(root, nodes, index);
    root = buildBalanced(nodes, 0, nodeCount - 1);
    delete[] nodes;
}

int IncidentBST::heightOf(const BSTNode* node) {
    if (node == nullptr) return 0;
    const int l = heightOf(node->left);
    const int r = heightOf(node->right);
    return 1 + (l > r ? l : r);
}

int IncidentBST::getHeight() const { return heightOf(root); }

void IncidentBST::destroy(BSTNode* node) {
    if (node == nullptr) return;
    destroy(node->left);
    destroy(node->right);
    delete node;
}

void IncidentBST::clear() {
    destroy(root);
    root = nullptr;
    nodeCount = 0;
}

int IncidentBST::size() const { return nodeCount; }
