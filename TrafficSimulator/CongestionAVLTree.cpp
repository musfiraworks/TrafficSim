#include "CongestionAVLTree.h"

CongestionAVLTree::CongestionAVLTree() : root(nullptr), nodeCount(0) {}

CongestionAVLTree::~CongestionAVLTree() { clear(); }

int CongestionAVLTree::compareKeys(float scoreA, int idA, float scoreB, int idB) {
    if (scoreA < scoreB) return -1;
    if (scoreA > scoreB) return 1;
    if (idA < idB) return -1; // tie on score: order by road id
    if (idA > idB) return 1;
    return 0;
}

int CongestionAVLTree::height(const AVLNode* node) { return node == nullptr ? 0 : node->height; }

int CongestionAVLTree::balanceFactor(const AVLNode* node) {
    return node == nullptr ? 0 : height(node->left) - height(node->right);
}

void CongestionAVLTree::updateHeight(AVLNode* node) {
    const int l = height(node->left);
    const int r = height(node->right);
    node->height = 1 + (l > r ? l : r);
}

CongestionAVLTree::AVLNode* CongestionAVLTree::rotateLeft(AVLNode* node) {
    AVLNode* pivot = node->right;
    node->right = pivot->left; // middle subtree changes parent
    pivot->left = node;
    updateHeight(node);        // child first, then the new root
    updateHeight(pivot);
    return pivot;
}

CongestionAVLTree::AVLNode* CongestionAVLTree::rotateRight(AVLNode* node) {
    AVLNode* pivot = node->left;
    node->left = pivot->right;
    pivot->right = node;
    updateHeight(node);
    updateHeight(pivot);
    return pivot;
}

CongestionAVLTree::AVLNode* CongestionAVLTree::rebalance(AVLNode* node) {
    updateHeight(node);
    const int balance = balanceFactor(node);
    if (balance > 1) {                                                        // left heavy
        if (balanceFactor(node->left) < 0) node->left = rotateLeft(node->left); // LR
        return rotateRight(node);                                             // LL
    }
    if (balance < -1) {                                                           // right heavy
        if (balanceFactor(node->right) > 0) node->right = rotateRight(node->right); // RL
        return rotateLeft(node);                                                  // RR
    }
    return node;
}

void CongestionAVLTree::insert(const RoadCongestionRecord& record) {
    if (record.congestionScore != record.congestionScore) return; // NaN would break ordering
    root = insertNode(root, record);
}

CongestionAVLTree::AVLNode* CongestionAVLTree::insertNode(AVLNode* node, const RoadCongestionRecord& record) {
    if (node == nullptr) {
        ++nodeCount;
        return new AVLNode{record, 1, nullptr, nullptr};
    }
    const int order = compareKeys(record.congestionScore, record.roadId,
                                  node->data.congestionScore, node->data.roadId);
    if (order < 0) node->left = insertNode(node->left, record);
    else if (order > 0) node->right = insertNode(node->right, record);
    else { node->data = record; return node; }
    return rebalance(node); // fix heights and balance while unwinding
}

bool CongestionAVLTree::remove(float congestionScore, int roadId) {
    bool removed = false;
    root = removeNode(root, congestionScore, roadId, removed);
    return removed;
}

CongestionAVLTree::AVLNode* CongestionAVLTree::removeNode(AVLNode* node, float score, int roadId, bool& removed) {
    if (node == nullptr) return nullptr; // key not present
    const int order = compareKeys(score, roadId, node->data.congestionScore, node->data.roadId);
    if (order < 0) {
        node->left = removeNode(node->left, score, roadId, removed);
    } else if (order > 0) {
        node->right = removeNode(node->right, score, roadId, removed);
    } else {
        removed = true;
        if (node->left == nullptr || node->right == nullptr) { // zero or one child
            AVLNode* child = node->left != nullptr ? node->left : node->right;
            delete node;
            --nodeCount;
            return child;
        }
        // Two children: copy the in-order successor up, then delete it below.
        const AVLNode* successor = node->right;
        while (successor->left != nullptr) successor = successor->left;
        node->data = successor->data;
        bool ignored = false;
        node->right = removeNode(node->right, node->data.congestionScore, node->data.roadId, ignored);
    }
    return rebalance(node);
}

void CongestionAVLTree::collectTop(const AVLNode* node, RoadCongestionRecord* out, int maxCount, int& written) {
    if (node == nullptr || written >= maxCount) return;
    collectTop(node->right, out, maxCount, written); // larger keys first
    if (written >= maxCount) return;
    out[written++] = node->data;
    collectTop(node->left, out, maxCount, written);
}

int CongestionAVLTree::getTopCongestedRoads(RoadCongestionRecord* outList, int maxCount) const {
    if (outList == nullptr || maxCount <= 0) return 0;
    int written = 0;
    collectTop(root, outList, maxCount, written);
    return written;
}

int CongestionAVLTree::size() const { return nodeCount; }

int CongestionAVLTree::getHeight() const { return height(root); }

int CongestionAVLTree::checkedHeight(const AVLNode* node) {
    if (node == nullptr) return 0;
    const int l = checkedHeight(node->left);
    const int r = checkedHeight(node->right);
    if (l < 0 || r < 0 || l - r > 1 || r - l > 1) return -1;
    const int actual = 1 + (l > r ? l : r);
    return actual == node->height ? actual : -1;
}

bool CongestionAVLTree::isBalanced() const { return checkedHeight(root) >= 0; }

void CongestionAVLTree::destroy(AVLNode* node) {
    if (node == nullptr) return;
    destroy(node->left);
    destroy(node->right);
    delete node;
}

void CongestionAVLTree::clear() {
    destroy(root);
    root = nullptr;
    nodeCount = 0;
}
