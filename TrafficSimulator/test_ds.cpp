// Standalone unit tests for all five structures. No SFML, no STL containers.
#include "CongestionAVLTree.h"
#include "DispatchQueue.h"
#include "IncidentBST.h"
#include "LookupHashTable.h"
#include "RoadGraph.h"
#include <fstream>
#include <iostream>
#include <string>

static int passed = 0;
static int failed = 0;
#define CHECK(condition)                                                        \
    do {                                                                        \
        if (condition) ++passed;                                                \
        else { ++failed; std::cout << "FAIL line " << __LINE__ << ": " #condition "\n"; } \
    } while (0)

static void testQueue() {
    DispatchQueue q;
    CHECK(q.isEmpty() && q.size() == 0);
    CHECK(q.dequeue().requestId == -1 && q.peek().requestId == -1);
    for (int i = 1; i <= 3; ++i) q.enqueue(EmergencyRequest{i, 0, 1, "INT_02", 3, i});
    CHECK(q.size() == 3 && q.peek().requestId == 1);
    CHECK(q.dequeue().requestId == 1);
    CHECK(q.dequeue().requestId == 2);
    CHECK(q.dequeue().requestId == 3);
    CHECK(q.isEmpty());
    q.enqueue(EmergencyRequest{4, 0, 1, "INT_02", 1, 4}); // reuse after emptying
    CHECK(q.peek().requestId == 4);
    q.clear();
    CHECK(q.isEmpty() && q.size() == 0);
}

static void testHashTable() {
    LookupHashTable t(1); // tiny start forces collisions and repeated rehashing
    for (int i = 0; i < 50; ++i) t.insert("KEY_" + std::to_string(i), i, "label");
    CHECK(t.size() == 50);
    CHECK(t.getBucketCount() > 1);
    CHECK(static_cast<float>(t.size()) / t.getBucketCount() <= 0.75f);
    LookupEntry e;
    bool allFound = true;
    for (int i = 0; i < 50; ++i) {
        allFound = allFound && t.search("KEY_" + std::to_string(i), e) && e.recordId == i;
    }
    CHECK(allFound);
    CHECK(e.next == nullptr);
    t.insert("KEY_7", 700, "updated");
    CHECK(t.size() == 50 && t.search("KEY_7", e) && e.recordId == 700 && e.label == "updated");
    CHECK(t.remove("KEY_7") && !t.search("KEY_7", e) && t.size() == 49);
    CHECK(!t.remove("KEY_7"));
    CHECK(t.saveToFile("test_vehicles.tmp"));
    LookupHashTable copy;
    CHECK(copy.loadFromFile("test_vehicles.tmp") && copy.size() == 49);
    CHECK(!copy.loadFromFile("no_such_file.tmp") && copy.size() == 49);
    { std::ofstream bad("test_bad.tmp"); bad << "garbage\nX|abc|y\n|4|z\nOK|4|fine\r\n"; }
    CHECK(copy.loadFromFile("test_bad.tmp") && copy.size() == 1);
    CHECK(copy.search("OK", e) && e.label == "fine");
}

static void testAvl() {
    CongestionAVLTree tree;
    for (int i = 1; i <= 100; ++i) tree.insert(RoadCongestionRecord{i, 0, 1, "r", i * 0.05f}); // RR
    CHECK(tree.size() == 100 && tree.isBalanced() && tree.getHeight() <= 9);
    RoadCongestionRecord top[5];
    CHECK(tree.getTopCongestedRoads(top, 5) == 5);
    CHECK(top[0].roadId == 100 && top[4].roadId == 96);
    bool allRemoved = true;
    for (int i = 1; i <= 100; i += 2) allRemoved = tree.remove(i * 0.05f, i) && allRemoved;
    CHECK(allRemoved && tree.size() == 50 && tree.isBalanced());
    CHECK(!tree.remove(123.0f, 1));
    tree.clear();
    CHECK(tree.size() == 0 && tree.getTopCongestedRoads(top, 5) == 0);

    const float shapes[4][3] = {{3, 2, 1}, {3, 1, 2}, {1, 2, 3}, {1, 3, 2}}; // LL LR RR RL
    for (int s = 0; s < 4; ++s) {
        CongestionAVLTree t;
        for (int i = 0; i < 3; ++i) t.insert(RoadCongestionRecord{i, 0, 1, "r", shapes[s][i]});
        CHECK(t.getHeight() == 2 && t.isBalanced());
    }
    for (int i = 1; i <= 3; ++i) tree.insert(RoadCongestionRecord{i, 0, 1, "same", 2.0f});
    CHECK(tree.size() == 3); // equal scores stay distinct
    CHECK(tree.getTopCongestedRoads(top, 5) == 3 && top[0].roadId == 3 && top[2].roadId == 1);
}

static void testBst() {
    IncidentBST tree;
    for (int i = 1; i <= 15; ++i) tree.insert(IncidentRecord{1000 + i, i, 0, "T", "n"});
    CHECK(tree.size() == 15 && tree.getHeight() == 15); // documented worst case
    tree.rebalance();
    CHECK(tree.size() == 15 && tree.getHeight() == 4);
    IncidentRecord r;
    CHECK(tree.searchByTimestamp(1007, r) && r.incidentId == 7);
    CHECK(!tree.searchByTimestamp(5000, r));
    tree.insert(IncidentRecord{1007, 2, 3, "DUP_TIME", "a|b"});
    CHECK(tree.searchByTimestamp(1007, r) && r.incidentId == 2);
    IncidentRecord out[20];
    CHECK(tree.queryRange(1005, 1008, out, 20) == 5);
    CHECK(out[0].timestamp == 1005 && out[2].incidentId == 2 && out[4].timestamp == 1008);
    CHECK(tree.queryRange(1000, 2000, out, 3) == 3);
    CHECK(tree.queryRange(2000, 1000, out, 20) == 0);
    CHECK(tree.saveToFile("test_history.tmp"));
    IncidentBST loaded;
    CHECK(loaded.loadFromFile("test_history.tmp"));
    CHECK(loaded.size() == tree.size() && loaded.getHeight() == tree.getHeight());
    CHECK(loaded.searchByTimestamp(1007, r) && r.notes == "a|b");
    CHECK(tree.remove(1008, 8));  // root: two children
    CHECK(tree.remove(1001, 1));  // leaf
    CHECK(!tree.remove(1001, 1));
    CHECK(tree.size() == 14);
    CHECK(tree.queryRange(0, 9999, out, 20) == 14);
    bool ordered = true;
    for (int i = 1; i < 14; ++i) ordered = ordered && out[i - 1].timestamp <= out[i].timestamp;
    CHECK(ordered);
    CHECK(!loaded.loadFromFile("no_such_file.tmp"));
}

static void testGraphAndSync() {
    RoadGraph g(1); // forces array resizing
    for (int i = 0; i < 5; ++i) g.addIntersection("INT_" + std::to_string(i), "n", i * 10.0f, 0.0f);
    CHECK(g.getVertexCount() == 5);
    const int direct = g.addRoad(0, 2, "direct", 5.0f, 1.0f);
    CHECK(direct > 0);
    CHECK(g.addRoad(0, 1, "a", 1.0f, 1.0f) > 0);
    CHECK(g.addRoad(1, 2, "b", 1.0f, 2.0f) > 0);
    CHECK(g.addRoad(2, 3, "c", 1.0f, 1.0f) > 0);
    CHECK(g.addRoad(1, 1, "self", 1.0f, 1.0f) == -1);
    CHECK(g.addRoad(2, 0, "duplicate", 1.0f, 1.0f) == -1);
    CHECK(g.addRoad(0, 99, "bad", 1.0f, 1.0f) == -1);
    CHECK(g.addRoad(0, 3, "negative", -1.0f, 1.0f) == -1);

    int path[8];
    int length = 0;
    float cost = g.findShortestPath(0, 3, path, length, 8);
    CHECK(cost > 3.99f && cost < 4.01f && length == 4 && path[1] == 1 && path[2] == 2);
    CHECK(g.findShortestPath(0, 4, path, length, 8) < 0.0f && length == 0); // isolated
    CHECK(!g.isReachable(0, 4) && g.isReachable(3, 0));
    CHECK(g.findShortestPath(2, 2, path, length, 8) == 0.0f && length == 1);
    CHECK(g.findShortestPath(0, 3, path, length, 2) < 0.0f); // buffer too small

    // Cross-structure invariant: block, then reopen, must never duplicate a road.
    CongestionAVLTree avl;
    avl.insert(RoadCongestionRecord{direct, 0, 2, "direct", 1.0f});
    for (int step = 0; step < 4; ++step) {
        const bool block = (step % 2 == 0);
        float oldScore = 0.0f;
        int roadId = 0;
        std::string name;
        CHECK(g.updateRoadTraffic(2, 0, 1.0f, block, oldScore, roadId, name));
        CHECK(avl.remove(oldScore, roadId));
        avl.insert(RoadCongestionRecord{roadId, 0, 2, name, block ? BLOCKED_ROAD_SCORE : 1.0f});
        CHECK(avl.size() == 1);
    }

    float oldScore = 0.0f;
    int roadId = 0;
    std::string name;
    CHECK(g.updateRoadTraffic(1, 2, 2.0f, true, oldScore, roadId, name));
    cost = g.findShortestPath(0, 3, path, length, 8);
    CHECK(cost > 5.99f && cost < 6.01f && length == 3); // rerouted over the direct road
    CHECK(g.updateRoadTraffic(0, 2, 1.0f, true, oldScore, roadId, name));
    CHECK(!g.isReachable(0, 3));
    CHECK(!g.updateRoadTraffic(0, 4, 1.0f, false, oldScore, roadId, name));

    CHECK(g.saveToFile("test_roads.tmp"));
    RoadGraph loaded;
    CHECK(loaded.loadFromFile("test_roads.tmp"));
    CHECK(loaded.getVertexCount() == 5 && !loaded.isReachable(0, 3));
    CHECK(!loaded.loadFromFile("no_such_file.tmp") && loaded.getVertexCount() == 5);
    { std::ofstream bad("test_bad.tmp"); bad << "V|A|a|oops|2\n"; }
    CHECK(!loaded.loadFromFile("test_bad.tmp") && loaded.getVertexCount() == 5);
    loaded.clear();
    CHECK(loaded.getVertexCount() == 0 && loaded.getNeighbors(0) == nullptr);
}

int main() {
    testQueue();
    testHashTable();
    testAvl();
    testBst();
    testGraphAndSync();
    std::cout << passed << " checks passed, " << failed << " failed\n";
    return failed == 0 ? 0 : 1;
}
