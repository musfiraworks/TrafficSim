#ifndef ROAD_GRAPH_H
#define ROAD_GRAPH_H

#include <string>

// Congestion score that ranks a blocked road above every open road.
// Open-road multipliers must stay strictly below this value.
const float BLOCKED_ROAD_SCORE = 9.9f;

// A vertex of the road network.
struct Intersection {
    int id = -1;         // index into the vertex array
    std::string code;    // e.g. "INT_01"
    std::string name;    // e.g. "F-6 Markaz"
    float x = 0.0f;      // map position
    float y = 0.0f;
    bool active = false; // inactive vertices are ignored by routing
};

// One directed adjacency-list node.
struct RoadEdge {
    int roadId = -1;          // shared by both directions of a two-way road
    int toId = -1;            // destination vertex
    std::string roadName;
    float baseDistance = 0.0f; // km
    float congestion = 1.0f;   // multiplier; kept while blocked so reopening restores it
    bool blocked = false;      // skipped by routing and reachability
    RoadEdge* next = nullptr;  // next edge leaving the same vertex
};

// Weighted adjacency-list graph. Effective weight = baseDistance * congestion.
class RoadGraph {
public:
    // Allocates the vertex and list-head arrays. Time: O(V) in the capacity
    explicit RoadGraph(int initialCapacity = 32);
    // Frees every edge and both arrays. Time: O(V + E)
    ~RoadGraph();
    // Copying is disabled: the graph owns raw pointers. Time: O(1)
    RoadGraph(const RoadGraph&) = delete;
    // Copy assignment is disabled for the same reason. Time: O(1)
    RoadGraph& operator=(const RoadGraph&) = delete;

    // Adds a vertex and returns its id, or -1 if code is empty. Time: O(1) amortized
    int addIntersection(const std::string& code, const std::string& name, float x, float y);
    // Adds a road; returns its roadId, or -1 on self-loop, bad id, bad weight or duplicate.
    // Time: O(degree(u) + degree(v)) when bidirectional
    int addRoad(int fromId, int toId, const std::string& roadName, float baseDistance,
                float congestion, bool bidirectional = true, bool blocked = false);
    // Updates both directions. outOldCongestion is the road's previous ranking score
    // (BLOCKED_ROAD_SCORE if it was blocked). Time: O(degree(u) + degree(v))
    bool updateRoadTraffic(int fromId, int toId, float newCongestion, bool blocked,
                           float& outOldCongestion, int& outRoadId, std::string& outRoadName);
    // Dijkstra with a linear-scan minimum; returns cost, or -1.0f if unreachable
    // or outPath is too small. Time: O(V^2 + E)
    float findShortestPath(int startId, int goalId, int* outPath, int& outPathLen, int maxPathLen) const;
    // Recursive DFS over open roads. Time: O(V + E)
    bool isReachable(int startId, int targetId) const;
    // Copies a vertex; false if the id is invalid. Time: O(1)
    bool getIntersection(int id, Intersection& outNode) const;
    // Head of a vertex's edge list (read only; change via updateRoadTraffic). Time: O(1)
    RoadEdge* getNeighbors(int id) const;
    // Number of vertices. Time: O(1)
    int getVertexCount() const;
    // Removes all vertices and edges, keeping capacity. Time: O(V + E)
    void clear();
    // Atomically replaces the graph from a V|/E| file; the current graph survives a
    // failed load. Bad edge lines are skipped, a bad vertex line fails. Time: O(V + E)
    // for a sparse road map (each edge insert also scans its endpoints' lists)
    bool loadFromFile(const std::string& filename);
    // Writes vertices, then each two-way road once (fromId < toId) in roadId order.
    // Time: O(V + E)
    bool saveToFile(const std::string& filename) const;

private:
    Intersection* vertices; // owned, length = capacity
    RoadEdge** adjLists;    // owned array of owned lists
    int vertexCount;
    int capacity;
    int nextRoadId;         // ids start at 1 and are never reused until clear()

    // True for an existing, active vertex. Time: O(1)
    bool isValid(int id) const;
    // Edge u -> v or nullptr. Time: O(degree(u))
    RoadEdge* findEdge(int fromId, int toId) const;
    // Doubles both arrays. Time: O(V)
    void grow();
    // Recursive helper for isReachable. Time: O(V + E)
    bool depthFirst(int current, int target, bool* visited) const;
    // Exchanges all internals, used for the atomic load. Time: O(1)
    void swapWith(RoadGraph& other);
};

#endif
