#include "RoadGraph.h"
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace {
const float INFINITE_COST = 1.0e30f;
const float MAX_DISTANCE = 100000.0f;

// Strict numeric parses: the whole field must be consumed. Time: O(length)
bool parseReal(const std::string& text, float& out) {
    if (text.empty()) return false;
    char* end = nullptr;
    out = std::strtof(text.c_str(), &end);
    return *end == '\0';
}
bool parseWhole(const std::string& text, int& out) {
    if (text.empty()) return false;
    char* end = nullptr;
    const long value = std::strtol(text.c_str(), &end, 10);
    out = static_cast<int>(value);
    return *end == '\0';
}
}

RoadGraph::RoadGraph(int initialCapacity)
    : vertices(nullptr), adjLists(nullptr), vertexCount(0),
      capacity(initialCapacity < 1 ? 1 : initialCapacity), nextRoadId(1) {
    vertices = new Intersection[capacity];
    adjLists = new RoadEdge*[capacity](); // all heads nullptr
}

RoadGraph::~RoadGraph() {
    clear();
    delete[] vertices;
    delete[] adjLists;
}

bool RoadGraph::isValid(int id) const {
    return id >= 0 && id < vertexCount && vertices[id].active;
}

void RoadGraph::grow() {
    const int bigger = capacity * 2;
    Intersection* newVertices = new Intersection[bigger];
    RoadEdge** newLists = new RoadEdge*[bigger]();
    for (int i = 0; i < vertexCount; ++i) {
        newVertices[i] = vertices[i];
        newLists[i] = adjLists[i]; // edge nodes move by pointer
    }
    delete[] vertices;
    delete[] adjLists;
    vertices = newVertices;
    adjLists = newLists;
    capacity = bigger;
}

int RoadGraph::addIntersection(const std::string& code, const std::string& name, float x, float y) {
    if (code.empty()) return -1;
    if (vertexCount == capacity) grow();
    const int id = vertexCount++;
    vertices[id] = Intersection{id, code, name, x, y, true};
    return id;
}

RoadEdge* RoadGraph::findEdge(int fromId, int toId) const {
    for (RoadEdge* e = adjLists[fromId]; e != nullptr; e = e->next) {
        if (e->toId == toId) return e;
    }
    return nullptr;
}

int RoadGraph::addRoad(int fromId, int toId, const std::string& roadName, float baseDistance,
                       float congestion, bool bidirectional, bool blocked) {
    if (!isValid(fromId) || !isValid(toId) || fromId == toId) return -1;
    // Written as !(in range) so that NaN is rejected too.
    if (!(baseDistance > 0.0f && baseDistance < MAX_DISTANCE)) return -1;
    if (!(congestion > 0.0f && congestion < BLOCKED_ROAD_SCORE)) return -1;
    if (findEdge(fromId, toId) != nullptr) return -1;
    if (bidirectional && findEdge(toId, fromId) != nullptr) return -1;

    const int roadId = nextRoadId++;
    adjLists[fromId] = new RoadEdge{roadId, toId, roadName, baseDistance, congestion, blocked, adjLists[fromId]};
    if (bidirectional) {
        adjLists[toId] = new RoadEdge{roadId, fromId, roadName, baseDistance, congestion, blocked, adjLists[toId]};
    }
    return roadId;
}

bool RoadGraph::updateRoadTraffic(int fromId, int toId, float newCongestion, bool blocked,
                                  float& outOldCongestion, int& outRoadId, std::string& outRoadName) {
    if (!isValid(fromId) || !isValid(toId)) return false;
    if (!(newCongestion > 0.0f && newCongestion < BLOCKED_ROAD_SCORE)) return false;
    RoadEdge* forward = findEdge(fromId, toId);
    if (forward == nullptr) return false;

    // This must be the key the AVL tree currently holds, not just the multiplier.
    outOldCongestion = forward->blocked ? BLOCKED_ROAD_SCORE : forward->congestion;
    outRoadId = forward->roadId;
    outRoadName = forward->roadName;
    forward->congestion = newCongestion;
    forward->blocked = blocked;

    RoadEdge* backward = findEdge(toId, fromId);
    if (backward != nullptr && backward->roadId == forward->roadId) {
        backward->congestion = newCongestion;
        backward->blocked = blocked;
    }
    return true;
}

float RoadGraph::findShortestPath(int startId, int goalId, int* outPath, int& outPathLen, int maxPathLen) const {
    outPathLen = 0;
    if (!isValid(startId) || !isValid(goalId) || outPath == nullptr || maxPathLen <= 0) return -1.0f;

    float* distance = new float[vertexCount];
    int* parent = new int[vertexCount]; // previous vertex on the best path
    bool* settled = new bool[vertexCount];
    for (int i = 0; i < vertexCount; ++i) {
        distance[i] = INFINITE_COST;
        parent[i] = -1;
        settled[i] = false;
    }
    distance[startId] = 0.0f;

    for (int round = 0; round < vertexCount; ++round) {
        int current = -1;
        // Tie-break: strict '<' keeps the lowest vertex id among equal distances.
        for (int i = 0; i < vertexCount; ++i) {
            if (!settled[i] && distance[i] < INFINITE_COST &&
                (current == -1 || distance[i] < distance[current])) current = i;
        }
        if (current == -1 || current == goalId) break; // exhausted, or goal is final
        settled[current] = true;
        for (const RoadEdge* e = adjLists[current]; e != nullptr; e = e->next) {
            if (e->blocked || settled[e->toId] || !vertices[e->toId].active) continue;
            const float candidate = distance[current] + e->baseDistance * e->congestion;
            if (candidate < distance[e->toId]) { // relax
                distance[e->toId] = candidate;
                parent[e->toId] = current;
            }
        }
    }

    float cost = -1.0f;
    if (distance[goalId] < INFINITE_COST) {
        int length = 0;
        for (int v = goalId; v != -1; v = parent[v]) ++length;
        if (length <= maxPathLen) {
            int slot = length - 1; // fill back to front: parents run goal -> start
            for (int v = goalId; v != -1; v = parent[v]) outPath[slot--] = v;
            outPathLen = length;
            cost = distance[goalId];
        }
    }
    delete[] distance;
    delete[] parent;
    delete[] settled;
    return cost;
}

bool RoadGraph::depthFirst(int current, int target, bool* visited) const {
    if (current == target) return true;
    visited[current] = true; // prevents cycles
    for (const RoadEdge* e = adjLists[current]; e != nullptr; e = e->next) {
        if (!e->blocked && vertices[e->toId].active && !visited[e->toId] &&
            depthFirst(e->toId, target, visited)) return true;
    }
    return false;
}

bool RoadGraph::isReachable(int startId, int targetId) const {
    if (!isValid(startId) || !isValid(targetId)) return false;
    bool* visited = new bool[vertexCount]();
    const bool found = depthFirst(startId, targetId, visited);
    delete[] visited;
    return found;
}

bool RoadGraph::getIntersection(int id, Intersection& outNode) const {
    if (id < 0 || id >= vertexCount) return false;
    outNode = vertices[id];
    return true;
}

RoadEdge* RoadGraph::getNeighbors(int id) const {
    return (id >= 0 && id < vertexCount) ? adjLists[id] : nullptr;
}

int RoadGraph::getVertexCount() const { return vertexCount; }

void RoadGraph::clear() {
    for (int i = 0; i < vertexCount; ++i) {
        while (adjLists[i] != nullptr) {
            RoadEdge* doomed = adjLists[i];
            adjLists[i] = doomed->next;
            delete doomed;
        }
        vertices[i] = Intersection();
    }
    vertexCount = 0;
    nextRoadId = 1;
}

void RoadGraph::swapWith(RoadGraph& other) {
    Intersection* v = vertices; vertices = other.vertices; other.vertices = v;
    RoadEdge** a = adjLists; adjLists = other.adjLists; other.adjLists = a;
    int n = vertexCount; vertexCount = other.vertexCount; other.vertexCount = n;
    n = capacity; capacity = other.capacity; other.capacity = n;
    n = nextRoadId; nextRoadId = other.nextRoadId; other.nextRoadId = n;
}

bool RoadGraph::loadFromFile(const std::string& filename) {
    std::ifstream in(filename);
    if (!in) return false;
    RoadGraph loaded(capacity); // built aside; its destructor frees it on failure
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line[line.size() - 1] == '\r') line.erase(line.size() - 1);
        if (line.empty()) continue;
        std::istringstream fields(line);
        std::string tag;
        std::getline(fields, tag, '|');
        if (tag == "V") {
            std::string code, name, xText, yText;
            float x = 0.0f, y = 0.0f;
            // Skipping a vertex would shift every later id, so reject the file.
            if (!std::getline(fields, code, '|') || !std::getline(fields, name, '|') ||
                !std::getline(fields, xText, '|') || !std::getline(fields, yText) ||
                !parseReal(xText, x) || !parseReal(yText, y) ||
                loaded.addIntersection(code, name, x, y) < 0) return false;
        } else if (tag == "E") {
            std::string fromText, toText, distanceText, congestionText, blockedText, roadName;
            int from = 0, to = 0, blocked = 0;
            float distance = 0.0f, congestion = 0.0f;
            if (!std::getline(fields, fromText, '|') || !std::getline(fields, toText, '|') ||
                !std::getline(fields, distanceText, '|') || !std::getline(fields, congestionText, '|') ||
                !std::getline(fields, blockedText, '|')) continue;
            std::getline(fields, roadName);
            if (!parseWhole(fromText, from) || !parseWhole(toText, to) ||
                !parseReal(distanceText, distance) || !parseReal(congestionText, congestion) ||
                !parseWhole(blockedText, blocked)) continue;
            loaded.addRoad(from, to, roadName, distance, congestion, true, blocked != 0);
        }
    }
    if (loaded.vertexCount == 0) return false;
    swapWith(loaded); // 'loaded' now holds the old graph and frees it
    return true;
}

bool RoadGraph::saveToFile(const std::string& filename) const {
    std::ofstream out(filename);
    if (!out) return false;
    for (int i = 0; i < vertexCount; ++i) {
        const Intersection& v = vertices[i];
        out << "V|" << v.code << '|' << v.name << '|' << v.x << '|' << v.y << '\n';
    }
    // Index edges by roadId so that ids stay the same after a reload.
    const RoadEdge** byId = new const RoadEdge*[nextRoadId]();
    int* fromById = new int[nextRoadId]();
    for (int u = 0; u < vertexCount; ++u) {
        for (const RoadEdge* e = adjLists[u]; e != nullptr; e = e->next) {
            if (u < e->toId) {
                byId[e->roadId] = e;
                fromById[e->roadId] = u;
            }
        }
    }
    for (int id = 1; id < nextRoadId; ++id) {
        const RoadEdge* e = byId[id];
        if (e == nullptr) continue;
        out << "E|" << fromById[id] << '|' << e->toId << '|' << e->baseDistance << '|'
            << e->congestion << '|' << (e->blocked ? 1 : 0) << '|' << e->roadName << '\n';
    }
    delete[] byId;
    delete[] fromById;
    return static_cast<bool>(out);
}
