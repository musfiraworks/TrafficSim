// Intelligent Traffic Prediction and Emergency Routing Simulator - SFML 2.5/2.6 GUI.
#include <SFML/Graphics.hpp>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include "CongestionAVLTree.h"
#include "DispatchQueue.h"
#include "IncidentBST.h"
#include "LookupHashTable.h"
#include "RoadGraph.h"

namespace {
const char* const ROAD_FILE = "road_network.txt";
const char* const VEHICLE_FILE = "vehicles.txt";
const char* const HISTORY_FILE = "traffic_history.txt";
const char* const LOG_FILE = "dispatch_logs.txt";

const int TOP_ROADS = 4;
const int RECENT_INCIDENTS = 8;
const int BUTTON_COUNT = 6;
const float NODE_RADIUS = 20.0f;
const float HUD_X = 880.0f;
const long long TIME_LIMIT = 9000000000000000000LL;

const sf::Color BACKGROUND(18, 22, 30);
const sf::Color PANEL(25, 31, 43);
const sf::Color CONTROL(42, 52, 72);
const sf::Color CONTROL_HOVER(62, 77, 105);
const sf::Color TEXT_MAIN(228, 234, 246);
const sf::Color TEXT_MUTED(142, 154, 178);
const sf::Color ROAD_GREEN(70, 190, 110);
const sf::Color ROAD_YELLOW(230, 190, 60);
const sf::Color ROAD_RED(225, 80, 80);
const sf::Color ROAD_GRAY(105, 110, 120);
const sf::Color ROUTE_CYAN(0, 220, 255);

// True if the file can be opened for reading. Time: O(1)
bool fileExists(const char* name) {
    std::ifstream probe(name);
    return probe.good();
}

// Formats a number with one decimal place. Time: O(1)
std::string oneDecimal(float value) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(1) << value;
    return out.str();
}

// Truncates long text so it stays inside its panel. Time: O(length)
std::string clipText(const std::string& text, std::size_t limit) {
    return text.size() <= limit ? text : text.substr(0, limit - 2) + "..";
}

// Colour of a road that is not on the active route. Time: O(1)
sf::Color roadColor(const RoadEdge& road) {
    if (road.blocked) return ROAD_GRAY;
    if (road.congestion < 1.6f) return ROAD_GREEN;
    if (road.congestion < 2.5f) return ROAD_YELLOW;
    return ROAD_RED;
}

// Screen rectangle of button i (two columns, three rows). Time: O(1)
sf::FloatRect buttonRect(int i) {
    return sf::FloatRect(HUD_X + (i % 2) * 193.0f, 142.0f + (i / 2) * 38.0f, 182.0f, 32.0f);
}

// Screen rectangle of the hash search box. Time: O(1)
sf::FloatRect searchRect() { return sf::FloatRect(HUD_X, 276.0f, 375.0f, 28.0f); }
}

// Owns the five structures and keeps them synchronised with the screen.
class TrafficApp {
public:
    // Opens the window and loads or seeds the data. Time: O(n log n + V^2 + E)
    TrafficApp();
    // Frees the route buffer; the structures free themselves. Time: O(1) for the buffer
    ~TrafficApp();
    // Copying is disabled: the app owns a raw route buffer. Time: O(1)
    TrafficApp(const TrafficApp&) = delete;
    // Copy assignment is disabled for the same reason. Time: O(1)
    TrafficApp& operator=(const TrafficApp&) = delete;
    // Iterative event/render loop. Time: O(V + E) per frame
    void run();

private:
    RoadGraph graph;
    DispatchQueue pending;
    LookupHashTable directory;
    CongestionAVLTree congestion;
    IncidentBST history;

    sf::RenderWindow window;
    sf::Font font;
    bool fontLoaded;

    int startId;     // -1 = not selected
    int goalId;
    int highlightId; // hash search result
    int* path;       // owned; vertex ids of the active route
    int pathLength;
    float pathCost;  // -1 when there is no route

    std::string status;
    std::string searchText;
    std::string searchResult;
    bool searchFocused;

    int nextRequestId;
    int nextIncidentId;
    long long nextTick;

    // Panel caches, refreshed after changes instead of every frame.
    RoadCongestionRecord topRoads[TOP_ROADS];
    int topCount;
    IncidentRecord recent[RECENT_INCIDENTS];
    int recentCount;

    // Tries each candidate font path. Time: O(1)
    void loadFont();
    // Loads each file, seeding whichever is missing. Time: O(n log n + V^2 + E) typical
    void initialiseData();
    // Builds the 8-node, 12-road default map. Time: O(V + E)
    void seedCity();
    // Adds the four default vehicles. Time: O(1) average
    void seedVehicles();
    // Adds the three default incidents. Time: O(1)
    void seedIncidents();
    // Mirrors intersection codes into the hash table. Time: O(V) average
    void syncIntersectionCodes();
    // Rebuilds the AVL tree from the graph. Time: O(V + E log E)
    void rebuildCongestionTree();
    // Continues tick and incident ids after a load. Time: O(n)
    void syncCounters();
    // Re-reads the AVL and BST panel data. Time: O(n + log E)
    void refreshPanels();
    // Re-runs Dijkstra for the current selection. Time: O(V^2 + E)
    void recalculateRoute();
    // Inserts an incident at the next tick. Time: O(n) worst
    void logIncident(int locationId, const std::string& type, const std::string& notes);
    // Changes a road and synchronises every structure. Time: O(V^2 + E + n)
    bool applyTrafficChange(int fromId, int toId, float multiplier, bool blocked, const std::string& type);

    // Button 1: validates and queues the selection. Time: O(1)
    void enqueueCall();
    // Button 2: dispatches the oldest request. Time: O(V^2 + E + n)
    void dispatchNext();
    // Button 3: congests one random open road. Time: O(V^2 + E + n)
    void trafficSpike();
    // Button 4: closes or reopens the direct road. Time: O(V^2 + E + n)
    void toggleRoadblock();
    // Button 5: balances the history and saves three files. Time: O(V + E + n + m)
    void saveFiles();
    // Button 6: reloads and resynchronises. Time: O(n log n + V^2 + E) typical
    void reloadFiles();
    // Looks up the typed key and highlights its node. Time: O(1) average
    void runSearch();
    // Maps a button index to its action. Time: that of the action
    void pressButton(int index);
    // Handles one window event. Time: O(V) plus any action
    void handleEvent(const sf::Event& event);
    // Hit-tests search box, buttons, then nodes. Time: O(V) plus any action
    void handleClick(const sf::Vector2f& point, sf::Mouse::Button button);

    // Intersection code for an id, "?" if invalid. Time: O(1)
    std::string codeOf(int id) const;
    // Status-bar description of the route. Time: O(path length^2) string building
    std::string routeText() const;
    // True if road a-b is on the active route. Time: O(path length)
    bool onRoute(int a, int b) const;

    // Filled rectangle. Time: O(1)
    void drawBox(const sf::FloatRect& area, const sf::Color& fill);
    // Text at a position, optionally centred; no-op without a font. Time: O(length)
    void drawText(const std::string& content, float x, float y, unsigned size,
                  const sf::Color& color, bool centred = false);
    // Unfilled circle outline. Time: O(1)
    void drawRing(float x, float y, float radius, float thickness, const sf::Color& color);
    // Roads, labels and nodes. Time: O(V + E * path length)
    void drawMap();
    // Latest message and route cost. Time: O(path length^2)
    void drawStatusBar();
    // Right-hand panel from cached data. Time: O(1) for fixed panel sizes
    void drawHud();
};

TrafficApp::TrafficApp()
    : window(sf::VideoMode(1280, 760), "Traffic Prediction and Emergency Routing Simulator",
             sf::Style::Titlebar | sf::Style::Close),
      fontLoaded(false), startId(-1), goalId(-1), highlightId(-1), path(nullptr),
      pathLength(0), pathCost(-1.0f), searchResult("Keys: INT_01..INT_08, AMB_01, FIRE_01"),
      searchFocused(false), nextRequestId(1), nextIncidentId(1), nextTick(1000),
      topCount(0), recentCount(0) {
    window.setFramerateLimit(60);
    std::srand(static_cast<unsigned>(std::time(nullptr)));
    loadFont();
    initialiseData();
}

TrafficApp::~TrafficApp() { delete[] path; }

void TrafficApp::loadFont() {
    const char* const candidates[] = {
        "arial.ttf", "C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/consola.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"};
    for (const char* candidate : candidates) {
        if (fileExists(candidate) && font.loadFromFile(candidate)) {
            fontLoaded = true;
            return;
        }
    }
    std::cout << "Warning: no font found. Copy arial.ttf next to the executable.\n";
}

void TrafficApp::seedCity() {
    graph.clear();
    graph.addIntersection("INT_01", "F-6 Markaz", 180, 150);
    graph.addIntersection("INT_02", "Blue Area", 420, 160);
    graph.addIntersection("INT_03", "F-7 Jinnah", 670, 145);
    graph.addIntersection("INT_04", "F-8 Exchange", 150, 360);
    graph.addIntersection("INT_05", "PIMS Hospital", 430, 355);
    graph.addIntersection("INT_06", "G-9 Markaz", 690, 365);
    graph.addIntersection("INT_07", "Zero Point", 290, 560);
    graph.addIntersection("INT_08", "F-10 Markaz", 600, 565);
    graph.addRoad(0, 1, "Jinnah Ave W", 2.8f, 1.2f);
    graph.addRoad(1, 2, "Jinnah Ave E", 3.0f, 1.8f);
    graph.addRoad(0, 3, "7th Ave N", 2.5f, 1.4f);
    graph.addRoad(1, 4, "Faisal Ave N", 2.6f, 2.7f);
    graph.addRoad(2, 5, "9th Ave N", 2.9f, 1.3f);
    graph.addRoad(3, 4, "Ibn-e-Sina W", 3.2f, 1.6f);
    graph.addRoad(4, 5, "Ibn-e-Sina E", 3.1f, 2.1f);
    graph.addRoad(3, 6, "Srinagar W", 3.4f, 1.1f);
    graph.addRoad(4, 6, "Zero Pt Link", 2.7f, 2.5f);
    graph.addRoad(5, 7, "9th Ave S", 2.8f, 1.5f);
    graph.addRoad(4, 7, "G-9 Bypass", 3.6f, 1.9f);
    graph.addRoad(6, 7, "Kashmir Hwy", 4.1f, 1.2f);
}

void TrafficApp::seedVehicles() {
    directory.insert("AMB_01", 4, "Ambulance at PIMS Hospital");
    directory.insert("AMB_02", 6, "Ambulance at Zero Point");
    directory.insert("FIRE_01", 1, "Fire tender at Blue Area");
    directory.insert("RESC_01", 5, "Rescue unit at G-9 Markaz");
}

void TrafficApp::seedIncidents() {
    // Inserted middle-first so the seed tree is balanced.
    history.insert(IncidentRecord{1005, 2, 1, "CONGESTION", "Office-hour rush at Blue Area"});
    history.insert(IncidentRecord{1001, 1, 4, "ACCIDENT", "Minor collision near PIMS"});
    history.insert(IncidentRecord{1010, 3, 6, "ROADWORK", "Lane maintenance at Zero Point"});
}

void TrafficApp::syncIntersectionCodes() {
    Intersection node;
    for (int id = 0; id < graph.getVertexCount(); ++id) {
        if (graph.getIntersection(id, node)) directory.insert(node.code, id, node.name);
    }
}

void TrafficApp::rebuildCongestionTree() {
    congestion.clear();
    for (int u = 0; u < graph.getVertexCount(); ++u) {
        for (const RoadEdge* e = graph.getNeighbors(u); e != nullptr; e = e->next) {
            if (u < e->toId) {
                congestion.insert(RoadCongestionRecord{e->roadId, u, e->toId, e->roadName,
                    e->blocked ? BLOCKED_ROAD_SCORE : e->congestion});
            }
        }
    }
}

void TrafficApp::syncCounters() {
    const int total = history.size();
    if (total == 0) return;
    IncidentRecord* all = new IncidentRecord[total];
    const int found = history.queryRange(-TIME_LIMIT, TIME_LIMIT, all, total);
    for (int i = 0; i < found; ++i) {
        if (all[i].timestamp >= nextTick) nextTick = all[i].timestamp + 1;
        if (all[i].incidentId >= nextIncidentId) nextIncidentId = all[i].incidentId + 1;
    }
    delete[] all;
}

void TrafficApp::refreshPanels() {
    topCount = congestion.getTopCongestedRoads(topRoads, TOP_ROADS);
    recentCount = 0;
    const int total = history.size();
    if (total == 0) return;
    IncidentRecord* all = new IncidentRecord[total];
    const int found = history.queryRange(-TIME_LIMIT, TIME_LIMIT, all, total);
    for (int i = found > RECENT_INCIDENTS ? found - RECENT_INCIDENTS : 0; i < found; ++i) {
        recent[recentCount++] = all[i];
    }
    delete[] all;
}

void TrafficApp::initialiseData() {
    status = "Ready. Left-click a node for Start, right-click for Goal.";
    if (!fileExists(ROAD_FILE)) {
        seedCity();
        graph.saveToFile(ROAD_FILE);
    } else if (!graph.loadFromFile(ROAD_FILE)) {
        seedCity(); // keep the bad file for inspection
        status = "road_network.txt is malformed: using the default map.";
    }
    if (!fileExists(VEHICLE_FILE)) {
        seedVehicles();
        syncIntersectionCodes();
        directory.saveToFile(VEHICLE_FILE);
    } else {
        directory.loadFromFile(VEHICLE_FILE);
        syncIntersectionCodes();
    }
    if (!fileExists(HISTORY_FILE)) {
        seedIncidents();
        history.saveToFile(HISTORY_FILE);
    } else {
        history.loadFromFile(HISTORY_FILE);
    }
    syncCounters();
    rebuildCongestionTree();
    refreshPanels();
}

std::string TrafficApp::codeOf(int id) const {
    Intersection node;
    return graph.getIntersection(id, node) ? node.code : std::string("?");
}

void TrafficApp::recalculateRoute() {
    delete[] path;
    path = nullptr;
    pathLength = 0;
    pathCost = -1.0f;
    if (startId < 0 || goalId < 0 || startId == goalId) return;
    const int count = graph.getVertexCount();
    path = new int[count];
    pathCost = graph.findShortestPath(startId, goalId, path, pathLength, count);
}

std::string TrafficApp::routeText() const {
    if (startId < 0 || goalId < 0) return "Route: select a start and a goal.";
    if (startId == goalId) return "Route: start and goal are the same intersection.";
    if (pathCost < 0.0f) return "Route " + codeOf(startId) + " to " + codeOf(goalId) + ": UNREACHABLE";
    std::string text = "Route ";
    for (int i = 0; i < pathLength; ++i) text += (i ? " > " : "") + codeOf(path[i]);
    return text + "   cost " + oneDecimal(pathCost) + ", hops " + std::to_string(pathLength - 1);
}

bool TrafficApp::onRoute(int a, int b) const {
    for (int i = 0; i + 1 < pathLength; ++i) {
        if ((path[i] == a && path[i + 1] == b) || (path[i] == b && path[i + 1] == a)) return true;
    }
    return false;
}

void TrafficApp::logIncident(int locationId, const std::string& type, const std::string& notes) {
    history.insert(IncidentRecord{nextTick++, nextIncidentId++, locationId, type, notes});
}

// Synchronisation invariant: Graph -> AVL (remove old, insert new) -> BST -> route.
bool TrafficApp::applyTrafficChange(int fromId, int toId, float multiplier, bool blocked,
                                    const std::string& type) {
    float oldScore = 0.0f;
    int roadId = -1;
    std::string roadName;
    if (!graph.updateRoadTraffic(fromId, toId, multiplier, blocked, oldScore, roadId, roadName)) {
        return false;
    }
    congestion.remove(oldScore, roadId);
    congestion.insert(RoadCongestionRecord{roadId, fromId < toId ? fromId : toId,
        fromId < toId ? toId : fromId, roadName, blocked ? BLOCKED_ROAD_SCORE : multiplier});
    logIncident(fromId, type, roadName + (blocked ? " closed" : " now x" + oneDecimal(multiplier)));
    recalculateRoute();
    refreshPanels();
    return true;
}

void TrafficApp::enqueueCall() {
    if (startId < 0 || goalId < 0) {
        status = "Select a start (left-click) and a goal (right-click) first.";
        return;
    }
    if (startId == goalId) {
        status = "Start and goal must be different.";
        return;
    }
    const int id = nextRequestId++;
    pending.enqueue(EmergencyRequest{id, startId, goalId, codeOf(goalId), 1 + std::rand() % 5, nextTick});
    status = "Queued REQ#" + std::to_string(id) + ": " + codeOf(startId) + " to " + codeOf(goalId) + ".";
}

void TrafficApp::dispatchNext() {
    const EmergencyRequest request = pending.dequeue();
    if (request.requestId == -1) {
        status = "The dispatch queue is empty.";
        return;
    }
    const std::string tag = "REQ#" + std::to_string(request.requestId);
    Intersection probe;
    if (!graph.getIntersection(request.startId, probe) || !graph.getIntersection(request.goalId, probe)) {
        status = tag + " dropped: its intersection is no longer on the map.";
        return;
    }
    startId = request.startId;
    goalId = request.goalId;
    recalculateRoute();
    if (!graph.isReachable(startId, goalId) || pathCost < 0.0f) {
        pending.enqueue(request); // an emergency call is never silently lost
        logIncident(goalId, "UNREACHABLE", tag + " re-queued");
        status = tag + " is UNREACHABLE: moved to the back of the queue.";
    } else {
        logIncident(goalId, "DISPATCH", tag + " from " + codeOf(startId) + ", cost " + oneDecimal(pathCost));
        std::ofstream log(LOG_FILE, std::ios::app);
        log << tag << " | " << codeOf(startId) << " -> " << codeOf(goalId) << " | Cost: "
            << std::fixed << std::setprecision(2) << pathCost << " | Hops: " << pathLength - 1 << '\n';
        status = log ? tag + " dispatched and logged."
                     : tag + " dispatched, but dispatch_logs.txt could not be written.";
    }
    refreshPanels();
}

void TrafficApp::trafficSpike() {
    int openRoads = 0;
    for (int u = 0; u < graph.getVertexCount(); ++u) {
        for (const RoadEdge* e = graph.getNeighbors(u); e != nullptr; e = e->next) {
            if (u < e->toId && !e->blocked) ++openRoads;
        }
    }
    if (openRoads == 0) {
        status = "No open road available for a spike.";
        return;
    }
    int pick = std::rand() % openRoads;
    for (int u = 0; u < graph.getVertexCount(); ++u) {
        for (const RoadEdge* e = graph.getNeighbors(u); e != nullptr; e = e->next) {
            if (u < e->toId && !e->blocked && pick-- == 0) {
                const float multiplier = 2.5f + (std::rand() % 16) / 10.0f; // 2.5 .. 4.0
                const std::string name = e->roadName;
                if (applyTrafficChange(u, e->toId, multiplier, false, "SPIKE")) {
                    status = "Traffic spike on " + name + ": x" + oneDecimal(multiplier) + ".";
                }
                return;
            }
        }
    }
}

void TrafficApp::toggleRoadblock() {
    if (startId < 0 || goalId < 0) {
        status = "Select both ends of the road first.";
        return;
    }
    for (const RoadEdge* e = graph.getNeighbors(startId); e != nullptr; e = e->next) {
        if (e->toId != goalId) continue;
        const bool block = !e->blocked;
        const std::string name = e->roadName;
        if (applyTrafficChange(startId, goalId, e->congestion, block, block ? "ROADBLOCK" : "REOPENED")) {
            status = name + (block ? " is now blocked." : " has reopened.");
        }
        return;
    }
    status = "No direct road between " + codeOf(startId) + " and " + codeOf(goalId) + ".";
}

void TrafficApp::saveFiles() {
    history.rebalance(); // pre-order then preserves a balanced shape
    const bool roads = graph.saveToFile(ROAD_FILE);
    const bool vehicles = directory.saveToFile(VEHICLE_FILE);
    const bool incidents = history.saveToFile(HISTORY_FILE);
    status = roads && vehicles && incidents ? "All files saved."
                                            : "Save failed: check folder permissions.";
}

void TrafficApp::reloadFiles() {
    if (!graph.loadFromFile(ROAD_FILE)) {
        status = "Reload failed: road_network.txt is missing or malformed.";
        return;
    }
    // Each load leaves its structure untouched if the file cannot be opened.
    const bool vehicles = directory.loadFromFile(VEHICLE_FILE);
    syncIntersectionCodes();
    const bool incidents = history.loadFromFile(HISTORY_FILE);
    syncCounters();
    rebuildCongestionTree();
    if (startId >= graph.getVertexCount()) startId = -1;
    if (goalId >= graph.getVertexCount()) goalId = -1;
    highlightId = -1;
    recalculateRoute();
    refreshPanels();
    status = vehicles && incidents ? "Files reloaded from disk."
                                   : "Map reloaded; a vehicle or history file is missing.";
}

void TrafficApp::runSearch() {
    highlightId = -1;
    LookupEntry entry;
    Intersection node;
    if (searchText.empty()) {
        searchResult = "Type a key, for example AMB_01.";
    } else if (!directory.search(searchText, entry)) {
        searchResult = "Not found: " + searchText;
    } else if (!graph.getIntersection(entry.recordId, node)) {
        searchResult = entry.key + ": its station is not on this map.";
    } else {
        highlightId = entry.recordId;
        searchResult = clipText(entry.key + ": " + entry.label, 52);
    }
}

void TrafficApp::pressButton(int index) {
    switch (index) {
        case 0: enqueueCall(); break;
        case 1: dispatchNext(); break;
        case 2: trafficSpike(); break;
        case 3: toggleRoadblock(); break;
        case 4: saveFiles(); break;
        case 5: reloadFiles(); break;
        default: break;
    }
}

void TrafficApp::handleClick(const sf::Vector2f& point, sf::Mouse::Button button) {
    if (button != sf::Mouse::Left && button != sf::Mouse::Right) return;
    const bool left = button == sf::Mouse::Left;
    if (left) {
        searchFocused = searchRect().contains(point);
        if (searchFocused) return;
        for (int i = 0; i < BUTTON_COUNT; ++i) {
            if (buttonRect(i).contains(point)) {
                pressButton(i);
                return;
            }
        }
    }
    Intersection node;
    for (int id = 0; id < graph.getVertexCount(); ++id) {
        if (!graph.getIntersection(id, node)) continue;
        const float dx = point.x - node.x;
        const float dy = point.y - node.y;
        if (dx * dx + dy * dy > (NODE_RADIUS + 4) * (NODE_RADIUS + 4)) continue;
        if (left) startId = id;
        else goalId = id;
        recalculateRoute();
        status = std::string(left ? "Start: " : "Goal: ") + node.code + " " + node.name;
        return;
    }
}

void TrafficApp::handleEvent(const sf::Event& event) {
    if (event.type == sf::Event::Closed) {
        window.close();
    } else if (event.type == sf::Event::MouseButtonPressed) {
        const sf::Vector2i pixel(event.mouseButton.x, event.mouseButton.y);
        handleClick(window.mapPixelToCoords(pixel), event.mouseButton.button);
    } else if (event.type == sf::Event::TextEntered && searchFocused) {
        const sf::Uint32 code = event.text.unicode;
        if (code == 8) { // Backspace
            if (!searchText.empty()) searchText.erase(searchText.size() - 1);
        } else if (code == 13 || code == 10) { // Enter
            runSearch();
        } else if (code > 32 && code < 127 && searchText.size() < 16) {
            char letter = static_cast<char>(code);
            if (letter >= 'a' && letter <= 'z') letter = static_cast<char>(letter - 'a' + 'A');
            searchText += letter;
        }
    }
}

void TrafficApp::drawBox(const sf::FloatRect& area, const sf::Color& fill) {
    sf::RectangleShape box(sf::Vector2f(area.width, area.height));
    box.setPosition(area.left, area.top);
    box.setFillColor(fill);
    window.draw(box);
}

void TrafficApp::drawText(const std::string& content, float x, float y, unsigned size,
                          const sf::Color& color, bool centred) {
    if (!fontLoaded) return;
    sf::Text text(content, font, size);
    text.setFillColor(color);
    if (centred) {
        const sf::FloatRect bounds = text.getLocalBounds();
        text.setOrigin(std::floor(bounds.left + bounds.width / 2), std::floor(bounds.top + bounds.height / 2));
    }
    text.setPosition(x, y);
    window.draw(text);
}

void TrafficApp::drawRing(float x, float y, float radius, float thickness, const sf::Color& color) {
    sf::CircleShape ring(radius);
    ring.setOrigin(radius, radius);
    ring.setPosition(x, y);
    ring.setFillColor(sf::Color::Transparent);
    ring.setOutlineThickness(thickness);
    ring.setOutlineColor(color);
    window.draw(ring);
}

void TrafficApp::drawMap() {
    drawBox(sf::FloatRect(10, 10, 850, 680), PANEL);
    const int count = graph.getVertexCount();
    Intersection a, b;
    // Pass 0 draws roads; pass 1 draws labels so no road covers them.
    for (int pass = 0; pass < 2; ++pass) {
        for (int u = 0; u < count; ++u) {
            graph.getIntersection(u, a);
            for (const RoadEdge* e = graph.getNeighbors(u); e != nullptr; e = e->next) {
                if (e->toId <= u || !graph.getIntersection(e->toId, b)) continue;
                const float dx = b.x - a.x;
                const float dy = b.y - a.y;
                if (pass == 0) {
                    const bool active = onRoute(u, e->toId);
                    const float thickness = active ? 8.0f : 4.5f;
                    sf::RectangleShape line(sf::Vector2f(std::sqrt(dx * dx + dy * dy), thickness));
                    line.setOrigin(0.0f, thickness / 2);
                    line.setPosition(a.x, a.y);
                    line.setRotation(std::atan2(dy, dx) * 180.0f / 3.14159265f);
                    line.setFillColor(active ? ROUTE_CYAN : roadColor(*e));
                    window.draw(line);
                } else {
                    const std::string label = e->blocked ? std::string("BLOCKED")
                        : oneDecimal(e->baseDistance) + " km  x" + oneDecimal(e->congestion);
                    const float midX = a.x + dx / 2;
                    const float midY = a.y + dy / 2;
                    drawBox(sf::FloatRect(midX - 40, midY - 9, 80, 18), BACKGROUND);
                    drawText(label, midX, midY, 11, TEXT_MAIN, true);
                }
            }
        }
    }
    for (int u = 0; u < count; ++u) {
        graph.getIntersection(u, a);
        sf::CircleShape node(NODE_RADIUS);
        node.setOrigin(NODE_RADIUS, NODE_RADIUS);
        node.setPosition(a.x, a.y);
        node.setFillColor(CONTROL);
        node.setOutlineThickness(4.0f);
        node.setOutlineColor(u == goalId ? ROAD_RED : u == startId ? ROAD_GREEN : sf::Color(110, 130, 165));
        window.draw(node);
        if (u == startId && u == goalId) drawRing(a.x, a.y, NODE_RADIUS + 5, 2.0f, ROAD_GREEN);
        if (u == highlightId) drawRing(a.x, a.y, NODE_RADIUS + 8, 3.0f, ROAD_YELLOW);
        drawText(a.code, a.x, a.y, 10, TEXT_MAIN, true);
        drawText(a.name, a.x, a.y + 36, 13, TEXT_MAIN, true);
    }
}

void TrafficApp::drawStatusBar() {
    drawBox(sf::FloatRect(10, 700, 850, 50), PANEL);
    drawText(clipText(status, 110), 20, 705, 13, TEXT_MAIN);
    const bool unreachable = startId >= 0 && goalId >= 0 && startId != goalId && pathCost < 0.0f;
    drawText(clipText(routeText(), 115), 20, 727, 13, unreachable ? ROAD_RED : ROUTE_CYAN);
}

void TrafficApp::drawHud() {
    drawText("Emergency Routing Simulator", HUD_X, 10, 18, TEXT_MAIN);
    drawText("CS 216L, Air University", HUD_X, 36, 12, TEXT_MUTED);
    drawText("Dispatch queue: " + std::to_string(pending.size()) + " pending", HUD_X, 58, 14, TEXT_MAIN);
    const EmergencyRequest next = pending.peek();
    drawText(next.requestId == -1 ? std::string("Next: none")
                 : "Next: REQ#" + std::to_string(next.requestId) + "  " + codeOf(next.startId) + " to " +
                       codeOf(next.goalId) + "  (severity " + std::to_string(next.severity) + ")",
             HUD_X, 80, 12, TEXT_MUTED);

    const char* const legendText[] = {"below 1.6", "1.6 to 2.49", "2.5 and up", "blocked", "active route"};
    const sf::Color legendColor[] = {ROAD_GREEN, ROAD_YELLOW, ROAD_RED, ROAD_GRAY, ROUTE_CYAN};
    for (int i = 0; i < 5; ++i) {
        const float x = HUD_X + (i % 3) * 125.0f;
        const float y = 104.0f + (i / 3) * 18.0f;
        drawBox(sf::FloatRect(x, y + 5, 16, 6), legendColor[i]);
        drawText(legendText[i], x + 22, y, 12, TEXT_MUTED);
    }

    const char* const labels[BUTTON_COUNT] = {"Enqueue call", "Dispatch next", "Traffic spike",
                                              "Toggle roadblock", "Save files", "Reload files"};
    const sf::Vector2f mouse = window.mapPixelToCoords(sf::Mouse::getPosition(window));
    for (int i = 0; i < BUTTON_COUNT; ++i) {
        const sf::FloatRect area = buttonRect(i);
        drawBox(area, area.contains(mouse) ? CONTROL_HOVER : CONTROL);
        drawText(labels[i], area.left + area.width / 2, area.top + area.height / 2, 13, TEXT_MAIN, true);
    }

    drawText("Hash lookup: click, type, press Enter", HUD_X, 256, 12, TEXT_MUTED);
    const sf::FloatRect box = searchRect();
    drawBox(box, searchFocused ? ROUTE_CYAN : CONTROL_HOVER); // border
    drawBox(sf::FloatRect(box.left + 2, box.top + 2, box.width - 4, box.height - 4), BACKGROUND);
    drawText(searchText + (searchFocused ? "_" : ""), box.left + 10, box.top + 5, 14, TEXT_MAIN);
    drawText(searchResult, HUD_X, 309, 12, TEXT_MUTED);

    drawText("Most congested roads (AVL tree)", HUD_X, 334, 14, TEXT_MAIN);
    for (int i = 0; i < topCount; ++i) {
        const RoadCongestionRecord& r = topRoads[i];
        const bool closed = r.congestionScore >= BLOCKED_ROAD_SCORE;
        drawText(std::to_string(i + 1) + ".  " + r.roadName + "  (" + codeOf(r.fromId) + ", " +
                     codeOf(r.toId) + ")  " + (closed ? std::string("BLOCKED") : "x" + oneDecimal(r.congestionScore)),
                 HUD_X, 356.0f + i * 18, 12, closed ? ROAD_GRAY : TEXT_MAIN);
    }

    drawText("Recent incidents (BST, oldest first)", HUD_X, 436, 14, TEXT_MAIN);
    for (int i = 0; i < recentCount; ++i) {
        const IncidentRecord& r = recent[i];
        const float y = 458.0f + i * 35;
        drawText("t" + std::to_string(r.timestamp) + "  #" + std::to_string(r.incidentId) + "  " +
                     r.type + " at " + codeOf(r.locationId), HUD_X, y, 12, TEXT_MAIN);
        drawText(clipText(r.notes, 56), HUD_X + 12, y + 15, 11, TEXT_MUTED);
    }
}

void TrafficApp::run() {
    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) handleEvent(event);
        if (!window.isOpen()) break;
        window.clear(BACKGROUND);
        drawMap();
        drawStatusBar();
        drawHud();
        window.display();
    }
}

int main() {
    TrafficApp app;
    app.run();
    return 0;
}
