// PIBT-CP Custom Guidance v1.0: PIBT with cover points that follows a guidance file, in one file. Replaces src/MAPFPlanner.cpp
// of the 2024 start kit (MAPFPlanner.h stays as in the kit).
//
// The guidance file is the .json of the Custom guidance page: corridors one cell wide, their entrances and waiting lines.
// In each corridor the robots take turns. Without a file this is PIBT-CP.
//   PIBT       a robot cannot step into a corridor without its turn, even when pushed
//   waiting    its goal table is replaced by the table of its place in the line, and there it prefers to stay
//   priority   inside a corridor first, then robots just let out of a line, then the others, waiting robots last
//   signal     turns to the other side when nobody wants the open one, or after the green time if the other side has more
//              robots; the corridor empties before it turns
// Known limit of v1.0: there is no time limit on emptying, so a robot that cannot leave a corridor keeps its signal.
//
//
// PIBT moves every robot one step toward its goal, in priority order; a robot that is in the way is asked to move first.
// Choosing "toward the goal" needs the distance of a cell to the goal. Instead of a table of the whole map for every goal,
// this file computes it from cover points:
//
//   once per map   1. Cover points: one pass over the cells. A free cell that no earlier cover point covers becomes a cover
//                     point and covers every cell within C steps of it (walls count).
//                  2. Lists: from every cover point a search of R steps. Every cell keeps the cover points within R steps and
//                     the exact steps to each. Cover points within R steps of each other are joined into a graph.
//   per goal       3. Window: a search of R steps from the goal gives the exact distance of the cells around it.
//                  4. One Dijkstra over the cover-point graph, started from the cover points inside the window, gives every
//                     cover point its distance to the goal.
//   score of cell  inside the window its exact distance; outside, the smallest (steps to a cover point + that cover point's
//                  distance to the goal). A robot steps to the neighbour with the lowest score.
//
// Settings (environment variables, read once): GUIDANCE (path of the guidance file), COVER_R (default 24) and COVER_C
// (default 11, at most (R - 1) / 2).

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#include "MAPFPlanner.h"
#include "nlohmann/json.hpp"
#include "const.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kDefaultR = 24;
constexpr int kDefaultC = 11;
constexpr int kDeadlineMs = 900;          // planning stops here; robots that were not planned wait
constexpr int kMarginMs = 20;             // kept free below the time limit of the harness
constexpr uint16_t kNone = 0xFFFF;        // "no value" in the distance tables
constexpr int kUnreachable = 60000;       // score of a cell that cannot reach the goal

int envInt(const char* name, int fallback) {
    const char* s = std::getenv(name);
    return s && *s ? std::atoi(s) : fallback;
}

// direction of a move between two neighbouring cells: 0 east, 1 south, 2 west, 3 north
int directionOf(int diff, int cols) {
    if (diff == 1) { return 0; }
    if (diff == cols) { return 1; }
    if (diff == -1) { return 2; }
    assert(diff == -cols);
    return 3;
}

class CoverPoints;

// What one goal holds: the exact distances inside a window of R steps around it, and for every cover point its distance to it.
class GoalTable {
public:
    int dist(int loc) const;                      // score of a cell: how far it is from the goal (smaller is closer)

private:
    friend class CoverPoints;
    const CoverPoints* index = nullptr;
    int cols = 0, row0 = 0, col0 = 0, height = 0, width = 0;
    std::vector<uint16_t> window;                 // exact steps to the goal for the box around it, kNone outside the window
    std::vector<uint16_t> coverDist;              // cover point -> goal, kNone if unknown

    int exact(int loc) const;                     // exact steps inside the window, kNone outside
};

// Cover points of a map, built once.
//   C: every free cell is within C steps of a cover point.
//   R: every cell knows its exact steps to each cover point within R steps; cover points within R steps of each other are joined.
// C is capped at (R - 1) / 2, which keeps the cover points connected whenever the map is.
class CoverPoints {
public:
    CoverPoints(const SharedEnvironment* env, int R, int C) : rows(env->rows), cols(env->cols), R(R), C(C) {
        const int n = rows * cols;
        std::vector<char> freeCell(n);
        for (int u = 0; u < n; ++u) { freeCell[u] = env->map[u] != 1; }

        nb.assign((size_t)n * 4, -1);
        for (int u = 0; u < n; ++u) {
            if (!freeCell[u]) { continue; }
            const int c = u % cols;
            const int next[4] = {c + 1 < cols ? u + 1 : -1, u + cols < n ? u + cols : -1, c > 0 ? u - 1 : -1, u - cols >= 0 ? u - cols : -1};
            for (int d = 0; d < 4; ++d) {
                if (next[d] >= 0 && freeCell[next[d]]) { nb[(size_t)u * 4 + d] = next[d]; }
            }
        }

        steps.assign(n, kNone);
        placeCoverPoints(freeCell);
        buildLists();
    }

    // free neighbour of a cell in a direction (0 east, 1 south, 2 west, 3 north), -1 if there is none
    int neighbor(int loc, int dir) const { return nb[(size_t)loc * 4 + dir]; }

    std::shared_ptr<GoalTable> makeTable(int goal);

private:
    friend class GoalTable;
    int rows, cols, R, C;
    std::vector<int> nb;                          // nb[loc * 4 + dir]
    std::vector<int> cell;                        // cover point -> its cell
    std::vector<int> listStart, listCp;           // per cell: the cover points within R steps ...
    std::vector<uint16_t> listSteps;              // ... and the exact steps to each
    std::vector<int> edgeStart, edgeTo;           // per cover point: the cover points within R steps ...
    std::vector<uint16_t> edgeCost;               // ... and the exact steps to each

    // breadth-first search workspace: after search(), steps holds the distances of the cells in reached
    std::vector<uint16_t> steps;
    std::vector<int> reached;

    void search(int source, int limit) {
        reached.clear();
        steps[source] = 0;
        reached.push_back(source);
        for (size_t head = 0; head < reached.size(); ++head) {
            const int u = reached[head];
            if (steps[u] >= limit) { continue; }
            for (int d = 0; d < 4; ++d) {
                const int v = nb[(size_t)u * 4 + d];
                if (v >= 0 && steps[v] == kNone) {
                    steps[v] = steps[u] + 1;
                    reached.push_back(v);
                }
            }
        }
    }

    void clear() {
        for (int u : reached) { steps[u] = kNone; }
    }

    void placeCoverPoints(const std::vector<char>& freeCell) {
        const int n = rows * cols;
        std::vector<char> covered(n, 0);
        for (int u = 0; u < n; ++u) {
            if (!freeCell[u] || covered[u]) { continue; }
            cell.push_back(u);
            search(u, C);
            for (int t : reached) { covered[t] = 1; }
            clear();
        }
    }

    // Two passes over the same searches: pass 0 counts the entries of every list, pass 1 stores them (compact arrays, no per-cell vectors).
    void buildLists() {
        const int n = rows * cols, m = (int)cell.size();
        std::vector<int> coverOf(n, -1);
        for (int i = 0; i < m; ++i) { coverOf[cell[i]] = i; }

        listStart.assign(n + 1, 0);
        edgeStart.assign(m + 1, 0);
        std::vector<int> listAt, edgeAt;
        for (int pass = 0; pass < 2; ++pass) {
            if (pass == 1) {
                for (int u = 0; u < n; ++u) { listStart[u + 1] += listStart[u]; }
                for (int i = 0; i < m; ++i) { edgeStart[i + 1] += edgeStart[i]; }
                listCp.resize(listStart[n]);
                listSteps.resize(listStart[n]);
                edgeTo.resize(edgeStart[m]);
                edgeCost.resize(edgeStart[m]);
                listAt.assign(listStart.begin(), listStart.end() - 1);
                edgeAt.assign(edgeStart.begin(), edgeStart.end() - 1);
            }
            for (int i = 0; i < m; ++i) {
                search(cell[i], R);
                for (int t : reached) {
                    const bool otherCover = coverOf[t] >= 0 && coverOf[t] != i;
                    if (pass == 0) {
                        ++listStart[t + 1];
                        if (otherCover) { ++edgeStart[i + 1]; }
                    } else {
                        listCp[listAt[t]] = i;
                        listSteps[listAt[t]++] = steps[t];
                        if (otherCover) {
                            edgeTo[edgeAt[i]] = coverOf[t];
                            edgeCost[edgeAt[i]++] = steps[t];
                        }
                    }
                }
                clear();
            }
        }
    }
};

std::shared_ptr<GoalTable> CoverPoints::makeTable(int goal) {
    auto table = std::make_shared<GoalTable>();
    table->index = this;
    table->cols = cols;
    const int goalRow = goal / cols, goalCol = goal % cols;
    table->row0 = std::max(0, goalRow - R);
    table->col0 = std::max(0, goalCol - R);
    table->height = std::min(rows - 1, goalRow + R) - table->row0 + 1;
    table->width = std::min(cols - 1, goalCol + R) - table->col0 + 1;
    table->window.assign((size_t)table->height * table->width, kNone);
    table->coverDist.assign(cell.size(), kNone);

    // window: exact distances around the goal
    search(goal, R);
    for (int t : reached) {
        table->window[(size_t)(t / cols - table->row0) * table->width + (t % cols - table->col0)] = steps[t];
    }
    clear();

    // Dijkstra over the cover points, started from those inside the window
    using Entry = std::pair<uint16_t, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    for (int i = 0; i < (int)cell.size(); ++i) {
        const int d = table->exact(cell[i]);
        if (d != kNone) {
            table->coverDist[i] = (uint16_t)d;
            queue.push({(uint16_t)d, i});
        }
    }
    while (!queue.empty()) {
        const auto [d, i] = queue.top();
        queue.pop();
        if (d > table->coverDist[i]) { continue; }
        for (int e = edgeStart[i]; e < edgeStart[i + 1]; ++e) {
            const int j = edgeTo[e], nd = d + edgeCost[e];
            if (nd < table->coverDist[j]) {
                table->coverDist[j] = (uint16_t)nd;
                queue.push({(uint16_t)nd, j});
            }
        }
    }
    return table;
}

int GoalTable::exact(int loc) const {
    const int r = loc / cols - row0, c = loc % cols - col0;
    if (r < 0 || r >= height || c < 0 || c >= width) { return kNone; }
    return window[(size_t)r * width + c];
}

int GoalTable::dist(int loc) const {
    const int d = exact(loc);
    if (d != kNone) { return d; }
    int best = kUnreachable;
    for (int e = index->listStart[loc]; e < index->listStart[loc + 1]; ++e) {
        const uint16_t toGoal = coverDist[index->listCp[e]];
        if (toGoal != kNone) { best = std::min(best, index->listSteps[e] + toGoal); }
    }
    return best;
}

struct Agent {
    int id;
    double p;                             // current priority (higher plans first)
    double baseP;                         // the priority a robot gets with a new goal
    int nextLoc = -1;                     // cell chosen for this step, -1 if none yet
    int goal = -1;
    std::shared_ptr<GoalTable> table;     // distances to the goal, built for every new goal
};

// ---------- custom guidance: corridors one cell wide where the robots take turns ----------
//
// A corridor has two ends and a signal that is open for one direction at a time. A robot whose path goes through a corridor
// near it may enter only if it travels that way; otherwise it drives to the waiting line of its entrance and waits there.

constexpr int kJoin = 15;                 // a robot is stopped (or let in) this many steps before the corridor
constexpr int kMinGreen = 40;             // a direction stays open at least this long while the other side is not busier ...
constexpr int kGreenPerCell = 4;          // ... or this many steps per cell of corridor length, whichever is more
constexpr int kStarve = 3;                // a side that waits this many green times gets the turn even with fewer robots
constexpr int kReportEvery = 100;         // a line with the state of the signals is printed every so many steps

struct Entrance {
    bool side = false;                    // a side opening: the direction is not measured from it
    std::vector<int> mouth;               // its corridor cells
    std::vector<int> line;                // waiting line outside the corridor, front first; empty = none
};

struct Corridor {
    std::vector<int> cells;
    std::vector<Entrance> entrances;
    std::vector<int> ends;                // entrances that are not side openings; the first two give the direction
    int green = kMinGreen;
};

// The file of the Custom guidance page, read once.
struct Guidance {
    std::vector<Corridor> corridors;
    std::vector<int> of;                  // cell -> corridor, -1 outside
    std::vector<int> nearest;             // corridor cell -> its nearest entrance, -1 if none
    std::vector<double> pos;              // corridor cell -> place along the corridor: 0 at the first end, 1 at the second
    std::vector<uint8_t> near;            // cell -> steps to the nearest corridor, up to kJoin (255 = farther)

    Guidance(const std::string& path, const SharedEnvironment* env, const CoverPoints& cover) {
        std::ifstream file(path);
        if (!file) { throw std::runtime_error("the file cannot be opened"); }
        const auto data = nlohmann::json::parse(file);
        const int rows = env->rows, cols = env->cols, n = rows * cols;
        if (data.at("rows").get<int>() != rows || data.at("cols").get<int>() != cols) {
            throw std::runtime_error("the file is for a " + std::to_string(data.at("rows").get<int>()) + " x " +
                                     std::to_string(data.at("cols").get<int>()) + " map, this one is " + std::to_string(rows) +
                                     " x " + std::to_string(cols));
        }
        const auto cellsOf = [&](const nlohmann::json& pairs) {
            std::vector<int> out;
            for (const auto& p : pairs) {
                const int r = p.at(0).get<int>(), c = p.at(1).get<int>();
                if (r < 0 || r >= rows || c < 0 || c >= cols || env->map[r * cols + c] == 1) {
                    throw std::runtime_error("the file does not match this map (cell " + std::to_string(r) + ", " + std::to_string(c) + ")");
                }
                out.push_back(r * cols + c);
            }
            return out;
        };

        of.assign(n, -1);
        nearest.assign(n, -1);
        pos.assign(n, 0.5);
        near.assign(n, 255);
        int skipped = 0, lineCells = 0;
        for (const auto& area : data.at("areas")) {
            const std::string control = area.value("control", std::string("alternate"));
            if (!area.contains("corridor") || control == "lanes" || control == "none") { continue; }
            const auto& described = area.at("corridor");

            Corridor corridor;
            corridor.cells = cellsOf(described.at("cells"));
            for (const auto& e : described.at("entrances")) {
                Entrance entrance;
                entrance.side = e.value("side_opening", false);
                entrance.mouth = cellsOf(e.at("cells"));
                if (e.contains("waiting_line") && !e.at("waiting_line").is_null()) { entrance.line = cellsOf(e.at("waiting_line")); }
                if (!entrance.side) { corridor.ends.push_back((int)corridor.entrances.size()); }
                corridor.entrances.push_back(std::move(entrance));
            }
            if (corridor.ends.size() < 2) { ++skipped; continue; }

            const int id = (int)corridors.size();
            for (int u : corridor.cells) {
                if (of[u] >= 0 && of[u] != id) { throw std::runtime_error("two corridors share a cell"); }
                of[u] = id;
            }
            for (const Entrance& entrance : corridor.entrances) {
                if (entrance.mouth.empty()) { throw std::runtime_error("an entrance has no cells"); }
                for (int u : entrance.mouth) {
                    if (of[u] != id) { throw std::runtime_error("an entrance cell is outside its corridor"); }
                }
                lineCells += (int)entrance.line.size();
            }

            // steps inside the corridor from a set of entrances; label: the entrance that reached the cell first
            const auto inside = [&](const std::vector<int>& from) {
                std::unordered_map<int, std::pair<int, int>> reached;          // cell -> (steps, label)
                std::vector<int> queue;
                for (int k : from) {
                    for (int u : corridor.entrances[k].mouth) {
                        if (reached.emplace(u, std::make_pair(0, k)).second) { queue.push_back(u); }
                    }
                }
                for (size_t head = 0; head < queue.size(); ++head) {
                    const int u = queue[head];
                    const auto at = reached[u];
                    for (int d = 0; d < 4; ++d) {
                        const int v = cover.neighbor(u, d);
                        if (v >= 0 && of[v] == id && reached.emplace(v, std::make_pair(at.first + 1, at.second)).second) { queue.push_back(v); }
                    }
                }
                return reached;
            };
            std::vector<int> all(corridor.entrances.size());
            for (size_t k = 0; k < all.size(); ++k) { all[k] = (int)k; }
            const auto from0 = inside({corridor.ends[0]}), from1 = inside({corridor.ends[1]}), fromAll = inside(all);
            int length = 1;
            for (int u : corridor.cells) {
                const auto a = from0.find(u), b = from1.find(u), c = fromAll.find(u);
                const int stepsA = a == from0.end() ? 0 : a->second.first, stepsB = b == from1.end() ? 0 : b->second.first;
                pos[u] = stepsA + stepsB > 0 ? (double)stepsA / (stepsA + stepsB) : 0.5;
                nearest[u] = c == fromAll.end() ? -1 : c->second.second;
                length = std::max(length, stepsA);
            }
            corridor.green = std::max(kMinGreen, kGreenPerCell * length);
            corridors.push_back(std::move(corridor));
        }

        std::vector<int> queue;
        for (const Corridor& corridor : corridors) {
            for (int u : corridor.cells) { near[u] = 0; queue.push_back(u); }
        }
        for (size_t head = 0; head < queue.size(); ++head) {
            const int u = queue[head];
            if (near[u] >= kJoin) { continue; }
            for (int d = 0; d < 4; ++d) {
                const int v = cover.neighbor(u, d);
                if (v >= 0 && near[v] == 255) { near[v] = near[u] + 1; queue.push_back(v); }
            }
        }

        std::cout << "[guidance] " << path << ": " << corridors.size() << " corridors take turns, " << lineCells << " waiting line cells";
        if (skipped > 0) { std::cout << " (" << skipped << " corridors with fewer than 2 entrances left out)"; }
        std::cout << std::endl;
    }
};

// What the guidance tells PIBT in one step, for every robot.
class Control {
public:
    std::vector<int> permit;                          // the corridor the robot may enter now, -1 if none
    std::vector<double> bonus;                        // added to the priority
    std::vector<const GoalTable*> table;              // table of its place in a waiting line, used instead of its own
    std::vector<char> hold;                           // it prefers to stay where it is

    Control(Guidance g, SharedEnvironment* env, CoverPoints& cover, int robots)
        : permit(robots, -1), bonus(robots, 0), table(robots, nullptr), hold(robots, 0), guide(std::move(g)), env(env), cover(cover),
          signals(guide.corridors.size()), waiting(robots), released(robots), seen(robots) {
        // one goal table for every place of every waiting line, made here so that no step has to
        queues.resize(guide.corridors.size());
        for (size_t c = 0; c < guide.corridors.size(); ++c) {
            queues[c].resize(guide.corridors[c].entrances.size());
            for (const Entrance& entrance : guide.corridors[c].entrances) {
                for (int slot : entrance.line) {
                    if (!slotTables.count(slot)) { slotTables.emplace(slot, cover.makeTable(slot)); }
                }
            }
        }
    }

    // may a robot step from one cell to the other?
    bool mayEnter(int robot, int from, int to) const {
        const int c = guide.of[to];
        return c < 0 || guide.of[from] >= 0 || permit[robot] == c;
    }

    // called every step, after the goal tables are made and before the moves are planned
    void plan(const std::vector<Agent>& agents) {
        const int n = (int)agents.size(), k = (int)guide.corridors.size(), step = env->curr_timestep;
        std::vector<std::array<int, 2>> want(k, std::array<int, 2>{0, 0});    // robots that want each direction
        std::vector<int> inside(k, 0), keep(k, 0);                            // keep: let out of a line, not in yet
        std::vector<Found> intent(n);

        for (int i = 0; i < n; ++i) {
            const Agent& a = agents[i];
            const int here = guide.of[location(i)];
            permit[i] = -1; bonus[i] = 0; table[i] = nullptr; hold[i] = 0;
            Released& rel = released[i];
            // it is in, or it has a new goal, or it took too long
            if (rel.on && (here >= 0 || rel.goal != a.goal || step - rel.step > 3 * guide.corridors[rel.c].green)) { rel.on = false; }
            if (here >= 0) {                                    // inside: always free to go on, and planned first
                leave(i);
                ++inside[here];
                const Found f = look(a);
                bonus[i] = f.on && (f.way == -1 || f.way == signals[here].to) ? 2e9 : 1e9;
                continue;
            }
            if (waiting[i].on && waiting[i].goal != a.goal) { leave(i); }
            int c = -1, way = -1;
            if (waiting[i].on) { c = waiting[i].c; way = waiting[i].way; }
            else {
                intent[i] = look(a);
                if (intent[i].on) { c = intent[i].c; way = intent[i].way; }
            }
            if (c >= 0 && way >= 0) { ++want[c][way]; }
            if (rel.on) { ++keep[rel.c]; }
        }

        // The busier side is served first: after the green time the signal changes only if more robots want the other direction;
        // with equal or fewer it waits, but not longer than kStarve green times. Then the corridor empties before it turns.
        for (int c = 0; c < k; ++c) {
            Signal& sig = signals[c];
            const int here = want[c][sig.to], other = want[c][1 - sig.to], green = guide.corridors[c].green, since = step - sig.since;
            if (!sig.draining && keep[c] == 0 && other > 0 && (here == 0 || (since >= green && other > here) || since >= kStarve * green)) {
                sig.draining = true;
            }
            if (sig.draining && inside[c] == 0) {
                sig.to = 1 - sig.to;
                sig.draining = false;
                sig.since = step;
                ++switches;
            }
        }

        for (int i = 0; i < n; ++i) {
            if (guide.of[location(i)] >= 0) { continue; }
            Waiting& w = waiting[i];
            int c, e, way;
            if (w.on) { c = w.c; e = w.e; way = w.way; }
            else if (intent[i].on) { c = intent[i].c; e = intent[i].e; way = intent[i].way; }
            else { continue; }
            const Signal& sig = signals[c];
            if (!sig.draining && (way == -1 || way == sig.to)) {
                if (w.on) {                                     // let out of the line: the front goes first
                    const auto& queue = queues[c][e];
                    bonus[i] = 5e8 - (double)(std::find(queue.begin(), queue.end(), i) - queue.begin());
                    w.letOut = true;
                    released[i] = Released{true, c, agents[i].goal, step};
                }
                permit[i] = c;
                continue;
            }
            if (!w.on && !guide.corridors[c].entrances[e].line.empty()) {
                w = Waiting{true, false, c, e, way, agents[i].goal};
                queues[c][e].push_back(i);
                ++count;
            }
        }
        for (int i = 0; i < n; ++i) {
            if (waiting[i].on && waiting[i].letOut) { leave(i); }
        }

        // the places in the lines
        for (int c = 0; c < k; ++c) {
            for (size_t e = 0; e < queues[c].size(); ++e) {
                const auto& line = guide.corridors[c].entrances[e].line;
                for (size_t j = 0; j < queues[c][e].size(); ++j) {
                    const int a = queues[c][e][j];
                    const int slot = line[std::min(j, line.size() - 1)];
                    table[a] = slotTables.at(slot).get();
                    // others may push a waiting robot aside; it stays in its place, or just behind a full line
                    bonus[a] = -1e9 - (double)j * 1e6;
                    hold[a] = location(a) == slot || (j >= line.size() && table[a]->dist(location(a)) <= 3) ? 1 : 0;
                }
            }
        }

        if (step % kReportEvery == 0) {
            std::cout << "[guidance] step " << step << ": " << count << " in waiting lines, " << switches << " signal changes so far" << std::endl;
        }
    }

private:
    struct Signal { int to = 0; bool draining = false; int since = 0; };
    struct Waiting { bool on = false; bool letOut = false; int c = -1, e = -1, way = -1, goal = -1; };
    struct Released { bool on = false; int c = -1, goal = -1, step = 0; };
    struct Found { bool on = false; int c = -1, e = -1, way = -1; };       // the next corridor on a robot's way
    struct Seen { int loc = -1, goal = -1; Found found; };

    Guidance guide;
    SharedEnvironment* env;
    CoverPoints& cover;
    std::vector<Signal> signals;
    std::vector<std::vector<std::vector<int>>> queues;            // [corridor][entrance]: robots, front first
    std::vector<Waiting> waiting;
    std::vector<Released> released;
    std::vector<Seen> seen;                                       // look-ahead of a robot's cell, kept until it moves
    std::unordered_map<int, std::shared_ptr<GoalTable>> slotTables;
    int count = 0;                                                // robots in waiting lines
    long long switches = 0;

    int location(int robot) const { return env->curr_states[robot].location; }

    void leave(int robot) {
        Waiting& w = waiting[robot];
        if (!w.on) { return; }
        auto& queue = queues[w.c][w.e];
        queue.erase(std::find(queue.begin(), queue.end(), robot));
        w.on = false;
        --count;
    }

    // follow the lowest scores from the robot's cell: the next corridor on its way, its entrance and the direction through it
    Found look(const Agent& a) {
        int u = location(a.id);
        Seen& s = seen[a.id];
        if (s.loc == u && s.goal == a.goal) { return s.found; }
        Found found;
        if (guide.near[u] <= kJoin) {
            int c = guide.of[u];
            int first = c >= 0 ? u : -1, last = first, before = 0, score = a.table->dist(u);
            int limit = kJoin + (c >= 0 ? (int)guide.corridors[c].cells.size() : 0);
            for (int step = 0; step < limit && u != a.goal; ++step) {
                int best = -1, bestScore = score;
                for (int d = 0; d < 4; ++d) {
                    const int v = cover.neighbor(u, d);
                    if (v < 0) { continue; }
                    const int sv = a.table->dist(v);
                    if (sv < bestScore) { best = v; bestScore = sv; }
                }
                if (best < 0) { break; }
                u = best;
                score = bestScore;
                if (c < 0) {
                    ++before;
                    if (guide.of[u] >= 0) {
                        c = guide.of[u];
                        first = last = u;
                        limit = step + 1 + (int)guide.corridors[c].cells.size();
                    } else if (before >= kJoin) { break; }
                } else if (guide.of[u] == c) { last = u; }
                else { break; }
            }
            if (c >= 0) {
                const Corridor& corridor = guide.corridors[c];
                const int e = guide.nearest[first];
                const double inP = guide.pos[first];
                double outP = guide.pos[last];
                if (guide.of[u] != c) {                          // left the corridor: the direction is the end it left toward
                    const int x = guide.nearest[last];
                    if (x >= 0) { outP = guide.pos[corridor.entrances[x].mouth[0]]; }
                }
                const int way = outP - inP > 0.05 ? 1 : inP - outP > 0.05 ? 0 : -1;
                found = Found{true, c, e < 0 ? corridor.ends[0] : e, way};
            }
        }
        s.loc = location(a.id);
        s.goal = a.goal;
        s.found = found;
        return found;
    }
};

class PIBT {
public:
    explicit PIBT(SharedEnvironment* env) : env(env) {
        const int R = std::max(3, envInt("COVER_R", kDefaultR));
        const int C = std::clamp(envInt("COVER_C", kDefaultC), 1, (R - 1) / 2);
        cover = std::make_unique<CoverPoints>(env, R, C);

        prevReservations.assign(env->map.size(), -1);
        nextReservations.assign(env->map.size(), -1);

        // robot 0 has the highest base priority, the last robot the lowest
        const int n = env->num_of_agents;
        agents.reserve(n);
        for (int i = 0; i < n; ++i) {
            const double base = (n - i) / (n + 1.0);
            agents.push_back(Agent{i, base, base});
            order.push_back(i);
        }

        const char* path = std::getenv("GUIDANCE");
        if (path && *path) {
            try {
                control = std::make_unique<Control>(Guidance(path, env, *cover), env, *cover, n);
            } catch (const std::exception& error) {
                std::cerr << "[guidance] " << path << ": " << error.what() << std::endl;
                std::exit(1);                // running on without it would look like a guided run
            }
        } else {
            std::cout << "[guidance] GUIDANCE is not set: plain PIBT-CP" << std::endl;
        }
    }

    void nextStep(int timeLimitMs, std::vector<Action>& actions) {
        const auto start = Clock::now();
        const int budgetMs = std::max(1, std::min(kDeadlineMs, timeLimitMs - kMarginMs));
        deadline = start + std::chrono::milliseconds(budgetMs);
        aborted = false;
        calls = 0;
        const int n = env->num_of_agents;

        for (const Agent& a : agents) { prevReservations[loc(a)] = a.id; }

        // a robot on its way gains priority every step; with a new goal it starts again from its base priority
        for (Agent& a : agents) {
            if (isNewGoal(a)) { setGoal(a); a.p = a.baseP; }
            else if (loc(a) != a.goal) { a.p += 1; }
        }

        for (Agent& a : agents) {
            if (!a.table) { a.table = cover->makeTable(a.goal); }
        }
        if (control) { control->plan(agents); }
        std::sort(order.begin(), order.end(), [this](int x, int y) { return priority(x) > priority(y); });

        // plan in priority order; robots not reached before the deadline wait
        for (int id : order) {
            if (Clock::now() > deadline) { break; }
            if (agents[id].nextLoc == -1) { getNextLoc(agents[id], nullptr); }
        }

        actions.assign(n, Action::NA);
        std::vector<bool> visited(n, false);
        for (int i = 0; i < n; ++i) {
            if (actions[i] == Action::NA) { actions[i] = getNextAction(actions, visited, agents[i]); }
            agents[i].nextLoc = -1;
        }

        std::fill(prevReservations.begin(), prevReservations.end(), -1);
        std::fill(nextReservations.begin(), nextReservations.end(), -1);
    }

private:
    SharedEnvironment* env;
    std::unique_ptr<CoverPoints> cover;
    std::vector<Agent> agents;
    std::vector<int> order;                  // robot ids, highest priority first
    std::vector<int> prevReservations;       // cell -> robot standing on it now
    std::vector<int> nextReservations;       // cell -> robot that will stand on it after this step

    std::unique_ptr<Control> control;        // the custom guidance, if a file was given

    double priority(int id) const { return agents[id].p + (control ? control->bonus[id] : 0); }

    // the priority recursion gives up (the robots wait) when the step deadline has passed
    Clock::time_point deadline;
    bool aborted = false;
    unsigned calls = 0;

    int loc(const Agent& a) const { return env->curr_states[a.id].location; }
    int dir(const Agent& a) const { return env->curr_states[a.id].orientation; }

    bool isNewGoal(const Agent& a) const {
        if (env->goal_locations[a.id].empty()) { return a.goal == -1; }
        return a.goal != env->goal_locations[a.id].front().first;
    }

    void setGoal(Agent& a) {
        a.goal = env->goal_locations[a.id].empty() ? loc(a) : env->goal_locations[a.id].front().first;
        a.table.reset();
    }

    // Gives robot a the best free neighbour cell (lowest score). If a robot stands there, it is asked to move on first (priority
    // inheritance); b is the robot that asked a, whose cell a must not take. Returns false if a found no cell.
    bool getNextLoc(Agent& a, const Agent* b) {
        // the recursion can blow up in narrow places, so the deadline is checked in here too
        if (aborted) { return false; }
        if ((++calls & 255u) == 0 && Clock::now() > deadline) { aborted = true; return false; }

        auto neighbors = getNeighbors(a);
        std::sort(neighbors.begin(), neighbors.end(),
            [this, &a](const std::pair<int, int>& x, const std::pair<int, int>& y) { return neighborTieBreak(x, y, a); });

        for (const auto& neighbor : neighbors) {
            const int cellNext = neighbor.first;
            if (nextReservations[cellNext] != -1) { continue; }
            if (b != nullptr && prevReservations[cellNext] == b->id) { continue; }
            if (control && !control->mayEnter(a.id, loc(a), cellNext)) { continue; }     // no turn: not into the corridor

            a.nextLoc = cellNext;
            nextReservations[cellNext] = a.id;

            const int other = prevReservations[cellNext];
            if (other != -1 && agents[other].nextLoc == -1 && !getNextLoc(agents[other], &a)) {
                a.nextLoc = -1;
                nextReservations[cellNext] = -1;
                continue;
            }
            return true;
        }
        return false;
    }

    // the cells a robot can move to, each with its score; a robot in its place of a waiting line can also stay, and prefers to
    std::vector<std::pair<int, int>> getNeighbors(const Agent& a) const {
        std::vector<std::pair<int, int>> result;
        const int from = loc(a);
        const GoalTable& table = control && control->table[a.id] ? *control->table[a.id] : *a.table;
        for (int d = 0; d < 4; ++d) {
            const int v = cover->neighbor(from, d);
            if (v >= 0) { result.emplace_back(v, table.dist(v)); }
        }
        if (control && control->hold[a.id]) { result.emplace_back(from, -1); }
        return result;
    }

    // Turns the chosen cell into an action (forward, turn or wait). A robot moves forward only if the robot in front of it does.
    Action getNextAction(std::vector<Action>& actions, std::vector<bool>& visited, const Agent& a) {
        if (a.nextLoc == -1 || a.nextLoc == loc(a)) { return Action::W; }
        const int want = directionOf(a.nextLoc - loc(a), env->cols);
        Action action;

        if (dir(a) == want) {
            const int other = prevReservations[a.nextLoc];
            assert(other != a.id);
            if (other != -1 && actions[other] == Action::NA && !visited[other]) {
                visited[a.id] = true;
                actions[other] = getNextAction(actions, visited, agents[other]);
                action = nextReservations[a.nextLoc] == a.id ? Action::FW : Action::W;
            } else if (other != -1 && actions[other] == Action::NA && visited[other]) {
                action = Action::FW;
            } else if (other != -1 && actions[other] != Action::FW) {
                action = Action::W;
            } else {
                action = Action::FW;
            }
        } else {
            const int incr = want - dir(a);
            action = (incr == 1 || incr == -3 || incr == 2 || incr == -2) ? Action::CR : Action::CCR;
        }

        // a robot that does not move keeps its own cell
        if (action != Action::FW) {
            if (nextReservations[a.nextLoc] == a.id) { nextReservations[a.nextLoc] = -1; }
            nextReservations[loc(a)] = a.id;
        }
        return action;
    }

    // lower score first; on equal scores a free cell first, then fewer turns
    bool neighborTieBreak(const std::pair<int, int>& x, const std::pair<int, int>& y, const Agent& a) const {
        if (x.second != y.second) { return x.second < y.second; }
        if (prevReservations[x.first] == prevReservations[y.first]) {
            return turnCount(a, x.first) < turnCount(a, y.first);
        }
        return prevReservations[x.first] == -1;
    }

    int turnCount(const Agent& a, int toLoc) const {
        const int diff = toLoc - loc(a);
        if (diff == 0) { return 99; }
        const int turns = std::abs(directionOf(diff, env->cols) - dir(a));
        return turns == 3 ? 1 : turns;
    }
};

std::unique_ptr<PIBT> planner;            // one per process: the harness creates a single MAPFPlanner

}  // namespace

void MAPFPlanner::initialize(int preprocess_time_limit) {
    planner = std::make_unique<PIBT>(env);
}

// the 2024 harness gives the limit in milliseconds, and the task scheduler has already used part of it in this step
void MAPFPlanner::plan(int time_limit, std::vector<Action>& actions) {
    const auto used = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - env->plan_start_time).count();
    planner->nextStep((int)(time_limit - used - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE), actions);
}
