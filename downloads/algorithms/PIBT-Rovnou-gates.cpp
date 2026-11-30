// PIBT with the portal distances of Team Rovnou (League of Robot Runners 2026 code archive). Replaces src/MAPFPlanner.cpp.
//
// The PIBT part is the one of PIBT-CP, unchanged. Only the distance of a cell to the goal comes from Team Rovnou's code
// (inc/rovnou, unchanged), with their default region size of 64 cells and without their congestion prices (their default):
//
// Needs these files of theirs in inc/rovnou: fast/portal_heuristic.h, static/portal_graph.h, static/region_graph.h,
// core/grid.h, core/types.h, from
// https://github.com/MAPF-Competition/Code-Archive/tree/master/2026%20Competition/Team_Rovnou/3baa36fca27c928cf88bb510952b41936dd3a053/rovnou
//
//   once per map   The map is cut into 64 x 64 regions. A free cell on a region border with a free neighbour in the next
//                  region is a gate. Exact distances inside every region from each of its gates.
//   per goal       One Dijkstra over all gates. Their code keeps the result of every goal for the rest of the run.
//   score of cell  the smallest (steps to a gate of its region + that gate's distance to the goal)

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <queue>
#include <vector>
#include "MAPFPlanner.h"
#include "rovnou/fast/portal_heuristic.h"
#include "const.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kDeadlineMs = 900;          // planning stops here; robots that were not planned wait
constexpr int kMarginMs = 20;             // kept free below the time limit of the harness
constexpr int kUnreachable = 60000;       // score of a cell that cannot reach the goal

// direction of a move between two neighbouring cells: 0 east, 1 south, 2 west, 3 north
int directionOf(int diff, int cols) {
    if (diff == 1) { return 0; }
    if (diff == cols) { return 1; }
    if (diff == -1) { return 2; }
    assert(diff == -cols);
    return 3;
}

constexpr int kTile = 64;                 // Team Rovnou's default region size

class GoalTable {
public:
    GoalTable(rovnou::PortalHeuristic* portal, int goal) : portal(portal), goal(goal) {}

    int dist(int loc) const {                     // score of a cell: how far it is from the goal (smaller is closer)
        const std::int32_t d = portal->distance(loc, goal);
        return d >= rovnou::PortalHeuristic::kUnreach ? kUnreachable : d;
    }

private:
    rovnou::PortalHeuristic* portal;
    int goal;
};

class PortalDistances {
public:
    explicit PortalDistances(const SharedEnvironment* env) : cols(env->cols) {
        const int n = env->rows * env->cols;
        grid.rows = env->rows;
        grid.cols = env->cols;
        grid.walk.assign(n, 0);
        for (int u = 0; u < n; ++u) { grid.walk[u] = env->map[u] != 1; }

        nb.assign((size_t)n * 4, -1);
        for (int u = 0; u < n; ++u) {
            if (!grid.walk[u]) { continue; }
            const int c = u % cols;
            const int next[4] = {c + 1 < cols ? u + 1 : -1, u + cols < n ? u + cols : -1, c > 0 ? u - 1 : -1, u - cols >= 0 ? u - cols : -1};
            for (int d = 0; d < 4; ++d) {
                if (next[d] >= 0 && grid.walk[next[d]]) { nb[(size_t)u * 4 + d] = next[d]; }
            }
        }

        graph.build(grid, rovnou::PortalGraph::tile_partition(grid, kTile));
        portal = std::make_unique<rovnou::PortalHeuristic>(grid, graph);
        std::cout << "portal regions=" << graph.region_count() << " gates=" << graph.gate_count()
                  << " static_kib=" << graph.bytes() / 1024 << std::endl;
    }

    // free neighbour of a cell in a direction (0 east, 1 south, 2 west, 3 north), -1 if there is none
    int neighbor(int loc, int dir) const { return nb[(size_t)loc * 4 + dir]; }

    // Their code computes a goal on the first question about it. Asking here does that before planning starts,
    // at the same point where PIBT-CP builds its table.
    std::shared_ptr<GoalTable> makeTable(int goal) {
        portal->distance(goal, goal);
        return std::make_shared<GoalTable>(portal.get(), goal);
    }

private:
    int cols;
    std::vector<int> nb;                          // nb[loc * 4 + dir]
    rovnou::Grid grid;
    rovnou::PortalGraph graph;
    std::unique_ptr<rovnou::PortalHeuristic> portal;
};

struct Agent {
    int id;
    double p;                             // current priority (higher plans first)
    double baseP;                         // the priority a robot gets with a new goal
    int nextLoc = -1;                     // cell chosen for this step, -1 if none yet
    int goal = -1;
    std::shared_ptr<GoalTable> table;     // distances to the goal, built for every new goal
};

class PIBT {
public:
    explicit PIBT(SharedEnvironment* env) : env(env) {
        distances = std::make_unique<PortalDistances>(env);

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
        std::sort(order.begin(), order.end(), [this](int x, int y) { return agents[x].p > agents[y].p; });

        for (Agent& a : agents) {
            if (!a.table) { a.table = distances->makeTable(a.goal); }
        }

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
    std::unique_ptr<PortalDistances> distances;
    std::vector<Agent> agents;
    std::vector<int> order;                  // robot ids, highest priority first
    std::vector<int> prevReservations;       // cell -> robot standing on it now
    std::vector<int> nextReservations;       // cell -> robot that will stand on it after this step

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

    // the cells a robot can move to, each with its score
    std::vector<std::pair<int, int>> getNeighbors(const Agent& a) const {
        std::vector<std::pair<int, int>> result;
        const int from = loc(a);
        for (int d = 0; d < 4; ++d) {
            const int v = distances->neighbor(from, d);
            if (v >= 0) { result.emplace_back(v, a.table->dist(v)); }
        }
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
