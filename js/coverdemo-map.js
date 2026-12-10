/* PIBT-CP demo on real maps (tools/coverdemo.html, tab "Example maps"). The same steps as downloads/algorithms/PIBT-CP.cpp:
   once per map: cover points (every free cell within C steps of one) and, for every cell, the exact steps to the cover points
   within R steps; per goal: the exact window of R steps around it and one Dijkstra over the cover points; score of a cell:
   exact inside the window, else the smallest (steps to a cover point + its distance to the goal).
   "Many robots" runs the planner of PIBT-CP.cpp (priorities, priority inheritance, turning) for every robot. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var NONE = 0xFFFF, INF = 1 << 30, UNREACH = 60000;
  var NA = -2, FW = 0, CR = 1, CCR = 2, WAIT = 3;               // actions of the 2024 start kit
  var DEADLINE_MS = 900;                        // PIBT stops here, as in PIBT-CP.cpp; robots not planned yet wait
  var MAX_LIST = 150e6;                         // most list entries the page will build (about 1 GB)
  var STUCK_STEPS = 50;                         // stuck: this many steps without getting closer to the goal
  var redrawStuck = false;                      // the "stuck" checkbox (not in PIBT-CP.cpp)

  var view = new MapTools.MapView($("canvas"));
  var map = null, mapName = "", CPS = null;
  var one = { goal: -1, start: -1, robot: -1, path: [], table: null, k: 0, Dv: null, full: null, note: "", inspect: -1 };
  var sim = null, oneTimer = null, simTimer = null, dijTimer = null, rebuildTimer = null;
  var scoreImg = null, winImg = null;
  var circled = -1;                             // the robot with the circle around it
  var corridors = null;                         // from a bottleneck file, for the corridor control
  var lanes = null, lanesKey = "", fileLanes = null, fileData = null, autoCorr = null;                             // keep-right lanes in those corridors

  // ---------- cover points (once per map) ----------
  // cost (optional): cost[cell * 4 + direction] of every move, for lanes; without it every move costs 1
  function buildCovers(m, R, C, cost) {
    var t0 = performance.now(), rows = m.rows, cols = m.cols, n = rows * cols, grid = m.grid;
    var nb = new Int32Array(n * 4).fill(-1);
    for (var u = 0; u < n; u++) {
      if (grid[u]) { continue; }
      var c = u % cols, nx = [c + 1 < cols ? u + 1 : -1, u + cols < n ? u + cols : -1, c > 0 ? u - 1 : -1, u - cols >= 0 ? u - cols : -1];
      for (var d = 0; d < 4; d++) { if (nx[d] >= 0 && !grid[nx[d]]) { nb[u * 4 + d] = nx[d]; } }
    }
    var steps = new Uint16Array(n).fill(NONE), reached = new Int32Array(n), rc = 0;
    function search(src, lim) {
      rc = 0; steps[src] = 0; reached[rc++] = src;
      for (var h = 0; h < rc; h++) {
        var x = reached[h];
        if (steps[x] >= lim) { continue; }
        for (var e = 0; e < 4; e++) {
          var v = nb[x * 4 + e];
          if (v >= 0 && steps[v] === NONE) { steps[v] = steps[x] + 1; reached[rc++] = v; }
        }
      }
      if (cost) { drive(src); }
      return rc;
    }
    // with costs: the cells stay the ones within lim steps, but steps[x] becomes the cheapest way of driving from x to src
    var best = cost ? new Uint16Array(n) : null, buckets = [];
    function drive(src) {
      var i, left = 1;
      for (i = 0; i < rc; i++) { best[reached[i]] = NONE; }
      best[src] = 0; buckets[0] = [src];
      for (var d = 0; left > 0; d++) {
        var bucket = buckets[d];
        if (!bucket) { continue; }
        buckets[d] = null;
        for (i = 0; i < bucket.length; i++) {
          var y = bucket[i];
          left--;
          if (best[y] !== d) { continue; }
          for (var e = 0; e < 4; e++) {
            var x = nb[y * 4 + e];
            if (x < 0 || steps[x] === NONE) { continue; }
            var through = d + cost[x * 4 + (e + 2) % 4];            // the move from x to y
            if (through < best[x]) { best[x] = through; (buckets[through] || (buckets[through] = [])).push(x); left++; }
          }
        }
      }
      for (i = 0; i < rc; i++) { steps[reached[i]] = best[reached[i]]; }
    }
    function clear() { for (var i = 0; i < rc; i++) { steps[reached[i]] = NONE; } }

    var cell = [], covered = new Uint8Array(n);
    for (u = 0; u < n; u++) {
      if (grid[u] || covered[u]) { continue; }
      cell.push(u);
      search(u, C);
      for (var i = 0; i < rc; i++) { covered[reached[i]] = 1; }
      clear();
    }
    var mcp = cell.length, coverOf = new Int32Array(n).fill(-1);
    for (i = 0; i < mcp; i++) { coverOf[cell[i]] = i; }
    var listStart = new Int32Array(n + 1), edgeStart = new Int32Array(mcp + 1), listCp, listSteps, edgeTo, edgeCost, listAt, edgeAt;
    var entries = 0;
    for (var pass = 0; pass < 2; pass++) {
      if (pass === 1) {
        for (u = 0; u < n; u++) { listStart[u + 1] += listStart[u]; }
        for (i = 0; i < mcp; i++) { edgeStart[i + 1] += edgeStart[i]; }
        listCp = new Int32Array(listStart[n]); listSteps = new Uint16Array(listStart[n]);
        edgeTo = new Int32Array(edgeStart[mcp]); edgeCost = new Uint16Array(edgeStart[mcp]);
        listAt = listStart.slice(0, n); edgeAt = edgeStart.slice(0, mcp);
      }
      for (i = 0; i < mcp; i++) {
        search(cell[i], R);
        for (var h = 0; h < rc; h++) {
          var t = reached[h], other = coverOf[t] >= 0 && coverOf[t] !== i;
          if (pass === 0) { listStart[t + 1]++; if (other) { edgeStart[i + 1]++; } }
          else {
            listCp[listAt[t]] = i; listSteps[listAt[t]++] = steps[t];
            if (other) { edgeTo[edgeAt[i]] = coverOf[t]; edgeCost[edgeAt[i]++] = steps[t]; }
          }
        }
        if (pass === 0 && (entries += rc) > MAX_LIST) {
          clear();
          throw new Error("R = " + R + " with CP spacing " + C + " needs too much memory on this map. Use a bigger spacing or a smaller R.");
        }
        clear();
      }
    }
    var bytes = [nb, steps, reached, coverOf, listStart, listCp, listSteps, edgeStart, edgeTo, edgeCost]
      .reduce(function (sum, a) { return sum + a.byteLength; }, 0);
    return { map: m, bytes: bytes, R: R, C: C, nb: nb, cost: cost || null, cell: cell, coverOf: coverOf, listStart: listStart, listCp: listCp, listSteps: listSteps,
             edgeStart: edgeStart, edgeTo: edgeTo, edgeCost: edgeCost, search: search, steps: steps, reached: reached,
             clear: clear, ms: performance.now() - t0 };
  }

  // ---------- per goal: window + Dijkstra over the cover points ----------
  function makeTable(goal, keepOrder) {
    var K = CPS, cols = map.cols, R = K.R, gr = (goal / cols) | 0, gc = goal % cols;
    var t = { goal: goal, r0: Math.max(0, gr - R), c0: Math.max(0, gc - R) };
    t.h = Math.min(map.rows - 1, gr + R) - t.r0 + 1;
    t.w = Math.min(cols - 1, gc + R) - t.c0 + 1;
    t.win = new Uint16Array(t.h * t.w).fill(NONE);
    var rc = K.search(goal, R);
    t.winCells = rc;
    for (var i = 0; i < rc; i++) {
      var x = K.reached[i];
      t.win[(((x / cols) | 0) - t.r0) * t.w + (x % cols - t.c0)] = K.steps[x];
    }
    K.clear();
    var m = K.cell.length, D = new Int32Array(m).fill(INF), heapD = [], heapI = [], order = keepOrder ? [] : null;
    function push(d, j) {
      var p = heapD.length; heapD.push(d); heapI.push(j);
      while (p > 0) { var q = (p - 1) >> 1; if (heapD[q] <= heapD[p]) { break; } swap(p, q); p = q; }
    }
    function swap(a, b) { var td = heapD[a]; heapD[a] = heapD[b]; heapD[b] = td; var ti = heapI[a]; heapI[a] = heapI[b]; heapI[b] = ti; }
    function pop() {
      var last = heapD.length - 1; swap(0, last);
      var d = heapD.pop(), j = heapI.pop(), p = 0, len = heapD.length;
      for (;;) {
        var l = 2 * p + 1, r = l + 1, s = p;
        if (l < len && heapD[l] < heapD[s]) { s = l; }
        if (r < len && heapD[r] < heapD[s]) { s = r; }
        if (s === p) { break; }
        swap(p, s); p = s;
      }
      return [d, j];
    }
    for (i = 0; i < m; i++) { var e = exact(t, K.cell[i]); if (e !== NONE) { D[i] = e; push(e, i); } }
    while (heapD.length) {
      var top = pop(), d = top[0], j = top[1];
      if (d > D[j]) { continue; }
      if (order) { order.push(j); }
      for (var k = K.edgeStart[j]; k < K.edgeStart[j + 1]; k++) {
        var to = K.edgeTo[k], nd = d + K.edgeCost[k];
        if (nd < D[to]) { D[to] = nd; push(nd, to); }
      }
    }
    t.D = D; t.order = order;
    return t;
  }
  function exact(t, u) {
    var cols = map.cols, r = ((u / cols) | 0) - t.r0, c = u % cols - t.c0;
    if (r < 0 || r >= t.h || c < 0 || c >= t.w) { return NONE; }
    return t.win[r * t.w + c];
  }
  function dist(t, u, D) {                      // score of a cell (D: the cover-point distances to use)
    var e = exact(t, u);
    if (e !== NONE) { return e; }
    var K = CPS, best = UNREACH;
    for (var k = K.listStart[u]; k < K.listStart[u + 1]; k++) {
      var dv = D[K.listCp[k]];
      if (dv < INF) { var s = K.listSteps[k] + dv; if (s < best) { best = s; } }
    }
    return best;
  }
  function explain(t, u, D) {                   // {score, exact} or {score, cp, steps, d}
    var e = exact(t, u);
    if (e !== NONE) { return { score: e, exact: true }; }
    var K = CPS, best = null;
    for (var k = K.listStart[u]; k < K.listStart[u + 1]; k++) {
      var dv = D[K.listCp[k]];
      if (dv >= INF) { continue; }
      var s = K.listSteps[k] + dv;
      if (!best || s < best.score) { best = { score: s, cp: K.listCp[k], steps: K.listSteps[k], d: dv }; }
    }
    return best;
  }
  function fullBfs(src) {
    var n = map.rows * map.cols, d = new Int32Array(n).fill(-1), q = new Int32Array(n), qn = 0, nb = CPS.nb;
    d[src] = 0; q[qn++] = src;
    for (var h = 0; h < qn; h++) {
      var u = q[h];
      for (var e = 0; e < 4; e++) { var v = nb[u * 4 + e]; if (v >= 0 && d[v] < 0) { d[v] = d[u] + 1; q[qn++] = v; } }
    }
    return d;
  }
  function rc(u) { return "row " + ((u / map.cols) | 0) + ", col " + (u % map.cols); }

  // ---------- one robot ----------
  function oneD() {                             // the distances of the cover points settled so far
    if (!one.table) { return null; }
    if (!one.Dv) {
      var t = one.table, Dv = new Int32Array(t.D.length).fill(INF);
      for (var i = 0; i < one.k; i++) { Dv[t.order[i]] = t.D[t.order[i]]; }
      one.Dv = Dv;
    }
    return one.Dv;
  }
  function resetOne(keepTable) {
    stop("one");
    if (!keepTable) { one.table = null; one.k = 0; one.Dv = null; one.full = one.goal >= 0 ? fullBfs(one.goal) : null; }
    one.robot = one.start; one.path = one.start >= 0 ? [one.start] : []; one.note = "";
    scoreImg = winImg = null;
  }
  function runDijkstra(animate) {
    stop("dij");
    if (one.goal < 0) { return; }
    one.table = makeTable(one.goal, true);
    var total = one.table.order.length;
    one.k = animate ? 0 : total; one.Dv = null; scoreImg = winImg = null;
    if (animate) {
      var stepK = Math.max(1, Math.ceil(total / 80));
      dijTimer = setInterval(function () {
        one.k = Math.min(total, one.k + stepK); one.Dv = null; scoreImg = null;
        if (one.k >= total) { stop("dij"); }
        refresh();
      }, 25);
    }
    refresh();
  }
  function stepOne() {
    if (one.goal < 0 || one.start < 0) { one.note = "Put a goal and a robot on the map first."; refresh(); return false; }
    if (!one.table) { runDijkstra(false); }
    if (one.k < one.table.order.length) { stop("dij"); one.k = one.table.order.length; one.Dv = null; scoreImg = null; }
    var D = oneD();
    if (one.robot === one.goal) { one.note = "At the goal."; refresh(); return false; }
    var cur = dist(one.table, one.robot, D), best = -1, bestScore = Infinity, names = ["east", "south", "west", "north"], bestDir = 0;
    for (var d = 0; d < 4; d++) {
      var v = CPS.nb[one.robot * 4 + d];
      if (v < 0) { continue; }
      var s = dist(one.table, v, D);
      if (s < bestScore) { bestScore = s; best = v; bestDir = d; }
    }
    if (best < 0 || bestScore >= UNREACH) { one.note = "The goal cannot be reached from here."; refresh(); return false; }
    var visits = 0;
    one.path.forEach(function (u) { if (u === best) { visits++; } });
    if (visits >= 3) { one.note = "Stuck in a loop at " + rc(best) + "."; refresh(); return false; }
    one.robot = best; one.path.push(best);
    one.note = "Moved " + names[bestDir] + ", score " + bestScore + "." + (bestScore >= cur ? " Not lower than before: scores are approximate here." : "");
    if (one.robot === one.goal) {
      one.note = "Goal reached in " + (one.path.length - 1) + " steps (shortest " + one.full[one.start] + ").";
      refresh(); return false;
    }
    refresh();
    return true;
  }

  // ---------- many robots: the planner of PIBT-CP.cpp ----------
  function rng(seed) {                          // mulberry32
    return function () {
      seed |= 0; seed = seed + 0x6D2B79F5 | 0;
      var t = Math.imul(seed ^ seed >>> 15, 1 | seed);
      t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t;
      return ((t ^ t >>> 14) >>> 0) / 4294967296;
    };
  }
  function largestPart() {                      // free cells of the largest connected part of the map
    var n = map.rows * map.cols, seen = new Uint8Array(n), best = [];
    for (var s = 0; s < n; s++) {
      if (map.grid[s] || seen[s]) { continue; }
      var part = [s]; seen[s] = 1;
      for (var h = 0; h < part.length; h++) {
        for (var e = 0; e < 4; e++) { var v = CPS.nb[part[h] * 4 + e]; if (v >= 0 && !seen[v]) { seen[v] = 1; part.push(v); } }
      }
      if (part.length > best.length) { best = part; }
    }
    return best;
  }
  function Sim(count, seed) {
    var n = map.rows * map.cols;
    this.seed = seed;
    this.rand = rng(seed);
    this.cells = largestPart();
    count = Math.min(count, this.cells.length - 1);
    var pick = this.cells.slice();
    for (var i = 0; i < count; i++) { var j = i + Math.floor(this.rand() * (pick.length - i)); var x = pick[i]; pick[i] = pick[j]; pick[j] = x; }
    this.n = count;
    // each robot draws its goals from its own generator: the same seed gives the same tasks, whoever finishes first
    this.goalRand = [];
    for (i = 0; i < count; i++) { this.goalRand.push(rng(seed + Math.imul(i + 1, 0x9E3779B1) | 0)); }
    this.control = null;                       // corridor control (coverdemo-control.js), if switched on
    this.loc = new Int32Array(count); this.dir = new Int8Array(count); this.goal = new Int32Array(count);
    this.p = new Float64Array(count); this.base = new Float64Array(count); this.next = new Int32Array(count).fill(-1);
    this.tables = new Array(count); this.state = new Uint8Array(count); this.fresh = new Uint8Array(count).fill(1);
    for (i = 0; i < count; i++) {
      this.loc[i] = pick[i]; this.dir[i] = Math.floor(this.rand() * 4);
      this.base[i] = this.p[i] = (count - i) / (count + 1);
      this.goal[i] = this.newGoal(i);
    }
    this.order = []; for (i = 0; i < count; i++) { this.order.push(i); }
    this.prevRes = new Int32Array(n).fill(-1); this.nextRes = new Int32Array(n).fill(-1);
    this.at = new Int32Array(n).fill(-1);
    for (i = 0; i < count; i++) { this.at[this.loc[i]] = i; }
    this.step = 0; this.done = 0; this.errors = 0; this.lastMs = 0; this.totalMs = 0; this.maxMs = 0; this.tablesMade = 0; this.cut = 0;
    this.best = new Int32Array(count); this.since = new Int32Array(count); this.bestFor = new Int32Array(count).fill(-1); this.redrawn = 0;
  }
  Sim.prototype.newGoal = function (i) {
    var g;
    var r = this.goalRand[i];
    do { g = this.cells[Math.floor(r() * this.cells.length)]; } while (g === this.loc[i]);
    return g;
  };
  Sim.prototype.tick = function () {
    var t0 = performance.now(), n = this.n, self = this, i;
    var loc = this.loc, dir = this.dir, next = this.next, prevRes = this.prevRes, nextRes = this.nextRes, nb = CPS.nb, cols = map.cols;
    // a robot at its goal has finished a task and gets a new goal (and its base priority); the others gain priority
    for (i = 0; i < n; i++) {
      if (loc[i] === this.goal[i]) { this.done++; this.goal[i] = this.newGoal(i); this.tables[i] = null; this.p[i] = this.base[i]; }
      else if (this.fresh[i]) { this.fresh[i] = 0; }
      else { this.p[i] += 1; }
    }
    for (i = 0; i < n; i++) { prevRes[loc[i]] = i; }
    for (i = 0; i < n; i++) { if (!this.tables[i]) { this.tables[i] = makeTable(this.goal[i], false); this.tablesMade++; } }
    var ctl = this.control;
    if (ctl) { ctl.plan(this); }
    // the lowest score each robot has had for its goal; a stuck robot draws a new priority, which changes the planning order
    for (i = 0; i < n; i++) {
      var sc = dist(this.tables[i], loc[i], this.tables[i].D);
      if (this.bestFor[i] !== this.goal[i] || sc < this.best[i]) { this.bestFor[i] = this.goal[i]; this.best[i] = sc; this.since[i] = this.step; }
      else if (redrawStuck && this.step - this.since[i] >= STUCK_STEPS && !(ctl && ctl.waiting[i])) { this.since[i] = this.step; this.p[i] = this.rand() * 100; this.redrawn++; }
    }
    this.order.sort(ctl ? function (x, y) { return self.p[y] + ctl.bonus[y] - self.p[x] - ctl.bonus[x]; }
                        : function (x, y) { return self.p[y] - self.p[x]; });

    function directionOf(diff) { return diff === 1 ? 0 : diff === cols ? 1 : diff === -1 ? 2 : 3; }
    function turnCount(a, to) {
      var diff = to - loc[a];
      if (diff === 0) { return 99; }
      var t = Math.abs(directionOf(diff) - dir[a]);
      return t === 3 ? 1 : t;
    }
    var deadline = performance.now() + DEADLINE_MS, calls = 0, aborted = false;
    function getNextLoc(a, b) {
      if (aborted) { return false; }
      if ((++calls & 255) === 0 && performance.now() > deadline) { aborted = true; return false; }
      var tab = ctl && ctl.table[a] || self.tables[a], opts = [];
      for (var d = 0; d < 4; d++) {
        var v = nb[loc[a] * 4 + d];
        if (v >= 0) { opts.push([v, dist(tab, v, tab.D) + (CPS.cost ? CPS.cost[loc[a] * 4 + d] - 1 : 0)]); }
      }
      if (ctl && ctl.hold[a]) { opts.push([loc[a], -1]); }      // a robot in its place of a waiting line prefers to stay
      opts.sort(function (x, y) {                 // lower score; on equal a free cell first, then fewer turns
        if (x[1] !== y[1]) { return x[1] - y[1]; }
        if (prevRes[x[0]] === prevRes[y[0]]) { return turnCount(a, x[0]) - turnCount(a, y[0]); }
        return prevRes[x[0]] === -1 ? -1 : prevRes[y[0]] === -1 ? 1 : 0;
      });
      for (var k = 0; k < opts.length; k++) {
        var c = opts[k][0];
        if (nextRes[c] !== -1) { continue; }
        if (b !== -1 && prevRes[c] === b) { continue; }
        if (ctl && !ctl.mayEnter(a, loc[a], c)) { continue; }   // no turn yet: not into the corridor, even if pushed
        next[a] = c; nextRes[c] = a;
        var other = prevRes[c];
        if (other !== -1 && next[other] === -1 && !getNextLoc(other, a)) { next[a] = -1; nextRes[c] = -1; continue; }
        return true;
      }
      return false;
    }
    for (i = 0; i < n && !aborted; i++) { var id = this.order[i]; if (next[id] === -1) { getNextLoc(id, -1); } }
    if (aborted) { this.cut++; }

    var actions = new Int8Array(n).fill(NA), visited = new Uint8Array(n);
    function getNextAction(a) {
      var nl = next[a];
      if (nl === -1 || nl === loc[a]) { return WAIT; }
      var want = directionOf(nl - loc[a]), action;
      if (dir[a] === want) {
        var other = prevRes[nl];
        if (other !== -1 && actions[other] === NA && !visited[other]) {
          visited[a] = 1;
          actions[other] = getNextAction(other);
          action = nextRes[nl] === a ? FW : WAIT;
        } else if (other !== -1 && actions[other] === NA && visited[other]) { action = FW; }
        else if (other !== -1 && actions[other] !== FW) { action = WAIT; }
        else { action = FW; }
      } else {
        var incr = want - dir[a];
        action = (incr === 1 || incr === -3 || incr === 2 || incr === -2) ? CR : CCR;
      }
      if (action !== FW) { if (nextRes[nl] === a) { nextRes[nl] = -1; } nextRes[loc[a]] = a; }
      return action;
    }
    for (i = 0; i < n; i++) { if (actions[i] === NA) { actions[i] = getNextAction(i); } next[i] = -1; }
    for (i = 0; i < n; i++) { prevRes[loc[i]] = -1; }
    nextRes.fill(-1);
    var ms = performance.now() - t0;

    // apply the actions; like the harness, if two robots would collide nobody moves
    var newLoc = new Int32Array(n), ok = true, at = this.at;
    for (i = 0; i < n; i++) { newLoc[i] = actions[i] === FW ? nb[loc[i] * 4 + dir[i]] : loc[i]; if (newLoc[i] < 0) { ok = false; } }
    if (ok) {
      var seen = new Map();
      for (i = 0; i < n && ok; i++) {
        if (seen.has(newLoc[i])) { ok = false; }
        seen.set(newLoc[i], i);
        var o = at[newLoc[i]];
        if (o !== -1 && o !== i && newLoc[o] === loc[i]) { ok = false; }       // two robots swapping cells
      }
    }
    if (!ok) { this.errors++; }
    for (i = 0; i < n; i++) { at[loc[i]] = -1; }
    for (i = 0; i < n; i++) {
      var act = ok ? actions[i] : WAIT;
      if (act === FW) { loc[i] = newLoc[i]; this.state[i] = 0; }
      else if (act === CR) { dir[i] = (dir[i] + 1) % 4; this.state[i] = 1; }
      else if (act === CCR) { dir[i] = (dir[i] + 3) % 4; this.state[i] = 1; }
      else { this.state[i] = 2; }
      at[loc[i]] = i;
    }
    this.step++;
    this.lastMs = ms; this.totalMs += ms; this.maxMs = Math.max(this.maxMs, ms);
  };

  // ---------- drawing ----------
  var RAMP = [[12, 44, 132], [34, 94, 168], [29, 145, 192], [65, 182, 196], [127, 205, 187], [199, 233, 180], [255, 255, 204]];
  function ramp(x) {
    x = Math.max(0, Math.min(1, x)) * (RAMP.length - 1);
    var i = Math.min(RAMP.length - 2, Math.floor(x)), f = x - i, a = RAMP[i], b = RAMP[i + 1];
    return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
  }
  function layerScores(ctx) {
    if (mode() !== "one" || !one.table || !$("m-show-scores").checked) { return; }
    if (!scoreImg) {
      var D = oneD(), t = one.table, n = map.rows * map.cols, sc = new Int32Array(n).fill(-1), max = 1;
      for (var u = 0; u < n; u++) {
        if (map.grid[u]) { continue; }
        var s = dist(t, u, D);
        if (s < UNREACH) { sc[u] = s; if (s > max) { max = s; } }
      }
      scoreImg = view.cellLayer(function (u) {
        if (sc[u] < 0) { return null; }
        var c = ramp(Math.sqrt(sc[u] / max));
        return [c[0], c[1], c[2], 255];
      });
    }
    ctx.drawImage(scoreImg, 0, 0);
  }
  function layerWindow(ctx) {
    if (mode() !== "one" || !one.table || !$("m-show-win").checked) { return; }
    if (!winImg) { var t = one.table; winImg = view.cellLayer(function (u) { return !map.grid[u] && exact(t, u) !== NONE ? [224, 49, 49, 110] : null; }); }
    ctx.drawImage(winImg, 0, 0);
  }
  function dot(ctx, u, size, color) {
    var r = (u / map.cols) | 0, c = u % map.cols;
    ctx.fillStyle = color;
    ctx.fillRect(c + 0.5 - size / 2, r + 0.5 - size / 2, size, size);
  }
  function layerOne(ctx, v) {
    if (mode() !== "one") { return; }
    var cols = map.cols, px = 1 / v.scale, K = CPS, D = oneD();
    if ($("m-show-cp").checked) {
      var s = Math.max(0.6, 4 * px), outline = v.scale >= 16;           // zoomed in: an outline, so the labels stay readable
      ctx.lineWidth = 0.08;
      for (var i = 0; i < K.cell.length; i++) {
        var col = !D || D[i] < INF ? "#1971c2" : "#adb5bd";
        if (outline) { ctx.strokeStyle = col; ctx.strokeRect(K.cell[i] % cols + 0.05, ((K.cell[i] / cols) | 0) + 0.05, 0.9, 0.9); }
        else { dot(ctx, K.cell[i], s, col); }
      }
    }
    if (one.inspect >= 0) {                     // the cell's list: a line to every cover point within R steps
      var u = one.inspect, ur = ((u / cols) | 0) + 0.5, uc = u % cols + 0.5, ex = one.table ? explain(one.table, u, D) : null;
      ctx.lineWidth = 1.2 * px;
      for (var k = K.listStart[u]; k < K.listStart[u + 1]; k++) {
        var cpu = K.cell[K.listCp[k]], win = ex && !ex.exact && ex.cp === K.listCp[k];
        ctx.strokeStyle = win ? "#f59f00" : "rgba(25,113,194,0.7)";
        ctx.lineWidth = (win ? 3 : 1.2) * px;
        ctx.beginPath(); ctx.moveTo(uc, ur); ctx.lineTo(cpu % cols + 0.5, ((cpu / cols) | 0) + 0.5); ctx.stroke();
      }
      ctx.strokeStyle = "#101418"; ctx.lineWidth = 2 * px;
      ctx.strokeRect(u % cols, (u / cols) | 0, 1, 1);
    }
    if (one.path.length > 1) {
      ctx.strokeStyle = "#2f9e44"; ctx.lineWidth = Math.max(0.35, 2.5 * px); ctx.lineJoin = "round";
      ctx.beginPath();
      one.path.forEach(function (p, j) { var x = p % cols + 0.5, y = ((p / cols) | 0) + 0.5; if (j) { ctx.lineTo(x, y); } else { ctx.moveTo(x, y); } });
      ctx.stroke();
    }
    var big = Math.max(1, 9 * px);
    if (one.goal >= 0) { dot(ctx, one.goal, big, "#e8590c"); }
    if (one.robot >= 0) {
      ctx.fillStyle = "#2f9e44";
      ctx.beginPath(); ctx.arc(one.robot % cols + 0.5, ((one.robot / cols) | 0) + 0.5, big / 2, 0, 2 * Math.PI); ctx.fill();
    }
    if (v.scale >= 16 && one.table) {           // zoomed in: the numbers
      var vis = v.visible();
      ctx.textAlign = "center"; ctx.textBaseline = "middle";
      ctx.font = "600 0.3px system-ui, sans-serif";
      ctx.lineWidth = 0.08; ctx.strokeStyle = "rgba(255,255,255,0.85)"; ctx.fillStyle = "#101418";
      function label(text, x, y) { ctx.strokeText(text, x, y); ctx.fillText(text, x, y); }
      for (var r = vis[0]; r <= vis[1]; r++) {
        for (var c = vis[2]; c <= vis[3]; c++) {
          var w = r * cols + c;
          if (map.grid[w]) { continue; }
          if (K.coverOf[w] >= 0) {
            var dv = D[K.coverOf[w]];
            label("CP" + K.coverOf[w], c + 0.5, r + 0.28);
            label(dv < INF ? "D " + dv : "D ?", c + 0.5, r + 0.74);
          } else {
            var sc = dist(one.table, w, D);
            if (sc < UNREACH) { label(String(sc), c + 0.5, r + 0.5); }
          }
        }
      }
    }
  }
  function layerMany(ctx, v) {
    if (mode() !== "many" || !sim) { return; }
    var cols = map.cols, px = 1 / v.scale, s = Math.max(0.8, 3 * px), colors = ["#2f9e44", "#1971c2", "#e8590c"];
    if ($("s-goals").checked) {
      var gs = Math.max(0.5, 2 * px);
      ctx.fillStyle = "#c2255c";
      for (var i = 0; i < sim.n; i++) { var g = sim.goal[i]; ctx.fillRect(g % cols + 0.5 - gs / 2, ((g / cols) | 0) + 0.5 - gs / 2, gs, gs); }
    }
    for (var st = 0; st < 3; st++) {
      ctx.fillStyle = colors[st];
      for (i = 0; i < sim.n; i++) {
        if (sim.state[i] !== st) { continue; }
        var u = sim.loc[i];
        ctx.fillRect(u % cols + 0.5 - s / 2, ((u / cols) | 0) + 0.5 - s / 2, s, s);
      }
    }
    if (sim.control) {
      ctx.fillStyle = "#7048e8";
      for (i = 0; i < sim.n; i++) {
        if (!sim.control.waiting[i]) { continue; }
        var h = sim.loc[i];
        ctx.fillRect(h % cols + 0.5 - s / 2, ((h / cols) | 0) + 0.5 - s / 2, s, s);
      }
    }
    if (v.scale >= 10) {                        // zoomed in: which way each robot faces
      ctx.strokeStyle = "#fff"; ctx.lineWidth = 0.12;
      var dx = [1, 0, -1, 0], dy = [0, 1, 0, -1];
      for (i = 0; i < sim.n; i++) {
        var w = sim.loc[i], x = w % cols + 0.5, y = ((w / cols) | 0) + 0.5, d = sim.dir[i];
        ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + dx[d] * 0.4, y + dy[d] * 0.4); ctx.stroke();
      }
    }
    if ($("s-circle").checked && circled >= 0 && circled < sim.n) {     // dark and yellow, to show on floor and wall
      var f = sim.loc[circled];
      ctx.beginPath(); ctx.arc(f % cols + 0.5, ((f / cols) | 0) + 0.5, Math.max(1, 9 * px), 0, 2 * Math.PI);
      ctx.strokeStyle = "#000"; ctx.lineWidth = Math.max(0.3, 5 * px); ctx.stroke();
      ctx.strokeStyle = "#ffd43b"; ctx.lineWidth = Math.max(0.15, 2.5 * px); ctx.stroke();
    }
  }
  // keep right: the lane cells coloured by their direction, with arrows when zoomed in
  var LANE_COLORS = ["25,113,194", "47,158,68", "232,89,12", "156,54,181"];     // east, south, west, north
  function layerLanes(ctx, v) {
    if (mode() !== "many" || !CPS.cost || !lanes) { return; }
    var cols = map.cols, arrows = v.scale >= 7;
    for (var i = 0; i < lanes.cells.length; i++) {
      var u = lanes.cells[i], x = lanes.x[u], y = lanes.y[u], c = u % cols, r = (u / cols) | 0;
      var way = Math.abs(x) >= Math.abs(y) ? (x > 0 ? 0 : 2) : (y > 0 ? 1 : 3);
      ctx.fillStyle = "rgba(" + LANE_COLORS[way] + ",.28)";
      ctx.fillRect(c, r, 1, 1);
      if (!arrows) { continue; }
      var mx = c + 0.5, my = r + 0.5;
      ctx.beginPath();
      ctx.moveTo(mx + x * 0.38, my + y * 0.38);
      ctx.lineTo(mx - x * 0.22 - y * 0.2, my - y * 0.22 + x * 0.2);
      ctx.lineTo(mx - x * 0.22 + y * 0.2, my - y * 0.22 - x * 0.2);
      ctx.closePath();
      ctx.fillStyle = "rgba(" + LANE_COLORS[way] + ",.75)"; ctx.fill();
    }
  }
  // corridors, waiting lines and signals of the loaded bottleneck file
  function layerCorridors(ctx, v) {
    var act = alt();
    if (mode() !== "many" || !act) { return; }
    var cols = map.cols, px = 1 / v.scale;
    function xy(u) { return [u % cols + 0.5, ((u / cols) | 0) + 0.5]; }
    function middle(list) {
      var x = 0, y = 0;
      list.forEach(function (u) { x += xy(u)[0]; y += xy(u)[1]; });
      return [x / list.length, y / list.length];
    }
    function cell(u, color) { ctx.fillStyle = color; ctx.fillRect(u % cols, (u / cols) | 0, 1, 1); }
    act.corridors.forEach(function (cor, c) {
      cor.cells.forEach(function (u) { cell(u, "rgba(250,82,82,.28)"); });
      cor.entrances.forEach(function (e) { if (e.line) { e.line.forEach(function (u, k) { cell(u, k ? "rgba(55,178,77,.35)" : "rgba(20,83,45,.6)"); }); } });
      var sig = sim && sim.control ? sim.control.signal[c] : null;
      if (!sig) { return; }
      // a light at each end: green where robots may go in now
      cor.ends.forEach(function (k, end) {
        var m = middle(cor.entrances[k].mouth);
        ctx.beginPath(); ctx.arc(m[0], m[1], Math.max(0.6, 5 * px), 0, 2 * Math.PI);
        ctx.fillStyle = !sig.draining && end !== sig.to ? "#2f9e44" : "#e03131"; ctx.fill();
        ctx.strokeStyle = "#fff"; ctx.lineWidth = Math.max(0.12, 1.5 * px); ctx.stroke();
      });
      // an arrow in the middle, pointing the way of the signal
      var to = middle(cor.entrances[cor.ends[sig.to]].mouth), from = middle(cor.entrances[cor.ends[1 - sig.to]].mouth);
      var mid = cor.cells.reduce(function (b, u) { return Math.abs(cor.pos.get(u) - 0.5) < Math.abs(cor.pos.get(b) - 0.5) ? u : b; }, cor.cells[0]);
      var at = xy(mid), dx = to[0] - from[0], dy = to[1] - from[1], len = Math.sqrt(dx * dx + dy * dy) || 1, a = Math.max(1.5, 12 * px);
      dx /= len; dy /= len;
      ctx.beginPath();
      ctx.moveTo(at[0] + dx * a, at[1] + dy * a);
      ctx.lineTo(at[0] - dx * a * 0.6 - dy * a * 0.7, at[1] - dy * a * 0.6 + dx * a * 0.7);
      ctx.lineTo(at[0] - dx * a * 0.6 + dy * a * 0.7, at[1] - dy * a * 0.6 - dx * a * 0.7);
      ctx.closePath();
      ctx.fillStyle = sig.draining ? "rgba(224,49,49,.85)" : "rgba(47,158,68,.85)"; ctx.fill();
    });
  }
  // the robot nearest to the clicked cell, if one is close (robots are small and may be moving)
  function circleAt(cell) {
    var reach = Math.max(2, 12 / view.scale), best = -1, bestD = reach * reach;
    for (var i = 0; i < sim.n; i++) {
      var u = sim.loc[i], dr = ((u / map.cols) | 0) - cell.r, dc = u % map.cols - cell.c, d = dr * dr + dc * dc;
      if (d <= bestD) { best = i; bestD = d; }
    }
    if (best >= 0) { circled = best; $("s-robot").value = best; view.draw(); }
  }
  view.layers = [layerScores, layerWindow, layerOne, layerLanes, layerCorridors, layerMany].map(function (f) {
    return function (ctx, v) { if (CPS) { f(ctx, v); } };          // nothing to draw while a new map is being built
  });

  // ---------- panel ----------
  function mode() { return document.querySelector("input[name=m-what]:checked").value; }
  function clickMode() { return document.querySelector("input[name=m-click]:checked").value; }
  function stats(rows) { $("m-stats").innerHTML = rows.map(function (r) { return "<dt>" + r[0] + "</dt><dd>" + r[1] + "</dd>"; }).join(""); }
  function fmt(x) { return Number(x).toLocaleString("en-US"); }
  function size(b) { return b < 1e6 ? (b / 1e3).toFixed(1) + " KB" : (b / 1e6).toFixed(1) + " MB"; }
  function tableBytes(t) { return t.win.byteLength + t.D.byteLength; }
  function refresh() {
    if (!map || !CPS) { view.draw(); return; }
    var K = CPS, isOne = mode() === "one";
    $("one-panel").hidden = !isOne; $("many-panel").hidden = isOne;
    $("one-legend").hidden = !isOne; $("many-legend").hidden = isOne;
    var rows = [["map", map.rows + " x " + map.cols], ["free cells", fmt(map.free)], ["cover points", fmt(K.cell.length)],
                ["list entries (stored once)", fmt(K.listCp.length)], ["built in", Math.round(K.ms) + " ms"],
                ["memory: map data", size(K.bytes)]];
    if (isOne) {
      var total = one.table ? one.table.order.length : 0;
      $("m-dk").max = total; $("m-dk").value = one.k; $("m-dk").disabled = !one.table;
      $("m-dkv").textContent = one.table ? one.k + " of " + total : "not run";
      $("m-onenote").textContent = one.note;
      if (one.table) {
        rows.push(["per goal: window cells", fmt(one.table.winCells)], ["per goal: CP distances", fmt(K.cell.length)],
                  ["a full table would hold", fmt(map.free)], ["memory: this goal table", size(tableBytes(one.table))]);
      }
      if (one.path.length) { rows.push(["robot steps", (one.path.length - 1) + (one.full && one.full[one.start] >= 0 ? " (shortest " + one.full[one.start] + ")" : "")]); }
    } else if (sim) {
      rows.push(["robots", fmt(sim.n)], ["step", fmt(sim.step)], ["tasks finished", fmt(sim.done)],
                ["planning, last step", sim.lastMs.toFixed(1) + " ms"], ["planning, mean / max", (sim.step ? sim.totalMs / sim.step : 0).toFixed(1) + " / " + sim.maxMs.toFixed(1) + " ms"],
                ["goal tables made", fmt(sim.tablesMade)],
                ["memory: goal tables", size(sim.tables.reduce(function (sum, t) { return sum + (t ? tableBytes(t) : 0); }, 0))]);
      var stuck = 0;
      for (var i = 0; i < sim.n; i++) { if (sim.step - sim.since[i] >= STUCK_STEPS) { stuck++; } }
      rows.push(["no closer to goal for " + STUCK_STEPS + " steps", fmt(stuck)]);
      if (sim.control) { rows.push(["in waiting lines", fmt(sim.control.count)], ["signal changes", fmt(sim.control.switches)]); }
      if (sim.redrawn) { rows.push(["new priorities for stuck robots", fmt(sim.redrawn)]); }
      if (sim.cut) { rows.push(["steps cut at " + DEADLINE_MS + " ms", fmt(sim.cut)]); }
      if (sim.errors) { rows.push(["steps with a collision (nobody moved)", sim.errors]); }
    }
    stats(rows);
    $("m-rv").textContent = K.R;
    $("m-cv").textContent = K.C < +$("m-c").value ? $("m-c").value + " (uses " + K.C + ")" : K.C;
    $("m-nv").textContent = $("m-n").value;
    if (isOne) { showInspect(); } else { $("m-info").textContent = ""; }
    view.draw();
  }
  function showInspect() {
    var u = one.inspect;
    if (u < 0) { $("m-info").textContent = "Click a cell in “shows its CPs” mode to see its list."; return; }
    var K = CPS, D = oneD(), n = K.listStart[u + 1] - K.listStart[u], ex = one.table ? explain(one.table, u, D) : null;
    var txt = rc(u) + ": " + n + " cover points within R = " + K.R + " steps. ";
    if (!one.table) { txt += "Run the Dijkstra to see its score."; }
    else if (!ex) { txt += "No score yet (none of its cover points is settled)."; }
    else if (ex.exact) { txt += "Inside the goal window: exact distance " + ex.score + "."; }
    else { txt += "Score " + ex.score + " = " + ex.steps + " steps to CP" + ex.cp + " + its distance " + ex.d + " (yellow line)."; }
    if (one.full && one.full[u] >= 0) { txt += " True distance: " + one.full[u] + "."; }
    $("m-info").textContent = txt;
  }
  function stop(which) {
    if ((!which || which === "one") && oneTimer) { clearInterval(oneTimer); oneTimer = null; $("m-play").textContent = "Play"; }
    if ((!which || which === "sim") && simTimer) { clearTimeout(simTimer); simTimer = null; $("s-play").textContent = "Play"; }
    if ((!which || which === "dij") && dijTimer) { clearInterval(dijTimer); dijTimer = null; }
  }
  function newSim(seed) {
    stop("sim"); circled = -1; $("s-robot").value = "";
    sim = new Sim(+$("m-n").value, typeof seed === "number" ? seed : (Math.random() * 1e9) | 0);
    setControl();
    refresh();
  }
  function controlMode() { return corridors ? $("s-control").value : "none"; }
  // the lanes belong to the map data: keep right needs the cover points built with the cost of the moves
  function laneCost() {
    var m = controlMode();
    if ((m !== "keepright" && m !== "auto") || mode() !== "many") { return null; }
    if (lanesKey !== m) { lanes = null; lanesKey = m; }
    if (!lanes) {
      var list = [], pair = function (p) { return p[0] * map.cols + p[1]; };
      if (fileLanes && (m === "auto" || !corridors.corridors.length)) {                         // lanes of the file, found by the tool for the wide corridors
        lanes = CorridorLanes.fromList(map.grid, map.rows, map.cols, fileLanes);
      } else {
        fileData.areas.forEach(function (a) {
          if (a.corridor && (m === "keepright" || a.control === "lanes")) {
            list.push({ cells: a.corridor.cells.map(pair),
                        mouths: a.corridor.entrances.reduce(function (l, e) { return l.concat(e.cells.map(pair)); }, []) });
          }
        });
        lanes = list.length ? CorridorLanes.corridorLanes(map.grid, map.rows, map.cols, list) : null;
        if (lanes) { lanes.cost = CorridorLanes.costsOf(map.grid, map.rows, map.cols, lanes); }
      }
    }
    return lanes ? lanes.cost : null;
  }
  // the corridors where robots take turns: all of them, or only the 1 wide ones
  function alt() {
    var m = controlMode();
    return m === "alternate" ? corridors : m === "auto" ? autoCorr : null;
  }
  // the corridor control was changed: keep right on or off rebuilds the map data and restarts the same robots
  function controlChanged() {
    if (!CPS) { return; }
    var cost = laneCost();
    if (cost !== CPS.cost) {
      var seed = sim ? sim.seed : undefined;
      rebuild(true, seed);
    } else { setControl(); }
    refresh();
  }
  // switch the alternating control of the running robots on or off
  function setControl() {
    if (!sim) { return; }
    var act = alt();
    if (!act || !act.corridors.length) { sim.control = null; return; }
    sim.control = new CorridorControl.Control(act, {
      nb: CPS.nb, dist: dist, makeTable: function (cell) { return makeTable(cell, false); } }, sim.n);
  }
  function loadCorridors(file) {
    var status = $("s-bstatus"), forMap = map;
    var reader = new FileReader();
    reader.onload = function () {
      if (map !== forMap) { return; }
      try {
        var data = JSON.parse(reader.result);
        var lay = CorridorControl.layout(data, map.rows, map.cols, map.grid);
        if (!lay.corridors.length && !(Array.isArray(data.lanes) && data.lanes.length)) { throw new Error("The file has no corridor and no lanes."); }
        var turns = CorridorControl.layout(data, map.rows, map.cols, map.grid, function (a) { return a.control !== "lanes" && a.control !== "none"; });
        corridors = lay; lanes = null; lanesKey = ""; fileData = data; autoCorr = turns;
        fileLanes = Array.isArray(data.lanes) ? data.lanes : null;
        status.className = "small";
        status.textContent = (!lay.corridors.length ? fileLanes.length.toLocaleString("en-US") + " lane cells" :
          lay.corridors.length + (lay.corridors.length > 1 ? " corridors" : " corridor")) + " from " + file.name +
          (data.areas.some(function (a) { return a.control; }) ? " (" + turns.corridors.length + " take turns, " +
            data.areas.filter(function (a) { return a.control === "lanes"; }).length + " with lanes)" : "");
        $("s-control").disabled = false;
        if ($("s-control").value === "none") { $("s-control").value = "auto"; }
        controlChanged();
      } catch (e) {
        status.className = "small bad";
        status.textContent = e instanceof SyntaxError ? "This is not a JSON file." : e.message;
      }
      refresh();
    };
    reader.readAsText(file);
  }
  function clearCorridors() {
    corridors = null; lanes = null; fileLanes = null; fileData = null; autoCorr = null;
    $("s-file").value = ""; $("s-bstatus").textContent = "";
    $("s-control").value = "none"; $("s-control").disabled = true;
  }
  function simLoop() {
    var delay = +$("m-speed").value, t0 = performance.now();
    do { sim.tick(); } while (delay === 0 && performance.now() - t0 < 30);
    refresh();
    simTimer = setTimeout(simLoop, delay);
  }

  // a sensible first goal and robot: two far apart cells in the largest part of the map
  function defaultPair() {
    var part = largestPart(), a = part[0], d = fullBfs(a), far = a;
    for (var i = 0; i < part.length; i++) { if (d[part[i]] > d[far]) { far = part[i]; } }
    d = fullBfs(far); var far2 = far;
    for (i = 0; i < part.length; i++) { if (d[part[i]] > d[far2]) { far2 = part[i]; } }
    one.goal = far; one.start = far2;
  }
  function rebuild(keepPoints, seed) {
    stop();
    var R = +$("m-r").value, C = Math.min(+$("m-c").value, (R - 1) >> 1);
    try {
      CPS = buildCovers(map, R, C, laneCost());
      $("m-status").textContent = mapName; $("m-status").className = "small";
    } catch (e) {
      if (!CPS || CPS.map !== map) {              // a new map: fall back to the default settings
        $("m-r").value = 24; $("m-c").value = 11;
        CPS = buildCovers(map, 24, 11);
      }
      $("m-r").value = CPS.R; $("m-c").value = CPS.C;   // the sliders show the settings in use
      $("m-status").textContent = e instanceof RangeError ? "Not enough memory for these settings." : e.message;
      $("m-status").className = "small bad";
    }
    if (!keepPoints || one.goal < 0) { defaultPair(); }
    one.inspect = -1;
    resetOne(false);
    sim = null;
    if (mode() === "many") { newSim(seed); } else { runDijkstra(true); }
    refresh();
  }
  function onMap(m, name) {
    map = m; mapName = name;
    clearCorridors();
    view.setMap(m);
    $("m-n").max = Math.max(1, Math.min(5000, Math.floor(m.free / 2)));
    $("m-n").value = m.free > 10000 ? 1000 : Math.min(100, Math.floor(m.free / 4));
    rebuild(false);
  }

  view.onClick = function (cell) {
    if (!cell || !map) { return; }
    if (mode() !== "one") { if (sim && $("s-circle").checked) { circleAt(cell); } return; }
    var u = cell.u, cm = clickMode();
    if (cm === "inspect") { one.inspect = map.grid[u] ? -1 : u; refresh(); return; }
    if (map.grid[u]) { one.note = "That cell is a wall."; refresh(); return; }
    if (cm === "goal") { one.goal = u; resetOne(false); runDijkstra(true); }
    else { one.start = u; resetOne(true); refresh(); }
  };
  view.onMove = function (cell) {
    var hv = $("hover");
    if (!cell || !map || !CPS) { hv.hidden = true; return; }
    var u = cell.u, txt = "row " + cell.r + ", col " + cell.c;
    if (map.grid[u]) { txt += " · wall"; }
    else if (mode() === "one" && one.table) {
      var ex = explain(one.table, u, oneD());
      txt += ex ? " · score " + ex.score + (ex.exact ? " (exact, in the window)" : " = " + ex.steps + " to CP" + ex.cp + " + " + ex.d) : " · no score yet";
    } else if (mode() === "many" && sim && sim.at[u] >= 0) {
      var i = sim.at[u];
      txt += " · robot " + i + ", goal " + rc(sim.goal[i]) + (sim.tables[i] ? ", score " + dist(sim.tables[i], u, sim.tables[i].D) : "");
      if (sim.control && sim.control.waiting[i]) { txt += " · in a waiting line"; }
    }
    if (CPS.coverOf[u] >= 0) { txt += " · CP" + CPS.coverOf[u]; }
    hv.textContent = txt; hv.hidden = false;
  };

  $("m-run").addEventListener("click", function () { runDijkstra(true); });
  $("m-dk").addEventListener("input", function () { stop("dij"); one.k = +$("m-dk").value; one.Dv = null; scoreImg = null; refresh(); });
  $("m-step").addEventListener("click", function () { stop("one"); stepOne(); });
  $("m-home").addEventListener("click", function () { resetOne(true); refresh(); });
  $("m-play").addEventListener("click", function () {
    if (oneTimer) { stop("one"); return; }
    $("m-play").textContent = "Pause";
    oneTimer = setInterval(function () { if (!stepOne()) { stop("one"); } }, 60);
  });
  ["m-show-scores", "m-show-win", "m-show-cp", "s-goals", "s-circle"].forEach(function (id) { $(id).addEventListener("change", function () { view.draw(); }); });
  ["m-r", "m-c"].forEach(function (id) {
    $(id).addEventListener("input", function () {
      $("m-rv").textContent = $("m-r").value; $("m-cv").textContent = $("m-c").value;
      clearTimeout(rebuildTimer);
      rebuildTimer = setTimeout(function () { if (map) { rebuild(true); } }, 250);
    });
  });
  Array.prototype.forEach.call(document.querySelectorAll("input[name=m-what]"), function (r) {
    r.addEventListener("change", function () {
      stop();
      if (CPS && laneCost() !== CPS.cost) { rebuild(true, sim ? sim.seed : undefined); }       // lanes only for many robots
      if (mode() === "many" && !sim) { newSim(); }
      refresh();
    });
  });
  $("m-n").addEventListener("input", function () { $("m-nv").textContent = $("m-n").value; });
  $("m-n").addEventListener("change", function () { if (map) { newSim(); } });
  $("s-new").addEventListener("click", function () { newSim(); });
  $("s-again").addEventListener("click", function () { if (map) { newSim(sim ? sim.seed : undefined); } });
  $("s-file").addEventListener("change", function () { if (map && CPS && this.files[0]) { loadCorridors(this.files[0]); } });
  $("s-control").addEventListener("change", controlChanged);
  $("s-robot").addEventListener("input", function () {
    circled = this.value === "" ? -1 : Math.floor(+this.value);
    if (circled >= 0) { $("s-circle").checked = true; }
    view.draw();
  });
  redrawStuck = $("s-stuck").checked;
  $("s-stuck").addEventListener("change", function () { redrawStuck = this.checked; });
  $("s-step").addEventListener("click", function () { stop("sim"); if (!sim) { newSim(); } sim.tick(); refresh(); });
  $("s-play").addEventListener("click", function () {
    if (simTimer) { stop("sim"); return; }
    if (!sim) { newSim(); }
    $("s-play").textContent = "Pause";
    simLoop();
  });
  $("zin").addEventListener("click", function () { view.zoomCenter(1.5); });
  $("zout").addEventListener("click", function () { view.zoomCenter(1 / 1.5); });
  $("fit").addEventListener("click", function () { view.fit(); });

  var loadSample = MapTools.setupLoader({ file: $("m-file"), drop: $("m-drop"), sample: $("m-sample"), status: $("m-status"), onMap: onMap });
  $("m-sample").value = "3";                     // Paris

  // tabs: "Small grid" and "Example maps" (the map is loaded the first time its tab opens; #maps in the address opens it)
  var loaded = false;
  function showTab(isMap) {
    $("tab-small").setAttribute("aria-selected", String(!isMap));
    $("tab-map").setAttribute("aria-selected", String(isMap));
    $("pane-small").hidden = isMap; $("pane-map").hidden = !isMap;
    if (isMap && !loaded) { loaded = true; loadSample(); }
    if (!isMap) { stop(); }
    if (isMap) { view.resize(); }
    try { history.replaceState(null, "", isMap ? "#maps" : location.pathname + location.search); } catch (e) { /* file:// */ }
  }
  $("tab-small").addEventListener("click", function () { showTab(false); });
  $("tab-map").addEventListener("click", function () { showTab(true); });
  if (location.hash === "#maps") { showTab(true); }

  window.coverDemoMap = { get sim() { return sim; }, get cps() { return CPS; }, one: one, makeTable: makeTable, dist: dist, fullBfs: fullBfs };
})();
