// Alternating one-way control of the corridors that the bottleneck tool found (its downloaded JSON).
// A corridor has two ends and a signal that points to one of them at a time. A robot whose path goes
// through a corridor near it may enter only if it travels the way the signal points; otherwise it drives
// to the waiting line of its entrance and waits there. The signal changes when nobody else wants the
// current way, or after GREEN steps if more robots wait for the other one; then the corridor first empties. A robot let
// out of a waiting line keeps the signal until it is in the corridor (at most 3 x GREEN steps).
(function (root) {
  "use strict";
  var JOIN = 15;                 // a robot is stopped (or let in) this many steps before the corridor
  var MIN_GREEN = 40, GREEN_PER_CELL = 4;
  var STARVE = 3;                // a way that waits longer than this many times the green time gets the signal even with fewer robots

  // ---------- reading the file: done once per map ----------
  function layout(data, rows, cols, grid, filter) {      // filter(area): which areas to take
    if (!data || !data.areas) { throw new Error("This is not a file from the bottleneck tool."); }
    if (data.rows !== rows || data.cols !== cols) {
      throw new Error("The file is for a " + data.rows + " x " + data.cols + " map, not for this one.");
    }
    var n = rows * cols, of = new Int16Array(n).fill(-1), list = [];
    function cellsOf(pairs) {
      return pairs.map(function (p) {
        var u = p[0] * cols + p[1];
        if (!(p[0] >= 0 && p[0] < rows && p[1] >= 0 && p[1] < cols) || grid[u]) { throw new Error("The file does not match this map."); }
        return u;
      });
    }
    function neighbours(u) {
      var out = [], r = (u / cols) | 0, c = u % cols;
      if (c + 1 < cols) { out.push(u + 1); }
      if (r + 1 < rows) { out.push(u + cols); }
      if (c > 0) { out.push(u - 1); }
      if (r > 0) { out.push(u - cols); }
      return out;
    }
    data.areas.forEach(function (area) {
      if (!area.corridor || (filter && !filter(area))) { return; }
      var cells = cellsOf(area.corridor.cells), id = list.length;
      var entrances = area.corridor.entrances.map(function (e) {
        return { side: !!e.side_opening, mouth: cellsOf(e.cells), line: e.waiting_line ? cellsOf(e.waiting_line) : null };
      });
      var ends = [];
      entrances.forEach(function (e, k) { if (!e.side) { ends.push(k); } });
      if (ends.length < 2) { return; }
      cells.forEach(function (u) { of[u] = id; });
      // steps inside the corridor from a set of cells; label: which of the sets reached the cell first
      function inside(starts) {
        var d = new Map(), label = new Map(), queue = [];
        starts.forEach(function (set, k) { set.forEach(function (u) { if (of[u] === id && !d.has(u)) { d.set(u, 0); label.set(u, k); queue.push(u); } }); });
        for (var h = 0; h < queue.length; h++) {
          var u = queue[h];
          neighbours(u).forEach(function (v) {
            if (of[v] === id && !d.has(v)) { d.set(v, d.get(u) + 1); label.set(v, label.get(u)); queue.push(v); }
          });
        }
        return { d: d, label: label };
      }
      var from0 = inside([entrances[ends[0]].mouth]).d, from1 = inside([entrances[ends[1]].mouth]).d;
      var pos = new Map(), length = 1;              // position of a cell along the corridor: 0 at end 0, 1 at end 1
      cells.forEach(function (u) {
        var a = from0.has(u) ? from0.get(u) : 0, b = from1.has(u) ? from1.get(u) : 0;
        pos.set(u, a + b > 0 ? a / (a + b) : 0.5);
        length = Math.max(length, a);
      });
      list.push({ area: area.id, cells: cells, entrances: entrances, ends: ends, pos: pos, length: length,
                  nearest: inside(entrances.map(function (e) { return e.mouth; })).label,
                  green: Math.max(MIN_GREEN, GREEN_PER_CELL * length) });
    });
    // steps from every cell to the nearest corridor, up to JOIN
    var near = new Uint8Array(n).fill(255), q = [];
    list.forEach(function (c) { c.cells.forEach(function (u) { near[u] = 0; q.push(u); }); });
    for (var h = 0; h < q.length; h++) {
      var u = q[h];
      if (near[u] >= JOIN) { continue; }
      neighbours(u).forEach(function (v) { if (!grid[v] && near[v] === 255) { near[v] = near[u] + 1; q.push(v); } });
    }
    return { corridors: list, of: of, near: near };
  }

  // ---------- one run ----------
  // env: nb (4 neighbours of every cell), dist(table, cell, table.D), makeTable(cell)
  function Control(lay, env, robots) {
    this.lay = lay; this.env = env;
    var k = lay.corridors.length;
    this.signal = lay.corridors.map(function () { return { to: 0, draining: false, since: 0 }; });
    this.queues = lay.corridors.map(function (c) { return c.entrances.map(function () { return []; }); });
    this.waiting = new Array(robots).fill(null);        // {c, e, way}: the robot is in (or going to) a waiting line
    this.released = new Array(robots).fill(null);       // {c, goal, step}: let out of a line, not in the corridor yet; the signal stays for it
    this.permit = new Int16Array(robots).fill(-1);      // the corridor the robot may enter now
    this.bonus = new Float64Array(robots);              // added to the priority
    this.table = new Array(robots).fill(null);          // goal table of its place in the line, instead of its own
    this.hold = new Uint8Array(robots);                 // it may stay where it is
    this.seen = new Array(robots).fill(null);           // look-ahead of the robot's cell, kept until it moves
    this.slotTables = new Map();
    this.switches = 0; this.count = 0; this.inside = new Int32Array(k);
  }
  // follow the lowest scores from the robot's cell: the next corridor on its way, its entrance and the way through
  Control.prototype.look = function (sim, a) {
    var u = sim.loc[a], goal = sim.goal[a], s = this.seen[a];
    if (s && s.u === u && s.goal === goal) { return s.found; }
    var lay = this.lay, env = this.env, tab = sim.tables[a], found = null;
    if (lay.near[u] <= JOIN) {
      var c = lay.of[u], first = c >= 0 ? u : -1, last = first, before = 0, score = env.dist(tab, u, tab.D);
      var limit = JOIN + (c >= 0 ? lay.corridors[c].cells.length : 0);
      for (var step = 0; step < limit && u !== goal; step++) {
        var best = -1, bestScore = score;
        for (var d = 0; d < 4; d++) {
          var v = env.nb[u * 4 + d];
          if (v >= 0) { var sv = env.dist(tab, v, tab.D); if (sv < bestScore) { best = v; bestScore = sv; } }
        }
        if (best < 0) { break; }
        u = best; score = bestScore;
        if (c < 0) {
          before++;
          if (lay.of[u] >= 0) { c = lay.of[u]; first = last = u; limit = step + 1 + lay.corridors[c].cells.length; }
          else if (before >= JOIN) { break; }
        } else if (lay.of[u] === c) { last = u; }
        else { break; }
      }
      if (c >= 0) {
        var cor = lay.corridors[c], e = cor.nearest.get(first);
        var inP = cor.pos.get(first), outP = cor.pos.get(last);
        // left the corridor: the way is the end it left toward
        if (lay.of[u] !== c) { var x = cor.nearest.get(last); if (x !== undefined) { outP = cor.pos.get(cor.entrances[x].mouth[0]); } }
        var way = outP - inP > 0.05 ? 1 : inP - outP > 0.05 ? 0 : -1;
        found = { c: c, e: e === undefined ? cor.ends[0] : e, way: way };
      }
    }
    this.seen[a] = { u: sim.loc[a], goal: goal, found: found };
    return found;
  };
  Control.prototype.leave = function (a) {
    var w = this.waiting[a];
    if (!w) { return; }
    var q = this.queues[w.c][w.e];
    q.splice(q.indexOf(a), 1);
    this.waiting[a] = null; this.count--;
  };
  // called every step, after the goal tables are made and before the moves are planned
  Control.prototype.plan = function (sim) {
    var lay = this.lay, env = this.env, n = sim.n, k = lay.corridors.length, i, c;
    var want = [], intent = new Array(n), keep = new Int32Array(k);     // keep: robots let out of a line, on their way in
    for (c = 0; c < k; c++) { want.push([0, 0]); this.inside[c] = 0; }
    for (i = 0; i < n; i++) {
      var u = sim.loc[i], here = lay.of[u];
      this.permit[i] = -1; this.bonus[i] = 0; this.table[i] = null; this.hold[i] = 0;
      var rel = this.released[i];
      if (rel && (here >= 0 || rel.goal !== sim.goal[i] || sim.step - rel.step > 3 * lay.corridors[rel.c].green)) { this.released[i] = rel = null; }   // in, or new goal, or too long
      if (here >= 0) {                                   // inside: always free to go on, and planned first
        this.leave(i);
        this.inside[here]++;
        var f = this.look(sim, i);
        this.bonus[i] = f && (f.way === -1 || f.way === this.signal[here].to) ? 2e9 : 1e9;
        continue;
      }
      var w = this.waiting[i];
      if (w && w.goal !== sim.goal[i]) { this.leave(i); w = null; }
      if (!w) { intent[i] = this.look(sim, i); w = intent[i]; }
      if (w && w.way >= 0) { want[w.c][w.way]++; }
      if (rel) { keep[rel.c]++; }
    }
    for (c = 0; c < k; c++) {
      var sig = this.signal[c];
      // the way with more robots (waiting in the lines or on their way) is served first: after the green time the signal
      // changes only if more robots want the other way; with equal or fewer it waits, but not longer than STARVE x green
      var here = want[c][sig.to], other = want[c][1 - sig.to], green = lay.corridors[c].green, since = sim.step - sig.since;
      if (!sig.draining && keep[c] === 0 && other > 0 && (here === 0 || (since >= green && other > here) || since >= STARVE * green)) { sig.draining = true; }
      if (sig.draining && this.inside[c] === 0) { sig.to = 1 - sig.to; sig.draining = false; sig.since = sim.step; this.switches++; }
    }
    for (i = 0; i < n; i++) {
      if (lay.of[sim.loc[i]] >= 0) { continue; }
      var p = this.waiting[i] || intent[i];
      if (!p) { continue; }
      var s = this.signal[p.c];
      if (!s.draining && (p.way === -1 || p.way === s.to)) {
        if (this.waiting[i]) {                           // released: the front of the line goes first
          this.bonus[i] = 5e8 - this.queues[p.c][p.e].indexOf(i);
          this.waiting[i].released = true;
          this.released[i] = { c: p.c, goal: sim.goal[i], step: sim.step };
        }
        this.permit[i] = p.c;
        continue;
      }
      if (!this.waiting[i] && lay.corridors[p.c].entrances[p.e].line) {
        this.waiting[i] = { c: p.c, e: p.e, way: p.way, goal: sim.goal[i] };
        this.queues[p.c][p.e].push(i); this.count++;
      }
    }
    for (i = 0; i < n; i++) { if (this.waiting[i] && this.waiting[i].released) { this.leave(i); } }
    // the places in the lines
    for (c = 0; c < k; c++) {
      for (var e = 0; e < this.queues[c].length; e++) {
        var q = this.queues[c][e], line = lay.corridors[c].entrances[e].line;
        for (var j = 0; j < q.length; j++) {
          var a = q[j], slot = line[Math.min(j, line.length - 1)], tab = this.slotTables.get(slot);
          if (!tab) { tab = env.makeTable(slot); this.slotTables.set(slot, tab); }
          this.table[a] = tab;
          // others may push a waiting robot aside; it stays in its place, or just behind a full line
          this.bonus[a] = -1e9 - j * 1e6;
          this.hold[a] = sim.loc[a] === slot || (j >= line.length && env.dist(tab, sim.loc[a], tab.D) <= 3) ? 1 : 0;
        }
      }
    }
  };
  // may robot a step from one cell to the other?
  Control.prototype.mayEnter = function (a, from, to) {
    var c = this.lay.of[to];
    return c < 0 || this.lay.of[from] >= 0 || this.permit[a] === c;
  };

  root.CorridorControl = { layout: layout, Control: Control };
})(typeof self !== "undefined" ? self : globalThis);
