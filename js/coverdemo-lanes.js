// "Keep right" lanes in the corridors of a bottleneck file. Every corridor cell that is 2 or more cells
// wide gets a direction: the one that keeps the nearest wall on the robot's right. Driving against it is
// still possible but costs WRONG steps instead of 1, in the distance scores and in the choice of a move.
// Wide, room-like places (over MAX_WIDTH) and 1-wide places get no lane.
(function (root) {
  "use strict";
  var WRONG = 3;
  // settings (the bottleneck tool can change them): places wider than maxWidth get no lane; mouth: no lane within this many
  // steps of an opening of the corridor
  var settings = { maxWidth: 20, mouth: 6 };
  var DX = [1, 0, -1, 0], DY = [0, 1, 0, -1];          // east, south, west, north, as the demo numbers them

  // grid: 1 = wall; cells: the corridor cells. Returns the lane cells and their unit directions x, y (per cell)
  function directions(grid, rows, cols, cells) {
    var n = rows * cols, u, i;
    function wall(r, c) { return r < 0 || r >= rows || c < 0 || c >= cols || grid[r * cols + c] === 1; }

    // distance to the nearest wall (straight step 3, diagonal step 4), in two passes
    var d = new Float32Array(n);
    for (u = 0; u < n; u++) { d[u] = grid[u] ? 0 : 1e9; }
    function at(r, c) { return wall(r, c) ? 0 : d[r * cols + c]; }
    for (var pass = 0; pass < 2; pass++) {
      var s = pass ? -1 : 1;
      for (var k = 0; k < n; k++) {
        u = pass ? n - 1 - k : k;
        if (grid[u]) { continue; }
        var r = (u / cols) | 0, c = u % cols;
        d[u] = Math.min(d[u], at(r, c - s) + 3, at(r - s, c) + 3, at(r - s, c - 1) + 4, at(r - s, c + 1) + 4);
      }
    }
    // how wide the place around a cell is: the widest free square that covers it
    var width = new Uint16Array(n);
    for (u = 0; u < n; u++) {
      if (grid[u]) { continue; }
      var half = Math.min(settings.maxWidth, Math.round(d[u] / 3)) - 1, r0 = (u / cols) | 0, c0 = u % cols, w = 2 * half + 1;
      // not only centred squares: a corridor of even width has no middle cell
      var even = !wall(r0, c0 + half + 1) && !wall(r0 + half + 1, c0) ? 1 : 0;
      for (var a = -half; a <= half + even; a++) {
        for (var b = -half; b <= half + even; b++) {
          if (!wall(r0 + a, c0 + b) && width[(r0 + a) * cols + c0 + b] < w + even) { width[(r0 + a) * cols + c0 + b] = w + even; }
        }
      }
    }

    // direction: away from the wall (the gradient of the distance), turned a quarter so that the wall is on the right
    var hx = new Float32Array(n), hy = new Float32Array(n), want = new Uint8Array(n);
    for (i = 0; i < cells.length; i++) { want[cells[i]] = 1; }
    for (u = 0; u < n; u++) {
      if (!want[u] || grid[u] || width[u] > settings.maxWidth) { continue; }
      var row = (u / cols) | 0, col = u % cols;
      if ((wall(row - 1, col) && wall(row + 1, col)) || (wall(row, col - 1) && wall(row, col + 1))) { continue; }   // 1 wide
      var gx = 0, gy = 0;
      for (var y = -2; y <= 2; y++) {
        for (var x = -2; x <= 2; x++) {
          if (!x && !y) { continue; }
          var diff = (at(row + y, col + x) - d[u]) / (x * x + y * y);
          gx += x * diff; gy += y * diff;
        }
      }
      var len = Math.sqrt(gx * gx + gy * gy);
      if (len < 3) { continue; }                        // the middle of the corridor stays free
      hx[u] = -gy / len; hy[u] = gx / len;
    }
    // smooth over jagged walls, mixing only cells that already point about the same way
    var sx = new Float32Array(n), sy = new Float32Array(n), lanes = [];
    for (u = 0; u < n; u++) {
      if (!hx[u] && !hy[u]) { continue; }
      var ur = (u / cols) | 0, uc = u % cols, tx = 0, ty = 0;
      for (var p = -2; p <= 2; p++) {
        for (var q = -2; q <= 2; q++) {
          if (wall(ur + p, uc + q)) { continue; }
          var v = (ur + p) * cols + uc + q;
          if (hx[v] * hx[u] + hy[v] * hy[u] > 0.3) { tx += hx[v]; ty += hy[v]; }
        }
      }
      var l = Math.sqrt(tx * tx + ty * ty) || 1;
      sx[u] = tx / l; sy[u] = ty / l; lanes.push(u);
    }

    return { cells: lanes, x: sx, y: sy };
  }

  // the cost of every move: cost[from * 4 + direction]; a move against the lane of the cell it enters costs WRONG
  function costs(grid, rows, cols, lane) {
    var n = rows * cols, u, cost = new Uint8Array(n * 4).fill(1), sx = lane.x, sy = lane.y;
    function wall(r, c) { return r < 0 || r >= rows || c < 0 || c >= cols || grid[r * cols + c] === 1; }
    for (u = 0; u < n; u++) {
      if (grid[u]) { continue; }
      for (var e = 0; e < 4; e++) {
        var rr = ((u / cols) | 0) + DY[e], cc = u % cols + DX[e];
        if (wall(rr, cc)) { continue; }
        var to = rr * cols + cc;
        if (DX[e] * sx[to] + DY[e] * sy[to] < -0.5) { cost[u * 4 + e] = WRONG; }
      }
    }
    return cost;
  }

  // the cells of a corridor within MOUTH steps of an opening; cor = { cells: [cell], mouths: [corridor cells next to an opening] }
  function mouthZone(rows, cols, cor) {
    var inside = new Set(cor.cells), dist = new Map(), queue = [];
    cor.mouths.forEach(function (u) { if (inside.has(u) && !dist.has(u)) { dist.set(u, 0); queue.push(u); } });
    for (var h = 0; h < queue.length; h++) {
      var u = queue[h], d = dist.get(u);
      if (d >= settings.mouth) { continue; }
      var r = (u / cols) | 0, c = u % cols, next = [c + 1 < cols ? u + 1 : -1, r + 1 < rows ? u + cols : -1, c > 0 ? u - 1 : -1, r > 0 ? u - cols : -1];
      for (var k = 0; k < 4; k++) { if (next[k] >= 0 && inside.has(next[k]) && !dist.has(next[k])) { dist.set(next[k], d + 1); queue.push(next[k]); } }
    }
    return dist;
  }

  // Lanes in the given corridors except near their openings, where the walls open out and have no clear direction
  function corridorLanes(grid, rows, cols, corridors) {
    var seen = new Uint8Array(rows * cols), cells = [];
    corridors.forEach(function (cor) {
      var zone = mouthZone(rows, cols, cor);
      cor.cells.forEach(function (u) { if (!zone.has(u) && !seen[u]) { seen[u] = 1; cells.push(u); } });
    });
    return directions(grid, rows, cols, cells);
  }

  // Lanes on the whole map. Left out: the corridors where robots take turns (turns: [{ cells }]) and, as above, the
  // places near the openings of the corridors that have lanes (lane: [{ cells, mouths }]). Rooms and 1 wide places
  // get none anyway.
  function mapLanes(grid, rows, cols, lane, turns) {
    var skip = new Uint8Array(rows * cols), cells = [], u;
    turns.forEach(function (cor) { cor.cells.forEach(function (v) { skip[v] = 1; }); });
    lane.forEach(function (cor) { mouthZone(rows, cols, cor).forEach(function (d, v) { skip[v] = 1; }); });
    for (u = 0; u < rows * cols; u++) { if (!grid[u] && !skip[u]) { cells.push(u); } }
    return directions(grid, rows, cols, cells);
  }

  function build(grid, rows, cols, cells) {
    var lane = directions(grid, rows, cols, cells);
    lane.cost = costs(grid, rows, cols, lane);
    return lane;
  }

  // the lanes as a list of [row, column, x, y] (the bottleneck file) and back
  function toList(cols, lane) {
    return lane.cells.map(function (u) { return [(u / cols) | 0, u % cols, +lane.x[u].toFixed(3), +lane.y[u].toFixed(3)]; });
  }
  function fromList(grid, rows, cols, list) {
    var n = rows * cols, lane = { cells: [], x: new Float32Array(n), y: new Float32Array(n) };
    list.forEach(function (e) {
      var u = e[0] * cols + e[1];
      if (e[0] < 0 || e[0] >= rows || e[1] < 0 || e[1] >= cols || grid[u]) { return; }
      lane.cells.push(u); lane.x[u] = e[2]; lane.y[u] = e[3];
    });
    lane.cost = costs(grid, rows, cols, lane);
    return lane;
  }

  root.CorridorLanes = { build: build, directions: directions, corridorLanes: corridorLanes, mapLanes: mapLanes, settings: settings, costsOf: costs, toList: toList, fromList: fromList, WRONG: WRONG };
})(typeof self !== "undefined" ? self : globalThis);
