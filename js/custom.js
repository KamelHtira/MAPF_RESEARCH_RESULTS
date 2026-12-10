/* Custom guidance (tools/custom.html): corridors, entrances and waiting lines drawn by hand. Nothing is searched for.
   The file has the format of the bottleneck tool, so the PIBT-CP demo loads it. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var view = new MapTools.MapView($("canvas"));
  var map = null, mapName = "";
  var list = [];                 // corridors: { cells: [cell], entrances: [{ cells: [cell], line: [cell] (front first) }] }
  var cur = -1, ent = -1;        // the selected corridor and entrance
  var history = [], stroke = null, hoverCell = null;
  var TURNS = "#e03131", END = "#1098ad", LINE = "#37b24d", FRONT = "#14532d";
  var HELP = {
    move: "drag to move the map",
    corridor: "drag over free cells: they join the selected corridor",
    entrance: "click, or drag across, the corridor cells at one opening",
    line: "press at the front of the line and drag away; it belongs to the nearest entrance",
    erase: "drag to remove corridor cells, entrances and lines"
  };

  function tool() { return document.querySelector('input[name="tool"]:checked').value; }
  function brush() { return Math.max(1, Math.min(15, Math.round(+$("brush").value) || 1)); }
  function rc(u) { return { r: (u / map.cols) | 0, c: u % map.cols }; }
  function corridorAt(u) { for (var i = 0; i < list.length; i++) { if (list[i].cells.indexOf(u) >= 0) { return i; } } return -1; }
  function drop(array, u) { var k = array.indexOf(u); if (k >= 0) { array.splice(k, 1); } }

  // ----- drawing -----
  view.layers = [function (ctx, v) {
    if (!map) { return; }
    var cols = map.cols, px = 1 / v.scale;
    var fill = function (cells, style, alpha) {
      ctx.fillStyle = style; ctx.globalAlpha = alpha || 1;
      cells.forEach(function (u) { ctx.fillRect(u % cols, (u / cols) | 0, 1, 1); });
      ctx.globalAlpha = 1;
    };
    var label = function (text, u, size) {
      ctx.font = (size * px) + "px sans-serif"; ctx.textBaseline = "middle"; ctx.lineJoin = "round";
      ctx.strokeStyle = "#fff"; ctx.lineWidth = 3 * px; ctx.strokeText(text, u % cols + 1.2, ((u / cols) | 0) + 0.5);
      ctx.fillStyle = "#101418"; ctx.fillText(text, u % cols + 1.2, ((u / cols) | 0) + 0.5);
    };
    list.forEach(function (c, i) {
      fill(c.cells, TURNS, i === cur ? 0.75 : 0.35);
      c.entrances.forEach(function (e, k) {
        fill(e.cells, END);
        if (e.line.length) { fill(e.line, LINE, 0.85); fill(e.line.slice(0, 1), FRONT); }
        if (i === cur && k === ent) {                        // the selected entrance and its line are outlined
          ctx.strokeStyle = "#101418"; ctx.lineWidth = 1.5 * px;
          e.cells.concat(e.line).forEach(function (u) { ctx.strokeRect(u % cols, (u / cols) | 0, 1, 1); });
        }
        if (v.scale >= 6 && e.cells.length) {
          label((i + 1) + "." + (k + 1), e.cells[0], 11);
          if (e.line.length) { label((i + 1) + "." + (k + 1), e.line[0], 11); }
        }
      });
      if (c.cells.length) {                                  // the number of the corridor, with a ring when it is small on screen
        var mid = rc(c.cells[Math.floor(c.cells.length / 2)]);
        if (v.scale < 3) {
          ctx.beginPath(); ctx.arc(mid.c + 0.5, mid.r + 0.5, 9 * px, 0, 2 * Math.PI);
          ctx.strokeStyle = TURNS; ctx.lineWidth = (i === cur ? 3 : 1.5) * px; ctx.stroke();
        }
        if (v.scale < 6) { label(String(i + 1), mid.r * cols + mid.c, 13); }
      }
    });
    if (hoverCell && tool() !== "move") {                    // the brush under the mouse
      var size = tool() === "corridor" || tool() === "erase" ? brush() : 1, half = Math.floor((size - 1) / 2);
      ctx.strokeStyle = "#101418"; ctx.lineWidth = 1.2 * px;
      ctx.strokeRect(hoverCell.c - half, hoverCell.r - half, size, size);
    }
  }];

  // ----- the two tables -----
  function state(c) {
    if (!c.cells.length) { return "empty"; }
    if (c.entrances.length < 2) { return "needs 2 entrances"; }
    return c.entrances.every(function (e) { return e.line.length; }) ? "ok" : "ok, entrance without line";
  }
  function row(body, cells, on, click) {
    var tr = body.insertRow();
    cells.forEach(function (text) { var td = tr.insertCell(); td.className = typeof text === "number" ? "num" : ""; td.textContent = text; });
    tr.className = on ? "on" : "";
    tr.addEventListener("click", click);
    return tr;
  }
  function tables() {
    var body = $("list").tBodies[0], inner = $("entrances").tBodies[0];
    body.textContent = ""; inner.textContent = "";
    list.forEach(function (c, i) {
      var tr = row(body, [i + 1, c.cells.length, c.entrances.length,
                          c.entrances.filter(function (e) { return e.line.length; }).length, state(c)], i === cur,
                   function () { cur = i; ent = -1; refresh(); });
      tr.cells[0].style.borderLeft = "4px solid " + TURNS;
    });
    if (cur >= 0) {
      list[cur].entrances.forEach(function (e, k) {
        var tr = row(inner, [k + 1, e.cells.length, e.line.length], k === ent, function () { ent = k; refresh(); });
        tr.cells[0].style.borderLeft = "4px solid " + END;
        var x = document.createElement("button"); x.type = "button"; x.textContent = "×"; x.title = "delete this entrance and its line";
        x.addEventListener("click", function (ev) { ev.stopPropagation(); remember(); list[cur].entrances.splice(k, 1); ent = -1; changed(); });
        tr.insertCell().appendChild(x);
      });
    }
  }
  function refresh() {
    tables();
    $("download").disabled = !list.some(function (c) { return c.cells.length; });
    $("remove").disabled = cur < 0;
    $("undo").disabled = !history.length;
    view.draw();
  }
  function note(text, bad) { $("note").textContent = text; $("note").className = "small" + (bad ? " bad" : ""); }

  // ----- undo and the copy kept in the browser -----
  function copy() { return JSON.stringify({ list: list, cur: cur, ent: ent }); }
  function remember() { history.push(copy()); if (history.length > 200) { history.shift(); } }
  function key() { return "custom-guidance:" + mapName + ":" + map.rows + "x" + map.cols + ":" + map.free; }
  function changed() {
    try { localStorage.setItem(key(), JSON.stringify(list)); } catch (e) { note("The browser could not keep a copy; download the file to keep your work.", true); }
    refresh();
  }
  function undo() {
    if (!history.length) { return; }
    var s = JSON.parse(history.pop());
    list = s.list; cur = s.cur; ent = s.ent;
    changed();
  }

  // ----- the tools -----
  // the cells from a to b, one step at a time without diagonals, so a fast drag leaves no gaps
  function between(a, b) {
    var out = [], r = a.r, c = a.c;
    while (r !== b.r || c !== b.c) {
      if (Math.abs(b.r - r) >= Math.abs(b.c - c)) { r += b.r > r ? 1 : -1; } else { c += b.c > c ? 1 : -1; }
      out.push({ r: r, c: c, u: r * map.cols + c });
    }
    return out;
  }
  function brushed(cell) {
    var size = brush(), half = Math.floor((size - 1) / 2), out = [], r, c;
    for (r = cell.r - half; r < cell.r - half + size; r++) {
      for (c = cell.c - half; c < cell.c - half + size; c++) {
        if (r >= 0 && c >= 0 && r < map.rows && c < map.cols && !map.grid[r * map.cols + c]) { out.push(r * map.cols + c); }
      }
    }
    return out;
  }
  // take a cell away from everything: corridors, entrances and lines (a line is cut at that cell)
  function clearCell(u, keepCorridor) {
    list.forEach(function (c, i) {
      if (i !== keepCorridor) {
        drop(c.cells, u);
        c.entrances.forEach(function (e) { drop(e.cells, u); });
      }
      c.entrances.forEach(function (e) { var k = e.line.indexOf(u); if (k >= 0) { e.line.length = k; } });
    });
  }
  function tidy() {                                  // entrances with nothing left are gone
    var chosen = cur >= 0 && ent >= 0 ? list[cur].entrances[ent] : null;
    list.forEach(function (c) { c.entrances = c.entrances.filter(function (e) { return e.cells.length; }); });
    ent = chosen ? list[cur].entrances.indexOf(chosen) : -1;
  }
  function newCorridor() { list.push({ cells: [], entrances: [] }); cur = list.length - 1; ent = -1; }

  function paint(cell) {
    var kind = stroke.tool;
    if (kind === "corridor") {
      brushed(cell).forEach(function (u) {
        clearCell(u, cur);
        if (list[cur].cells.indexOf(u) < 0) { list[cur].cells.push(u); }
      });
    } else if (kind === "erase") {
      brushed(cell).forEach(function (u) { clearCell(u, -1); });
    } else if (kind === "entrance") {
      if (corridorAt(cell.u) !== cur || stroke.entrance.cells.indexOf(cell.u) >= 0) { return; }
      list[cur].entrances.forEach(function (e) { if (e !== stroke.entrance) { drop(e.cells, cell.u); } });
      stroke.entrance.cells.push(cell.u);
    } else if (kind === "line") {
      var line = stroke.entrance.line, k = line.indexOf(cell.u);
      if (k >= 0) { line.length = k + 1; return; }               // dragged back: shorten
      if (map.grid[cell.u] || corridorAt(cell.u) >= 0) { return; }
      var last = rc(line[line.length - 1]);
      if (Math.abs(last.r - cell.r) + Math.abs(last.c - cell.c) !== 1) { return; }   // only on from the end of the line
      if (list.some(function (c) { return c.entrances.some(function (e) { return e !== stroke.entrance && e.line.indexOf(cell.u) >= 0; }); })) { return; }
      line.push(cell.u);
    }
  }

  // the entrance nearest to a cell (straight distance), the front of a new line
  function nearestEntrance(cell) {
    var best = null, bestD = 1e18;
    list.forEach(function (c, i) {
      c.entrances.forEach(function (e, k) {
        e.cells.forEach(function (u) {
          var p = rc(u), d = (p.r - cell.r) * (p.r - cell.r) + (p.c - cell.c) * (p.c - cell.c);
          if (d < bestD) { bestD = d; best = { i: i, k: k }; }
        });
      });
    });
    return best;
  }

  view.onDown = function (cell) {
    var kind = tool();
    if (kind === "move" || !map) { return false; }
    stroke = null;
    if (!cell) { return true; }
    var before = copy();
    note("");
    if (kind === "corridor") {
      var there = corridorAt(cell.u);
      if (there >= 0 && there !== cur) { cur = there; ent = -1; }         // starting on a corridor goes on with it
      if (cur < 0) { newCorridor(); }
      stroke = { tool: kind };
    } else if (kind === "erase") {
      stroke = { tool: kind };
    } else if (kind === "entrance") {
      var i = corridorAt(cell.u);
      if (i < 0) { note("An entrance is made of corridor cells: click inside a corridor, at an opening.", true); return true; }
      cur = i;
      var k = list[i].entrances.findIndex(function (e) { return e.cells.indexOf(cell.u) >= 0; });
      if (k < 0) {                                                         // a new one
        list[i].entrances.push({ cells: [], line: [] });
        k = list[i].entrances.length - 1;
      }
      ent = k;
      stroke = { tool: kind, entrance: list[i].entrances[k] };
    } else if (kind === "line") {
      if (map.grid[cell.u] || corridorAt(cell.u) >= 0) { note("A waiting line starts on a free cell outside the corridors.", true); return true; }
      var n = nearestEntrance(cell);
      if (!n) { note("Mark an entrance first; the line belongs to the nearest one.", true); return true; }
      cur = n.i; ent = n.k;
      clearCell(cell.u, -1);
      var entrance = list[n.i].entrances[n.k];
      entrance.line = [cell.u];
      stroke = { tool: kind, entrance: entrance };
    }
    stroke.before = before;
    stroke.at = cell;
    paint(cell);
    refresh();
    return true;
  };
  view.onDrag = function (cell) {
    if (!stroke || !cell || (cell.u === stroke.at.u)) { return; }
    between(stroke.at, cell).forEach(paint);
    stroke.at = cell;
    view.draw();
  };
  view.onUp = function () {
    if (!stroke) { return; }
    tidy();
    if (stroke.before !== copy()) { history.push(stroke.before); if (history.length > 200) { history.shift(); } }
    stroke = null;
    changed();
  };
  view.onMove = function (cell) {
    var hv = $("hover");
    var moved = (hoverCell && hoverCell.u) !== (cell && cell.u);
    hoverCell = cell;
    if (!cell || !map) { hv.hidden = true; } else {
      hv.textContent = "row " + cell.r + ", col " + cell.c + (map.grid[cell.u] ? " · wall" : "");
      hv.hidden = false;
    }
    if (moved) { view.draw(); }
  };

  // ----- files -----
  function pair(u) { return [(u / map.cols) | 0, u % map.cols]; }
  $("download").addEventListener("click", function () {
    var used = list.filter(function (c) { return c.cells.length; });
    var json = JSON.stringify({
      map: mapName, rows: map.rows, cols: map.cols,
      areas: used.map(function (c, i) {
        return {
          id: i + 1, passages: [], control: "alternate",
          corridor: {
            cells: c.cells.map(pair),
            entrances: c.entrances.map(function (e) { return { side_opening: false, cells: e.cells.map(pair), waiting_line: e.line.length ? e.line.map(pair) : null }; })
          }
        };
      })
    });
    var a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([json], { type: "application/json" }));
    a.download = mapName.replace(/\s*\(.*\)$/, "").replace(/\.(map|txt)$/i, "") + "_custom.json";
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(function () { URL.revokeObjectURL(a.href); }, 1000);
    var bad = used.filter(function (c) { return c.entrances.length < 2; }).length;
    note(bad ? bad + (bad === 1 ? " corridor has" : " corridors have") + " fewer than 2 entrances; the demo leaves those out." : "Downloaded.", bad > 0);
  });

  // the demo judges the direction by the first two entrances, so the side openings of other files go last
  function endsFirst(entrances) {
    var side = function (e) { return !!(e.side_opening || e.side); };
    return entrances.filter(function (e) { return !side(e); }).concat(entrances.filter(side));
  }

  // the corridors of a file made here or by the other tools
  function fromData(data) {
    if (!data || !data.areas) { throw new Error("This is not a corridor file."); }
    if (data.rows !== map.rows || data.cols !== map.cols) { throw new Error("The file is for a " + data.rows + " x " + data.cols + " map, not for this one."); }
    var cell = function (p) {
      var u = p[0] * map.cols + p[1];
      if (!(p[0] >= 0 && p[0] < map.rows && p[1] >= 0 && p[1] < map.cols) || map.grid[u]) { throw new Error("The file does not match this map."); }
      return u;
    };
    return data.areas.filter(function (a) { return a.corridor; }).map(function (a) {
      return {
        cells: a.corridor.cells.map(cell),
        entrances: endsFirst(a.corridor.entrances).map(function (e) { return { cells: e.cells.map(cell), line: e.waiting_line ? e.waiting_line.map(cell) : [] }; })
      };
    });
  }
  $("json").addEventListener("change", function () {
    var f = $("json").files[0];
    if (!f || !map) { return; }
    var rd = new FileReader();
    rd.onload = function () {
      try {
        var data = JSON.parse(String(rd.result)), loaded = fromData(data);
        remember();
        list = loaded; cur = list.length ? 0 : -1; ent = -1;
        note(list.length + (list.length === 1 ? " corridor" : " corridors") + " from " + f.name + (data.lanes && data.lanes.length ? " (its keep-right lanes are not kept)" : "") + ".");
        changed();
      } catch (err) {
        note(err instanceof SyntaxError ? "This is not a JSON file." : err.message, true);
      }
      $("json").value = "";
    };
    rd.readAsText(f);
  });

  // ----- buttons and keys -----
  $("add").addEventListener("click", function () {
    if (!map) { return; }
    if (list.length && !list[list.length - 1].cells.length) { cur = list.length - 1; ent = -1; }      // the empty one is the new one
    else { remember(); newCorridor(); }
    document.querySelector('input[name="tool"][value="corridor"]').checked = true;
    showHelp();
    changed();
  });
  $("remove").addEventListener("click", function () {
    if (cur < 0) { return; }
    remember();
    list.splice(cur, 1); cur = Math.min(cur, list.length - 1); ent = -1;
    changed();
  });
  $("undo").addEventListener("click", undo);
  $("clear").addEventListener("click", function () {
    if (!list.length || !window.confirm("Remove all corridors and waiting lines from this map?")) { return; }
    remember();
    list = []; cur = -1; ent = -1;
    changed();
  });
  function showHelp() {
    $("help").textContent = HELP[tool()];
    $("canvas").className = tool() === "move" ? "move" : "";
    view.draw();
  }
  Array.prototype.forEach.call(document.querySelectorAll('input[name="tool"]'), function (el) { el.addEventListener("change", showHelp); });
  $("brush").addEventListener("change", function () { view.draw(); });
  $("canvas").addEventListener("contextmenu", function (e) { e.preventDefault(); });
  document.addEventListener("keydown", function (e) {
    if (e.target && (e.target.type === "number" || e.target.tagName === "SELECT")) { return; }
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z") { e.preventDefault(); undo(); return; }
    if (e.ctrlKey || e.metaKey || e.altKey) { return; }
    var kind = { m: "move", c: "corridor", n: "entrance", l: "line", e: "erase" }[e.key.toLowerCase()];
    if (kind) { document.querySelector('input[name="tool"][value="' + kind + '"]').checked = true; showHelp(); }
  });
  $("zin").addEventListener("click", function () { view.zoomCenter(1.5); });
  $("zout").addEventListener("click", function () { view.zoomCenter(1 / 1.5); });
  $("fit").addEventListener("click", function () { view.fit(); });

  function onMap(m, name) {
    map = m; mapName = name; list = []; cur = -1; ent = -1; history = []; stroke = null; hoverCell = null;
    view.setMap(m);
    note("");
    try {
      var kept = JSON.parse(localStorage.getItem(key()));
      if (kept && kept.length) {
        kept.forEach(function (c) { c.entrances = endsFirst(c.entrances); c.entrances.forEach(function (e) { delete e.side; }); });
        list = kept; cur = 0; note(list.length + (list.length === 1 ? " corridor" : " corridors") + " restored from your last visit."); }
    } catch (e) { /* nothing kept */ }
    refresh();
  }

  var loadSample = MapTools.setupLoader({ file: $("file"), drop: $("drop"), sample: $("sample"), status: $("status"), onMap: onMap });
  $("sample").value = "3";                       // Paris
  showHelp();
  loadSample();
})();
