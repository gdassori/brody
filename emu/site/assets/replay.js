/* The replay: one clock, four views, the readings, the controls. Plain JavaScript, no request.
   The projection and scene() repeat proj.py line by line; test-replay.py holds the two together. */
(function () {
  "use strict";
  var theme = /[?&]theme=(dark|light)/.exec(location.search);
  if (theme) document.documentElement.classList.add(theme[1]);
  var root = document.querySelector("[data-replay]");
  if (!root) return;
  var D = JSON.parse(document.getElementById("rp-data").textContent);
  var $ = function (s) { return root.querySelector(s); };
  var $$ = function (s) { return Array.prototype.slice.call(root.querySelectorAll(s)); };

  // ---- constants of proj.py
  var W = 420, H = 340, GRID = 100, TOP_S = 0.5, VERT_S = 0.72, FLOOR_Y = 275, OBL_S = 0.75, OBL_Y = 235;
  var AZ = 35 * Math.PI / 180, EL = 30 * Math.PI / 180, ROOM_MARGIN = 350, PERSON_R = 800;
  var VIEWS = ["top", "side", "front", "obl"];
  var HOLD = { state: 1, count: 1 };

  function fmt(v) { var s = v.toFixed(1); return s === "-0.0" ? "0.0" : s; }
  function pts(a) { return a.map(function (p) { return fmt(p[0]) + "," + fmt(p[1]); }).join(" "); }
  function hull(points) {
    var seen = {}, p = [];
    points.forEach(function (q) { var k = q[0] + "," + q[1]; if (!seen[k]) { seen[k] = 1; p.push(q); } });
    p.sort(function (a, b) { return a[0] - b[0] || a[1] - b[1]; });
    if (p.length < 3) return p;
    function cross(o, a, b) { return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]); }
    var lo = [], up = [], i;
    for (i = 0; i < p.length; i++) {
      while (lo.length >= 2 && cross(lo[lo.length - 2], lo[lo.length - 1], p[i]) <= 0) lo.pop();
      lo.push(p[i]);
    }
    for (i = p.length - 1; i >= 0; i--) {
      while (up.length >= 2 && cross(up[up.length - 2], up[up.length - 1], p[i]) <= 0) up.pop();
      up.push(p[i]);
    }
    lo.pop(); up.pop();
    return lo.concat(up);
  }

  // ---- the trace: sum the changes between frames, then the same dictionaries as runmodel.frame_dict
  var layout = {}, off = 0;
  D.layout.forEach(function (e) { layout[e[0]] = { o: off, n: e[1], delta: e[2] }; off += e[1]; });
  var rows = [], prev = null;
  D.frames.forEach(function (fr) {
    var row = fr.slice();
    if (prev) {
      D.layout.forEach(function (e) {
        if (!e[2]) return;
        for (var j = layout[e[0]].o; j < layout[e[0]].o + e[1]; j++) row[j] = prev[j] + fr[j];
      });
    }
    rows.push(row); prev = row;
  });
  function slice(row, name) { var l = layout[name]; return row.slice(l.o, l.o + l.n); }
  var frames = rows.map(function (row) {
    var pose = slice(row, "pose"), legs = slice(row, "legs"), sup = slice(row, "support"), co = slice(row, "corners");
    var f = {
      pos: [pose[0] / 10, pose[1] / 10, pose[2] / 10], yaw: pose[3] / 100 * Math.PI / 180,
      corners: [], head: slice(row, "head").map(function (v) { return v / 10; }),
      legs: [], touch: slice(row, "touch"), com: slice(row, "com").map(function (v) { return v / 10; }),
      support: [], people: [], sensed: null
    };
    if (layout.touch_sensed) {
      var cs = slice(row, "cop_sensed");
      f.sensed = { touch: slice(row, "touch_sensed"), trusted: slice(row, "trusted"),
                   kpa: slice(row, "pressure_sensed").map(function (v) { return v / 100; }), full: slice(row, "at_end_of_scale"), cop: cs[0] ? [cs[1] / 10, cs[2] / 10] : null };
    }
    for (var k = 0; k < 4; k++) f.corners.push([co[3 * k] / 10, co[3 * k + 1] / 10, co[3 * k + 2] / 10]);
    for (var i = 0; i < D.names.length; i++) {
      var l = [];
      for (k = 0; k < 4; k++) l.push([legs[12 * i + 3 * k] / 10, legs[12 * i + 3 * k + 1] / 10, legs[12 * i + 3 * k + 2] / 10]);
      f.legs.push(l);
    }
    for (var j = 0; j < sup[0]; j++) f.support.push([sup[1 + 2 * j] / 10, sup[2 + 2 * j] / 10]);
    if (D.max_people && layout.people) {
      var pp = slice(row, "people_present"), pl = slice(row, "people");
      for (k = 0; k < D.max_people; k++) f.people.push([pp[k], pl[3 * k] / 10, pl[3 * k + 1] / 10, pl[3 * k + 2] / 100 * Math.PI / 180]);
    }
    return f;
  });
  var T = D.duration, N = frames.length;
  function frameIndex(t) { return Math.max(0, Math.min(N - 1, Math.floor(t * D.rate + 1e-6))); }

  function roomFit() {
    var xs = [], ys = [];
    frames.forEach(function (F) {
      xs.push(F.pos[0]); ys.push(F.pos[1]);
      F.people.forEach(function (p) { if (p[0]) { xs.push(p[1]); ys.push(p[2]); } });
    });
    if (!xs.length) return [0, 0, TOP_S];
    var x0 = Math.min.apply(null, xs) - ROOM_MARGIN, x1 = Math.max.apply(null, xs) + ROOM_MARGIN;
    var y0 = Math.min.apply(null, ys) - ROOM_MARGIN, y1 = Math.max.apply(null, ys) + ROOM_MARGIN;
    return [(x0 + x1) / 2, (y0 + y1) / 2, Math.min(TOP_S, (W - 30) / (y1 - y0), (H - 30) / (x1 - x0))];
  }
  var room = roomFit();

  function makeView(view, F, mode) {
    var v = { view: view, x0: F.pos[0], y0: F.pos[1], ch: Math.cos(F.yaw), sh: Math.sin(F.yaw) };
    if (view === "top") {
      if (mode === "room") { v.cx = room[0]; v.cy = room[1]; v.s = room[2]; }
      else { v.cx = v.x0; v.cy = v.y0; v.s = TOP_S; }
    } else v.s = view === "obl" ? OBL_S : VERT_S;
    v.xy = function (p) {
      var s = v.s;
      if (view === "top") return [W / 2 - s * (p[1] - v.cy), H / 2 - s * (p[0] - v.cx)];
      var dx = p[0] - v.x0, dy = p[1] - v.y0;
      if (view === "side") return [W / 2 + s * (dx * v.ch + dy * v.sh), FLOOR_Y - s * p[2]];
      if (view === "front") return [W / 2 + s * (-dx * v.sh + dy * v.ch), FLOOR_Y - s * p[2]];
      var u = -Math.sin(AZ) * dx + Math.cos(AZ) * dy;
      var w = -Math.sin(EL) * Math.cos(AZ) * dx - Math.sin(EL) * Math.sin(AZ) * dy + Math.cos(EL) * p[2];
      return [W / 2 + s * u, OBL_Y - s * w];
    };
    return v;
  }

  function clusters(items, gap) {
    items.sort(function (a, b) { return a[0] - b[0] || (a[1] < b[1] ? -1 : a[1] > b[1] ? 1 : 0); });
    var groups = [];
    items.forEach(function (it) {
      var g = groups[groups.length - 1];
      if (g && it[0] - g[g.length - 1][0] < gap) g.push(it); else groups.push([it]);
    });
    return groups.map(function (g) {
      var sum = 0; g.forEach(function (it) { sum += it[0]; });
      return [sum / g.length, g.map(function (it) { return it[1]; }).join(" ")];
    });
  }
  // the names of the legs: kept in the frame, apart from each other and from the scale (place_labels of proj.py)
  var LAB_UP = 11.5, LAB_DOWN = 4, LAB_EDGE = 2, LAB_STEPS = [0, 17, -17, 34, -34, 51, -51, 68, -68, 85, -85, 102, -102];
  function labWidth(text) { var w = 0; for (var c = 0; c < text.length; c++) w += text.charAt(c) === " " ? 4.4 : 7.9; return w; }
  function labBox(x, y, anchor, text) {
    var w = labWidth(text), left = anchor === "end" ? x - w : (anchor === "middle" ? x - w / 2 : x);
    return [left - 1, y - LAB_UP, left + w + 1, y + LAB_DOWN];
  }
  function labHit(a, b) { return a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3]; }
  function scaleWords(view, s) {
    if (view === "top") { var bar = s >= 0.3 ? GRID : 5 * GRID; return [16 + bar * s + 8, bar < 1000 ? bar + " mm" : "1 m"]; }
    if (view === "obl") return [28, "100 mm height; grid cells 100 mm"];
    return [16 + 100 * s + 8, "100 mm"];
  }
  function placeLabels(labs, view, s, fixed) {
    var sw = scaleWords(view, s), placed = [[10, H - 24, sw[0] + 6.6 * sw[1].length, H - 6]].concat(fixed || []), out = [];
    labs.forEach(function (l) {
      var x = l[0], y = l[1], a = l[2], b = labBox(x, y, a, l[3]);
      if (b[0] < LAB_EDGE) x += LAB_EDGE - b[0]; else if (b[2] > W - LAB_EDGE) x -= b[2] - (W - LAB_EDGE);
      var lo = LAB_EDGE + LAB_UP, hi = H - LAB_EDGE - LAB_DOWN, pick = Math.min(Math.max(y, lo), hi);
      for (var d = 0; d < LAB_STEPS.length; d++) {
        var yy = Math.min(Math.max(y + LAB_STEPS[d], lo), hi), bb = labBox(x, yy, a, l[3]);
        if (!placed.some(function (q) { return labHit(bb, q); })) { pick = yy; break; }
      }
      placed.push(labBox(x, pick, a, l[3]));
      out.push([x, pick, a, l[3]]);
    });
    return out;
  }
  // ---- the ground (proj.py, "the ground"): the pieces in millimetres and degrees, as Python wrote them into the data
  var G = D.ground || null, GROUND_E = 1e-6, SOFT_GAP = 7, PAD_R = 9, GLAB_Y = FLOOR_Y + 36, OBL_HALF = 300, BIG = 1e9;
  function groundH(x) {
    var z = 0;
    G.forEach(function (p) {
      if (p.kind === "sill") { if (p.x <= x && x < p.x + p.width) z += p.height; }
      else if (p.kind === "step") { if (x >= p.x) z += p.height; }
      else if (p.kind === "ramp") {
        var run = x - p.x;
        if (run > 0) { if (p.length !== null) run = Math.min(run, p.length); z += run * Math.tan(p.angle * Math.PI / 180); }
      }
    });
    return z;
  }
  function groundMarks() {
    var out = [];
    function add(x) { if (out.indexOf(x) < 0) out.push(x); }
    G.forEach(function (p) {
      if (p.kind === "sill") { add(p.x); add(p.x + p.width); }
      else if (p.kind === "step") add(p.x);
      else if (p.kind === "ramp") { add(p.x); if (p.length !== null) add(p.x + p.length); }
    });
    return out.sort(function (a, b) { return a - b; });
  }
  function groundProfile(xa, xb) {
    var pts = [[xa, groundH(xa)]];
    groundMarks().forEach(function (m) {
      if (xa < m && m < xb) { pts.push([m, groundH(m - GROUND_E)]); pts.push([m, groundH(m + GROUND_E)]); }
    });
    pts.push([xb, groundH(xb)]);
    return pts;
  }
  function gnum(v) { var t = fmt(v); return t.slice(-2) === ".0" ? t.slice(0, -2) : t; }
  function pieceText(p) {
    if (p.kind === "sill") return "sill " + gnum(p.height) + " mm";
    if (p.kind === "step") return "step " + (p.height > 0 ? "+" : "-") + gnum(Math.abs(p.height)) + " mm";
    if (p.kind === "ramp") return "ramp " + gnum(p.angle) + "\u00b0";
    return "carpet";
  }
  function pieceExtent(p) {
    if (p.kind === "sill" || p.kind === "carpet") return [p.x, p.x + p.width];
    if (p.kind === "ramp" && p.length !== null) return [p.x, p.x + p.length];
    return [p.x, BIG];
  }
  function pieceFaces(p) { return p.kind === "sill" ? [p.x, p.x + p.width] : (p.kind === "step" ? [p.x] : []); }
  function vertK(view, v) { return view === "side" ? v.ch : -v.sh; }
  function vertLabelSpots(view, v) {
    var k = vertK(view, v), out = [];
    G.forEach(function (p, i) {
      var e = pieceExtent(p);
      if (Math.abs(k) < 1e-9) { if (e[0] <= v.x0 && v.x0 < e[1]) out.push([i, W / 2]); return; }
      var pa = W / 2 + v.s * (e[0] - v.x0) / k, pb = W / 2 + v.s * (e[1] - v.x0) / k;
      var lo = Math.max(Math.min(pa, pb), 0), hi = Math.min(Math.max(pa, pb), W);
      if (hi - lo >= 2) out.push([i, (lo + hi) / 2]);
    });
    return out;
  }
  function topLabelSpots(v) {
    var out = [];
    G.forEach(function (p, i) {
      var e = pieceExtent(p), ya = v.xy([e[0], v.cy, 0])[1], yb = v.xy([e[1], v.cy, 0])[1];
      var lo = Math.max(Math.min(ya, yb), 0), hi = Math.min(Math.max(ya, yb), H);
      if (hi - lo >= 2) out.push([i, (lo + hi) / 2]);
    });
    return out;
  }
  function quad(q) { return "M" + q.map(function (c) { return fmt(c[0]) + " " + fmt(c[1]); }).join("L") + "Z"; }
  function groundVertical(view, v) {
    var s = v.s, x0 = v.x0, k = vertK(view, v), flat = Math.abs(k) < 1e-9, prof, out = {};
    if (flat) { var y = FLOOR_Y - s * groundH(x0); prof = [[0, y], [W, y]]; }
    else {
      var xa = x0 + k * (-W / 2 / s), xb = x0 + k * (W / 2 / s);
      var gpts = groundProfile(Math.min(xa, xb), Math.max(xa, xb));
      if (k < 0) gpts.reverse();
      prof = gpts.map(function (q) { return [W / 2 + s * (q[0] - x0) / k, FLOOR_Y - s * q[1]]; });
    }
    out.floor = { points: pts(prof) };
    out.floorfill = { points: pts(prof.concat([[prof[prof.length - 1][0], H], [prof[0][0], H]])) };
    var d = "", carpets = G.filter(function (p) { return p.kind === "carpet"; });
    if (carpets.length) {
      for (var px = SOFT_GAP / 2; px < W; px += SOFT_GAP) {
        var x = flat ? x0 : x0 + k * (px - W / 2) / s;
        if (carpets.some(function (c) { return c.x <= x && x < c.x + c.width; })) {
          var yy = FLOOR_Y - s * groundH(x);
          d += "M" + fmt(px) + " " + fmt(yy + 2) + "V" + fmt(yy + 8);
        }
      }
    }
    out.soft = { d: d };
    return out;
  }
  function groundTop(v) {
    var out = {}, d = "";
    G.forEach(function (p, i) {
      var e = pieceExtent(p), ya = v.xy([e[0], v.cy, 0])[1], yb = v.xy([e[1], v.cy, 0])[1];
      var lo = Math.min(ya, yb), hi = Math.max(ya, yb);
      if (hi < -2 || lo > H + 2) { out["gb-" + i] = { points: "", display: "none" }; return; }
      lo = Math.max(lo, -2); hi = Math.min(hi, H + 2);
      out["gb-" + i] = { points: pts([[-2, lo], [W + 2, lo], [W + 2, hi], [-2, hi]]), display: "inline" };
      pieceFaces(p).forEach(function (f) {
        var y = v.xy([f, v.cy, 0])[1];
        if (y >= 0 && y <= H) d += "M0 " + fmt(y) + "H" + W;
      });
    });
    out.gfaces = { d: d };
    return out;
  }
  function groundOblique(v) {
    var x0 = v.x0, y0 = v.y0, ylo = y0 - OBL_HALF, yhi = y0 + OBL_HALF, prof = groundProfile(x0 - OBL_HALF, x0 + OBL_HALF);
    var walls = "", tops = "", d = "", g, i;
    for (i = 0; i + 1 < prof.length; i++) {
      var xa = prof[i][0], za = prof[i][1], xb = prof[i + 1][0], zb = prof[i + 1][1];
      if (xa === xb) {
        if (Math.abs(za - zb) > 1e-9) walls += quad([[xa, ylo, za], [xa, yhi, za], [xa, yhi, zb], [xa, ylo, zb]].map(v.xy));
      } else tops += quad([[xa, ylo, za], [xb, ylo, zb], [xb, yhi, zb], [xa, yhi, za]].map(v.xy));
    }
    for (g = -3; g <= 3; g++) {
      var gx = Math.round(x0 / GRID) * GRID + g * GRID, gy = Math.round(y0 / GRID) * GRID + g * GRID, z = groundH(gx);
      var a = v.xy([gx, ylo, z]), b = v.xy([gx, yhi, z]);
      d += "M" + fmt(a[0]) + " " + fmt(a[1]) + "L" + fmt(b[0]) + " " + fmt(b[1]);
      d += "M" + prof.map(function (q) { var c = v.xy([q[0], gy, q[1]]); return fmt(c[0]) + " " + fmt(c[1]); }).join("L");
    }
    var soft = "";
    G.forEach(function (p) {
      if (p.kind !== "carpet") return;
      var ca = Math.max(p.x, x0 - OBL_HALF), cb = Math.min(p.x + p.width, x0 + OBL_HALF);
      if (ca < cb) {
        var cp = groundProfile(ca, cb);
        soft += quad(cp.map(function (q) { return v.xy([q[0], ylo, q[1]]); }).concat(cp.slice().reverse().map(function (q) { return v.xy([q[0], yhi, q[1]]); })));
      }
    });
    return { "g-wall": { d: walls }, "g-top": { d: tops }, grid: { d: d }, "g-soft": { d: soft } };
  }
  function barPath(x, y, len) {
    return "M" + fmt(x) + " " + fmt(y - 4) + "V" + fmt(y + 4) + "M" + fmt(x) + " " + fmt(y) + "H" + fmt(x + len) +
      "M" + fmt(x + len) + " " + fmt(y - 4) + "V" + fmt(y + 4);
  }

  // ---- scene(): the attributes of every element of a view at one instant
  function scene(view, i, mode) {
    var F = frames[i], v = makeView(view, F, mode), s = v.s, out = {}, names = D.names, feet = [], k;
    names.forEach(function (nm, n) {
      var p = F.legs[n].map(v.xy), t = F.touch[n] ? "1" : "0";
      out["leg-" + nm] = { points: pts(p), "data-touch": t };
      for (var j = 0; j < 3; j++) out["j-" + nm + "-" + j] = { cx: fmt(p[j][0]), cy: fmt(p[j][1]) };
      out["foot-" + nm] = { cx: fmt(p[3][0]), cy: fmt(p[3][1]), "data-touch": t };
      var sf = F.sensed;
      if (sf) {
        var pr = Math.max(0, Math.min(1, sf.kpa[n] / D.feet_range));
        out["foot-" + nm]["data-sensed"] = sf.touch[n] ? "1" : "0";
        out["foot-" + nm]["data-trusted"] = sf.trusted[n] ? "1" : "0";
        out["foot-" + nm]["data-dis"] = (!!sf.touch[n]) !== (!!F.touch[n]) ? "1" : "0";
        out["foot-" + nm]["data-full"] = sf.full[n] ? "1" : "0";
        out["foot-" + nm].style = "--p:" + pr.toFixed(2);
      }
      feet.push([p[0], p[3]]);
      if (G && view !== "top") {
        var fp = F.legs[n][3], gp = v.xy([fp[0], fp[1], groundH(fp[0])]), on = F.touch[n] ? "inline" : "none";
        out["pad-" + nm] = view === "obl" ? { cx: fmt(gp[0]), cy: fmt(gp[1]), display: on }
          : { x1: fmt(gp[0] - PAD_R), y1: fmt(gp[1]), x2: fmt(gp[0] + PAD_R), y2: fmt(gp[1]), display: on };
      }
    });
    var sn = F.sensed;
    if (sn && view === "top") {
      if (sn.cop) {
        var q = v.xy([sn.cop[0], sn.cop[1], 0]);
        out["cop-d"] = { d: "M" + fmt(q[0]) + " " + fmt(q[1] - 7) + "L" + fmt(q[0] + 7) + " " + fmt(q[1]) + "L" + fmt(q[0]) + " " + fmt(q[1] + 7) + "L" + fmt(q[0] - 7) + " " + fmt(q[1]) + "Z", display: "inline" };
      } else out["cop-d"] = { d: "M0 0", display: "none" };
    }
    var bp = F.corners.map(v.xy);
    if (view !== "top") names.forEach(function (nm, n) { bp.push(v.xy(F.legs[n][0])); });
    out.body = { points: pts(hull(bp)) };
    var h = v.xy(F.head);
    out.head = { cx: fmt(h[0]), cy: fmt(h[1]), r: fmt(Math.max(4, 24 * s)) };
    var c = v.xy(F.com);
    out["com-c"] = { cx: fmt(c[0]), cy: fmt(c[1]) };
    out["com-x"] = {};
    out["com-x"].d = "M" + fmt(c[0] - 5) + " " + fmt(c[1]) + "H" + fmt(c[0] + 5) + "M" + fmt(c[0]) + " " + fmt(c[1] - 5) + "V" + fmt(c[1] + 5);
    var labs = [];
    if (view === "top" || view === "obl") {
      names.forEach(function (nm, n) {
        var x1 = feet[n][0][0], y1 = feet[n][0][1], x2 = feet[n][1][0], y2 = feet[n][1][1];
        if (view === "top") {
          var dx = x2 - x1, dy = y2 - y1, ln = Math.sqrt(dx * dx + dy * dy) || 1, ux = dx / ln, uy = dy / ln;
          labs.push([x2 + ux * 14, y2 + uy * 14 + 4, ux > 0.4 ? "start" : (ux < -0.4 ? "end" : "middle"), nm]);
        } else {
          var far = nm.charAt(0) === "R";
          labs.push([far ? x2 - 8 : x2 + 8, y2 + 14, far ? "end" : "start", nm]);
        }
      });
    } else {
      clusters(names.map(function (nm, n) { return [feet[n][1][0], nm]; }), view === "side" ? 34 : 30).forEach(function (g) {
        labs.push([g[0], FLOOR_Y + 18, "middle", g[1]]);
      });
    }
    var fixed = [];
    if (G && view !== "obl") {      // the labels of the pieces first: the names of the legs keep clear of them
      var spots = view === "top" ? topLabelSpots(v).map(function (q) { return [q[0], W - 6, q[1], "end"]; })
        : vertLabelSpots(view, v).map(function (q) { return [q[0], q[1], GLAB_Y, "middle"]; });
      var gl = placeLabels(spots.map(function (q) { return [q[1], q[2], q[3], pieceText(G[q[0]])]; }), view, s), placedG = {};
      spots.forEach(function (q, n) { placedG[q[0]] = gl[n]; fixed.push(labBox(gl[n][0], gl[n][1], gl[n][2], gl[n][3])); });
      G.forEach(function (p, n) {
        var q = placedG[n];
        out["g-lab-" + n] = q ? { x: fmt(q[0]), y: fmt(q[1]), "text-anchor": q[2], "#text": q[3], display: "inline" }
          : { x: "0", y: "0", "text-anchor": "start", "#text": "", display: "none" };
      });
    }
    labs = placeLabels(labs, view, s, fixed);
    for (k = 0; k < names.length; k++) {
      out["lab-" + k] = k < labs.length
        ? { x: fmt(labs[k][0]), y: fmt(labs[k][1]), "text-anchor": labs[k][2], "#text": labs[k][3], display: "inline" }
        : { x: "0", y: "0", "text-anchor": "start", "#text": "", display: "none" };
    }
    if (view === "top") {
      var sup = F.support;
      out.support = { points: sup.length >= 3 ? pts(sup.map(function (q) { return v.xy([q[0], q[1], 0]); })) : "", display: sup.length >= 3 ? "inline" : "none" };
      var trail = [];
      for (k = 0; k <= i; k += 2) trail.push(v.xy([frames[k].pos[0], frames[k].pos[1], 0]));
      if (!trail.length) trail.push(v.xy([F.pos[0], F.pos[1], 0]));
      out.path = { points: pts(trail) };
      var step = s >= 0.3 ? GRID : 5 * GRID, d = "", hx = W / 2 / s, hy = H / 2 / s, g;
      for (g = Math.ceil((v.cx - hy) / step); g * step <= v.cx + hy; g++) d += "M0 " + fmt(v.xy([g * step, 0, 0])[1]) + "H" + W;
      for (g = Math.ceil((v.cy - hx) / step); g * step <= v.cy + hx; g++) d += "M" + fmt(v.xy([0, g * step, 0])[0]) + " 0V" + H;
      out.grid = { d: d };
      if (G) { var gt = groundTop(v); for (var gk in gt) out[gk] = gt[gk]; }
      var pc = v.xy([F.pos[0], F.pos[1], 0]), ex = -Math.sin(F.yaw), ey = -Math.cos(F.yaw);
      var tx = pc[0] + 46 * ex, ty = pc[1] + 46 * ey, bx = tx - 9 * ex, by = ty - 9 * ey;
      out.heading = { d: "M" + fmt(pc[0]) + " " + fmt(pc[1]) + "L" + fmt(tx) + " " + fmt(ty) + "M" + fmt(bx - 5 * ey) + " " + fmt(by + 5 * ex) +
        "L" + fmt(tx) + " " + fmt(ty) + "L" + fmt(bx + 5 * ey) + " " + fmt(by - 5 * ex) };
      F.people.forEach(function (p, n) {
        var q = v.xy([p[1], p[2], 0]), on = p[0] ? "inline" : "none", rd = Math.max(5, 150 * s), fl = Math.max(14, 400 * s);
        out["p-ring-" + n] = { cx: fmt(q[0]), cy: fmt(q[1]), r: fmt(PERSON_R * s), display: on };
        out["p-disc-" + n] = { cx: fmt(q[0]), cy: fmt(q[1]), r: fmt(rd), display: on };
        out["p-face-" + n] = { x1: fmt(q[0]), y1: fmt(q[1]), x2: fmt(q[0] - Math.sin(p[3]) * fl), y2: fmt(q[1] - Math.cos(p[3]) * fl), display: on };
        out["p-lab-" + n] = { x: fmt(q[0]), y: fmt(q[1] - rd - 6), display: on };
      });
      var bar = s >= 0.3 ? GRID : 5 * GRID, sw = scaleWords(view, s);
      out.scale = { d: barPath(16, H - 16, bar * s), "#text": sw[1], x: fmt(sw[0]) };
    } else if (view === "obl") {
      var dd = "";
      for (g = -3; g <= 3; g++) {
        var gx = Math.round(v.x0 / GRID) * GRID + g * GRID, gy = Math.round(v.y0 / GRID) * GRID + g * GRID;
        var a = v.xy([gx, v.y0 - 300, 0]), b = v.xy([gx, v.y0 + 300, 0]);
        dd += "M" + fmt(a[0]) + " " + fmt(a[1]) + "L" + fmt(b[0]) + " " + fmt(b[1]);
        a = v.xy([v.x0 - 300, gy, 0]); b = v.xy([v.x0 + 300, gy, 0]);
        dd += "M" + fmt(a[0]) + " " + fmt(a[1]) + "L" + fmt(b[0]) + " " + fmt(b[1]);
      }
      out.grid = { d: dd };
      if (G) { var go = groundOblique(v); for (var gok in go) out[gok] = go[gok]; }
      var hg = 100 * Math.cos(EL) * s;
      out.scale = { d: "M12 " + fmt(H - 16) + "H20M16 " + fmt(H - 16) + "V" + fmt(H - 16 - hg) + "M12 " + fmt(H - 16 - hg) + "H20",
        "#text": "100 mm height; grid cells 100 mm", x: "28" };
    } else {
      var along = view === "side" ? v.x0 * v.ch + v.y0 * v.sh : -v.x0 * v.sh + v.y0 * v.ch, tk = "";
      for (g = Math.ceil((along - W / 2 / s) / GRID); g * GRID <= along + W / 2 / s; g++) {
        var xx = W / 2 + s * (g * GRID - along);
        tk += "M" + fmt(xx) + " " + FLOOR_Y + "V" + (FLOOR_Y + 6);
      }
      out.ticks = { d: tk };
      if (G) { var gv = groundVertical(view, v); for (var gvk in gv) out[gvk] = gv[gvk]; }
      out.scale = { d: barPath(16, H - 16, 100 * s), "#text": "100 mm", x: fmt(16 + 100 * s + 8) };
    }
    return out;
  }

  // ---- drawing: set what changed
  var els = {};
  $$("svg[data-view]").forEach(function (svg) {
    var m = {};
    Array.prototype.forEach.call(svg.querySelectorAll("[data-e]"), function (e) { m[e.getAttribute("data-e")] = e; });
    els[svg.getAttribute("data-view")] = m;
  });
  var cache = {};
  function put(el, ck, name, val) {
    var k = ck + "|" + name;
    if (cache[k] === val) return;
    cache[k] = val;
    if (name === "#text") el.textContent = val; else el.setAttribute(name, val);
  }
  function drawView(view, i, mode) {
    var sc = scene(view, i, mode), m = els[view], key, name;
    for (key in sc) {
      var targets = key === "scale" ? [["scale-bar", ["d"]], ["scale", ["x", "#text"]]] : [[key, null]];
      targets.forEach(function (tg) {
        var el = m[tg[0]];
        if (!el) return;
        for (name in sc[key]) {
          if (tg[1] && tg[1].indexOf(name) < 0) continue;
          put(el, view + tg[0], name, sc[key][name]);
        }
      });
    }
  }

  // ---- the readings
  var series = D.series;
  function seriesAt(name, t) {
    var s = series[name];
    if (!s || !s.points.length || t < s.points[0][0]) return null;
    var p = s.points, lo = 0, hi = p.length - 1;
    while (lo < hi) { var mid = (lo + hi + 1) >> 1; if (p[mid][0] <= t) lo = mid; else hi = mid - 1; }
    var v0 = p[lo][1];
    if (v0 === null || HOLD[s.unit] || lo === p.length - 1) return v0;
    var t0 = p[lo][0], t1 = p[lo + 1][0], v1 = p[lo + 1][1];
    if (v1 === null || t1 <= t0) return v0;
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0);
  }
  function num(v, nd) { var s = v.toFixed(nd); return s.charAt(0) === "-" && !/[1-9]/.test(s) ? s.slice(1) : s; }
  // the command in force as a sentence with units (command_words of replay.py)
  function short(v) { var t = num(Math.abs(v), Math.abs(v) >= 10 ? 0 : 1); if (/\.0$/.test(t)) t = t.slice(0, -2); return t === "0" ? "" : t; }
  function signed(v) { var t = short(v); return (v < 0 && t ? "-" : "") + (t || "0"); }
  function joinWords(p) { return p.length === 1 ? p[0] : p.slice(0, -1).join(", ") + " and " + p[p.length - 1]; }
  function subset(args, keys) { return Object.keys(args).every(function (k) { return keys.indexOf(k) >= 0; }); }
  function words(raw) {
    var text = raw, tail = "", NT = " (not taken)";
    if (text.length >= NT.length && text.slice(-NT.length) === NT) { text = text.slice(0, -NT.length); tail = NT; }
    var sp = text.indexOf(" "), kind = sp < 0 ? text : text.slice(0, sp), rest = sp < 0 ? "" : text.slice(sp + 1), args = {}, bad = false;
    (rest ? rest.split(", ") : []).forEach(function (part) {
      var m = /^([a-z][a-z0-9_]*) (-?[0-9]+(?:\.[0-9]*)?(?:e[+-]?[0-9]+)?)$/.exec(part.trim());
      if (m) args[m[1]] = parseFloat(m[2]); else bad = true;
    });
    if (bad) return raw;
    var fixed = { hello: "open the session", stand: "stand up", sit: "sit down", stop: "stop" }, n = Object.keys(args).length, parts = [];
    if (fixed.hasOwnProperty(kind) && !n) return fixed[kind] + tail;
    if (kind === "twist" && subset(args, ["vx_m_s", "vy_m_s", "wz_rad_s"])) {
      [[args.vx_m_s || 0, "walk forward", "walk backward", " mm/s", 1000], [args.vy_m_s || 0, "step left", "step right", " mm/s", 1000],
       [args.wz_rad_s || 0, "turn left", "turn right", "\u00b0/s", 180 / Math.PI]].forEach(function (c) {
        var t = short(c[0] * c[4]);
        if (t) parts.push((c[0] > 0 ? c[1] : c[2]) + " at " + t + c[3]);
      });
      return (parts.length ? joinWords(parts) : "stand still, no motion asked") + tail;
    }
    if (kind === "pose" && n && subset(args, ["z_m", "roll_rad", "pitch_rad", "yaw_rad"])) {
      if (args.hasOwnProperty("z_m")) parts.push("height " + signed(args.z_m * 1000) + " mm");
      [["roll_rad", "roll"], ["pitch_rad", "pitch"], ["yaw_rad", "yaw"]].forEach(function (c) {
        if (args.hasOwnProperty(c[0])) parts.push(c[1] + " " + signed(args[c[0]] * 180 / Math.PI) + "\u00b0");
      });
      return "hold the body at " + joinWords(parts) + tail;
    }
    return raw;
  }
  var ACTOR = { env: "world", host: "host", body: "body" };
  var GROUND_EVENTS = ["a foot touches early", "a foot hits a side face", "a foot finds nothing", "the body tilts beyond", "the centre of mass leaves the support"];
  function isGroundEvent(what) { return GROUND_EVENTS.some(function (g) { return what.indexOf(g) === 0; }); }
  // an event as the page says it: a command as the sentence the command in force uses, the rest as written (event_text of replay.py)
  function eventText(what) { return what.indexOf("command:") === 0 ? "command: " + words(what.slice(8).trim()) : what; }
  function readings(t, i) {
    var tx = {}, wd = {}, v;
    tx.time = num(t, 2) + " s / " + num(T, 2) + " s";
    v = seriesAt("state", t);
    tx.state = v === null ? "not recorded" : (D.state_words[Math.trunc(v)] || "state " + Math.trunc(v));
    var cmd = null, ev = null;
    D.events.forEach(function (e) {
      if (e[0] <= t + 1e-9) { ev = e; if (e[3].indexOf("command:") === 0) cmd = e[3].slice(8).trim(); }
    });
    tx.command = cmd ? words(cmd) : "none yet";
    tx.event = ev ? num(ev[0], 2) + " s, " + (ACTOR[ev[1]] || ev[1]) + ": " + (isGroundEvent(ev[3]) ? "\u25b2 " : "") + eventText(ev[3]) : "none so far";
    v = seriesAt("stability_margin", t); tx.margin = v === null ? "n/a" : num(v, 1) + " mm";
    ["a", "b"].forEach(function (b) {
      var ex = seriesAt("bus_" + b + "_exchange_ms", t), fl = seriesAt("bus_" + b + "_failed", t);
      tx["bus-" + b] = (ex === null ? "n/a" : num(ex, 2) + " ms") + ", " + (fl === null ? "n/a" : num(fl, 0) + " failed");
    });
    v = seriesAt("voltage", t); tx.voltage = v === null ? "n/a" : num(v, 2) + " V";
    v = seriesAt("power", t); tx.power = v === null ? "n/a" : num(v, 1) + " W";
    for (var leg = 1; leg <= 8; leg++) for (var j = 1; j <= 3; j++) {
      var sid = String(leg * 10 + j), ld = seriesAt("servo_" + sid + "_load", t), tp = seriesAt("servo_" + sid + "_temperature", t);
      tx["ld-" + sid] = ld === null ? "-" : num(ld, 0) + " %";
      wd["ld-" + sid] = ld === null ? "0" : num(Math.max(0, Math.min(100, ld)), 0);
      tx["tp-" + sid] = tp === null ? "-" : num(tp, 1) + " C";
    }
    D.names.forEach(function (nm, n) {
      var sn = frames[i].sensed;
      tx["ft-" + nm] = (frames[i].touch[n] ? "\u25cf on floor" : "\u25cb in the air") +
        (sn ? "; sensed " + (sn.touch[n] ? "touch" : "none") + (sn.trusted[n] ? "" : ", not trusted") : "");
      if (sn) {
        tx["pr-" + nm] = num(Math.max(0, sn.kpa[n]), 1) + " kPa";
        wd["pw-" + nm] = num(100 * Math.max(0, Math.min(1, sn.kpa[n] / D.feet_range)), 0);
      }
    });
    return { tx: tx, wd: wd };
  }
  var rcache = {};
  var rEls = {}, wEls = {};
  $$("[data-r]").forEach(function (e) { rEls[e.getAttribute("data-r")] = e; });
  $$("[data-w]").forEach(function (e) { wEls[e.getAttribute("data-w")] = e; });
  function drawReadings(t, i) {
    var r = readings(t, i), k;
    for (k in r.tx) if (rEls[k] && rcache[k] !== r.tx[k]) { rcache[k] = r.tx[k]; rEls[k].textContent = r.tx[k]; }
    for (k in r.wd) if (wEls[k] && rcache["w" + k] !== r.wd[k]) { rcache["w" + k] = r.wd[k]; wEls[k].style.width = r.wd[k] + "%"; }
  }

  // ---- the clock and the controls
  var t = 0, speed = 1, playing = false, last = 0, raf = 0, mode = "follow", drawnI = -1, drawnMode = "";
  var seek = $("[data-seek]"), btnPlay = $("[data-play]"), clockEl = $("[data-clock]"), bar = $("[data-bar]");
  var evList = $("[data-ev]"), speeds = [1, 2, 4, 8, 16];
  var cursors = Array.prototype.slice.call(document.querySelectorAll("[data-cursor]"));
  function render() {
    var i = frameIndex(t);
    if (i !== drawnI || mode !== drawnMode) {
      VIEWS.forEach(function (v) { drawView(v, i, mode); });
      drawnI = i; drawnMode = mode;
    }
    drawReadings(t, i);
    var c = num(t, 2) + " / " + num(T, 2);
    if (cache.clock !== c) { cache.clock = c; clockEl.textContent = c; }
    if (document.activeElement !== seek) seek.value = t;
    cursors.forEach(function (cu) {
      var x0 = +cu.getAttribute("data-x0"), x1 = +cu.getAttribute("data-x1"), x = fmt(x0 + (x1 - x0) * (T > 0 ? t / T : 0));
      put(cu, "cur" + cu.getAttribute("data-i"), "x1", x); put(cu, "cur" + cu.getAttribute("data-i"), "x2", x);
    });
    if (evList) {
      var cur = null;
      Array.prototype.forEach.call(evList.children, function (li) { if (+li.getAttribute("data-t") <= t + 1e-9) cur = li; });
      Array.prototype.forEach.call(evList.children, function (li) {
        var on = li === cur;
        if (li.hasAttribute("aria-current") !== on) { if (on) li.setAttribute("aria-current", "true"); else li.removeAttribute("aria-current"); }
      });
      if (cur && cache.evc !== cur) { cache.evc = cur; evList.scrollTop = Math.max(0, cur.offsetTop - evList.offsetTop - 40); }
    }
    document.dispatchEvent(new CustomEvent("brody:time", { detail: { t: t, playing: playing } }));
  }
  function label() { btnPlay.textContent = playing ? "\u275a\u275a Pause" : t >= T ? "\u21bb Restart" : "\u25b6 Play"; }
  function frame(now) {
    if (!playing) return;
    var dt = (now - last) / 1000;
    last = now;
    if (dt > 0.5) dt = 0.5;
    t += dt * speed;
    if (t >= T) { t = T; playing = false; label(); }
    render();
    if (playing) raf = requestAnimationFrame(frame);
  }
  function play() { if (t >= T) t = 0; playing = true; last = performance.now(); label(); cancelAnimationFrame(raf); raf = requestAnimationFrame(frame); }
  function pause() { playing = false; cancelAnimationFrame(raf); label(); render(); }
  function seekTo(v) { t = Math.max(0, Math.min(T, +v || 0)); label(); render(); }
  function setSpeed(s) {
    speed = s;
    $$("[data-speed]").forEach(function (b) { b.setAttribute("aria-pressed", +b.getAttribute("data-speed") === s ? "true" : "false"); });
  }
  function jump(dir) {
    var best = null;
    D.events.forEach(function (e) {
      if (dir > 0 && e[0] > t + 1e-6 && (best === null || e[0] < best)) best = e[0];
      if (dir < 0 && e[0] < t - 1e-6 && (best === null || e[0] > best)) best = e[0];
    });
    if (best !== null) seekTo(best);
  }
  function setMode(m) {
    mode = m;
    var b = $("[data-follow]");
    b.setAttribute("aria-pressed", m === "follow" ? "true" : "false");
    b.textContent = m === "follow" ? "From above: follows the body" : "From above: stays with the room";
    render();
  }
  seek.max = T;
  btnPlay.addEventListener("click", function () { if (playing) pause(); else play(); });
  $("[data-prev]").addEventListener("click", function () { jump(-1); });
  $("[data-next]").addEventListener("click", function () { jump(1); });
  $("[data-follow]").addEventListener("click", function () { setMode(mode === "follow" ? "room" : "follow"); });
  $$("[data-speed]").forEach(function (b) { b.addEventListener("click", function () { setSpeed(+b.getAttribute("data-speed")); }); });
  seek.addEventListener("input", function () { seekTo(seek.value); });
  function rowClick(ev) { var li = ev.target.closest("li[data-t]"); if (li) seekTo(parseFloat(li.getAttribute("data-t"))); }
  if (evList) {
    evList.addEventListener("click", rowClick);
    evList.addEventListener("keydown", function (ev) { if (ev.key === "Enter") rowClick(ev); });
  }
  document.addEventListener("keydown", function (ev) {
    if (ev.ctrlKey || ev.metaKey || ev.altKey || ev.defaultPrevented) return;
    var tag = ev.target && ev.target.tagName, k = ev.key;
    if (tag === "TEXTAREA" || tag === "SELECT" || (tag === "INPUT" && ev.target.type !== "range")) return;
    if (k === " " || k === "Spacebar") {
      if (tag === "BUTTON" || tag === "A" || tag === "SUMMARY") return;
      ev.preventDefault();
      if (playing) pause(); else play();
    } else if (k === "ArrowLeft" || k === "ArrowRight") {
      if (tag === "INPUT" && !ev.shiftKey) return;
      ev.preventDefault();
      var dir = k === "ArrowRight" ? 1 : -1;
      if (ev.shiftKey) jump(dir); else seekTo(t + 5 * dir);
    } else if (k >= "1" && k <= "5") {
      setSpeed(speeds[+k - 1]);
    } else if (k === "f" || k === "F") {
      setMode(mode === "follow" ? "room" : "follow");
    } else if (k === "Home") { seekTo(0); } else if (k === "End") { seekTo(T); }
  });

  bar.hidden = false;
  root.classList.add("live");
  var qt = /[?&]t=([0-9.]+)/.exec(location.search);
  if (/[?&]mode=room/.test(location.search)) mode = "room";
  if (qt) t = Math.max(0, Math.min(T, parseFloat(qt[1])));
  setMode(mode);
  label();

  window.brodyReplay = {
    words: words, eventText: eventText, isGroundEvent: isGroundEvent, ground: G,
    duration: T, frames: N, seek: seekTo, play: play, pause: pause, setSpeed: setSpeed, setMode: setMode,
    time: function () { return t; }, speed: function () { return speed; }, playing: function () { return playing; },
    mode: function () { return mode; },
    scene: function (view, tt, m) { return scene(view, frameIndex(tt), m || mode); },
    project: function (view, tt, m, p) { return makeView(view, frames[frameIndex(tt)], m || mode).xy(p); },
    room: function () { return room; },
    readings: function (tt) { return readings(tt, frameIndex(tt)); }
  };
})();
