/* 두 화면이 같이 쓰는 것: 이름표 · 색, 상태 받기(ST 폴링), 토스트, 지도, 모의 카메라 */
var UI = (function () {
  // 정의서 v4 3.3 로봇 상태 13개
  var STATE = {
    INIT: ["초기화", "idle"], IDLE: ["작업 대기", "idle"], CHARGING: ["충전", "charge"], TO_CHARGER: ["충전소 이동", "charge"],
    TO_STOP: ["상하차지 이동", "load"], DOCKING: ["정렬 · 도킹", "load"], LOAD_WAIT: ["상하차 대기", "wait"],
    TO_POINT: ["순찰 포인트 이동", "patrol"], INSPECTING: ["순찰 점검", "patrol"],
    TO_CALL: ["호출지 이동", "follow"], REGISTERING: ["대상 등록", "wait"], FOLLOWING: ["추종", "follow"], FOLLOW_WAIT: ["추종 대기", "wait"], FOLLOW_END: ["추종 끝 · 멈춤 확인", "wait"]
  };
  var TASK = { WAITING: "배정 대기", ASSIGNED: "배정 완료", IN_PROGRESS: "수행 중", COMPLETED: "완료", CANCELED: "취소", FAILED: "실패" };
  var TYPE = { load: "상하차", patrol: "순찰", follow: "추종" };
  // 추종 중 화면: 로봇이 보낸 follow_status 그대로 (FM 이 정하지 않음) · AI 마지막 답
  var FS = { FOLLOW: "따라가는 중", PURSUE: "사라진 곳으로 가는 중", SEARCH: "돌며 찾는 중" };
  var FS_WAIT = { lost: "추종자를 놓쳤어요", idle: "시작을 기다리는 중", stale: "명령이 끊겨 멈춤", stopped: "멈춤",
                  paused: "멈춤 (중단)", blocked: "길이 막혀 멈춤", depth: "위험 감지로 멈춤", "yield": "비켜 서는 중" };
  function followText(r) {
    var f = r && r.follow;
    if (!f || !f.state) return "추종 프로그램 응답 없음";
    if (f.state === "WAIT") return FS_WAIT[f.wait] || ("멈춤" + (f.wait ? " (" + f.wait + ")" : ""));
    return FS[f.state] || f.state;
  }
  function aiText(r) { return !r || r.ai_seen == null ? "" : r.ai_seen ? "AI: 추종자 보임" : "AI: 추종자 안 보임"; }
  var cfg = null, LOC = {};

  function $(s, r) { return (r || document).querySelector(s); }
  function $$(s, r) { return Array.prototype.slice.call((r || document).querySelectorAll(s)); }
  function h(tag, attrs, kids) {
    var e = document.createElement(tag);
    Object.keys(attrs || {}).forEach(function (k) {
      if (k === "class") e.className = attrs[k]; else if (k.slice(0, 2) === "on") e.addEventListener(k.slice(2), attrs[k]);
      else if (attrs[k] !== false && attrs[k] != null) e.setAttribute(k, attrs[k] === true ? "" : attrs[k]);
    });
    [].concat(kids == null ? [] : kids).forEach(function (c) { if (c != null && c !== false) e.appendChild(c.nodeType ? c : document.createTextNode(c)); });
    return e;
  }
  function toast(msg, kind) {
    var box = $("#toasts") || document.body.appendChild(h("div", { id: "toasts" }));
    var t = box.appendChild(h("div", { class: "toast " + (kind || "") }, msg));
    setTimeout(function () { t.classList.add("out"); setTimeout(function () { t.remove(); }, 300); }, 2600);
  }
  function hhmm(ts) { var d = new Date(ts * 1000); return d.toTimeString().slice(0, 5); }
  function locName(id) { return LOC[id] ? LOC[id].name : id; }
  function batt(b) { if (b == null) return h("span", { class: "batt" }, "–"); return h("span", { class: "batt " + (b <= 30 ? "low" : b < 50 ? "mid" : "") }, [h("span", { class: "track" }, h("i", { style: "width:" + b + "%" })), h("b", null, b + "%")]); }
  function stateChip(code) { var s = STATE[code] || [code, "idle"]; return h("span", { class: "chip st-" + s[1] }, s[0]); }

  // ---------- ST 폴링 (정의서 4.3, 0.5초) ----------
  function poll(onState) {
    var after = 0, fails = 0;
    function once() {
      API.get("/api/state?after=" + after).then(function (s) {
        fails = 0; after = s.last_seq; setConn(s.fm_ok); onState(s);
      }).catch(function (e) { if (++fails >= 3) setConn(false); }).then(function () { setTimeout(once, 500); });
    }
    once();
  }
  if (/[?&]shot/.test(location.search)) document.documentElement.classList.add("noanim");   // 캡처용: 움직임 끔
  function setConn(ok) {
    var c = $("#conn"); if (!c) return;
    c.className = "conn " + (ok ? "ok" : "bad"); c.textContent = ok ? "ONLINE" : "OFFLINE · 관제 서버 연결 끊김";
    document.body.classList.toggle("offline", !ok);
  }
  // 기본 지점 (지도마다 이름이 달라 설정에서 고름): load = 첫 선반 칸 · unload = 첫 재배지 노드 · call = 첫 호출 위치
  function defLoc(kind) {
    var L = (cfg && cfg.locations) || [], load = L.filter(function (l) { return l.uses.indexOf("load") >= 0; });
    var pick = kind === "call" ? L.filter(function (l) { return l.uses.indexOf("call") >= 0; })
      : kind === "unload" ? load.filter(function (l) { return /^F/.test(l.id); }).concat(load.slice(-1)) : load;
    return pick.length ? pick[0].id : "";
  }
  function loadConfig() { return API.get("/api/config").then(function (c) { cfg = c; c.locations.forEach(function (l) { LOC[l.id] = l; }); return c; }); }

  // ---------- 지도 (SVG, 단위 = 도면 mm. 서버 좌표 m 는 FARM.toMm 로 바꾼다) ----------
  var NS = "http://www.w3.org/2000/svg";
  function sv(tag, a, kids) { var e = document.createElementNS(NS, tag); Object.keys(a || {}).forEach(function (k) { e.setAttribute(k, a[k]); }); (kids || []).forEach(function (c) { e.appendChild(c); }); return e; }
  function txt(x, y, t, cls, extra) { var e = sv("text", Object.assign({ x: x, y: y, class: cls }, extra || {})); e.textContent = t; return e; }
  function P(x, y) { return FARM.toMm(x, y); }
  function drawFloor(svg) {
    var d = FARM.drawing, g = sv("g", { class: "floor" });
    g.appendChild(sv("rect", { x: 0, y: 0, width: d.size[0], height: d.size[1], class: "outer" }));
    if (d.image) g.appendChild(sv("image", { href: d.image, x: 0, y: 0, width: d.size[0], height: d.size[1], preserveAspectRatio: "none", class: "scan" }));   // 로봇이 딴 지도 그림
    (d.chargerStations || []).forEach(function (points) {
      g.appendChild(sv("polyline", { points: points.map(function (p) { return p.join(","); }).join(" "), class: "charger-station" }));
    });
    d.zones.forEach(function (z) { g.appendChild(sv("rect", { x: z.x, y: z.y, width: z.w, height: z.h, class: "zone" })); });
    d.beds.forEach(function (b) { g.appendChild(sv("rect", { x: b[0], y: b[1], width: b[2], height: b[3], rx: 12, class: "bed" })); });
    d.racks.forEach(function (b) { g.appendChild(sv("rect", { x: b[0], y: b[1], width: b[2], height: b[3], class: "rack" })); });
    d.posts.forEach(function (b) { g.appendChild(sv("rect", { x: b[0], y: b[1], width: b[2], height: b[3], class: "post" })); });
    d.dashed.forEach(function (l) { g.appendChild(sv("line", { x1: l[0][0], y1: l[0][1], x2: l[1][0], y2: l[1][1], class: "dash" })); });
    d.walls.forEach(function (l) { g.appendChild(sv("line", { x1: l[0][0], y1: l[0][1], x2: l[1][0], y2: l[1][1], class: "wall" })); });
    var c = d.charger || { cells: [] }; if (d.charger) g.appendChild(sv("rect", { x: c.x, y: c.y, width: c.w, height: c.h, class: "chg" }));
    c.cells.forEach(function (cell, i) {
      var nx = i < c.cells.length - 1 ? c.cells[i + 1][0] : c.x + c.w;
      if (i) g.appendChild(sv("line", { x1: cell[0], y1: c.y, x2: cell[0], y2: c.y + c.h, class: "chg-line" }));
      var cx = (cell[0] + nx) / 2;
      g.appendChild(cell[1].length > 2 ? txt(cx + 20, c.y + c.h / 2, cell[1], "chg-name", { transform: "rotate(-90 " + (cx + 20) + " " + (c.y + c.h / 2) + ")" }) : txt(cx, c.y + c.h - 30, cell[1], "chg-name"));
    });
    d.labels.forEach(function (l) { g.appendChild(txt(l.x, l.y, l.text, "area", l.v ? { transform: "rotate(-90 " + l.x + " " + l.y + ")" } : null)); });
    d.zones.forEach(function (z) { g.appendChild(txt(z.x + 244, z.y + z.h - 36, z.name, "zone-name")); });
    svg.appendChild(g);
  }
  function Map(container, opts) {
    opts = opts || {};
    var D = FARM.drawing.size, svg = sv("svg", { viewBox: "-40 -40 " + (D[0] + 80) + " " + (D[1] + 80), class: "map" });
    drawFloor(svg);
    if (opts.showGraph !== false) {
      var g = sv("g", { class: "edges" });
      FARM.edges.concat(FARM.oneway || []).forEach(function (e) { var a = P.apply(null, FARM.nodes[e[0]]), b = P.apply(null, FARM.nodes[e[1]]); g.appendChild(sv("line", { x1: a[0], y1: a[1], x2: b[0], y2: b[1] })); });
      svg.appendChild(g);
    }
    var locs = sv("g", { class: "locs" });
    cfg.locations.forEach(function (l) {
      var kind = l.uses[0]; if (kind === "patrol" && !opts.showPatrol) return;
      if (kind === "charger") {                          // 충전소 그림이 따로 없는 지도(로봇이 딴 지도): 자리마다 네모 + 번호
        if (!FARM.drawing.charger) { var q = P(l.x, l.y); locs.appendChild(sv("g", { class: "floor", transform: "translate(" + q[0] + "," + q[1] + ")" }, [sv("rect", { x: -70, y: -70, width: 140, height: 140, class: "chg" }), txt(0, 22, l.name.replace("충전소 ", ""), "chg-name")])); }
        return;
      }
      var p = P(l.x, l.y), mk = sv("g", { class: "loc " + kind, transform: "translate(" + p[0] + "," + p[1] + ")" });
      mk.appendChild(sv("circle", { r: kind === "patrol" ? 14 : 24 }));
      if (opts.onLoc && kind !== "patrol") { mk.classList.add("pick"); mk.addEventListener("click", function () { opts.onLoc(l); }); }
      if (opts.labels !== false) {
        if (/^AISLE_/.test(l.id)) mk.appendChild(txt(0, 0, l.name.replace("온실 ", ""), "vert", { transform: "translate(18,-44) rotate(-90)" }));   // 세로 통로는 세로 글씨
        else mk.appendChild(txt(36, 20, l.name.replace("온실 ", "").replace("창고 ", ""), ""));
      }
      locs.appendChild(mk);
    });
    svg.appendChild(locs);
    var inspectionPaths = sv("g", { class: "inspection-paths" });
    svg.appendChild(inspectionPaths);
    var marks = sv("g", { class: "marks" }), paths = sv("g", { class: "paths" }), waits = sv("g", { class: "waits" }), tags = sv("g", { class: "tags" }), drafts = sv("g", { class: "drafts" }), bots = sv("g", { class: "bots" });
    svg.appendChild(marks); svg.appendChild(paths); svg.appendChild(waits); svg.appendChild(tags); svg.appendChild(drafts); svg.appendChild(bots);
    container.appendChild(svg);
    var botEl = {};
    function update(robots, hl) {
      paths.innerHTML = ""; waits.innerHTML = "";
      robots.forEach(function (r) {
        if (r.x == null) { if (botEl[r.id]) { botEl[r.id].remove(); delete botEl[r.id]; } return; }      // 아직 위치를 모르는 로봇은 안 그린다
        var at = P(r.x, r.y);
        if (r.path && r.path.length) {
          var d = "M" + at[0] + " " + at[1] + r.path.map(function (q) { var pp = P(q[0], q[1]); return "L" + pp[0] + " " + pp[1]; }).join("");
          paths.appendChild(sv("path", { d: d, class: "route" + (hl === r.id ? " hl" : "") }));
        }
        var b = botEl[r.id];
        if (!b) {
          b = botEl[r.id] = sv("g", { class: "bot", "data-id": r.id });
          b.appendChild(sv("circle", { r: 78, class: "ring" })); b.appendChild(sv("circle", { r: 58, class: "body" }));
          b.appendChild(sv("path", { d: "M58 -22 L94 0 L58 22 Z", class: "nose" }));
          b.appendChild(txt(0, 24, String(r.id), ""));
          if (opts.onRobot) b.addEventListener("click", function () { opts.onRobot(r.id); });
          if (opts.onHover) { b.addEventListener("mouseenter", function () { opts.onHover(r.id); }); b.addEventListener("mouseleave", function () { opts.onHover(null); }); }
          bots.appendChild(b);
        }
        // 교통: 기다리면 빨간 글씨 "기다림 ← mate2", 교착이라 비켜 서는 중이면 "비켜 섬" (FM 의 wait · giving_way)
        var why = r.giving_way ? "비켜 섬" : r.wait ? "기다림 ← mate" + r.wait.by : null;
        if (why) {
          var wg = sv("g", { class: "waittag" + (r.giving_way ? " give" : ""), transform: "translate(" + at[0] + "," + (at[1] - 120) + ")" });
          var tt = txt(0, 0, why, ""); wg.appendChild(tt); waits.appendChild(wg);
        }
        var grp = (STATE[r.state] || ["", "idle"])[1];
        b.setAttribute("class", "bot g-" + grp + (r.online ? "" : " off") + (hl === r.id ? " hl" : "") + (opts.dim && opts.dim !== r.id ? " dim" : ""));
        b.setAttribute("transform", "translate(" + at[0] + "," + at[1] + ")");
        b.querySelector(".nose").setAttribute("transform", "rotate(" + (-r.yaw * 180 / Math.PI) + ")");
      });
    }
    function mark(list) {           // 이상 감지 지점 (!)
      marks.innerHTML = "";
      list.forEach(function (mm) {
        var l = LOC[mm.location_id]; if (!l) return; var p = P(l.x, l.y);
        var g = sv("g", { class: "anom", transform: "translate(" + (p[0] + 60) + "," + (p[1] - 60) + ")" });
        g.appendChild(sv("circle", { r: 46 })); g.appendChild(txt(0, 20, "!", "")); marks.appendChild(g);
      });
    }
    function focus(locId) {
      var l = LOC[locId]; if (!l) return; var p = P(l.x, l.y);
      var c = sv("circle", { cx: p[0], cy: p[1], r: 100, class: "ping" }); marks.appendChild(c);
      setTimeout(function () { c.remove(); }, 2400);
    }
    function inspection(list) {
      inspectionPaths.replaceChildren();
      list.forEach(function (lane) {
        var points = lane.points.map(function (q) { return P(q[0], q[1]); });
        inspectionPaths.appendChild(sv("polyline", { points: points.map(function (p) { return p.join(","); }).join(" "),
          class: lane.verified ? "inspection-edge" : "inspection-edge candidate" }));
        var a = points[0], b = points[points.length - 1], mid = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
        var angle = Math.atan2(b[1] - a[1], b[0] - a[0]) * 180 / Math.PI;
        inspectionPaths.appendChild(sv("path", { d: "M -55 -35 L 0 0 L -55 35",
          transform: "translate(" + mid.join(",") + ") rotate(" + angle + ")", class: "inspection-arrow" }));
      });
    }
    // 요청 중인 지점: 주황 네모 + 순번 + 상차/하차/호출
    function draft(list) {
      drafts.innerHTML = "";
      list.forEach(function (d) {
        var l = LOC[d.location_id]; if (!l) return; var p = P(l.x, l.y);
        var g = sv("g", { class: "draft", transform: "translate(" + p[0] + "," + p[1] + ")" });
        g.appendChild(sv("rect", { x: -52, y: -52, width: 104, height: 104 }));
        g.appendChild(txt(0, 24, String(d.n), "dn"));
        g.appendChild(txt(0, 120, d.label, "dl"));
        drafts.appendChild(g);
      });
    }
    // 진행 중 작업의 목적지: 검은 꼬리표 "#1021"
    function targets(list) {
      tags.innerHTML = "";
      list.forEach(function (d) {
        var l = LOC[d.location_id]; if (!l) return; var p = P(l.x, l.y);
        var g = sv("g", { class: "tag" + (d.hl ? " hl" : ""), transform: "translate(" + p[0] + "," + p[1] + ")" });
        g.appendChild(sv("line", { x1: 0, y1: 0, x2: 0, y2: -150 }));
        g.appendChild(sv("rect", { x: 0, y: -230, width: 34 * d.text.length + 40, height: 84 }));
        g.appendChild(txt(20, -170, d.text, ""));
        tags.appendChild(g);
      });
    }
    return { update: update, mark: mark, focus: focus, inspection: inspection, draft: draft, targets: targets, svg: svg };
  }

  // ---------- 모의 카메라 (CM) — 서버 모드에서는 <img src="/camera/..."> ----------
  function camera(el, kind, id, label) {
    var url = API.cameraUrl(kind, id);
    if (url) { el.appendChild(h("img", { src: url, alt: label })); return { stop: function () { el.innerHTML = ""; } }; }
    var cv = el.appendChild(h("canvas", { width: 640, height: 480 })), ctx = cv.getContext("2d"), on = true, f = 0;
    (function draw() {
      if (!on) return; f++;
      var g = ctx.createLinearGradient(0, 0, 0, 480); g.addColorStop(0, kind === "cctv" ? "#cfd8d3" : "#dbe7df"); g.addColorStop(1, "#8fa597");
      ctx.fillStyle = g; ctx.fillRect(0, 0, 640, 480);
      ctx.fillStyle = "#5f8a68";
      for (var i = 0; i < 6; i++) { var x = ((i * 130 - f * (kind === "cctv" ? 0 : 1.2)) % 780 + 780) % 780 - 70; ctx.fillRect(x, 250 - i % 2 * 20, 60, 230); }
      ctx.fillStyle = "rgba(0,0,0,.55)"; ctx.fillRect(0, 0, 640, 34);
      ctx.fillStyle = "#fff"; ctx.font = "20px sans-serif"; ctx.fillText(label + "  (모의)", 12, 24);
      ctx.fillText(new Date().toLocaleTimeString("ko-KR"), 500, 24);
      setTimeout(function () { requestAnimationFrame(draw); }, 100);    // 10fps (정의서 6장)
    })();
    return { stop: function () { on = false; el.innerHTML = ""; } };
  }

  function logoSvg() { var s = document.createElementNS(NS, "svg"); s.setAttribute("viewBox", "0 0 24 24"); s.innerHTML = '<path d="M12 21c-4-3-7-6-7-10a7 7 0 0 1 14 0c0 4-3 7-7 10z" fill="none" stroke="currentColor" stroke-width="2"/><path d="M12 8v6M9 11h6" stroke="currentColor" stroke-width="2"/>'; return s; }

  return { followText: followText, aiText: aiText, defLoc: defLoc, STATE: STATE, TASK: TASK, TYPE: TYPE, $: $, $$: $$, h: h, toast: toast, hhmm: hhmm, locName: locName, batt: batt, stateChip: stateChip,
    poll: poll, loadConfig: loadConfig, Map: Map, camera: camera, cfg: function () { return cfg; }, LOC: LOC, logo: logoSvg };
})();
