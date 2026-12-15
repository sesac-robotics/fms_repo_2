/* 관리자 화면: 관제 · 작업 · 카메라 · 농장 장치 · 로그 · 계정
   받기 = ST(0.5초) 하나, 보내기 = TK · TC · SD · FL · FA, 조회 = CF(처음) · LQ · UL, 계정 = UA · UM */
(function () {
  var $ = UI.$, h = UI.h;
  var S = { robots: [], tasks: [], queue: [], farm: [] }, tab = "watch", sel = null, hover = null;
  var map, cards = {}, alerts = [], cams = {}, first = true;

  function start() {
    var me = API.me();
    var demo = !me && API.mode === "mock" && /[?&]demo/.test(location.search);
    (demo ? API.adminLogin("관리자", "farm-2026") : me ? Promise.resolve(me) : API.get("/me")).then(function (u) {
      if (u.role !== "admin") { location.href = "index.html" + API.suffix + "#admin"; return; }
      $("#me").textContent = u.nick_name;
      $("#mode").hidden = API.mode !== "mock";
      $("#logo").appendChild(UI.logo());
      return UI.loadConfig().then(build);
    }).catch(function () { location.href = "index.html" + API.suffix + "#admin"; });
  }

  function build() {
    map = UI.Map($("#map"), {
      onRobot: function (id) { select(id); },
      onHover: function (id) { hover = id; paintWatch(); },
      onLoc: pickLoc,
      onMapClick: pickPoint
    });
    S.robots = [];
    UI.cfg().robots.forEach(function (r) { cards[r.id] = robotCard(r); $("#robots").appendChild(cards[r.id].el); });
    reqStops = defStops(); reqCall = defCall();
    buildRequest(); buildCams(); buildLogFilters(); buildAcct();
    UI.$$("#tabs button").forEach(function (b) { b.addEventListener("click", function () { show(b.dataset.tab); }); });
    $("#logout").addEventListener("click", function () { API.logout().then(function () { location.href = "index.html" + API.suffix + "#admin"; }); });
    setInterval(function () { $("#clock").textContent = new Date().toLocaleTimeString("ko-KR", { hour: "2-digit", minute: "2-digit", hour12: false }); }, 1000);
    var want = (location.hash.match(/tab=(\w+)/) || [])[1]; if (want) show(want);
    // 모의 모드 캡처용: ?demo=draft (지도에서 지점 2개 고른 상태), ?demo=queue (작업 5개 요청 → 1개는 대기)
    var d = API.mode === "mock" && (location.search.match(/demo=(\w+)/) || [])[1];
    var lLocs = locsFor("load"), cLocs = locsFor("call");
    if (d === "draft" && lLocs.length >= 2) { pickLoc(lLocs[0]); pickLoc(lLocs[1]); }
    if (d === "queue" && lLocs.length >= 2 && cLocs.length >= 1) [
      { type: "load", stops: [{ location_id: lLocs[0].id, kind: "load" }, { location_id: lLocs[1].id, kind: "unload" }] },
      { type: "follow", location_id: cLocs[0].id }, { type: "patrol", route_id: (UI.cfg().routes[0] || { id: "ALL" }).id },
      { type: "load", stops: [{ location_id: lLocs[lLocs.length - 1].id, kind: "load" }, { location_id: lLocs[0].id, kind: "unload" }] },
      { type: "follow", location_id: cLocs[cLocs.length - 1].id }].forEach(function (b) { API.post("/api/tasks", b); });
    UI.poll(onState);
  }
  function show(t) {
    tab = t;
    UI.$$("#tabs button").forEach(function (b) { b.classList.toggle("on", b.dataset.tab === t); });
    UI.$$("[data-view]").forEach(function (v) { v.hidden = v.dataset.view !== t; });
    if (t === "log") loadLogs(true);
    if (t === "acct") loadUsers();
    if (t === "acct" && API.mode === "mock" && /newuser/.test(location.search))     // 캡처용
      API.post("/users", { nick_name: "박온실", birth: "010923" }).then(function () { loadUsers(); });
    paint();
  }

  // ---------- ST 받기 ----------
  function onState(s) {
    S = s;
    s.events.forEach(function (e) {
      if (e.kind === "ANOMALY") return;                                  // 이상 감지는 순찰 보고서에서만
      alerts.unshift(e); if (alerts.length > 80) alerts.pop();
      if (!first && e.kind === "ALERT") UI.toast(who(e), e.data && ["online", "recovered"].indexOf(e.data.reason) < 0 ? "bad" : "");
    });
    paint(s.events.length); first = false;
  }
  // 알림 앞에 로봇 번호: "2번 상하차 대기"
  function who(e) { return API.mode === "server" && e.robot_id ? e.robot_id + "번 " + e.text.replace("로봇 " + e.robot_id + "번 ", "") : e.text; }
  function paint(newCount) {
    if (tab === "watch") paintWatch(newCount);
    if (tab === "farm") paintFarm();
  }
  function taskOf(id) { return S.tasks.find(function (t) { return t.id === id; }); }
  function callLabel(t) {
    if (t.requested_xy) {
      var xy = "(" + t.requested_xy[0].toFixed(2) + ", " + t.requested_xy[1].toFixed(2) + ")";
      if (t.stop_mode === "GRAPH_WAIT") {
        var st = t.actual_xy || t.planned_xy;
        return "자유 호출 " + xy + " → 그래프 대기" + (st ? " (" + st[0].toFixed(2) + ", " + st[1].toFixed(2) + ")" : "");
      }
      return "자유 호출 " + xy;
    }
    return UI.locName(t.location_id);
  }
  function taskPlace(t) {
    return t.type === "load" ? UI.locName(t.stops[t.current].location_id) : t.type === "patrol" ? (t.current + 1) + "/" + t.points.length + " 포인트" : callLabel(t);
  }
  function taskLine(t) {
    if (!t) return "—";
    var where = t.type === "load" ? UI.locName(t.stops[t.current].location_id) : t.type === "patrol" ? (t.current + 1) + " / " + t.points.length + " 포인트" : callLabel(t);
    return "#" + t.id + " " + UI.TYPE[t.type] + " · " + where;
  }

  // ---------- 관제 ----------
  function robotCard(cfgR) {           // 표 한 줄: ID · 상태 · BAT · 작업 · 통신
    var el = h("div", { class: "rrow" }), open = false, cam = null;
    var cId = h("span", { class: "c-id" }, cfgR.name), cSt = h("span", { class: "c-st" }), cBat = h("span", { class: "c-bat num" }), cTask = h("span", { class: "c-task" }), cNet = h("span", { class: "c-net" });
    var det = h("dl", { class: "rdetail", hidden: true }), camBox = h("div", { class: "cam", hidden: true });
    var camBtn = h("button", { class: "btn sm", onclick: function (ev) {
      ev.stopPropagation();
      if (cam) { cam.stop(); cam = null; camBox.hidden = true; camBtn.textContent = "카메라 켜기"; }
      else { camBox.hidden = false; cam = UI.camera(camBox, "robot", cfgR.id, cfgR.name); camBtn.textContent = "카메라 끄기"; }
    } }, "카메라 켜기");
    el.appendChild(h("div", { class: "rline" }, [cId, cSt, cBat, cTask, cNet]));
    el.appendChild(det);
    el.addEventListener("click", function () { select(sel === cfgR.id ? null : cfgR.id); });
    el.addEventListener("mouseenter", function () { hover = cfgR.id; paintWatch(); });
    el.addEventListener("mouseleave", function () { hover = null; paintWatch(); });
    return { el: el, update: function (r) {
      var t = taskOf(r.task_id);
      var stInfo = UI.STATE[r.state] || [r.state, "idle"], grp = stInfo[1];
      cSt.textContent = stInfo[0] + (r.aisle_pass && r.aisle_pass.phase === "OFFERED" ? " · 025 허가대기" : r.scan_wait ? " · 라이다정지" : r.giving_way ? " · 비켜 섬" : r.wait ? " · 기다림" : "");
      cBat.textContent = r.battery == null ? "–" : r.battery; cBat.classList.toggle("low", r.battery != null && r.battery <= 30);
      cTask.textContent = t ? "#" + t.id + " " + UI.TYPE[t.type] : "—";
      cNet.textContent = r.online ? "" : "끊김";
      el.classList.toggle("off", !r.online); el.classList.toggle("turn", (grp === "wait" || (r.aisle_pass && r.aisle_pass.phase === "OFFERED")) && r.online);
      el.classList.toggle("hl", sel === r.id || hover === r.id);
      open = sel === r.id; det.hidden = !open;
      if (open) {
        det.innerHTML = "";
        var resZones = r.reserved && r.reserved.zones && r.reserved.zones.length ? r.reserved.zones.join(", ") : "없음";
        var waitWhy = (r.aisle_pass && r.aisle_pass.text) || r.scan_wait || (r.wait && r.wait.reason) || (t && t.graph_wait_reason) || "—";
        [["형상", r.profile || cfgR.profile || "—"],
         ["상태", stInfo[0] + (r.charging ? " (충전 중)" : "")],
         ["위치", r.x == null ? "모름" : "x " + r.x.toFixed(3) + " m, y " + r.y.toFixed(3) + " m"],
         ["예약 구역", resZones],
         ["대기 사유", waitWhy],
         ["작업", t ? "#" + t.id + " " + UI.TYPE[t.type] + ", " + taskPlace(t) : "없음"],
         ["요청자", t ? t.user_name : "—"],
         ["진행", t ? UI.TASK[t.status] : "—"]].forEach(function (p) { det.appendChild(h("dt", null, p[0])); det.appendChild(h("dd", null, p[1])); });
        if (API.mode === "server" && r.state === "TO_CHARGER") {
          var stopReturn = h("button", { class: "btn sm danger", disabled: r.canceling, onclick: function (e) {
            e.stopPropagation(); act("/api/robots/" + r.id + "/stop_return", {}, "복귀 정지 요청");
          } }, r.canceling ? "정지 중" : "복귀 정지");
          det.appendChild(h("dt", null, "복귀")); det.appendChild(h("dd", null, stopReturn));
        }
        det.appendChild(h("dt", null, "카메라")); det.appendChild(h("dd", null, camBtn)); det.appendChild(camBox);
      } else if (cam) { cam.stop(); cam = null; camBox.hidden = true; camBtn.textContent = "카메라 켜기"; }
    } };
  }
  function select(id) { sel = id; paintWatch(); }
  function paintWatch(newCount) {
    if (!map) return;
    map.update(S.robots, hover || sel);
    S.robots.forEach(function (r) { cards[r.id] && cards[r.id].update(r); });
    var hl = hover || sel;
    map.targets(S.tasks.filter(function (t) { return t.robot_id && !t.finished_at; }).map(function (t) {
      var r = S.robots.find(function (x) { return x.id === t.robot_id; });
      if (t.type === "load") return { location_id: t.stops[t.current].location_id, text: "#" + t.id, hl: hl === t.robot_id };
      if (t.type === "patrol") return { location_id: t.points[t.current], text: "#" + t.id, hl: hl === t.robot_id };
      if (r && (r.state === "TO_CALL" || r.state === "GRAPH_WAIT")) {
        if (t.requested_xy) {
          var tg = t.planned_xy || t.requested_xy;
          return { x: tg[0], y: tg[1], text: "#" + t.id + (t.stop_mode === "GRAPH_WAIT" ? " 대기" : ""), hl: hl === t.robot_id };
        }
        return t.location_id && { location_id: t.location_id, text: "#" + t.id, hl: hl === t.robot_id };
      }
      return null;
    }).filter(Boolean));
    map.draft(draftMarks());
    paintQueue();
    var ul = $("#alerts"); ul.innerHTML = "";
    alerts.slice(0, 40).forEach(function (e, i) {
      var li = h("li", { class: "k-" + e.kind + (i < (newCount || 0) ? " new" : "") }, [h("time", null, UI.hhmm(e.ts)), h("span", null, who(e))]);
      if (isPatrolDone(e)) li.appendChild(h("button", { class: "btn sm rep", onclick: function (ev) { ev.stopPropagation(); openReport(e.task_id); } }, "보고서"));
      if (e.robot_id) li.addEventListener("click", function () { select(e.robot_id); });
      ul.appendChild(li);
    });
    $("#alertcnt").textContent = alerts.length ? alerts.length + "건" : "";
    if (!alerts.length) ul.appendChild(h("li", { class: "muted" }, "알림 없음"));
  }

  // ---------- 작업 요청 [TK] — 등록 지점 및 지도 자유 좌표 클릭 지원 ----------
  function locsFor(use) { return (UI.cfg() ? UI.cfg().locations : []).filter(function (l) { return l.uses.indexOf(use) >= 0; }); }
  function defStops() {
    var ls = locsFor("load");
    if (!ls.length) return [];
    return [{ location_id: ls[0].id, kind: "load" }, { location_id: (ls[1] || ls[0]).id, kind: "unload" }];
  }
  function defCall() { var cs = locsFor("call"); return cs.length ? cs[0].id : ""; }
  var reqType = "load", reqStops = [], reqCall = "", reqCallXY = null, reqRobotId = "", reqReplace = false, mapPicked = false;
  function locOk(l) { return l.uses.indexOf(reqType === "load" ? "load" : "call") >= 0; }
  function pickLoc(l) {                         // 지도에서 등록 지점 마커를 누르면
    if (!l || reqType === "patrol") return;
    if (!locOk(l)) return UI.toast(l.name + "은(는) " + (reqType === "load" ? "상하차 지점이" : "호출 위치가") + " 아닙니다", "bad");
    if (reqType === "load") {
      if (!mapPicked) { reqStops = []; mapPicked = true; }
      reqStops.push({ location_id: l.id, kind: reqStops.length ? "unload" : "load" });
    } else { reqCall = l.id; reqCallXY = null; }
    buildRequest(); paintWatch();
  }
  function pickPoint(x, y) {                    // 지도 바닥의 임의 좌표를 누르면 자유 좌표 호출로 설정
    if (reqType !== "follow") return;
    reqCallXY = [x, y];
    buildRequest(); paintWatch();
  }
  function draftMarks() {
    if (reqType === "load") return reqStops.map(function (s, i) { return { location_id: s.location_id, n: i + 1, label: s.kind === "load" ? "상차" : "하차" }; });
    if (reqType === "follow") {
      if (reqCallXY) return [{ x: reqCallXY[0], y: reqCallXY[1], n: "★", label: "호출(" + reqCallXY[0].toFixed(2) + "," + reqCallXY[1].toFixed(2) + ")" }];
      if (reqCall) return [{ location_id: reqCall, n: "★", label: "호출" }];
    }
    return [];
  }
  function buildRequest() {
    var box = $("#req"); box.innerHTML = "";
    box.appendChild(h("div", { class: "seg" }, [["load", "상하차"], ["follow", "로봇 호출"], ["patrol", "순찰"]].map(function (p) {
      return h("button", { class: reqType === p[0] ? "on" : "", onclick: function () { reqType = p[0]; buildRequest(); paintWatch(); } }, p[1]);
    })));
    var locs = UI.cfg().locations.filter(locOk);
    if (reqType === "load") {
      if (!reqStops.length) box.appendChild(h("div", { class: "hint" }, "[+ 지점 추가] 또는 지도에서 지점을 누르세요."));
      reqStops.forEach(function (s, i) {
        var sel = h("select", { onchange: function () { s.location_id = sel.value; paintWatch(); } }, locs.map(function (l) { return h("option", { value: l.id, selected: l.id === s.location_id }, l.name); }));
        var kind = h("div", { class: "kind" }, [["load", "상차"], ["unload", "하차"]].map(function (k) { return h("button", { class: s.kind === k[0] ? "on" : "", onclick: function () { s.kind = k[0]; buildRequest(); paintWatch(); } }, k[1]); }));
        box.appendChild(h("div", { class: "stoprow" }, [h("span", { class: "n" }, String(i + 1)), sel, kind,
          h("button", { class: "btn sm", title: "빼기", onclick: function () { reqStops.splice(i, 1); buildRequest(); paintWatch(); } }, "×")]));
      });
      box.appendChild(h("button", { class: "btn", onclick: function () {
        var nextLoc = locs[reqStops.length % Math.max(1, locs.length)];
        if (nextLoc) reqStops.push({ location_id: nextLoc.id, kind: reqStops.length ? "unload" : "load" });
        buildRequest(); paintWatch();
      } }, "+ 지점 추가"));
      box.appendChild(h("div", { class: "tip" }, "지도에서 지점을 눌러도 순서대로 들어갑니다"));
    } else if (reqType === "follow") {
      if (!reqCall && !reqCallXY && locs.length) reqCall = locs[0].id;
      var opts = [h("option", { value: "__xy__", selected: !!reqCallXY }, reqCallXY ? "지도 클릭 (" + reqCallXY[0].toFixed(3) + ", " + reqCallXY[1].toFixed(3) + ")" : "지도에서 자유 좌표 클릭...")].concat(
        locs.map(function (l) { return h("option", { value: l.id, selected: !reqCallXY && l.id === reqCall }, l.name); })
      );
      var s2 = h("select", { onchange: function () { if (s2.value !== "__xy__") { reqCall = s2.value; reqCallXY = null; buildRequest(); paintWatch(); } } }, opts);
      var rSel = h("select", { onchange: function () { reqRobotId = rSel.value; } },
        [h("option", { value: "", selected: !reqRobotId }, "자동 배정")].concat(UI.cfg().robots.map(function (rb) {
          return h("option", { value: String(rb.id), selected: String(rb.id) === String(reqRobotId) }, rb.name + (rb.profile ? " (" + rb.profile + ")" : ""));
        }))
      );
      box.appendChild(h("div", { class: "stoprow" }, [h("span", { class: "n" }, "★"), s2]));
      box.appendChild(h("div", { class: "stoprow" }, [h("span", { class: "n" }, "R"), rSel]));
      var repChk = h("input", { type: "checkbox", checked: reqReplace, onchange: function () { reqReplace = repChk.checked; } });
      box.appendChild(h("label", { class: "tip", style: "display:flex;align-items:center;gap:6px;cursor:pointer" }, [repChk, "실행 중인 호출을 새 호출로 대체"]));
      box.appendChild(h("div", { class: "tip" }, "지도의 임의 위치(연결선 30cm 이내)나 마커를 클릭하면 해당 좌표로 호출합니다"));
    } else {
      var rt = UI.cfg().routes[0] || { id: "ALL", points: [] };
      box.appendChild(h("div", { class: "hint" }, (rt.name || "전체 순찰 경로") + ", 포인트 " + rt.points.length + "곳"));
    }
    var ready = reqType === "patrol" || (reqType === "load" ? reqStops.length > 0 : !!(reqCallXY || reqCall));
    box.appendChild(h("div", { class: "reqbtns" }, [
      reqType !== "patrol" ? h("button", { class: "btn", onclick: function () { reqStops = defStops(); reqCall = defCall(); reqCallXY = null; reqRobotId = ""; reqReplace = false; mapPicked = false; buildRequest(); paintWatch(); } }, "처음대로") : null,
      h("button", { class: "btn primary", disabled: !ready, onclick: sendTask }, "요청")]));
  }
  function sendTask() {
    var body;
    if (reqType === "load") {
      body = { type: "load", stops: reqStops.map(function (s) { return { location_id: s.location_id, kind: s.kind }; }) };
    } else if (reqType === "follow") {
      body = reqCallXY ? { type: "follow", x: reqCallXY[0], y: reqCallXY[1] } : { type: "follow", location_id: reqCall };
      if (reqRobotId) body.robot_id = +reqRobotId;
      if (reqReplace) body.replace = true;
    } else {
      body = { type: "patrol", route_id: (UI.cfg().routes[0] || { id: "ALL" }).id };
    }
    API.post("/api/tasks", body).then(function (t) {     // [TK]
      var extra = t.stop_mode === "GRAPH_WAIT" ? " · 그래프 대기 예정" : "";
      UI.toast("#" + t.id + " " + UI.TYPE[t.type] + " — " + (t.robot_id ? "mate" + t.robot_id + " 배정" : "배정 대기") + extra, "ok");
      reqStops = defStops(); reqCall = defCall(); reqCallXY = null; mapPicked = false; buildRequest(); paintWatch();
    }).catch(function (e) { UI.toast(e.message, "bad"); });
  }
  function act(p, body, okMsg) { API.post(p, body).then(function () { UI.toast(okMsg, "ok"); }).catch(function (e) { UI.toast(e.message, "bad"); }); }

  // ---------- 작업 큐: 진행 중 · 배정 대기 · 최근 끝남 ----------
  function where(t) {
    if (t.type === "load") return UI.locName(t.stops[t.current].location_id) + " (" + (t.current + 1) + "/" + t.stops.length + ")";
    if (t.type === "patrol") return "포인트 " + (t.current + 1) + "/" + t.points.length + (t.anomalies ? ", 이상 " + t.anomalies : "");
    var base = callLabel(t);
    if (t.stop_mode === "GRAPH_WAIT" && t.click_distance_m != null) base += " · 클릭까지 " + Math.round(t.click_distance_m * 100) + "cm";
    return base + (t.wait_reason === "paused" ? ", 중단됨" : t.wait_reason === "lost" ? ", 찾는 중" : t.wait_reason === "canceling" ? ", 정지 중" : t.wait_reason === "handoff" ? ", 경로 전환 대기" : "");
  }
  function paintQueue() {
    var running = S.tasks.filter(function (t) { return t.status === "ASSIGNED" || t.status === "IN_PROGRESS"; });
    var waiting = S.queue.map(function (id) { return taskOf(id); }).filter(Boolean);
    var done = S.tasks.filter(function (t) { return t.finished_at; }).sort(function (a, b) { return b.finished_at - a.finished_at; }).slice(0, 4);
    $("#qsum").textContent = "진행 " + running.length + " · 대기 " + waiting.length;
    var rows = [];
    running.forEach(function (t) {
      var r = S.robots.find(function (x) { return x.id === t.robot_id; }), btns = [];
      var stInfo = r ? (UI.STATE[r.state] || [r.state, "idle"]) : ["", "idle"];
      var turn = r && (stInfo[1] === "wait" || (r.aisle_pass && r.aisle_pass.phase === "OFFERED"));
      if (r && r.aisle_pass && r.aisle_pass.phase === "OFFERED") {
        btns.push(h("button", { class: "btn sm primary", onclick: function (e) { e.stopPropagation(); act("/api/robots/" + r.id + "/aisle_pass", { action: "approve", token: r.aisle_pass.token }, "025 좁은길 비켜 가기 시작"); } }, "025 비켜 가기"));
      }
      if (t.type === "load" && r && r.state === "LOAD_WAIT") btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/stop_done", { robot_no: r.id }, "대신 완료"); } }, "대신 완료"));  // [SD]
      if (t.type === "follow" && r) {
        if (r.state === "FOLLOWING" || (r.state === "FOLLOW_WAIT" && t.wait_reason === "lost")) btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/follow", { action: "pause" }, "추종 중단"); } }, "중단"));
        if (r.state === "FOLLOW_WAIT" && t.wait_reason === "paused") btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/follow", { action: "resume" }, "추종 재개"); } }, "재개"));
        if (r.state === "FOLLOWING" || r.state === "FOLLOW_WAIT" || r.state === "REGISTERING" || r.state === "GRAPH_WAIT") {
          btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/follow", { action: "done" }, "호출/추종 완료"); } }, "완료"));
        }
      }
      if (API.mode === "server" && r && !r.canceling && t.wait_reason !== "handoff" && ["TO_CALL", "TO_STOP", "TO_POINT"].indexOf(r.state) >= 0) {
        btns.push(h("button", { class: "btn sm", onclick: function (e) {
          e.stopPropagation(); act("/api/tasks/" + t.id + "/stop", { return_home: true }, "충전소 복귀 요청");
        } }, "복귀 전환"));
      }
      btns.push(h("button", { class: "btn sm danger", disabled: !!(r && r.canceling), onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/stop", { return_home: false }, "실행 중 정지 요청"); } }, r && r.canceling ? "정지 중" : "정지"));  // [TS]
      var row = h("div", { class: "qrow" + (turn ? " turn" : "") + ((hover || sel) === t.robot_id ? " hl" : "") }, [
        h("span", { class: "qid num" }, "#" + t.id),
        h("div", { class: "qmain" }, [h("div", { class: "q1" }, [h("b", null, UI.TYPE[t.type]), " " + t.user_name]),
          h("div", { class: "q2" }, [h("b", null, r ? "mate" + r.id : ""), " " + stInfo[0] + (r && r.scan_wait ? " (" + r.scan_wait + ")" : "") + " · " + where(t)])]),
        h("div", { class: "qact" }, btns)]);
      row.addEventListener("click", function () { select(sel === t.robot_id ? null : t.robot_id); });
      rows.push(row);
    });
    waiting.forEach(function (t, i) {
      rows.push(h("div", { class: "qrow wait" }, [h("span", { class: "qid num" }, "#" + t.id),
        h("div", { class: "qmain" }, [h("div", { class: "q1" }, [h("b", null, UI.TYPE[t.type]), " " + t.user_name]), h("div", { class: "q2" }, "배정 대기 " + (i + 1) + "번째 · " + UI.hhmm(t.requested_at) + " 요청")]),
        h("div", { class: "qact" }, h("button", { class: "btn sm danger", onclick: function () { API.del("/api/tasks/" + t.id).then(function () { UI.toast("취소했습니다", "ok"); }).catch(function (e) { UI.toast(e.message, "bad"); }); } }, "취소"))]));  // [TC]
    });
    done.forEach(function (t) {
      rows.push(h("div", { class: "qrow done" }, [h("span", { class: "qid num" }, "#" + t.id),
        h("div", { class: "qmain" }, [h("div", { class: "q1" }, [h("b", null, UI.TYPE[t.type]), " " + t.user_name]), h("div", { class: "q2" }, UI.TASK[t.status] + " " + UI.hhmm(t.finished_at) + (t.robot_id ? " · mate" + t.robot_id : ""))]), h("div", { class: "qact" })]));
    });
    $("#queue").replaceChildren.apply($("#queue"), rows.length ? rows : [h("div", { class: "empty" }, "작업 없음. 왼쪽에서 요청하세요.")]);
  }

  // ---------- 카메라 [CM] ----------
  function buildCams() {
    var box = $("#cams"), c = UI.cfg();
    c.robots.map(function (r) { return ["robot", r.id, r.name]; }).concat(c.cctvs.map(function (x) { return ["cctv", x.id, "CCTV " + x.name]; })).forEach(function (p) {
      var key = p[0] + p[1], body = h("div", { class: "cam" }, h("span", { class: "offmsg" }, "꺼짐"));
      var btn = h("button", { class: "btn sm" }, "켜기");
      var tile = h("div", { class: "panel camtile" }, [h("div", { class: "ph" }, [h("span", null, p[2]), btn]), body]);
      btn.addEventListener("click", function () {
        if (cams[key]) { cams[key].stop(); delete cams[key]; body.replaceChildren(h("span", { class: "offmsg" }, "꺼짐")); btn.textContent = "켜기"; tile.classList.remove("big"); }
        else { body.innerHTML = ""; cams[key] = UI.camera(body, p[0], p[1], p[2]); btn.textContent = "끄기"; }
      });
      body.addEventListener("click", function () { if (cams[key]) tile.classList.toggle("big"); });
      box.appendChild(tile);
    });
    if (API.mode === "mock" && /camon/.test(location.search)) UI.$$("#cams .ph .btn").slice(0, 3).forEach(function (b) { b.click(); });   // 캡처용
  }

  // ---------- 농장 장치 [FA] ----------
  var farmEls = {};
  function paintFarm() {
    var box = $("#farms");
    S.farm.forEach(function (f) {
      var name = (UI.cfg().farms.find(function (x) { return x.id === f.id; }) || {}).name || "장치 " + f.id;
      var e = farmEls[f.id];
      if (!e) {
        e = farmEls[f.id] = {};
        e.temp = h("b"); e.hum = h("b"); e.dot = h("span", { class: "dot" });
        e.sw = h("button", { class: "switch", onclick: function () { send(f.id, "light", e.sw.classList.contains("on") ? 0 : 1); } });
        e.s1 = h("input", { type: "range", min: 0, max: 180, step: 5 }); e.v1 = h("span", { class: "num" });
        e.s2 = h("input", { type: "range", min: 0, max: 180, step: 5 }); e.v2 = h("span", { class: "num" });
        e.s1.addEventListener("change", function () { send(f.id, "servo1", +e.s1.value); }); e.s1.addEventListener("input", function () { e.v1.textContent = e.s1.value + "°"; e.busy1 = 1; });
        e.s2.addEventListener("change", function () { send(f.id, "servo2", +e.s2.value); }); e.s2.addEventListener("input", function () { e.v2.textContent = e.s2.value + "°"; e.busy2 = 1; });
        box.appendChild(e.el = h("div", { class: "panel farm" }, [h("div", { class: "ph" }, [h("span", null, name), h("span", { class: "sp" }), e.dot]),
          h("div", { class: "body" }, [h("div", { class: "big" }, [h("div", null, [e.temp, h("span", null, "온도")]), h("div", null, [e.hum, h("span", null, "습도")])]),
            h("div", { class: "line" }, [h("label", null, "조명"), e.sw]),
            h("div", { class: "line" }, [h("label", null, "서보 1"), e.s1, e.v1]),
            h("div", { class: "line" }, [h("label", null, "서보 2"), e.s2, e.v2])])]));
      }
      e.temp.textContent = f.temp_c.toFixed(1) + "°C"; e.hum.textContent = f.humidity + "%";
      e.dot.className = "dot" + (f.online ? "" : " off");
      e.sw.classList.toggle("on", f.light_on);
      if (!e.busy1) { e.s1.value = f.servo1_deg; e.v1.textContent = f.servo1_deg + "°"; }
      if (!e.busy2) { e.s2.value = f.servo2_deg; e.v2.textContent = f.servo2_deg + "°"; }
      function send(id, target, value) {
        API.post("/api/farm/" + id + "/control", { target: target, value: value }).then(function () { e.busy1 = e.busy2 = 0; UI.toast("보냈습니다", "ok"); }).catch(function (er) { UI.toast(er.message, "bad"); });
      }
    });
  }

  // ---------- 로그 [LQ] ----------
  var EVT = ["주행 기록", "좁은길 비켜 가기 허가", "좁은길 비켜 가기 재합류", "도킹 완료", "상하차 완료", "순찰 시작", "순찰 완료", "추종 등록", "추종자 놓침", "추종자 찾음", "추종 중단", "추종 재개", "추종 종료", "충전 시작", "충전 완료"];
  var F = {}, nextBefore = null, logRows = [];
  var HIDE = { "점검 완료": 1, "이상 감지": 1 };                    // 순찰 중 기록은 보고서에서만
  function buildLogFilters() {
    var box = $("#filters");
    var rs = h("select", null, [h("option", { value: "" }, "모든 로봇")].concat(UI.cfg().robots.map(function (r) { return h("option", { value: r.id }, r.name); })));
    var es = h("select", null, [h("option", { value: "" }, "모든 종류")].concat(EVT.map(function (e) { return h("option", { value: e }, e); })));
    var tk = h("input", { type: "number", placeholder: "작업 번호", style: "width:110px" });
    var d0 = h("input", { type: "date" }), d1 = h("input", { type: "date" });
    [rs, es, tk, d0, d1].forEach(function (x) { x.addEventListener("change", function () { F = { robot_id: rs.value, event_type: es.value, task_id: tk.value, from: d0.value, to: d1.value }; loadLogs(true); }); });
    box.append(rs, es, tk, d0, h("span", { class: "muted" }, "~"), d1, h("span", { class: "sp" }), h("button", { class: "btn sm", onclick: function () { loadLogs(true); } }, "새로 고침"));
  }
  var KIND = { disease: "병해", pest: "해충", wilting: "시듦", crack: "벽 균열" };
  function detailText(d) {
    if (!d) return "";
    var o = [];
    if (d.kind) o.push((KIND[d.kind] || d.kind) + (d.score != null ? " " + Math.round(d.score * 100) + "%" : ""));
    if (d.battery != null) o.push("배터리 " + d.battery + "%");
    if (d.robot_no != null) o.push("로봇 번호 " + d.robot_no + " 확인");
    if (d.anomalies != null) o.push("이상 " + d.anomalies + "건");
    if (d.points != null) o.push("포인트 " + d.points + "곳");
    if (d.person_id) o.push("추종자 " + d.person_id);
    if (d.frames) o.push(d.frames + "프레임 못 찾음");
    if (d.outcome) o.push(d.outcome);
    if (d.actual_xy) o.push("실제 (" + d.actual_xy[0] + ", " + d.actual_xy[1] + ")");
    if (d.cmd_sign_flips) o.push("부호반전 " + d.cmd_sign_flips);
    if (d.reserved_zones && d.reserved_zones.length) o.push("구역 " + d.reserved_zones.join(","));
    if (d.message) o.push(d.message);
    return o.join(" · ");
  }
  function loadLogs(reset) {
    var q = Object.keys(F).filter(function (k) { return F[k]; }).map(function (k) { return k + "=" + encodeURIComponent(F[k]); });
    if (!reset && nextBefore) q.push("before=" + nextBefore);
    API.get("/api/logs" + (q.length ? "?" + q.join("&") : "")).then(function (r) {
      logRows = (reset ? [] : logRows).concat(r.logs.filter(function (l) { return !HIDE[l.event_type]; })); nextBefore = r.next_before;
      var t = table(logRows.map(function (l) {
        return h("tr", null, [h("td", { class: "num" }, l.logged_at.replace("T", " ")), h("td", null, l.robot_id ? "mate" + l.robot_id : ""), h("td", { class: "num" }, l.task_id ? "#" + l.task_id : "—"),
          h("td", null, l.point_code ? UI.locName(l.point_code) : "—"), h("td", { class: l.event_type === "이상 감지" ? "ev-anom" : "" }, l.event_type),
          h("td", { class: "muted" }, [detailText(l.detail), l.event_type === "순찰 완료" && l.task_id ? h("button", { class: "btn sm rep", onclick: function () { openReport(l.task_id); } }, "보고서") : null])]);
      }), ["시각", "로봇", "작업", "지점", "종류", "내용"]);
      $("#logtable").replaceChildren(t);
      if (nextBefore) $("#logtable").appendChild(h("div", { style: "padding:12px;text-align:center" }, h("button", { class: "btn", onclick: function () { loadLogs(false); } }, "더 보기")));
    }).catch(function (e) { UI.toast(e.message, "bad"); });
  }

  // ---------- 순찰 보고서: 그 순찰의 로그 [LQ] 로 만든다 ----------
  function isPatrolDone(e) { return e.kind === "DONE" && e.task_id && /^순찰 완료/.test(e.text); }
  function taskLogs(tid, before, acc) {
    return API.get("/api/logs?task_id=" + tid + (before ? "&before=" + before : "")).then(function (r) {
      acc = (acc || []).concat(r.logs);
      return r.next_before ? taskLogs(tid, r.next_before, acc) : acc;
    });
  }
  function openReport(tid) {
    taskLogs(tid).then(function (logs) {
      logs = logs.slice().reverse();                                   // 오래된 것부터
      var found = logs.filter(function (l) { return l.event_type === "이상 감지"; });
      var checked = logs.filter(function (l) { return l.event_type === "점검 완료"; }).length;
      var done = logs.find(function (l) { return l.event_type === "순찰 완료"; });
      var t0 = logs.length ? logs[0].logged_at : "", t1 = done ? done.logged_at : "";
      var hm = function (s) { return s ? s.slice(11, 16) : "—"; };
      var count = {}; found.forEach(function (l) { var k = (l.detail && l.detail.kind) || "?"; count[k] = (count[k] || 0) + 1; });
      var box = h("div", { class: "rmap" });
      var bg = h("div", { class: "dim-bg", onclick: function (ev) { if (ev.target === bg) bg.remove(); } }, h("div", { class: "report" }, [
        h("div", { class: "rtop" }, [h("h2", null, "순찰 보고서 #" + tid), h("span", { class: "sp" }),
          h("button", { class: "btn sm", onclick: function () { saveCsv(); } }, "엑셀 저장"),
          h("button", { class: "btn sm", onclick: function () { document.body.classList.add("printing"); window.print(); document.body.classList.remove("printing"); } }, "인쇄 · PDF"),
          h("button", { class: "btn sm", onclick: function () { bg.remove(); } }, "닫기")]),
        h("div", { class: "rsum" }, [
          h("div", null, [h("small", null, "로봇"), h("b", null, logs[0] && logs[0].robot_id ? "mate" + logs[0].robot_id : "—")]),
          h("div", null, [h("small", null, "시간"), h("b", null, (t0 ? t0.slice(5, 10).replace("-", "/") + " " : "") + hm(t0) + " ~ " + hm(t1))]),
          h("div", null, [h("small", null, "점검 포인트"), h("b", null, checked + "곳")]),
          h("div", { class: found.length ? "bad" : "" }, [h("small", null, "이상"), h("b", null, found.length + "건")])
        ]),
        found.length ? h("div", { class: "rkinds" }, Object.keys(count).map(function (k) { return h("span", { class: "chip" }, (KIND[k] || k) + " " + count[k]); })) : null,
        h("div", { class: "rbody" }, [box,
          found.length ? table(found.map(function (l, i) {
            return h("tr", { class: "pick", onclick: function () { rm.focus(l.point_code); } }, [h("td", { class: "num" }, String(i + 1)), h("td", { class: "num" }, l.logged_at.slice(11, 19)),
              h("td", null, l.point_code ? UI.locName(l.point_code) : "—"), h("td", { class: "ev-anom" }, KIND[l.detail && l.detail.kind] || "이상"),
              h("td", { class: "num" }, l.detail && l.detail.score != null ? Math.round(l.detail.score * 100) + "%" : "")]);
          }), ["", "시각", "지점", "종류", "확신"]) : h("div", { class: "muted", style: "padding:24px;text-align:center" }, "이상 없음")])
      ]));
      function saveCsv() {                                            // 엑셀에서 바로 열리는 CSV (UTF-8 BOM)
        var robot = logs[0] && logs[0].robot_id ? "mate" + logs[0].robot_id : "";
        var rows = [["순찰 보고서", "#" + tid], ["로봇", robot], ["시작", t0.replace("T", " ")], ["완료", t1.replace("T", " ")],
          ["점검 포인트", checked], ["이상", found.length], [], ["번호", "시각", "지점", "대상", "종류", "확신(%)"]];
        found.forEach(function (l, i) {
          var d = l.detail || {};
          rows.push([i + 1, l.logged_at.replace("T", " "), l.point_code ? UI.locName(l.point_code) : "", d.target === "facility" ? "시설물" : "작물", KIND[d.kind] || d.kind || "", d.score != null ? Math.round(d.score * 100) : ""]);
        });
        var csv = rows.map(function (r) { return r.map(function (c) { c = String(c == null ? "" : c); return /[",\n]/.test(c) ? '"' + c.replace(/"/g, '""') + '"' : c; }).join(","); }).join("\r\n");
        var a = h("a", { href: URL.createObjectURL(new Blob(["\ufeff" + csv], { type: "text/csv;charset=utf-8" })), download: "순찰보고서_" + tid + "_" + t0.slice(0, 10) + ".csv" });
        document.body.appendChild(a); a.click(); a.remove();
      }
      document.body.appendChild(bg);
      var rm = UI.Map(box, { showPatrol: true, labels: false });
      rm.mark(found.map(function (l) { return { location_id: l.point_code }; }));
    }).catch(function (e) { UI.toast(e.message, "bad"); });
  }

  // 표 그리기: rows = <tr> 목록, head = 머리글 글자 목록
  function table(rows, head) {
    return h("table", { class: "t" }, [h("thead", null, h("tr", null, head.map(function (x) { return h("th", null, x); }))), h("tbody", null, rows)]);
  }

  // ---------- 계정 [UL · UA · UM · UD] : 작업자 = 이름 + 생년월일 (비밀번호 없음) ----------
  function buildAcct() {
    $("#adduser").addEventListener("submit", function (ev) {
      ev.preventDefault(); var f = ev.target;
      API.post("/users", { nick_name: f.nick_name.value.trim(), birth: f.birth.value.trim() })
        .then(function (u) { f.reset(); loadUsers(); UI.toast(u.nick_name + " 등록", "ok"); }).catch(function (e) { UI.toast(e.message, "bad"); });
    });
  }
  function loadUsers() {
    API.get("/users").then(function (r) {
      $("#users").replaceChildren(table(r.users.map(function (u) {
        var nm = h("input", { type: "text", value: u.nick_name, style: "width:9em" });
        var bd = h("input", { type: "text", value: u.birth, maxlength: "6", inputmode: "numeric", style: "width:6em", class: "num" });
        var save = function () {
          var b = {}; if (nm.value.trim() !== u.nick_name) b.nick_name = nm.value.trim(); if (bd.value.trim() !== u.birth) b.birth = bd.value.trim();
          if (!Object.keys(b).length) return;
          API.patch("/users/" + u.user_id, b).then(function () { loadUsers(); UI.toast("바꿨습니다", "ok"); }).catch(function (e) { UI.toast(e.message, "bad"); loadUsers(); });
        };
        nm.addEventListener("change", save); bd.addEventListener("change", save);
        return h("tr", null, [h("td", { class: "num" }, String(u.user_id)), h("td", null, nm), h("td", null, bd),
          h("td", null, h("button", { class: "btn sm", onclick: function () {
            if (!confirm(u.nick_name + "을(를) 지울까요? 이 작업자는 더 들어오지 못합니다.")) return;
            API.del("/users/" + u.user_id).then(loadUsers).catch(function (e) { UI.toast(e.message, "bad"); });
          } }, "삭제"))]);
      }), ["번호", "이름", "생년월일", ""]));
    }).catch(function (e) { UI.toast(e.message, "bad"); });
  }

  start();
})();
