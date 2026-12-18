/* 관리자 화면: 관제 · 작업 · 카메라 · 모니터링(온습도 · 최근 순찰 보고서) · 로그 · 계정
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
    map = UI.Map($("#map"), { onRobot: function (id) { select(id); }, onHover: function (id) { hover = id; paintWatch(); }, onLoc: pickLoc });
    S.robots = [];
    UI.cfg().robots.forEach(function (r) { cards[r.id] = robotCard(r); $("#robots").appendChild(cards[r.id].el); });
    buildRequest(); buildCams(); buildLogFilters(); buildAcct();
    var history = $("#patrol-history");
    history.hidden = API.mode !== "server";
    history.addEventListener("toggle", function () { if (history.open) loadPatrolHistory(null); });
    UI.$$("#tabs button").forEach(function (b) { b.addEventListener("click", function () { show(b.dataset.tab); }); });
    $("#logout").addEventListener("click", function () { API.logout().then(function () { location.href = "index.html" + API.suffix + "#admin"; }); });
    setInterval(function () { $("#clock").textContent = new Date().toLocaleTimeString("ko-KR", { hour: "2-digit", minute: "2-digit", hour12: false }); }, 1000);
    var want = (location.hash.match(/tab=(\w+)/) || [])[1]; if (want) show(want);
    // 모의 모드 캡처용: ?demo=draft (지도에서 지점 2개 고른 상태), ?demo=queue (작업 5개 요청 → 1개는 대기)
    var d = API.mode === "mock" && (location.search.match(/demo=(\w+)/) || [])[1];
    if (d === "draft") { pickLoc(UI.LOC[UI.defLoc("load")]); pickLoc(UI.LOC[UI.defLoc("unload")]); }
    if (d === "queue") [
      { type: "load", stops: [{ location_id: "1-1", kind: "load" }, { location_id: "F2M", kind: "unload" }] },
      { type: "follow", location_id: "F1W" }, { type: "patrol", route_id: "ALL" },
      { type: "load", stops: [{ location_id: "4-2", kind: "load" }, { location_id: "F3E", kind: "unload" }] },
      { type: "follow", location_id: "F3M" }].forEach(function (b) { API.post("/api/tasks", b); });
    UI.poll(onState);
  }
  function show(t) {
    tab = t;
    UI.$$("#tabs button").forEach(function (b) { b.classList.toggle("on", b.dataset.tab === t); });
    UI.$$("[data-view]").forEach(function (v) { v.hidden = v.dataset.view !== t; });
    if (t === "log") loadLogs(true);
    if (t === "farm") { loadLatestReport(); loadCctv(); }
    else { monTid = null; StrawberryMonitor.watch(null, null, monCam); }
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
      if (tab === "farm" && isPatrolDone(e)) loadLatestReport();                 // 순찰이 끝나면 모니터링 보고서를 새로
      if (!first && e.kind === "ALERT") UI.toast(who(e), e.data && e.data.reason !== "online" ? "bad" : "");
      if (!first && isCctv(e) && tab === "farm") loadCctv();                      // 모니터링 탭을 보고 있으면 탐지 기록을 새로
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
  function taskPlace(t) {
    return t.type === "load" ? UI.locName(t.stops[t.current].location_id) : t.type === "patrol" ? (t.current + 1) + "/" + t.points.length + " 포인트" : UI.locName(t.location_id);
  }
  function taskLine(t) {
    if (!t) return "—";
    var where = t.type === "load" ? UI.locName(t.stops[t.current].location_id) : t.type === "patrol" ? (t.current + 1) + " / " + t.points.length + " 포인트" : UI.locName(t.location_id);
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
    var homeBtn = h("button", { class: "btn sm", onclick: function (ev) {          // [RC] 하던 작업을 멈추고 자기 충전소로 [시험용 TEST-RECALL]
      ev.stopPropagation();
      var rt = taskOf((lastR || {}).task_id);
      if (!confirm(cfgR.name + " 을(를) 충전소로 돌려보낼까요?" + (rt ? "\n하던 작업 #" + rt.id + " 은 중단됩니다." : ""))) return;
      API.post("/api/robots/" + cfgR.id + "/home").then(function () { UI.toast(cfgR.name + " 충전소로 복귀", "ok"); }).catch(function (e) { UI.toast(e.message, "bad"); });
    } }, "충전소로 복귀"), lastR = null;
    el.appendChild(h("div", { class: "rline" }, [cId, cSt, cBat, cTask, cNet]));
    el.appendChild(det);
    el.addEventListener("click", function () { select(sel === cfgR.id ? null : cfgR.id); });
    el.addEventListener("mouseenter", function () { hover = cfgR.id; paintWatch(); });
    el.addEventListener("mouseleave", function () { hover = null; paintWatch(); });
    return { el: el, update: function (r) {
      lastR = r;
      var t = taskOf(r.task_id), grp = (UI.STATE[r.state] || ["", "idle"])[1];
      cSt.textContent = r.stuck ? "실패로 멈춤" : r.obstacle ? "장애물 정지" : r.state === "FOLLOWING" && r.follow ? UI.followText(r)   // 좁은 칸: 로봇 · 실패 상태를 앞에
        : UI.STATE[r.state][0] + (r.giving_way ? " · 비켜 섬" : r.wait ? " · 기다림" : "");
      cSt.classList.toggle("bad", !!(r.stuck || r.obstacle));
      cBat.textContent = r.battery == null ? "–" : r.battery; cBat.classList.toggle("low", r.battery != null && r.battery <= 30);
      cTask.textContent = t ? "#" + t.id + " " + UI.TYPE[t.type] : "—";
      cNet.textContent = r.online ? "" : "끊김";
      el.classList.toggle("off", !r.online); el.classList.toggle("turn", grp === "wait" && r.online);
      el.classList.toggle("hl", sel === r.id || hover === r.id);
      open = sel === r.id; det.hidden = !open;
      if (open) {
        det.innerHTML = "";
        [["상태", UI.STATE[r.state][0] + (r.charging ? " (충전 중)" : "")]].concat(r.obstacle ? [["장애물", r.obstacle]] : []).concat(r.stuck ? [["멈춤", "이동이 계속 실패 · 확인 뒤 충전소로 복귀"]] : []).concat(r.fail_why ? [["실패 이유", r.fail_why]] : []).concat([ ["위치", r.x == null ? "모름" : "x " + r.x.toFixed(2) + " m, y " + r.y.toFixed(2) + " m"],
         ["작업", t ? "#" + t.id + " " + UI.TYPE[t.type] + ", " + taskPlace(t) : "없음"], ["요청자", t ? t.user_name : "—"], ["진행", t ? UI.TASK[t.status] : "—"]]).forEach(function (p) { det.appendChild(h("dt", null, p[0])); det.appendChild(h("dd", null, p[1])); });
        det.appendChild(h("dt", null, "충전소")); det.appendChild(h("dd", null, homeBtn));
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
      var loc = t.type === "load" ? t.stops[t.current].location_id : t.type === "patrol" ? t.points[t.current] : (r && r.state === "TO_CALL" ? t.location_id : null);
      return loc && { location_id: loc, text: "#" + t.id, hl: hl === t.robot_id };
    }).filter(Boolean));
    map.draft(draftMarks());
    paintQueue();
    var ul = $("#alerts"); ul.innerHTML = "";
    alerts.slice(0, 40).forEach(function (e, i) {
      var li = h("li", { class: "k-" + e.kind + (i < (newCount || 0) ? " new" : "") }, [h("time", null, UI.hhmm(e.ts)), h("span", null, who(e))]);
      if (isPatrolDone(e)) li.appendChild(h("button", { class: "btn sm rep", onclick: function (ev) { ev.stopPropagation(); openReport(e.task_id); } }, "보고서"));
      if (isCctv(e) && e.data.image && e.data.event_no) li.appendChild(h("button", { class: "btn sm rep", onclick: function (ev) { ev.stopPropagation(); openCctvPhoto({ event_no: e.data.event_no, message: e.text, alerted_at: "" }); } }, "사진"));
      if (e.robot_id) li.addEventListener("click", function () { select(e.robot_id); });
      ul.appendChild(li);
    });
    $("#alertcnt").textContent = alerts.length ? alerts.length + "건" : "";
    if (!alerts.length) ul.appendChild(h("li", { class: "muted" }, "알림 없음"));
  }

  // ---------- 작업 요청 [TK] — 지도와 같이 ----------
  // 기본은 드롭다운으로 고른 값이 채워져 있고, 지도에서 지점을 눌러도 된다 (2026-11-30 사용자 요청)
  function defStops() { return [{ location_id: UI.defLoc("load"), kind: "load" }, { location_id: UI.defLoc("unload"), kind: "unload" }]; }
  var reqType = "load", reqStops = defStops(), reqCall = "", mapPicked = false;
  function locOk(l) { return l.uses.indexOf(reqType === "load" ? "load" : "call") >= 0; }
  function pickLoc(l) {                         // 지도에서 지점을 누르면
    if (reqType === "patrol") return;
    if (!locOk(l)) return UI.toast(l.name + "은(는) " + (reqType === "load" ? "상하차 지점이" : "호출 위치가") + " 아닙니다", "bad");
    if (reqType === "load") {
      if (!mapPicked) { reqStops = []; mapPicked = true; }      // 지도로 처음 누르면 기본값 대신 누른 순서로
      reqStops.push({ location_id: l.id, kind: reqStops.length ? "unload" : "load" });
    } else reqCall = l.id;
    buildRequest(); paintWatch();
  }
  function draftMarks() {
    if (reqType === "load") return reqStops.map(function (s, i) { return { location_id: s.location_id, n: i + 1, label: s.kind === "load" ? "상차" : "하차" }; });
    if (reqType === "follow" && reqCall) return [{ location_id: reqCall, n: "★", label: "호출" }];
    return [];
  }
  function buildRequest() {
    var box = $("#req"); box.innerHTML = "";
    if (!mapPicked && reqStops.some(function (s) { return !s.location_id; })) reqStops = defStops();   // 설정을 받기 전에 만든 기본값 다시
    box.appendChild(h("div", { class: "seg" }, [["load", "상하차"], ["follow", "추종 호출"], ["patrol", "순찰"]].map(function (p) {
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
      box.appendChild(h("button", { class: "btn", onclick: function () { reqStops.push({ location_id: UI.defLoc(reqStops.length ? "unload" : "load"), kind: reqStops.length ? "unload" : "load" }); buildRequest(); paintWatch(); } }, "+ 지점 추가"));
      box.appendChild(h("div", { class: "tip" }, "지도에서 지점을 눌러도 순서대로 들어갑니다"));
    } else if (reqType === "follow") {
      if (!reqCall) reqCall = locs[0].id;
      var s2 = h("select", { onchange: function () { reqCall = s2.value; paintWatch(); } }, locs.map(function (l) { return h("option", { value: l.id, selected: l.id === reqCall }, l.name); }));
      box.appendChild(h("div", { class: "stoprow" }, [h("span", { class: "n" }, "★"), s2]));
      box.appendChild(h("div", { class: "tip" }, "지도에서 위치를 눌러도 바뀝니다"));
    } else box.appendChild(h("div", { class: "hint" }, "재배지와 창고를 도는 전체 경로, 포인트 " + UI.cfg().routes[0].points.length + "곳"));
    var ready = reqType === "patrol" || (reqType === "load" ? reqStops.length > 0 : !!reqCall);
    box.appendChild(h("div", { class: "reqbtns" }, [
      reqType !== "patrol" ? h("button", { class: "btn", onclick: function () { reqStops = defStops(); reqCall = UI.defLoc("call"); mapPicked = false; buildRequest(); paintWatch(); } }, "처음대로") : null,
      h("button", { class: "btn primary", disabled: !ready, onclick: sendTask }, "요청")]));
  }
  function sendTask() {
    var body = reqType === "load" ? { type: "load", stops: reqStops.map(function (s) { return { location_id: s.location_id, kind: s.kind }; }) }
      : reqType === "follow" ? { type: "follow", location_id: reqCall } : { type: "patrol", route_id: "ALL" };
    API.post("/api/tasks", body).then(function (t) {     // [TK]
      UI.toast("#" + t.id + " " + UI.TYPE[t.type] + " — " + (t.robot_id ? "mate" + t.robot_id + " 배정" : "배정 대기"), "ok");
      reqStops = defStops(); reqCall = UI.defLoc("call"); mapPicked = false; buildRequest(); paintWatch();
    }).catch(function (e) { UI.toast(e.message, "bad"); });
  }
  function act(p, body, okMsg) { API.post(p, body).then(function () { UI.toast(okMsg, "ok"); }).catch(function (e) { UI.toast(e.message, "bad"); }); }

  // ---------- 작업 큐: 진행 중 · 배정 대기 · 최근 끝남 ----------
  function where(t) {
    if (t.type === "load") return UI.locName(t.stops[t.current].location_id) + " (" + (t.current + 1) + "/" + t.stops.length + ")";
    if (t.type === "patrol") return "포인트 " + (t.current + 1) + "/" + t.points.length + (t.anomalies ? ", 이상 " + t.anomalies : "");
    var r = S.robots.find(function (x) { return x.id === t.robot_id; });
    if (r && r.state === "FOLLOWING") return UI.locName(t.location_id) + ", " + UI.followText(r) + (UI.aiText(r) ? " · " + UI.aiText(r) : "");   // 로봇 · AI 가 보낸 그대로
    return UI.locName(t.location_id) + ({ paused: ", 중단됨", blocked: ", 길 막힘", depth: ", 위험 정지", yield: ", 양보 중" }[t.wait_reason] || "");
  }
  function paintQueue() {
    var running = S.tasks.filter(function (t) { return t.status === "ASSIGNED" || t.status === "IN_PROGRESS"; });
    var waiting = S.queue.map(function (id) { return taskOf(id); }).filter(Boolean);
    var done = S.tasks.filter(function (t) { return t.finished_at; }).sort(function (a, b) { return b.finished_at - a.finished_at; }).slice(0, 4);
    $("#qsum").textContent = "진행 " + running.length + " · 대기 " + waiting.length;
    var rows = [];
    running.forEach(function (t) {
      var r = S.robots.find(function (x) { return x.id === t.robot_id; }), btns = [], turn = r && UI.STATE[r.state][1] === "wait";
      if (t.type === "load" && r && r.state === "LOAD_WAIT") btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/stop_done", { robot_no: r.id }, "대신 완료"); } }, "대신 완료"));  // [SD]
      if (t.type === "follow" && r) {
        if (r.state === "FOLLOWING") btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/follow", { action: "pause" }, "추종 중단"); } }, "중단"));
        if (r.state === "FOLLOW_WAIT" && ["paused", "blocked", "depth"].indexOf(t.wait_reason) >= 0) btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/follow", { action: "resume" }, "추종 재개"); } }, "재개"));
        if (r.state === "FOLLOWING" || r.state === "FOLLOW_WAIT") btns.push(h("button", { class: "btn sm", onclick: function (e) { e.stopPropagation(); act("/api/tasks/" + t.id + "/follow", { action: "done" }, "추종 완료"); } }, "완료"));
      }
      // [시험용 TEST-RECALL] 배정 · 진행 중 작업도 취소하고 로봇을 충전소로 (12-11, 시험 끝나면 이 3줄 지우기)
      if (r && t.type !== "follow") btns.push(h("button", { class: "btn sm danger", onclick: function (e) { e.stopPropagation();
        if (confirm("#" + t.id + " 작업을 취소하고 mate" + r.id + " 을(를) 충전소로 보낼까요?")) act("/api/robots/" + r.id + "/home", {}, "취소 · 충전소로 복귀"); } }, "취소·복귀"));
      var row = h("div", { class: "qrow" + (turn ? " turn" : "") + ((hover || sel) === t.robot_id ? " hl" : "") }, [
        h("span", { class: "qid num" }, "#" + t.id),
        h("div", { class: "qmain" }, [h("div", { class: "q1" }, [h("b", null, UI.TYPE[t.type]), " " + t.user_name]),
          h("div", { class: "q2" }, [h("b", null, r ? "mate" + r.id : ""), " " + (r ? UI.STATE[r.state][0] : "") + " · " + where(t)])]),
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

  // ---------- CCTV 탐지 기록 (12-18): 알림 · 사진 · DB (CctvEvent) ----------
  function isCctv(e) { return e && e.data && e.data.reason === "cctv"; }
  function cctvImg(a) { return "/api/cctv/alerts/" + a.event_no + "/image"; }
  function openCctvPhoto(a) {
    var box = h("div", { class: "report cctvpop" }, [
      h("div", { class: "rtop" }, [h("b", null, a.message), h("span", { class: "sp" }), a.alerted_at ? h("span", { class: "muted" }, a.alerted_at.replace("T", " ")) : null,
        h("button", { class: "btn sm", onclick: function () { bg.remove(); } }, "닫기")]),
      h("img", { src: cctvImg(a), alt: a.message })]);
    var bg = h("div", { class: "dim-bg", onclick: function (ev) { if (ev.target === bg) bg.remove(); } }, box);
    document.body.appendChild(bg);
  }
  function loadCctv() {
    if (API.mode !== "server") { $("#cctvlog").replaceChildren(h("div", { class: "muted", style: "padding:10px" }, "서버에 연결하면 보입니다")); return; }
    API.get("/api/cctv/alerts?limit=50").then(function (r) {
      $("#cctvcnt").textContent = r.events.length ? r.events.length + (r.next_before ? "+" : "") + "건" : "";
      if (!r.events.length) { $("#cctvlog").replaceChildren(h("div", { class: "muted", style: "padding:10px" }, "탐지 기록 없음")); return; }
      $("#cctvlog").replaceChildren(table(r.events.map(function (a) {
        return h("tr", { class: a.image ? "pick" : "", onclick: function () { if (a.image) openCctvPhoto(a); } }, [
          h("td", null, a.image ? h("img", { class: "cthumb", src: cctvImg(a), alt: "", loading: "lazy" }) : h("span", { class: "muted" }, "사진 없음")),
          h("td", { class: "num" }, (a.alerted_at || a.received_at).slice(0, 19).replace("T", " ")), h("td", null, "CCTV " + a.camera_id),
          h("td", { class: "ev-anom" }, a.name), h("td", { class: "num" }, Math.round(a.confidence * 100) + "%"), h("td", null, a.zone_id || "—")]);
      }), ["사진", "시각", "카메라", "무엇", "확률", "구역"]));
    }).catch(function (e) { UI.toast(e.message, "bad"); });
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

  // ---------- 모니터링: 온습도 장치 [FA] ----------
  var farmEls = {};
  // 한 줄: 이름 · 지금 상태 · [자동][켜기][끄기]. 수동은 '자동'을 누를 때까지 그대로
  function farmLine(fid, e, key, name, on, off) {
    var d = e.dev[key] = { text: h("span", { class: "num" }), btn: {} };
    [["auto", "자동"], ["on", on], ["off", off]].forEach(function (b) {
      d.btn[b[0]] = h("button", { type: "button", onclick: function () {
        act("/api/farm/" + fid + "/control", { target: key, value: b[0] }, name + " " + b[1] + (b[0] === "auto" ? "" : " (수동)"));
      } }, b[1]);
    });
    return h("div", { class: "line" }, [h("label", null, name), d.text, h("div", { class: "seg", role: "group", "aria-label": name + " 조작" }, [d.btn.auto, d.btn.on, d.btn.off])]);
  }
  function paintFarm() {
    var box = $("#farms");
    if (!S.farm.length) { if (!box.firstChild) box.appendChild(h("div", { class: "panel empty" }, "온습도 장치 연결 전")); return; }
    var ph = box.querySelector(".empty"); if (ph) ph.remove();
    S.farm.forEach(function (f) {
      var name = (UI.cfg().farms.find(function (x) { return x.id === f.id; }) || {}).name || "장치 " + f.id;
      var e = farmEls[f.id];
      if (!e) {
        e = farmEls[f.id] = {};
        e.temp = h("b"); e.hum = h("b"); e.lux = h("b"); e.dot = h("span", { class: "dot" });
        e.dev = {};
        box.appendChild(e.el = h("div", { class: "panel farm" }, [h("div", { class: "ph" }, [h("span", null, name), h("span", { class: "sp" }), e.dot]),
          h("div", { class: "body" }, [h("div", { class: "big" }, [h("div", null, [e.temp, h("span", null, "온도")]), h("div", null, [e.hum, h("span", null, "습도")]), h("div", null, [e.lux, h("span", null, "조도 lx")])]),
            farmLine(f.id, e, "roof", "지붕", "열기", "닫기"),
            farmLine(f.id, e, "ac", "에어컨", "켜기", "끄기"),
            farmLine(f.id, e, "heater", "히터", "켜기", "끄기")])]));
      }
      var ON = ["?", "꺼짐", "켜짐", "움직이는 중"], ROOF = ["?", "닫힘", "열림", "움직이는 중"];
      e.temp.textContent = f.temp_c == null ? "--" : f.temp_c.toFixed(1) + "°C"; e.hum.textContent = f.humidity == null ? "--" : f.humidity + "%";
      e.lux.textContent = f.illuminance == null ? "--" : f.illuminance;
      ["roof", "ac", "heater"].forEach(function (k) {
        var d = e.dev[k], man = (f.manual || []).indexOf(k) >= 0, v = f[k] || 0;
        d.text.textContent = (k === "roof" ? ROOF : ON)[v];
        var now = !man ? "auto" : v === 2 ? "on" : "off";
        Object.keys(d.btn).forEach(function (x) { d.btn[x].classList.toggle("on", x === now); d.btn[x].setAttribute("aria-pressed", x === now); });
      });
      e.dot.className = "dot" + (f.online ? "" : " off");
    });
  }

  // ---------- 로그 [LQ] ----------
  var EVT = ["도킹 완료", "상하차 완료", "순찰 시작", "순찰 완료", "추종 등록", "추종자 놓침", "추종자 찾음", "추종 중단", "추종 재개", "추종 종료", "충전 시작", "충전 완료"];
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
    if (d.kind) o.push((d.disease || KIND[d.kind] || d.kind) + (d.score != null ? " " + Math.round(d.score * 100) + "%" : ""));
    if (d.battery != null) o.push("배터리 " + d.battery + "%");
    if (d.robot_no != null) o.push("로봇 번호 " + d.robot_no + " 확인");
    if (d.anomalies != null) o.push("이상 " + d.anomalies + "건");
    if (d.points != null) o.push("포인트 " + d.points + "곳");
    if (d.person_id) o.push("추종자 " + d.person_id);
    if (d.frames) o.push(d.frames + "프레임 못 찾음");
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

  // ---------- 모니터링: 가장 최근에 끝난 순찰의 보고서 ----------
  var monTid = null, reportVersion = 0;
  setInterval(function () { if (tab === "farm") loadLatestReport(); }, 3000);   // 진행 중인 순찰은 3초마다 새로
  var mcam = null;                                                        // 모니터링: 순찰 중인 로봇 카메라 {rid, cam}
  function monCam(rid, url, status) {                                             // 같은 자리에서 일반 카메라 또는 딸기 검사 영상
    var badge = $("#strawberry-camera-status");
    badge.textContent = status || "";
    badge.hidden = !status;
    if (mcam && mcam.rid === rid && mcam.url === url) return;
    if (mcam) { mcam.cam.stop(); mcam = null; }
    $("#mcam").hidden = !rid; $("#mright").classList.toggle("live", !!rid);
    if (!rid) return;
    var cfgR = UI.cfg().robots.find(function (r) { return r.id === rid; }), name = cfgR ? cfgR.name : "로봇 " + rid;
    $("#mcamt").textContent = name + " 카메라";
    if (!url) {
      mcam = { rid: rid, url: url, cam: UI.camera($("#mcamv"), "robot", rid, name) };
      return;
    }
    var img = h("img", { alt: name + " 딸기 검출 영상" });
    mcam = { rid: rid, url: url, cam: { stop: function () { img.removeAttribute("src"); img.remove(); } } };
    img.addEventListener("error", function () {
      if (mcam && mcam.url === url && img.isConnected) monCam(rid, null, "검사 영상 연결 재시도 중");
    });
    $("#mcamv").appendChild(img);
    img.src = url;
  }
  function loadLatestReport() {
    var run = S && S.tasks.find(function (t) { return t.type === "patrol" && (t.status === "ASSIGNED" || t.status === "IN_PROGRESS"); });
    StrawberryMonitor.watch(run ? run.id : null, run && run.robot_id ? run.robot_id : null, monCam);
    if (run) { monTid = null; openReport(run.id, $("#mrep"), true); return; }
    if (API.mode === "server") {
      var ended = S.tasks.filter(function (t) { return t.type === "patrol" && t.finished_at && t.robot_id; })
        .sort(function (a, b) { return b.finished_at - a.finished_at; })[0];
      if (ended) {
        if (ended.id !== monTid) { monTid = ended.id; openReport(ended.id, $("#mrep")); }
        return;
      }
    }
    API.get("/api/logs?event_type=" + encodeURIComponent("순찰 완료")).then(function (r) {
      if (tab !== "farm" || S.tasks.some(function (t) {
        return t.type === "patrol" && (t.status === "ASSIGNED" || t.status === "IN_PROGRESS");
      })) return;
      var last = r.logs.find(function (l) { return l.task_id; });
      if (!last) { monTid = null; $("#mrep").replaceChildren(h("div", { class: "empty" }, "아직 끝난 순찰이 없습니다")); return; }
      if (last.task_id === monTid) return;
      monTid = last.task_id;
      openReport(last.task_id, $("#mrep"));
    }).catch(function (e) { $("#mrep").replaceChildren(h("div", { class: "empty" }, e.message)); });
  }

  // ---------- 순찰 보고서: 그 순찰의 로그 [LQ] 로 만든다 ----------
  function isPatrolDone(e) { return e.kind === "DONE" && e.task_id && /^순찰 완료/.test(e.text); }
  function taskLogs(tid, before, acc) {
    return API.get("/api/logs?task_id=" + tid + (before ? "&before=" + before : "")).then(function (r) {
      acc = (acc || []).concat(r.logs);
      return r.next_before ? taskLogs(tid, r.next_before, acc) : acc;
    });
  }
  function loadPatrolHistory(before) {
    var panel = $("#patrol-history-list");
    API.get("/api/history?limit=50" + (before ? "&before=" + before : "")).then(function (reply) {
      var rows = reply.tasks;
      panel.replaceChildren(...rows.filter(function (row) {
        return row.task_type === "patrol" && row.finished_at;
      }).map(function (row) {
        return h("p", {}, h("button", { class: "btn sm", type: "button",
          onclick: function () { openReport(row.task_id, null, false, row); } },
          "#" + row.task_id + " · " + row.finished_at.slice(0, 16).replace("T", " ") + " · " + (row.end_reason || row.task_state)));
      }));
      if (!panel.firstChild) panel.appendChild(h("p", {}, "이 페이지에 끝난 순찰이 없습니다"));
      if (before) panel.appendChild(h("button", { class: "btn sm", onclick: function () { loadPatrolHistory(null); } }, "처음"));
      if (rows.length === 50) panel.appendChild(h("button", { class: "btn sm",
        onclick: function () { loadPatrolHistory(rows[49].task_id); } }, "더 이전"));
    }).catch(function (error) { panel.textContent = error.message; });
  }

  function openReport(tid, into, live, historical) {                                    // into 가 있으면 그 칸에 (모니터링), 없으면 팝업
    var version = into ? ++reportVersion : null;
    return taskLogs(tid).then(function (logs) {
      if (into && (tab !== "farm" || version !== reportVersion)) return;
      logs = logs.slice().reverse();                                   // 오래된 것부터
      var done = logs.find(function (l) { return l.event_type === "순찰 완료"; });
      var runT = S.tasks.find(function (x) { return x.id === tid; });
      var finalReport = !live && (done || historical || runT && ["COMPLETED", "CANCELED", "FAILED"].includes(runT.status));
      var found = logs.filter(function (l) {
        return l.event_type === "이상 감지" && (finalReport || !l.detail || l.detail.target !== "crop");
      });
      var t0 = historical && historical.started_at || (logs.length ? logs[0].logged_at : ""), t1 = done ? done.logged_at : (historical && historical.finished_at || "");
      var strawberry = finalReport || live ? h("section", { class: "strawberry-final", hidden: !!live }) : null;
      var hm = function (s) { return s ? s.slice(11, 16) : "—"; };
      var anom = function (d) { d = d || {}; return d.disease || KIND[d.kind] || d.kind || "이상"; };              // AI 가 준 병 이름이 먼저
      var part = function (d) { return d && d.on_fruit === true ? "딸기" : d && d.on_fruit === false ? "잎 · 기타" : d && d.target === "facility" ? "시설물" : "—"; };
      // 지점: 순찰 경로 전체 vs 지난 곳 ('점검 완료'), 재배지 · 창고 외곽으로 나눔
      var cfg = UI.cfg() || {}, farmSet = {};
      ((cfg.areas || {}).farm || []).forEach(function (n) { farmSet[n] = 1; });
      var route = (runT && runT.route_id && (cfg.routes || []).find(function (x) { return x.id === runT.route_id; })) || (cfg.routes || [])[0] || { points: [] };
      var pts = historical ? historical.stops.map(function (stop) { return stop.point_code; }) :
        runT && Array.isArray(runT.points) ? runT.points : route.points;
      var visited = logs.filter(function (l) { return l.event_type === "점검 완료"; }).map(function (l) { return l.point_code; });
      var isFarm = function (p) { return !!farmSet[p]; }, notFarm = function (p) { return !farmSet[p]; };
      function cover(points, seenList) {                               // "지점 13 / 13 · 모두 지남" (못 간 곳 · 남은 곳 이름)
        var seen = {}, miss = [], once = {};
        seenList.forEach(function (p) { seen[p] = (seen[p] || 0) + 1; });
        points.forEach(function (p) { if (seen[p]) seen[p]--; else miss.push(p); });
        miss = miss.filter(function (p) { if (once[p]) return false; once[p] = 1; return true; });
        return h("span", { class: "rzone-cover" }, [h("strong", null, "지점 " + (points.length - miss.length) + " / " + points.length),
          miss.length ? (live ? " · 남은 곳 " : " · 못 간 곳 ") + miss.map(function (p) { return UI.locName(p); }).join(", ") : " · 모두 지남"]);
      }
      function zone(title, points, seenList) {
        return h("section", { class: "rzone" }, h("div", { class: "rzone-h" }, [h("h3", null, title), cover(points, seenList)]));
      }
      // 장애물: 로봇이 알린 정지 ('장애물 정지 (로봇)') ~ 풀림까지
      var obs = [];
      logs.forEach(function (l) {
        if (l.event_type === "장애물 정지 (로봇)") obs.push({ at: l.logged_at, point: l.point_code, why: ((l.detail || {}).reason || "장애물").replace(/\s*\(.*$/, ""), sec: null });
        else if (l.event_type === "장애물 정지 풀림 (로봇)" && obs.length && obs[obs.length - 1].sec == null)
          obs[obs.length - 1].sec = Math.max(0, Math.round((new Date(l.logged_at) - new Date(obs[obs.length - 1].at)) / 1000));
      });
      var mins = t0 && t1 ? Math.max(1, Math.round((new Date(t1) - new Date(t0)) / 60000)) : null;
      var box = h("div", { class: "rmap" });
      var rep = h("div", { class: "report" }, [
        h("div", { class: "rtop" }, [h("h2", null, "순찰 보고서 #" + tid + (live ? " (진행 중)" : "")), h("span", { class: "sp" }),
          h("button", { class: "btn sm", onclick: function () { saveCsv(); } }, "엑셀 저장"),
          into ? h("button", { class: "btn sm", onclick: function () { openReport(tid, null, live); } }, "크게 보기 · 인쇄")
               : h("button", { class: "btn sm", onclick: function () { document.body.classList.add("printing"); window.print(); document.body.classList.remove("printing"); } }, "인쇄 · PDF"),
          into ? null : h("button", { class: "btn sm", onclick: function () { bg.remove(); } }, "닫기")]),
        h("div", { class: "rsum" }, [
          h("div", null, [h("small", null, "로봇"), h("b", null, logs[0] && logs[0].robot_id ? "mate" + logs[0].robot_id : "—")]),
          h("div", null, [h("small", null, "시간"), h("b", null, (t0 ? t0.slice(5, 10).replace("-", "/") + " " : "") + hm(t0) + " ~ " + hm(t1) + (mins ? " (" + mins + "분)" : ""))]),
          h("div", { class: obs.length ? "warn" : "" }, [h("small", null, "장애물"), h("b", null, obs.length + "번")])
        ]),
        strawberry,
        h("div", { class: "rbody" }, [box, h("div", null, [
          zone("재배지 순찰", pts.filter(isFarm), visited.filter(isFarm)),
          zone("창고 외곽 순찰", pts.filter(notFarm), visited.filter(notFarm)),
          h("section", { class: "rzone" }, [h("div", { class: "rzone-h" }, h("h3", null, "장애물")),
            obs.length ? table(obs.map(function (o) {
              return h("tr", { class: "pick", onclick: function () { rm.focus(o.point); } }, [h("td", { class: "num" }, o.at.slice(11, 19)),
                h("td", null, o.point ? UI.locName(o.point) : "—"), h("td", { class: "num" }, o.sec == null ? "—" : o.sec + "초"), h("td", null, o.why)]);
            }), ["시각", "위치", "멈춤", "이유"]) : h("p", { class: "muted" }, "없음")]),
          found.length ? h("section", { class: "rzone" }, [h("div", { class: "rzone-h" }, h("h3", null, "이상 " + found.length + "건")),
            table(found.map(function (l) {
              return h("tr", { class: "pick", onclick: function () { rm.focus(l.point_code); } }, [h("td", { class: "num" }, l.logged_at.slice(11, 19)),
                h("td", null, l.point_code ? UI.locName(l.point_code) : "—"), h("td", { class: "ev-anom" }, anom(l.detail)), h("td", null, part(l.detail))]);
            }), ["시각", "지점", "종류", "부위"])]) : null])])
      ]);
      var bg = into ? null : h("div", { class: "dim-bg", onclick: function (ev) { if (ev.target === bg) bg.remove(); } }, rep);
      function saveCsv() {                                            // 엑셀에서 바로 열리는 CSV (UTF-8 BOM)
        var robot = logs[0] && logs[0].robot_id ? "mate" + logs[0].robot_id : "";
        var cnt = function (points, seenList) { var seen = {}, n = 0; seenList.forEach(function (p) { seen[p] = (seen[p] || 0) + 1; }); points.forEach(function (p) { if (seen[p]) { seen[p]--; n++; } }); return n + " / " + points.length; };
        var rows = [["순찰 보고서", "#" + tid], ["로봇", robot], ["시작", t0.replace("T", " ")], ["완료", t1.replace("T", " ")],
          ["재배지 지점", cnt(pts.filter(isFarm), visited.filter(isFarm))], ["창고 외곽 지점", cnt(pts.filter(notFarm), visited.filter(notFarm))],
          ["장애물", obs.length], [], ["장애물 시각", "위치", "멈춤(초)", "이유"]];
        obs.forEach(function (o) { rows.push([o.at.replace("T", " "), o.point ? UI.locName(o.point) : "", o.sec == null ? "" : o.sec, o.why]); });
        if (found.length) {
          rows.push([], ["이상 시각", "지점", "종류", "부위"]);
          found.forEach(function (l) { rows.push([l.logged_at.replace("T", " "), l.point_code ? UI.locName(l.point_code) : "", anom(l.detail), part(l.detail)]); });
        }
        var csv = rows.map(function (r) { return r.map(function (c) { c = String(c == null ? "" : c); return /[",\n]/.test(c) ? '"' + c.replace(/"/g, '""') + '"' : c; }).join(","); }).join("\r\n");
        var a = h("a", { href: URL.createObjectURL(new Blob(["﻿" + csv], { type: "text/csv;charset=utf-8" })), download: "순찰보고서_" + tid + "_" + t0.slice(0, 10) + ".csv" });
        document.body.appendChild(a); a.click(); a.remove();
      }
      if (into) into.replaceChildren(rep); else document.body.appendChild(bg);
      var rm = UI.Map(box, { showPatrol: true, labels: false });
      if (strawberry) StrawberryMonitor.report(tid, strawberry, live, rm);
      rm.mark(found.map(function (l) { return { location_id: l.point_code }; }).concat(obs.filter(function (o) { return o.point; }).map(function (o) { return { location_id: o.point }; })));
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
