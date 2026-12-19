/* 가짜 Web Service + FM Service (서버 없이 화면을 돌려 보기 위한 모의)
   정의서 v4 의 HTTP 주소 · 요청 · 응답 · 오류 코드를 그대로 흉내 낸다.
   로봇 4대는 지도 그래프 위를 움직이고, 상태 13개(3.3) · 작업 상태(3.4) · 알림(ST events)을 정의서대로 바꾼다.
   - 브라우저 탭 여러 개가 같은 가짜 서버를 보도록 SharedWorker(fm_worker.js) 안에서 돈다 (안 되면 그 페이지 안에서)
   - 로봇은 작업 요청(TK)이 들어올 때만 움직인다. 자동 데모(AUTO_DEMO)는 꺼 둠 */
function createFMSim(FARM) {
  "use strict";
  var now = function () { return Date.now() / 1000; };
  var T0 = now();

  // ---------- 지도 그래프 ----------
  var N = FARM.nodes, adj = {};
  Object.keys(N).forEach(function (k) { adj[k] = []; });
  FARM.edges.forEach(function (e) {
    var d = Math.hypot(N[e[0]][0] - N[e[1]][0], N[e[0]][1] - N[e[1]][1]);
    adj[e[0]].push([e[1], d]); adj[e[1]].push([e[0], d]);
  });
  (FARM.oneway || []).forEach(function (e) {        // 일방통행 (중앙 통로 2차선): 앞 → 뒤로만
    adj[e[0]].push([e[1], Math.hypot(N[e[0]][0] - N[e[1]][0], N[e[0]][1] - N[e[1]][1])]);
  });
  function route(a, b) {           // Dijkstra → 지나갈 지점 이름 목록
    var dist = {}, prev = {}, todo = Object.keys(N);
    todo.forEach(function (k) { dist[k] = Infinity; }); dist[a] = 0;
    while (todo.length) {
      todo.sort(function (p, q) { return dist[p] - dist[q]; });
      var u = todo.shift(); if (u === b || dist[u] === Infinity) break;
      adj[u].forEach(function (nd) { var alt = dist[u] + nd[1]; if (alt < dist[nd[0]]) { dist[nd[0]] = alt; prev[nd[0]] = u; } });
    }
    var path = [b]; while (path[0] !== a && prev[path[0]]) path.unshift(prev[path[0]]);
    return { nodes: path, dist: dist[b] };
  }
  var LOC = {}; FARM.config.locations.forEach(function (l) { LOC[l.id] = l; });
  function nodeOf(locId) { return LOC[locId] && LOC[locId].node ? LOC[locId].node : locId; }

  // ---------- 상태 ----------
  // 사용자: 로그인 아이디 · 비밀번호 없음. 작업자 = 이름 + 생년월일(YYMMDD), 관리자 = 이름 + 관리자 키 (정의서 v4.1 LG · LA)
  var ADMIN_KEY = "farm-2026";                     // 진짜 서버에서는 설정 파일 (모의 모드 기본값)
  var USERS = [
    { user_id: 1, nick_name: "관리자", birth: null, role: "admin" },          // 관리자 자리 하나 (이름은 들어올 때 적은 것)
    { user_id: 2, nick_name: "김현장", birth: "880412", role: "worker" },
    { user_id: 3, nick_name: "이수확", birth: "950727", role: "worker" }
  ];
  var DEMO_W = 3;                                  // 데모 작업자(이수확): 상하차 완료 · 추종 완료를 알아서 누름
  var nextUser = 4, seq = 0, events = [], tasks = [], nextTask = 1021, logs = [], nextLog = 801;
  var robots = [1, 2, 3, 4].map(function (i) {
    var pad = "C" + i;
    return { id: i, state: "IDLE", x: N[pad][0], y: N[pad][1], yaw: 0, battery: [92, 71, 88, 26][i - 1], charging: false,
      online: true, task_id: 0, node: pad, pad: pad, path: [], timer: 0, lostIn: 0, offline: 0 };
  });
  var farms = [{ id: 1, temp_c: 23.4, humidity: 61, illuminance: 0, light_on: true, servo1_deg: 45, servo2_deg: 90, roof: 1, ac: 1, heater: 1, manual: [], online: true },
               { id: 2, temp_c: 24.1, humidity: 58, illuminance: 0, light_on: false, servo1_deg: 0, servo2_deg: 0, roof: 1, ac: 1, heater: 1, manual: [], online: true }];
  var KIND_NAME = { load: "상하차", patrol: "순찰", follow: "추종" };

  function user(id) { return USERS.find(function (u) { return u.user_id === id; }); }
  function robot(id) { return robots.find(function (r) { return r.id === id; }); }
  function task(id) { return tasks.find(function (t) { return t.id === id; }); }
  function emit(kind, t, r, text, data) {
    events.push({ seq: ++seq, kind: kind, task_id: t ? t.id : null, robot_id: r ? r.id : null, text: text, data: data || {}, ts: now() });
    if (events.length > 200) events.shift();
  }
  function isoLocal(ts) {
    var d = new Date(ts * 1000), p = function (n) { return (n < 10 ? "0" : "") + n; };
    return d.getFullYear() + "-" + p(d.getMonth() + 1) + "-" + p(d.getDate()) + "T" + p(d.getHours()) + ":" + p(d.getMinutes()) + ":" + p(d.getSeconds());
  }
  function log(r, t, type, stopOrder, point, detail, ts) {
    logs.push({ log_id: nextLog++, logged_at: isoLocal(ts || now()), robot_id: r.id, task_id: t ? t.id : null,
      stop_order: stopOrder || null, point_code: point || null, event_type: type, detail: detail || null });
  }

  // ---------- 로봇 움직이기 ----------
  function goTo(r, locId, state) {
    var target = nodeOf(locId), rt = route(r.node, target);
    r.path = rt.nodes.slice(1).map(function (n) { return { node: n, x: N[n][0], y: N[n][1] }; });
    r.state = state;
  }
  function toCharger(r) { r.task_id = 0; goTo(r, r.pad, "TO_CHARGER"); }

  function startTask(t, r) {
    t.status = "ASSIGNED"; t.robot_id = r.id; t.assigned_at = now(); r.task_id = t.id;
    emit("ASSIGNED", t, r, "mate" + r.id + " 배정");
    if (t.type === "load") goTo(r, t.stops[0].location_id, "TO_STOP");
    if (t.type === "patrol") { log(r, t, "순찰 시작", 0, null, { points: t.points.length }); goTo(r, t.points[0], "TO_POINT"); }
    if (t.type === "follow") goTo(r, t.location_id, "TO_CALL");
  }
  function finish(t, r, text, data) {
    t.status = "COMPLETED"; t.finished_at = now();
    emit("DONE", t, r, text, data); toCharger(r);
  }
  var PRI = { follow: 0, load: 1, patrol: 2 };
  function assign() {
    var waiting = tasks.filter(function (t) { return t.status === "WAITING"; })
      .sort(function (a, b) { return PRI[a.type] - PRI[b.type] || a.requested_at - b.requested_at; });
    waiting.forEach(function (t) {
      var first = t.type === "load" ? t.stops[0].location_id : t.type === "patrol" ? t.points[0] : t.location_id;
      var cand = robots.filter(function (r) {
        return r.online && r.battery > 30 && (r.state === "IDLE" || r.state === "TO_CHARGER");
      }).sort(function (a, b) { return route(a.node, nodeOf(first)).dist - route(b.node, nodeOf(first)).dist; });
      if (cand.length) startTask(t, cand[0]);   // 충전소 이동 중이면 WAKE 뒤 바로 첫 명령
    });
  }

  function arrive(r) {
    var t = task(r.task_id);
    if (r.state === "TO_STOP") { r.state = "DOCKING"; r.timer = 1.5; return; }
    if (r.state === "TO_POINT") { r.state = "INSPECTING"; r.timer = 1.6; return; }
    if (r.state === "TO_CALL") { r.state = "REGISTERING"; r.timer = 3; emit("STATUS", t, r, "로봇 앞에 서세요"); return; }
    if (r.state === "TO_CHARGER") {
      // 충전소에 도착하면 배터리와 상관없이 충전 (80% 이상이면 다음 틱에 작업 대기)
      r.state = "CHARGING"; r.charging = true; log(r, null, "충전 시작", 0, null, { battery: Math.round(r.battery) });
      r.yaw = 0; return;
    }
    if (r.state === "FOLLOWING") { r.path = []; }
  }
  function timerDone(r) {
    var t = task(r.task_id);
    if (r.state === "DOCKING") {
      r.state = "LOAD_WAIT"; var s = t.stops[t.current];
      emit("STATUS", t, r, (s.kind === "load" ? "상차" : "하차") + " 대기", { location_id: s.location_id, kind: s.kind });
      log(r, t, "도킹 완료", t.current + 1, s.location_id);
      if (t.user === DEMO_W) r.autoSD = 7;           // 데모 작업자는 7초 뒤 알아서 누름
    } else if (r.state === "INSPECTING") {
      var p = t.points[t.current];
      if (Math.random() < 0.18) {
        var kinds = ["disease", "pest", "wilting", "crack"], k = kinds[Math.floor(Math.random() * 4)], tg = k === "crack" ? "facility" : "crop";
        var score = Math.round((0.75 + Math.random() * 0.24) * 100) / 100;
        t.anomalies++; t._found.push({ location_id: p, kind: k });
        emit("ANOMALY", t, r, p + " " + { disease: "병해", pest: "해충", wilting: "시듦", crack: "벽 균열" }[k] + " 감지", { location_id: p, target: tg, kind: k, score: score });
        log(r, t, "이상 감지", t.current + 1, p, { target: tg, kind: k, score: score });
      }
      log(r, t, "점검 완료", t.current + 1, p);
      if (t.current < t.points.length - 1) { t.current++; goTo(r, t.points[t.current], "TO_POINT"); }
      else { log(r, t, "순찰 완료", 0, null, { anomalies: t.anomalies }); finish(t, r, "순찰 완료 (이상 " + t.anomalies + "건)", { anomalies: t._found }); }
    } else if (r.state === "REGISTERING") {
      r.state = "FOLLOWING"; t.person_id = "p" + (1 + Math.floor(Math.random() * 9)); t.wait_reason = null;
      emit("STATUS", t, r, "추종 중", { wait_reason: null }); log(r, t, "추종 등록", 0, null, { person_id: t.person_id });
      r.lostIn = 14 + Math.random() * 10;
      if (t.user === DEMO_W) r.autoDone = 35;
    } else if (r.state === "FOLLOW_WAIT" && t.wait_reason === "lost") {
      r.state = "FOLLOWING"; t.wait_reason = null; r.lostIn = 18 + Math.random() * 12;
      emit("STATUS", t, r, "추종 중", { wait_reason: null }); log(r, t, "추종자 찾음", 0, null, null);
    }
  }

  function step(r, dt) {
    if (r.offline > 0) { r.offline -= dt; if (r.offline <= 0) { r.online = true; emit("ALERT", null, r, "mate" + r.id + " 다시 연결", { reason: "online" }); } return; }
    var moving = r.path.length > 0;
    var speed = r.state === "FOLLOWING" ? 0.08 : 0.22;     // Pinky 실제 속도에 가깝게 (m/s)
    if (moving && r.state !== "FOLLOW_WAIT") {
      var p = r.path[0], dx = p.x - r.x, dy = p.y - r.y, d = Math.hypot(dx, dy), m = speed * dt;
      r.yaw = Math.atan2(dy, dx);
      if (d <= m) { r.x = p.x; r.y = p.y; r.node = p.node; r.path.shift(); if (!r.path.length) arrive(r); }
      else { r.x += dx / d * m; r.y += dy / d * m; }
    }
    if (r.state === "CHARGING") {
      r.battery = Math.min(100, r.battery + 2.2 * dt);
      if (r.battery >= 80) { r.state = "IDLE"; r.charging = false; log(r, null, "충전 완료", 0, null, { battery: Math.round(r.battery) }); }
    } else r.battery = Math.max(0, r.battery - (moving ? 0.25 : 0.01) * dt);
    if (r.state === "IDLE" && r.battery <= 30 && r.node === r.pad) {
      r.state = "CHARGING"; r.charging = true; log(r, null, "충전 시작", 0, null, { battery: Math.round(r.battery) });
    }
    if (r.timer > 0) { r.timer -= dt; if (r.timer <= 0) timerDone(r); }
    var t = task(r.task_id);
    if (t && t.status === "ASSIGNED" && /^(TO_STOP|TO_POINT|TO_CALL)$/.test(r.state)) { t.status = "IN_PROGRESS"; t.started_at = now(); }
    if (r.state === "FOLLOWING") {                     // 사람을 따라 천천히 이웃 지점으로
      if (!r.path.length) { var nb = adj[r.node].filter(function (n) { return !/^C\d$/.test(n[0]); }); var n = nb[Math.floor(Math.random() * nb.length)][0]; r.path = [{ node: n, x: N[n][0], y: N[n][1] }]; }
      r.lostIn -= dt;
      if (r.lostIn <= 0) { r.state = "FOLLOW_WAIT"; t.wait_reason = "lost"; r.timer = 3.5; emit("STATUS", t, r, "추종자 찾는 중", { wait_reason: "lost" }); log(r, t, "추종자 놓침", 0, null, { frames: 5 }); }
    }
    if (r.autoSD > 0) { r.autoSD -= dt; if (r.autoSD <= 0 && r.state === "LOAD_WAIT") stopDone(t, r.id); }
    if (r.autoDone > 0) { r.autoDone -= dt; if (r.autoDone <= 0 && t && t.type === "follow" && t.status !== "COMPLETED") followAct(t, "done"); }
  }

  // ---------- 작업 동작 (TK · SD · FL · TC) ----------
  function newTask(u, body) {
    var t = { id: nextTask++, type: body.type, status: "WAITING", user: u.user_id, user_name: u.nick_name, robot_id: null,
      requested_at: now(), assigned_at: null, started_at: null, finished_at: null };
    if (t.type === "load") { t.stops = body.stops.map(function (s) { return { location_id: s.location_id, kind: s.kind, done: false }; }); t.current = 0; }
    if (t.type === "patrol") { t.route_id = "ALL"; t.points = FARM.config.routes[0].points.slice(); t.current = 0; t.anomalies = 0; t._found = []; }
    if (t.type === "follow") { t.location_id = body.location_id; t.person_id = null; t.wait_reason = null; }
    tasks.push(t); assign(); return t;
  }
  function stopDone(t, robotNo) {
    var r = robot(t.robot_id), s = t.stops[t.current];
    s.done = true; log(r, t, "상하차 완료", t.current + 1, s.location_id, { robot_no: robotNo });
    if (t.current < t.stops.length - 1) {
      t.current++; goTo(r, t.stops[t.current].location_id, "TO_STOP");
      emit("STATUS", t, r, "다음 지점으로 이동", { location_id: t.stops[t.current].location_id });
    } else finish(t, r, "운반 완료");
  }
  function followAct(t, action) {
    var r = robot(t.robot_id);
    if (action === "pause") { r.state = "FOLLOW_WAIT"; r.timer = 0; r.path = []; t.wait_reason = "paused"; emit("STATUS", t, r, "추종 중단", { wait_reason: "paused" }); log(r, t, "추종 중단"); }
    if (action === "resume") { r.state = "FOLLOWING"; t.wait_reason = null; r.lostIn = 18; emit("STATUS", t, r, "추종 재개", { wait_reason: null }); log(r, t, "추종 재개"); }
    if (action === "done") { t.wait_reason = null; log(r, t, "추종 종료"); finish(t, r, "추종 완료"); }
  }

  // ---------- 화면에 내보내는 모양 (정의서 3.4 작업 객체) ----------
  function pub(t) {
    var o = {}; Object.keys(t).forEach(function (k) { if (k[0] !== "_") o[k] = Array.isArray(t[k]) ? JSON.parse(JSON.stringify(t[k])) : t[k]; });
    return o;
  }
  function state(after) {
    var cut = now() - 600;
    return {
      robots: robots.map(function (r) {
        return { id: r.id, state: r.state, x: +r.x.toFixed(2), y: +r.y.toFixed(2), yaw: +r.yaw.toFixed(2), battery: Math.round(r.battery),
          charging: r.charging, online: r.online, task_id: r.task_id,
          path: r.path.map(function (p) { return [p.x, p.y]; }) };         // path 는 모의에서만 (지도에 점선)
      }),
      tasks: tasks.filter(function (t) { return !t.finished_at || t.finished_at > cut; }).map(pub),
      queue: tasks.filter(function (t) { return t.status === "WAITING"; }).map(function (t) { return t.id; }),
      farm: farms.map(function (f) { return Object.assign({}, f, { temp_c: +f.temp_c.toFixed(1), humidity: Math.round(f.humidity) }); }),
      fm_ok: true,
      events: events.filter(function (e) { return e.seq > after; }),
      last_seq: seq, ts: now()
    };
  }

  // ---------- HTTP 흉내 ----------
  var BIRTH = /^\d{6}$/;
  function err(code, detail) { return { status: code, body: { detail: detail } }; }
  function ok(body, code) { return { status: code || 200, body: body }; }
  function handle(req) {
    var m = req.method, path = req.path.split("?")[0], q = {}, b = req.body || {};
    (req.path.split("?")[1] || "").split("&").forEach(function (kv) { if (kv) { var p = kv.split("="); q[decodeURIComponent(p[0])] = decodeURIComponent(p[1] || ""); } });
    var me = req.user ? user(req.user) : null;
    if (me && me.role === "admin" && req.user_name) me = Object.assign({}, me, { nick_name: req.user_name });   // 관리자는 들어올 때 적은 이름
    var info = function (u) { return { user_id: u.user_id, nick_name: u.nick_name, role: u.role }; };

    if (m === "POST" && path === "/login") {          // [LG] 작업자: 이름 + 생년월일
      var nm = (b.nick_name || "").trim(), bd = (b.birth || "").trim();
      if (!nm || !BIRTH.test(bd)) return err(400, "이름과 생년월일 6자리를 입력하세요");
      var w = USERS.find(function (u) { return u.role === "worker" && u.nick_name === nm && u.birth === bd; });
      if (!w) return err(401, "등록된 작업자가 아닙니다. 관리자에게 등록을 부탁하세요");
      return ok(info(w));
    }
    if (m === "POST" && path === "/login/admin") {    // [LA] 관리자: 이름 + 관리자 키
      if (!(b.nick_name || "").trim() || !b.key) return err(400, "이름과 관리자 키를 입력하세요");
      if (b.key !== ADMIN_KEY) return err(401, "관리자 키가 틀립니다");
      return ok({ user_id: 1, nick_name: b.nick_name.trim(), role: "admin" });
    }
    if (m === "POST" && path === "/logout") return ok(null, 204);
    if (!me) return err(401, "먼저 이름을 입력하세요");
    var admin = me.role === "admin";
    if (m === "GET" && path === "/me") return ok(info(me));

    // 계정 (UL · UA · UM · UD): 작업자 목록. 비밀번호가 없어 관리자가 알 비밀도 없다
    if (path === "/users" || /^\/users\/\d+$/.test(path)) {
      if (!admin) return err(403, "관리자만 할 수 있습니다");
      var row = function (u) { return { user_id: u.user_id, nick_name: u.nick_name, birth: u.birth, role: u.role }; };
      var dup = function (nm, bd, not) { return USERS.some(function (u) { return u !== not && u.nick_name === nm && u.birth === bd; }); };
      if (m === "GET") return ok({ users: USERS.filter(function (u) { return u.role === "worker"; }).map(row) });
      if (m === "POST") {
        var nn = (b.nick_name || "").trim(), nb = (b.birth || "").trim();
        if (!nn || !BIRTH.test(nb)) return err(400, "이름과 생년월일 6자리를 입력하세요");
        if (dup(nn, nb)) return err(409, "같은 이름 · 생년월일인 작업자가 이미 있습니다");
        var nu = { user_id: nextUser++, nick_name: nn, birth: nb, role: "worker" };
        USERS.push(nu); return ok(row(nu), 201);
      }
      if (m === "PATCH") {
        var tu = USERS.find(function (u) { return u.user_id === +path.split("/")[2] && u.role === "worker"; });
        if (!tu) return err(404, "없는 작업자입니다");
        if (!b.nick_name && !b.birth) return err(400, "바꿀 값이 없습니다");
        if (b.birth && !BIRTH.test(b.birth)) return err(400, "생년월일은 6자리 숫자입니다 (예: 880412)");
        if (dup((b.nick_name || tu.nick_name).trim(), b.birth || tu.birth, tu)) return err(409, "같은 이름 · 생년월일인 작업자가 이미 있습니다");
        if (b.nick_name) tu.nick_name = b.nick_name.trim();
        if (b.birth) tu.birth = b.birth;
        return ok(row(tu));
      }
      if (m === "DELETE") {                         // [UD] 작업자 삭제 (그만둔 사람)
        var di = USERS.findIndex(function (u) { return u.user_id === +path.split("/")[2] && u.role === "worker"; });
        if (di < 0) return err(404, "없는 작업자입니다");
        USERS.splice(di, 1); return ok(null, 204);
      }
    }
    if (m === "GET" && path === "/api/config") return ok(FARM.config);
    if (m === "GET" && path === "/api/state") return ok(state(+(q.after || 0)));

    if (m === "POST" && path === "/api/tasks") {
      if (!KIND_NAME[b.type]) return err(400, "작업 종류가 없습니다");
      if (b.type === "patrol" && !admin) return err(403, "순찰은 관리자만 요청할 수 있습니다");
      if (b.type === "load" && (!b.stops || !b.stops.length || b.stops.some(function (s) { return !LOC[s.location_id]; }))) return err(400, "지점을 고르세요");
      if (b.type === "follow" && !LOC[b.location_id]) return err(400, "호출 위치를 고르세요");
      return ok(pub(newTask(me, b)), 201);
    }
    var mh = path.match(/^\/api\/robots\/(\d+)\/home$/);       // [RC] 충전소로 복귀 (관리자) [시험용 TEST-RECALL, 시험 끝나면 지우기]
    if (m === "POST" && mh) {
      if (!admin) return err(403, "충전소 복귀는 관리자만 할 수 있습니다");
      var rh = robot(+mh[1]); if (!rh) return err(404, "없는 로봇입니다");
      if (rh.state === "CHARGING" || rh.state === "TO_CHARGER" || (rh.node === rh.pad && !rh.task_id)) return err(409, "이미 충전소에 있거나 가는 중입니다");
      var th = task(rh.task_id); if (th) { th.status = "CANCELED"; th.finished_at = now(); emit("DONE", th, rh, "관리자가 충전소로 복귀시킴 (작업 중단)"); }
      toCharger(rh); return ok({ robot_id: rh.id, state: rh.state, goal: rh.pad });
    }
    var mt = path.match(/^\/api\/tasks\/(\d+)(\/(stop_done|follow))?$/);
    if (mt) {
      var t = task(+mt[1]); if (!t) return err(404, "없는 작업입니다");
      if (!admin && t.user !== me.user_id) return err(403, "내 작업이 아닙니다");
      if (m === "DELETE" && !mt[2]) {
        if (t.status !== "WAITING") return err(409, "로봇이 배정된 작업은 취소할 수 없습니다");
        t.status = "CANCELED"; t.finished_at = now(); emit("DONE", t, null, "작업 취소"); return ok(pub(t));
      }
      if (m === "POST" && mt[3] === "stop_done") {
        var r = robot(t.robot_id);
        if (t.type !== "load" || !r || r.state !== "LOAD_WAIT") return err(409, "로봇이 상하차 대기가 아닙니다");
        if (+b.robot_no !== r.id) return err(400, "로봇 번호가 다릅니다");
        stopDone(t, +b.robot_no); return ok(pub(t));
      }
      if (m === "POST" && mt[3] === "follow") {
        var fr = robot(t.robot_id), a = b.action;
        if (t.type !== "follow" || !fr) return err(409, "추종 작업이 아닙니다");
        if (["pause", "resume", "done"].indexOf(a) < 0) return err(400, "없는 동작입니다");
        var okNow = a === "pause" ? (fr.state === "FOLLOWING" || (fr.state === "FOLLOW_WAIT" && t.wait_reason === "lost"))
                  : a === "resume" ? (fr.state === "FOLLOW_WAIT" && t.wait_reason === "paused")
                  : (fr.state === "FOLLOWING" || fr.state === "FOLLOW_WAIT");
        if (!okNow) return err(409, "지금은 할 수 없습니다");
        followAct(t, a); return ok(pub(t));
      }
    }
    var mf = path.match(/^\/api\/farm\/(\d+)\/control$/);
    if (m === "POST" && mf) {
      if (!admin) return err(403, "관리자만 할 수 있습니다");
      var f = farms.find(function (x) { return x.id === +mf[1]; }); if (!f) return err(404, "없는 장치입니다");
      if (["roof", "ac", "heater"].indexOf(b.target) >= 0) {           // 수동 · 자동 (모의 온도는 23 ~ 25°C 라 자동이면 모두 꺼짐)
        if (["auto", "on", "off"].indexOf(b.value) < 0) return err(400, "value 는 auto · on · off");
        var set = function (k, val) { f.manual = f.manual.filter(function (x) { return x !== k; }); if (val !== "auto") f.manual.push(k); f[k] = val === "on" ? 2 : 1; };
        set(b.target, b.value);
        var other = { ac: "heater", heater: "ac" }[b.target];
        if (b.value === "on" && other && f[other] === 2) set(other, "auto");
        return ok({ ok: true });
      }
      var v = +b.value;
      if (b.target === "light" && (v === 0 || v === 1)) f.light_on = v === 1;
      else if ((b.target === "servo1" || b.target === "servo2") && v >= 0 && v <= 180) f[b.target + "_deg"] = v;
      else return err(400, "값이 범위를 벗어났습니다");
      return ok({ farm_id: f.id, target: b.target, value: v }, 202);
    }
    if (m === "GET" && path === "/api/logs") {
      if (!admin) return err(403, "관리자만 할 수 있습니다");
      var rows = logs.slice().reverse().filter(function (l) {
        return (!q.robot_id || l.robot_id === +q.robot_id) && (!q.task_id || l.task_id === +q.task_id) &&
          (!q.event_type || l.event_type === q.event_type) && (!q.before || l.log_id < +q.before) &&
          (!q.from || l.logged_at >= q.from) && (!q.to || l.logged_at.slice(0, q.to.length) <= q.to);
      });
      var page = rows.slice(0, 100);
      return ok({ logs: page, next_before: rows.length > 100 ? page[99].log_id : null });
    }
    return err(404, "없는 주소입니다: " + m + " " + path);
  }

  // ---------- 처음 모습 + 데모 ----------
  (function seed() {
    var w2 = user(DEMO_W), ad = user(1);
    log(robot(1), null, "충전 완료", 0, null, { battery: 80 }, now() - 2400);
    log(robot(4), null, "충전 시작", 0, null, { battery: 29 }, now() - 1500);
    log(robot(2), { id: 1019 }, "상하차 완료", 2, "AISLE_4", { robot_no: 2 }, now() - 900);
    log(robot(3), { id: 1020 }, "순찰 시작", 0, null, { points: 8 }, now() - 1200);           // 끝난 순찰 1건 (모니터링 보고서)
    for (var p = 1; p <= 8; p++) {
      var pc = "P_0" + p;
      if (p === 3) log(robot(3), { id: 1020 }, "이상 감지", 3, pc, { target: "crop", kind: "pest", score: 0.74 }, now() - 1200 + p * 70 - 5);
      if (p === 7) log(robot(3), { id: 1020 }, "이상 감지", 7, pc, { target: "crop", kind: "disease", score: 0.88 }, now() - 600);
      log(robot(3), { id: 1020 }, "점검 완료", p, pc, null, now() - 1200 + p * 70);
    }
    log(robot(3), { id: 1020 }, "순찰 완료", 0, null, { anomalies: 2, counts: { fruits: 12, ripe: 7, half_ripe: 0, unripe: 5 } }, now() - 560);
    robot(4).state = "CHARGING"; robot(4).charging = true;
    // 처음엔 작업 없음: 로봇은 요청이 들어올 때만 움직인다 (2026-11-29 사용자 요청)
  })();
  var AUTO_DEMO = false, demoIn = 25, offlineIn = 50;
  function demo(dt) {
    demoIn -= dt; offlineIn -= dt;
    if (demoIn <= 0) {
      demoIn = 35 + Math.random() * 20;
      var w2 = user(DEMO_W), busy = tasks.some(function (t) { return t.user === DEMO_W && !t.finished_at; });
      if (!busy) newTask(w2, Math.random() < 0.6
        ? { type: "load", stops: [{ location_id: ["WH_LOAD_A", "WH_LOAD_B"][Math.floor(Math.random() * 2)], kind: "load" }, { location_id: "AISLE_" + (1 + Math.floor(Math.random() * 4)), kind: "unload" }] }
        : { type: "follow", location_id: ["AISLE_3", "GH_S_OUT", "R_C"][Math.floor(Math.random() * 3)] });
    }
    if (offlineIn <= 0) {                                  // 통신 끊김 흉내 (정의서 3.1: 2초 없으면 online false)
      offlineIn = 90 + Math.random() * 60;
      var r = robots.filter(function (x) { return !x.task_id; })[0];
      if (r) { r.online = false; r.offline = 8; emit("ALERT", null, r, "mate" + r.id + " 통신 끊김", { reason: "offline" }); }
    }
  }

  var last = now();
  function tick() {
    var t = now(), dt = Math.min(0.5, t - last); last = t;
    robots.forEach(function (r) { step(r, dt); });
    farms.forEach(function (f, i) {
      f.temp_c = 23.5 + i * 0.6 + Math.sin((t - T0) / 40 + i) * 1.2;
      f.humidity = 60 - i * 3 + Math.cos((t - T0) / 55 + i) * 4;
    });
    assign();
    if (AUTO_DEMO) demo(dt);      // 자동 데모(가짜 작업자 요청 · 통신 끊김 흉내)는 꺼 둠
  }
  return { handle: handle, tick: tick };
}
if (typeof module !== "undefined") module.exports = createFMSim;
