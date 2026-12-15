/* 작업자 화면 (폰 · 태블릿): 홈 → 요청(상하차 · 로봇 호출) → 내 작업 카드 → 로봇 번호 확인
   받기 = ST(0.5초) 중 내 작업과 그 로봇, 보내기 = TK · TC · SD · FL */
(function () {
  var $ = UI.$, h = UI.h;
  var me, S = { robots: [], tasks: [], queue: [] }, screen = "home", sig = "", minis = {};
  var demoDialog = false;
  var dismissed = {}; try { dismissed = JSON.parse(sessionStorage.getItem("fm_dismissed")) || {}; } catch (e) {}
  var ICON = {
    load: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="7" width="13" height="10" rx="1"/><path d="M16 10h3l2 3v4h-5"/><circle cx="7.5" cy="18" r="1.8"/><circle cx="17.5" cy="18" r="1.8"/></svg>',
    call: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="7" r="3.2"/><path d="M5 21c0-4 3-6.5 7-6.5s7 2.5 7 6.5"/></svg>'
  };
  function svgIcon(k) { var s = h("span"); s.innerHTML = ICON[k]; return s.firstChild; }

  function start() {
    me = API.me();
    var demo = !me && API.mode === "mock" && /[?&]demo/.test(location.search);
    (demo ? API.login("김현장", "880412") : me ? Promise.resolve(me) : API.get("/me")).then(function (u) {
      me = u; $("#me").textContent = u.nick_name; $("#logo").appendChild(UI.logo());
      $("#logout").addEventListener("click", function () { API.logout().then(function () { location.href = "index.html" + API.suffix; }); });
      return UI.loadConfig().then(function () {
        // 모의 모드 데모: ?demo=load · ?demo=follow → 바로 요청, ?demo=dialog → 상하차 대기가 되면 번호 확인 창
        var d = API.mode === "mock" && (location.search.match(/demo=(\w+)/) || [])[1];
        var lLocs = UI.cfg().locations.filter(function (l) { return l.uses.indexOf("load") >= 0; });
        var cLocs = UI.cfg().locations.filter(function (l) { return l.uses.indexOf("call") >= 0; });
        if ((d === "load" || d === "dialog") && lLocs.length) API.post("/api/tasks", { type: "load", stops: [{ location_id: lLocs[0].id, kind: "load" }, { location_id: (lLocs[1] || lLocs[0]).id, kind: "unload" }] });
        if (d === "follow" && cLocs.length) API.post("/api/tasks", { type: "follow", location_id: cLocs[0].id });
        if (d === "dialog") demoDialog = true;
        UI.poll(onState);
        if (d === "reqload") setTimeout(openLoad, 300);      // 캡처용: 상하차 요청 칸 열기
        if (d === "reqcall") setTimeout(openCall, 300);      // 캡처용: 로봇 호출 칸 열기
      });
    }).catch(function () { location.href = "index.html" + API.suffix; });
  }
  function onState(s) {
    S = s; $("#conn").textContent = "";
    s.events.forEach(function (e) {        // 내 작업 알림만 토스트
      var t = s.tasks.find(function (x) { return x.id === e.task_id; });
      if (t && t.user === me.user_id && (e.kind === "ASSIGNED" || e.kind === "DONE")) UI.toast(e.text, "ok");
    });
    if (screen === "home") renderHome();
  }
  function mine() {
    return S.tasks.filter(function (t) { return t.user === me.user_id && !dismissed[t.id]; }).sort(function (a, b) { return b.requested_at - a.requested_at; });
  }
  function robotOf(t) { return S.robots.find(function (r) { return r.id === t.robot_id; }); }

  // ---------- 홈 ----------
  function renderHome() {
    var list = mine();
    var key = JSON.stringify(list.map(function (t) {
      var r = robotOf(t);
      return [t.id, t.status, t.current, t.wait_reason, t.stop_mode, t.graph_wait_reason, t.actual_xy,
        r && r.state, r && r.online, r && r.canceling, r && r.scan_wait, r && r.aisle_pass && r.aisle_pass.phase,
        t.stops && t.stops.map(function (s) { return s.done; })];
    })) + S.queue.join();
    list.forEach(function (t) { var r = robotOf(t); if (minis[t.id] && r) minis[t.id].update(S.robots.filter(function (x) { return x.id === r.id; }), r.id); });
    if (key === sig) return; sig = key;
    var body = $("#body"); body.innerHTML = ""; $("#foot").hidden = true;
    list.forEach(function (t) { body.appendChild(card(t)); });
    body.appendChild(h("div", { class: "sec" }, list.length ? "새 요청" : "무엇을 할까요?"));
    body.appendChild(h("div", { class: "bigbtns" }, [
      h("button", { class: "bigbtn", onclick: function () { openLoad(); } }, [svgIcon("load"), "상하차 요청"]),
      h("button", { class: "bigbtn", onclick: function () { openCall(); } }, [svgIcon("call"), "로봇 호출"])]));
  }

  // ---------- 내 작업 카드 ----------
  var STEPS = { load: ["배정", "이동", "도킹", "대기", "끝"], follow: ["배정", "이동", "등록", "추종", "끝"] };
  function stepOf(t, r) {
    if (t.status === "COMPLETED" || t.status === "CANCELED" || t.status === "FAILED") return 5;
    if (t.status === "WAITING" || !r) return 0;
    return { TO_STOP: 1, DOCKING: 2, LOAD_WAIT: 3, TO_CALL: 1, GRAPH_WAIT: 2, REGISTERING: 2, FOLLOWING: 3, FOLLOW_WAIT: 3 }[r.state] || 1;
  }
  function card(t) {
    var r = robotOf(t), msg, sub = null, acts = [];
    var offer025 = r && r.aisle_pass && r.aisle_pass.phase === "OFFERED";
    var turn = r && t.status !== "COMPLETED" && (r.state === "LOAD_WAIT" || r.state === "REGISTERING" || r.state === "GRAPH_WAIT" || offer025 || (r.state === "FOLLOW_WAIT" && t.wait_reason === "lost"));
    var c = h("div", { class: "tcard" + (turn ? " turn" : "") });
    var stop = t.stops ? t.stops[t.current] : null;
    var here = stop ? UI.locName(stop.location_id)
      : t.requested_xy ? "클릭 지점 (" + t.requested_xy[0].toFixed(2) + ", " + t.requested_xy[1].toFixed(2) + ")"
      : t.location_id ? UI.locName(t.location_id) : "";
    var kindWord = stop && stop.kind === "load" ? "상차" : "하차";
    if (t.status === "WAITING") {
      var ahead = S.queue.indexOf(t.id);
      msg = "로봇을 기다리는 중"; sub = ahead > 0 ? "앞에 " + ahead + "건" : "곧 배정됩니다";
      acts.push(h("button", { class: "btn danger", onclick: function () { API.del("/api/tasks/" + t.id).then(function () { UI.toast("배정 대기 요청을 취소했습니다", "ok"); }).catch(fail); } }, "요청 취소"));  // [TC]
    } else if (t.status === "CANCELED") {
      msg = t.cancel_kind === "replaced" ? "새 호출로 대체되었습니다" : t.cancel_kind === "in_progress_stop" ? "주행을 정지했습니다" : "요청을 취소했습니다";
      if (t.actual_xy) sub = "정차 위치 (" + t.actual_xy[0].toFixed(3) + ", " + t.actual_xy[1].toFixed(3) + ")";
      acts.push(okBtn(t));
    } else if (t.status === "FAILED") {
      msg = "호출 경로 검증 거부"; sub = t.wait_reason || "안전하게 진입할 수 없는 위치입니다";
      acts.push(okBtn(t));
    } else if (t.status === "COMPLETED") {
      msg = t.type === "load" ? "운반 완료" : "호출 · 추종 완료"; sub = "로봇은 충전소로 돌아갑니다"; acts.push(okBtn(t));
    } else if (t.type === "load") {
      if (r.state === "LOAD_WAIT") {
        msg = here + "에서 " + kindWord + "하세요";
        acts.push(h("button", { class: "btn primary", onclick: function () { askRobotNo(t, kindWord); } }, kindWord + " 완료"));
        if (demoDialog) { demoDialog = false; setTimeout(function () { askRobotNo(t, kindWord); }, 0); }
      } else if (r.state === "DOCKING") msg = here + " 도착 · 자리 맞추는 중";
      else { msg = here + "(으)로 가는 중"; sub = (t.current + 1) + "번째 지점 / " + t.stops.length; }
    } else if (t.type === "follow") {
      if (r.state === "TO_CALL") {
        msg = here + "(으)로 오는 중";
        if (t.stop_mode === "GRAPH_WAIT" && t.planned_xy) {
          sub = (t.graph_wait_reason || "벽 여유 부족") + " → 연결선 (" + t.planned_xy[0].toFixed(2) + ", " + t.planned_xy[1].toFixed(2) + ") 대기 예정";
        }
      } else if (r.state === "GRAPH_WAIT") {
        msg = "그래프 연결선에서 대기 중";
        var distCm = t.click_distance_m != null ? " · 클릭 지점까지 " + Math.round(t.click_distance_m * 100) + "cm" : "";
        var actXy = t.actual_xy ? " · 정차 (" + t.actual_xy[0].toFixed(3) + ", " + t.actual_xy[1].toFixed(3) + ")" : "";
        sub = (t.graph_wait_reason || "찍은 지점 진입 불가") + actXy + distCm;
        acts.push(flBtn(t, "done", "호출 완료", "primary"));
      } else if (r.state === "REGISTERING") {
        msg = "호출 지점 도착 · 로봇 앞에 서세요";
        sub = t.actual_xy ? "정차 좌표 (" + t.actual_xy[0].toFixed(3) + ", " + t.actual_xy[1].toFixed(3) + ")" : "카메라가 작업자를 기억합니다";
        acts.push(flBtn(t, "done", "호출 완료", "primary"));
      } else if (r.state === "FOLLOWING") { msg = "따라가는 중"; acts.push(flBtn(t, "pause", "잠깐 멈춤", "")); }
      else if (t.wait_reason === "paused") { msg = "멈춰 있습니다"; acts.push(flBtn(t, "resume", "다시 따라오기", "primary")); }
      else { msg = "작업자를 찾는 중"; sub = "로봇 앞으로 와 주세요"; acts.push(flBtn(t, "pause", "잠깐 멈춤", "")); }
      if (r.state === "FOLLOWING" || r.state === "FOLLOW_WAIT") acts.push(flBtn(t, "done", "추종 끝내기", "danger"));
    }
    if (r && (t.status === "ASSIGNED" || t.status === "IN_PROGRESS")) {
      if (r.scan_wait) sub = (r.aisle_pass && r.aisle_pass.text) || ("라이다 일시 정지: " + r.scan_wait);
      if (offer025) {
        acts.unshift(h("button", { class: "btn primary", onclick: function () {
          API.post("/api/robots/" + r.id + "/aisle_pass", { action: "approve", token: r.aisle_pass.token }).then(function () { UI.toast("좁은길 비켜 가기를 시작합니다", "ok"); sig = ""; }).catch(fail);
        } }, "좁은길 비켜 가기"));
      }
      acts.push(h("button", { class: "btn danger", disabled: !!r.canceling, onclick: function () {
        API.post("/api/tasks/" + t.id + "/stop", { return_home: false }).then(function () { UI.toast("실행 중 정지 요청을 보냈습니다", "ok"); sig = ""; }).catch(fail);
      } }, r.canceling ? "정지 중…" : "주행 정지"));
    }
    var steps = STEPS[t.type] || ["배정", "이동", "점검", "점검", "끝"], st = stepOf(t, r);
    c.appendChild(h("div", { class: "head" }, [h("span", null, UI.TYPE[t.type] + " #" + t.id), h("span", { class: "sp" }), h("span", { class: "chip tk-" + t.status }, UI.TASK[t.status])]));
    c.appendChild(h("div", { class: "prog" }, steps.map(function (_, i) { return h("i", { class: i < st ? "done" : i === st ? "cur" : "" }); })));
    c.appendChild(h("div", { class: "msg" }, msg));
    if (sub) c.appendChild(h("div", { class: "sub" }, sub));
    if (r && t.status !== "COMPLETED" && t.status !== "CANCELED" && t.status !== "FAILED") {
      var stInfo = UI.STATE[r.state] || [r.state, "idle"];
      c.appendChild(h("div", { class: "bot" }, [h("span", { class: "plate" }, [h("small", null, "mate"), h("b", null, String(r.id))]), h("div", null, [h("b", null, "mate" + r.id),
        h("span", { class: "muted" }, r.online ? stInfo[0] : "통신 끊김 — 잠시 기다려 주세요")]), h("span", { class: "sp" }), UI.batt(r.battery)]));
      if (/^(TO_STOP|TO_CALL|GRAPH_WAIT|REGISTERING|FOLLOWING|FOLLOW_WAIT)$/.test(r.state)) {
        if (!minis[t.id]) { var box = h("div", { class: "mini" }); minis[t.id] = UI.Map(box, { labels: false, dim: r.id }); minis[t.id].box = box; }
        minis[t.id].update(S.robots.filter(function (x) { return x.id === r.id; }), r.id);
        c.appendChild(minis[t.id].box);
      }
    }
    if (t.stops) c.appendChild(h("div", { class: "stops" }, t.stops.map(function (s, i) {
      return h("div", { class: s.done ? "done" : i === t.current && t.status !== "COMPLETED" ? "now" : "" }, [h("span", { class: "k" }, s.kind === "load" ? "상차" : "하차"), UI.locName(s.location_id)]);
    })));
    if (acts.length) c.appendChild(h("div", { class: "acts" }, acts));
    return c;
  }
  function okBtn(t) { return h("button", { class: "btn", onclick: function () { dismissed[t.id] = 1; try { sessionStorage.setItem("fm_dismissed", JSON.stringify(dismissed)); } catch (e) {} sig = ""; renderHome(); } }, "확인"); }
  function flBtn(t, action, label, cls) {    // [FL]
    return h("button", { class: "btn " + cls, onclick: function () { API.post("/api/tasks/" + t.id + "/follow", { action: action }).then(function () { sig = ""; }).catch(fail); } }, label);
  }
  function fail(e) { UI.toast(e.message, "bad"); }

  // ---------- 로봇 번호 확인 → [SD] ----------
  function askRobotNo(t, kindWord) {
    var pick = 0, bg, pad = h("div", { class: "numpad" }, UI.cfg().robots.map(function (r) {
      var b = h("button", { onclick: function () { pick = r.id; UI.$$(".numpad button").forEach(function (x) { x.classList.remove("on"); }); b.classList.add("on"); go.disabled = false; } }, String(r.id)); return b;
    }));
    var go = h("button", { class: "btn primary", disabled: true, onclick: function () {
      API.post("/api/tasks/" + t.id + "/stop_done", { robot_no: pick }).then(function () { bg.remove(); UI.toast(kindWord + " 완료", "ok"); sig = ""; }).catch(fail);
    } }, "확인");
    bg = document.body.appendChild(h("div", { class: "dim-bg", onclick: function (ev) { if (ev.target === bg) bg.remove(); } },
      h("div", { class: "dialog" }, [h("h2", null, "로봇 화면의 번호를 누르세요"), pad, go, h("button", { class: "btn", onclick: function () { bg.remove(); } }, "닫기")])));
  }

  // ---------- 상하차 요청 [TK] ----------
  function sheet(title, content, footLabel, onSend) {
    screen = "sheet"; sig = "";
    var body = $("#body"); body.innerHTML = "";
    body.appendChild(h("div", { class: "sheet" }, [h("button", { class: "btn sm", onclick: back }, "← 뒤로"), h("h2", { style: "margin-top:12px" }, title)]));
    content.forEach(function (c) { body.appendChild(c); });
    var foot = $("#foot"); foot.hidden = false; foot.replaceChildren(h("button", { class: "btn primary", onclick: onSend }, footLabel));
  }
  function back() { screen = "home"; sig = ""; renderHome(); window.scrollTo(0, 0); }
  function openLoad() {
    var locs = UI.cfg().locations.filter(function (l) { return l.uses.indexOf("load") >= 0; });
    var stops = locs.length ? [{ location_id: locs[0].id, kind: "load" }, { location_id: (locs[1] || locs[0]).id, kind: "unload" }] : [];
    var list = h("div", { class: "stack", style: "gap:10px" });
    function draw() {
      list.innerHTML = "";
      stops.forEach(function (s, i) {
        var sel = h("select", { style: "padding:12px;font-size:15px", onchange: function () { s.location_id = sel.value; } }, locs.map(function (l) { return h("option", { value: l.id, selected: l.id === s.location_id }, l.name); }));
        list.appendChild(h("div", { class: "tcard", style: "padding:12px;gap:10px" }, [
          h("div", { class: "head" }, [h("span", null, (i + 1) + "번째 지점"), h("span", { class: "sp" }), stops.length > 1 ? h("button", { class: "btn sm", onclick: function () { stops.splice(i, 1); draw(); } }, "빼기") : null]),
          sel, h("div", { class: "seg" }, [["load", "상차"], ["unload", "하차"]].map(function (k) { return h("button", { class: s.kind === k[0] ? "on" : "", style: "padding:10px 0", onclick: function () { s.kind = k[0]; draw(); } }, k[1]); }))]));
      });
      list.appendChild(h("button", { class: "btn", style: "padding:12px", onclick: function () {
        var nx = locs[stops.length % Math.max(1, locs.length)];
        if (nx) stops.push({ location_id: nx.id, kind: "unload" });
        draw();
      } }, "+ 지점 추가"));
    }
    draw();
    sheet("상하차 요청", [list], "요청 보내기", function () {
      API.post("/api/tasks", { type: "load", stops: stops }).then(function () { back(); }).catch(fail);
    });
  }
  // ---------- 로봇 호출 (등록 지점 + 지도 자유 좌표 클릭 + 대체 호출) [TK] ----------
  function openCall() {
    var pick = null, pickXY = null, grid = h("div", { class: "locgrid" });
    var hasActiveCall = mine().some(function (t) { return t.type === "follow" && (t.status === "ASSIGNED" || t.status === "IN_PROGRESS"); });
    var replaceCall = hasActiveCall;
    var statusEl = h("div", { class: "muted", style: "margin:8px 0;font-weight:600" }, "지도에서 원하는 위치를 누르거나 아래 버튼을 고르세요.");
    var mapBox = h("div", { class: "mini", style: "height:260px;margin-bottom:10px;cursor:crosshair" });
    var callMap = null;
    function syncDraft() {
      if (!callMap) return;
      if (pickXY) {
        callMap.draft([{ x: pickXY[0], y: pickXY[1], n: "★", label: "(" + pickXY[0].toFixed(2) + "," + pickXY[1].toFixed(2) + ")" }]);
        statusEl.textContent = "선택 좌표: (" + pickXY[0].toFixed(3) + " m, " + pickXY[1].toFixed(3) + " m)";
      } else if (pick) {
        callMap.draft([{ location_id: pick, n: "★", label: UI.locName(pick) }]);
        statusEl.textContent = "선택 지점: " + UI.locName(pick);
      } else {
        callMap.draft([]);
      }
    }
    UI.cfg().locations.filter(function (l) { return l.uses.indexOf("call") >= 0; }).forEach(function (l) {
      var b = grid.appendChild(h("button", { onclick: function () {
        pick = l.id; pickXY = null;
        UI.$$(".locgrid button").forEach(function (x) { x.classList.remove("on"); }); b.classList.add("on");
        syncDraft();
      } }, l.name.replace("재배지 ", "")));
    });
    var repRow = null;
    if (hasActiveCall) {
      var chk = h("input", { type: "checkbox", checked: replaceCall, onchange: function () { replaceCall = chk.checked; } });
      repRow = h("label", { class: "muted", style: "display:flex;align-items:center;gap:8px;margin-top:8px" }, [chk, "진행 중인 이전 호출을 정지하고 새 위치로 대체"]);
    }
    sheet("지금 어디에 있나요?", [mapBox, statusEl, grid, repRow, h("div", { class: "muted", style: "margin-top:8px" }, "벽 옆 등 좁은 지점은 연결선 위 안전한 위치에서 그래프 대기합니다.")].filter(Boolean), "로봇 부르기", function () {
      if (!pick && !pickXY) return UI.toast("지도에서 위치를 찍거나 버튼을 고르세요", "bad");
      var body = pickXY ? { type: "follow", x: pickXY[0], y: pickXY[1] } : { type: "follow", location_id: pick };
      if (replaceCall) body.replace = true;
      API.post("/api/tasks", body).then(function (t) {
        if (t.stop_mode === "GRAPH_WAIT") UI.toast("벽 여유가 좁아 그래프 연결선에서 대기할 예정입니다", "ok");
        back();
      }).catch(fail);
    });
    callMap = UI.Map(mapBox, {
      labels: false,
      onLoc: function (l) {
        if (l.uses.indexOf("call") < 0) return;
        pick = l.id; pickXY = null;
        UI.$$(".locgrid button").forEach(function (x) { x.classList.remove("on"); });
        syncDraft();
      },
      onMapClick: function (x, y) {
        pickXY = [x, y]; pick = null;
        UI.$$(".locgrid button").forEach(function (x) { x.classList.remove("on"); });
        syncDraft();
      }
    });
    callMap.update(S.robots, null);
  }

  start();
})();
