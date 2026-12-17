/* 작업자 화면 (폰 · 태블릿): 홈 → 요청(상하차 · 추종 호출) → 내 작업 카드 → 로봇 번호 확인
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
        if (d === "load" || d === "dialog") API.post("/api/tasks", { type: "load", stops: [{ location_id: "3-2", kind: "load" }, { location_id: "F2M", kind: "unload" }] });
        if (d === "follow") API.post("/api/tasks", { type: "follow", location_id: "F2M" });
        if (d === "dialog") demoDialog = true;
        UI.poll(onState);
        if (d === "reqload") setTimeout(openLoad, 300);      // 캡처용: 상하차 요청 칸 열기
        if (d === "reqcall") setTimeout(openCall, 300);      // 캡처용: 추종 호출 칸 열기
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
    var key = JSON.stringify(list.map(function (t) { var r = robotOf(t); return [t.id, t.status, t.current, t.wait_reason, r && r.state, r && r.online, r && r.follow && r.follow.state, r && r.follow && r.follow.wait, r && r.ai_seen, r && r.obstacle, r && r.stuck, t.stops && t.stops.map(function (s) { return s.done; })]; })) + S.queue.join();
    list.forEach(function (t) { var r = robotOf(t); if (minis[t.id] && r) minis[t.id].update(S.robots.filter(function (x) { return x.id === r.id; }), r.id); });
    if (key === sig) return; sig = key;
    var body = $("#body"); body.innerHTML = ""; $("#foot").hidden = true;
    list.forEach(function (t) { body.appendChild(card(t)); });
    body.appendChild(h("div", { class: "sec" }, list.length ? "새 요청" : "무엇을 할까요?"));
    body.appendChild(h("div", { class: "bigbtns" }, [
      h("button", { class: "bigbtn", onclick: function () { openLoad(); } }, [svgIcon("load"), "상하차 요청"]),
      h("button", { class: "bigbtn", onclick: function () { openCall(); } }, [svgIcon("call"), "추종 호출"])]));
  }

  // ---------- 내 작업 카드 ----------
  var STEPS = { load: ["배정", "이동", "도킹", "대기", "끝"], follow: ["배정", "이동", "등록", "추종", "끝"] };
  function stepOf(t, r) {
    if (t.status === "COMPLETED" || t.status === "CANCELED" || t.status === "FAILED") return 5;
    if (t.status === "WAITING" || !r) return 0;
    return { TO_STOP: 1, DOCKING: 2, LOAD_WAIT: 3, TO_CALL: 1, REGISTERING: 2, FOLLOWING: 3, FOLLOW_WAIT: 3 }[r.state] || 1;
  }
  function card(t) {
    var r = robotOf(t), msg, sub = null, acts = [];
    var turn = r && !t.finished_at && (r.state === "LOAD_WAIT" || r.state === "REGISTERING" || (r.state === "FOLLOW_WAIT" && ["blocked", "depth"].indexOf(t.wait_reason) >= 0) ||
      (r.state === "FOLLOWING" && r.follow && r.follow.state === "WAIT" && r.follow.wait === "lost"));   // 로봇이 놓쳤다고 알림 → 작업자가 로봇 앞으로
    var c = h("div", { class: "tcard" + (turn ? " turn" : "") });     // 사람 = 카드 전체 형광
    var stop = t.stops ? t.stops[t.current] : null, here = stop ? UI.locName(stop.location_id) : t.location_id ? UI.locName(t.location_id) : "";
    var kindWord = stop && stop.kind === "load" ? "상차" : "하차";
    if (t.status === "WAITING") {
      var ahead = S.queue.indexOf(t.id);
      msg = "로봇을 기다리는 중"; sub = ahead > 0 ? "앞에 " + ahead + "건" : "곧 배정됩니다";
      acts.push(h("button", { class: "btn danger", onclick: function () { API.del("/api/tasks/" + t.id).then(function () { UI.toast("요청을 취소했습니다", "ok"); }).catch(fail); } }, "요청 취소"));  // [TC]
    } else if (t.status === "CANCELED" || t.status === "FAILED") {
      if (t.end_reason === "관리자 복귀") {        // 관리자가 충전소로 돌려보냄: 실패(이동이 계속 실패) · 취소(그 밖)
        msg = t.status === "FAILED" ? "로봇 이동 실패로 작업을 못 끝냈어요" : "관리자가 작업을 중단했어요"; sub = "로봇은 충전소로 돌아갑니다";
      } else msg = "요청을 취소했습니다";
      acts.push(okBtn(t));
    } else if (t.status === "COMPLETED") {
      msg = t.type === "load" ? "운반 완료" : "추종 완료"; sub = "로봇은 충전소로 돌아갑니다"; acts.push(okBtn(t));
    } else if (t.type === "load") {
      if (r.state === "LOAD_WAIT") {
        msg = here + "에서 " + kindWord + "하세요";
        acts.push(h("button", { class: "btn primary", onclick: function () { askRobotNo(t, kindWord); } }, kindWord + " 완료"));
        if (demoDialog) { demoDialog = false; setTimeout(function () { askRobotNo(t, kindWord); }, 0); }
      } else if (r.state === "DOCKING") msg = here + " 도착 · 자리 맞추는 중";
      else { msg = here + "(으)로 가는 중"; sub = (t.current + 1) + "번째 지점 / " + t.stops.length; }
    } else if (t.type === "follow") {
      if (r.state === "TO_CALL") msg = here + "(으)로 오는 중";
      else if (r.state === "REGISTERING") { msg = "로봇 앞에 서세요"; sub = "카메라가 작업자를 기억합니다"; }
      else if (r.state === "FOLLOWING") {         // 로봇이 보낸 상태 그대로 · AI 답
        msg = UI.followText(r); sub = UI.aiText(r) || null;
        if (r.follow && r.follow.wait === "lost") sub = "로봇 앞으로 와 주세요" + (sub ? " · " + sub : "");
        acts.push(flBtn(t, "pause", "잠깐 멈춤", ""));
      }
      else if (["paused", "blocked", "depth"].indexOf(t.wait_reason) >= 0) {   // 작업자가 푸는 대기 (blocked · depth = 로봇이 스스로 멈춤, 12-16)
        msg = { paused: "멈춰 있습니다", blocked: "길이 막혀 멈췄습니다", depth: "위험 감지로 멈췄습니다" }[t.wait_reason];
        if (t.wait_reason !== "paused") sub = "주변을 확인하고 다시 따라오기를 눌러 주세요";
        acts.push(flBtn(t, "resume", "다시 따라오기", "primary"));
      }
      else if (t.wait_reason === "yield") { msg = "다른 로봇이 지나가는 중"; sub = "잠깐 기다려 주세요"; acts.push(flBtn(t, "pause", "잠깐 멈춤", "")); }
      if (r.state === "FOLLOWING" || r.state === "FOLLOW_WAIT") acts.push(flBtn(t, "done", "추종 끝내기", "danger"));
    }
    var steps = STEPS[t.type] || ["배정", "이동", "점검", "점검", "끝"], st = stepOf(t, r);
    c.appendChild(h("div", { class: "head" }, [h("span", null, UI.TYPE[t.type] + " #" + t.id), h("span", { class: "sp" }), h("span", { class: "chip tk-" + t.status }, UI.TASK[t.status])]));
    c.appendChild(h("div", { class: "prog" }, steps.map(function (_, i) { return h("i", { class: i < st ? "done" : i === st ? "cur" : "" }); })));
    c.appendChild(h("div", { class: "msg" }, msg));
    if (sub) c.appendChild(h("div", { class: "sub" }, sub));
    if (r && !t.finished_at) {
      c.appendChild(h("div", { class: "bot" }, [h("span", { class: "plate" }, [h("small", null, "mate"), h("b", null, String(r.id))]), h("div", null, [h("b", null, "mate" + r.id),
        h("span", { class: "muted" }, !r.online ? "통신 끊김 — 잠시 기다려 주세요" : r.stuck ? "이동이 계속 실패해 멈췄어요 · 관리자 확인 중"
          : r.obstacle ? "장애물 앞에서 멈춤 (" + r.obstacle + ")" : UI.STATE[r.state][0])]), h("span", { class: "sp" }), UI.batt(r.battery)]));
      if (/^(TO_STOP|TO_CALL|FOLLOWING|FOLLOW_WAIT)$/.test(r.state)) {
        if (!minis[t.id]) { var box = h("div", { class: "mini" }); minis[t.id] = UI.Map(box, { labels: false, dim: r.id }); minis[t.id].box = box; }
        minis[t.id].update(S.robots.filter(function (x) { return x.id === r.id; }), r.id);
        c.appendChild(minis[t.id].box);
      }
    }
    if (t.stops) c.appendChild(h("div", { class: "stops" }, t.stops.map(function (s, i) {
      return h("div", { class: s.done ? "done" : i === t.current && !t.finished_at ? "now" : "" }, [h("span", { class: "k" }, s.kind === "load" ? "상차" : "하차"), UI.locName(s.location_id)]);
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
    var stops = [{ location_id: UI.defLoc("load"), kind: "load" }, { location_id: UI.defLoc("unload"), kind: "unload" }];
    var locs = UI.cfg().locations.filter(function (l) { return l.uses.indexOf("load") >= 0; });
    var list = h("div", { class: "stack", style: "gap:10px" });
    function draw() {
      list.innerHTML = "";
      stops.forEach(function (s, i) {
        var sel = h("select", { style: "padding:12px;font-size:15px", onchange: function () { s.location_id = sel.value; } }, locs.map(function (l) { return h("option", { value: l.id, selected: l.id === s.location_id }, l.name); }));
        list.appendChild(h("div", { class: "tcard", style: "padding:12px;gap:10px" }, [
          h("div", { class: "head" }, [h("span", null, (i + 1) + "번째 지점"), h("span", { class: "sp" }), stops.length > 1 ? h("button", { class: "btn sm", onclick: function () { stops.splice(i, 1); draw(); } }, "빼기") : null]),
          sel, h("div", { class: "seg" }, [["load", "상차"], ["unload", "하차"]].map(function (k) { return h("button", { class: s.kind === k[0] ? "on" : "", style: "padding:10px 0", onclick: function () { s.kind = k[0]; draw(); } }, k[1]); }))]));
      });
      list.appendChild(h("button", { class: "btn", style: "padding:12px", onclick: function () { stops.push({ location_id: UI.defLoc("unload"), kind: "unload" }); draw(); } }, "+ 지점 추가"));
    }
    draw();
    sheet("상하차 요청", [list], "요청 보내기", function () {
      API.post("/api/tasks", { type: "load", stops: stops }).then(function () { back(); }).catch(fail);
    });
  }
  // ---------- 추종 호출 [TK] ----------
  function openCall() {
    var pick = null, grid = h("div", { class: "locgrid" });
    UI.cfg().locations.filter(function (l) { return l.uses.indexOf("call") >= 0; }).forEach(function (l) {
      var b = grid.appendChild(h("button", { onclick: function () { pick = l.id; UI.$$(".locgrid button").forEach(function (x) { x.classList.remove("on"); }); b.classList.add("on"); } }, l.name.replace("재배지 ", "")));
    });
    sheet("지금 어디에 있나요?", [grid, h("div", { class: "muted" }, "로봇이 오면 앞에 서세요. 그 뒤로 따라옵니다.")], "로봇 부르기", function () {
      if (!pick) return UI.toast("위치를 고르세요", "bad");
      API.post("/api/tasks", { type: "follow", location_id: pick }).then(function () { back(); }).catch(fail);
    });
  }

  start();
})();
