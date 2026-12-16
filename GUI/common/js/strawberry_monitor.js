/* Read-only strawberry inspection embedded in the administrator's patrol view. */
var StrawberryMonitor = (function () {
  var $ = UI.$, h = UI.h, base = "/api/strawberry";
  var task = null, session = null, pinned = false, poll = null, timer = null, detail = null;
  var cards = new Map();
  var names = {
    ripe: "완숙", semiripe: "반숙", unripe: "미숙",
    uncertain: "판정 불확실", failed: "검사 실패", not_inspected: "검사 미수행",
    queued: "검사 대기", running: "검사 중", completed: "검사 완료", checking: "상태 확인 중",
    ripeness: "숙성도", disease: "병해"
  };
  var sessionStates = { RUNNING: "검사 진행 중", COMPLETED: "검사 종료", FAILED: "검사 실패", CANCELLED: "검사 취소" };

  function sessionUrl() { return base + "/sessions/" + encodeURIComponent(session); }
  function cropUrl(url, id, observation) {
    return url + "/crops/" + encodeURIComponent(id) + "/" + encodeURIComponent(observation);
  }
  function stopVideo() {
    var img = $("#strawberry-video");
    img.hidden = true;
    img.removeAttribute("src");
  }
  function resetData(message) {
    closeDetail();
    stopVideo();
    cards.clear();
    $("#strawberry-crops").replaceChildren();
    $("#strawberry-picker").hidden = true;
    $("#strawberry-data").hidden = true;
    $("#strawberry-context").textContent = task === null ? "" : "순찰 #" + task;
    $("#strawberry-status").textContent = message;
  }
  function cancelPoll() {
    clearTimeout(timer);
    if (poll) poll.abort();
    poll = null;
  }
  function show(id) {
    if (API.mode !== "server" || task === id) return;
    cancelPoll();
    task = id;
    session = null;
    pinned = false;
    $("#strawberry-monitor").hidden = id === null;
    resetData("검사 세션 확인 중");
    if (id !== null) refresh();
  }
  function syncSession(list) {
    var picker = $("#strawberry-session"), key = list.map(function (it) { return it.session; }).join(",");
    if (picker.dataset.key !== key) {
      picker.replaceChildren(...list.map(function (it) {
        return h("option", { value: it.session }, (it.location_id || "검사 구역 미지정") + " · " + it.session.slice(4, 12));
      }));
      picker.dataset.key = key;
    }
    var next = pinned && list.some(function (it) { return it.session === session; }) ? session : (list[0] || {}).session;
    if ((next || null) !== session) {
      resetData("검사 세션 확인 중");
      session = next || null;
    }
    if (session) picker.value = session;
    $("#strawberry-picker").hidden = list.length < 2;
  }
  async function refresh() {
    if (task === null || poll) return;
    var request = new AbortController();
    poll = request;
    try {
      var responses = await Promise.all([
        API.get(base + "/health", request.signal),
        API.get(base + "/sessions?task_id=" + encodeURIComponent(task), request.signal)
      ]);
      if (poll !== request) return;
      var health = responses[0], list = responses[1].sessions;
      syncSession(list);
      if (!session) {
        resetData(health.strawberry_ready ? "AI 연결됨 · 검사 대기" : "AI 연결됨 · 모델 준비 안 됨");
        return;
      }
      var data = await API.get(sessionUrl() + "/monitor", request.signal);
      if (poll !== request || data.session.session !== session) return;
      render(data, health.strawberry_ready);
    } catch (error) {
      if (poll === request) resetData("검사 데이터 연결 끊김 · " + error.message);
    } finally {
      if (poll === request) {
        poll = null;
        timer = setTimeout(refresh, 1000);
      }
    }
  }
  function render(data, ready) {
    var info = data.session, running = info.status === "RUNNING";
    $("#strawberry-context").textContent = [
      "순찰 #" + task, info.robot_id || "차량 미지정", info.location_id || "검사 구역 미지정", "세션 " + info.session
    ].join(" · ");
    $("#strawberry-status").textContent = (ready ? "AI 연결됨" : "AI 연결됨 · 모델 준비 안 됨") +
      " · " + (sessionStates[info.status] || "세션 상태 확인 중");
    $("#strawberry-data").hidden = false;
    renderVideo(data.video, running, ready);
    var tracking = data.tracking_count;
    $("#strawberry-tracking").textContent = ready && tracking !== null ?
      tracking ? "현재 추적 중 " + tracking + "개" : "현재 검출 객체 없음" : "";
    renderCards(data.recent);
    $("#strawberry-total").textContent = data.summary.finalized_count + "개";
    $("#strawberry-summary-state").textContent = running ? "진행 중 집계" :
      sessionStates[info.status] ? "세션 종료 시점 집계" : "현재 저장된 결과";
    $("#strawberry-summary").replaceChildren(...["ripeness", "disease"].map(function (kind) {
      return h("section", {}, [
        h("h4", {}, names[kind]),
        h("dl", { class: "strawberry-counts" }, Object.entries(data.summary.attributes[kind]).flatMap(function (entry) {
          return [h("dt", {}, names[entry[0]] || entry[0]), h("dd", { class: "num" }, entry[1] + "개")];
        }))
      ]);
    }));
  }
  function renderVideo(video, running, ready) {
    var img = $("#strawberry-video"), message = $("#strawberry-video-message");
    if (!video.available || running && (!video.live || !ready)) {
      stopVideo();
      message.hidden = false;
      message.textContent = video.available ? "새 영상 수신 대기 중" : "검사 영상 대기 중";
      return;
    }
    var url = sessionUrl() + "/preview.mjpg";
    message.hidden = true;
    if (img.getAttribute("src") !== url) {
      img.hidden = false;
      img.src = url;
    }
  }
  function renderCards(rows) {
    var panel = $("#strawberry-crops"), next = new Map();
    for (var row of rows) {
      var key = row.object_uuid + "/" + row.observation_id;
      var card = cards.get(key);
      if (!card) {
        var badge = h("span", { class: "chip" }), notes = h("small", { class: "muted" });
        var image = h("img", { src: cropUrl(sessionUrl(), row.object_uuid, row.observation_id),
          alt: "객체 " + row.object_uuid.slice(0, 8) + " 대표 크롭" });
        var button = h("button", { type: "button", class: "strawberry-crop",
          onclick: openObject.bind(null, row.object_uuid) },
          [image, h("span", { class: "num" }, row.object_uuid.slice(0, 8)), badge, notes]);
        card = { el: button, badge: badge, notes: notes };
      }
      card.badge.textContent = names[row.progress];
      card.notes.textContent = row.outcomes.map(function (outcome) {
        return names[outcome.kind] + " " + names[outcome.state];
      }).join(" · ");
      next.set(key, card);
    }
    if (!rows.length && (cards.size || !panel.firstChild)) {
      panel.replaceChildren(h("p", { class: "muted" }, "검사할 대표 크롭 대기 중"));
    } else if (rows.length && Array.from(cards.keys()).join() !== Array.from(next.keys()).join()) {
      panel.replaceChildren(...Array.from(next.values(), function (card) { return card.el; }));
    }
    cards = next;
  }
  function closeDetail() {
    if (detail) detail.abort();
    detail = null;
    var box = $("#strawberry-detail");
    if (box.open) box.close();
    $("#strawberry-detail-body").replaceChildren();
  }
  async function loadDetail(path, renderDetail) {
    if (!session) return;
    if (detail) detail.abort();
    var request = new AbortController();
    detail = request;
    var dialog = $("#strawberry-detail"), body = $("#strawberry-detail-body");
    if (!dialog.open) dialog.showModal();
    body.replaceChildren(h("p", { role: "status" }, "조회 중"));
    try {
      var data = await API.get(sessionUrl() + path, request.signal);
      if (detail === request && dialog.open) renderDetail(body, data);
    } catch (error) {
      if (detail === request && dialog.open) body.textContent = error.message;
    }
  }
  function showResults(offset) {
    var limit = 20;
    loadDetail("/results?limit=" + limit + "&offset=" + offset, function (body, data) {
      body.replaceChildren(...data.results.map(function (row) {
        var attrs = row.result.attributes || {};
        return h("p", { class: "strawberry-result-row" }, [
          h("button", { class: "btn sm num", type: "button", onclick: openObject.bind(null, row.object_uuid) }, row.object_uuid.slice(0, 8)),
          h("span", {}, attributeLabel(attrs.ripeness, "ripeness") + " · " + attributeLabel(attrs.disease, "disease"))
        ]);
      }));
      if (!data.results.length) body.appendChild(h("p", {}, "이 페이지에 확정 결과가 없습니다"));
      if (offset) body.appendChild(h("button", { class: "btn sm", onclick: showResults.bind(null, offset - limit) }, "이전"));
      if (data.results.length === limit) body.appendChild(h("button", { class: "btn sm", onclick: showResults.bind(null, offset + limit) }, "다음"));
    });
  }
  function attributeLabel(item, kind) {
    if (!item || item.inspection_executed === false) return names.not_inspected;
    if (item.state === "FAILED") return names.failed;
    var attrs = item.result && item.result.attributes;
    if (item.state !== "COMPLETED" || !attrs) return names.uncertain;
    return kind === "ripeness" ? names[(attrs.ripeness || {}).label] || names.uncertain : attrs.class_name || names.uncertain;
  }
  function openObject(uid) {
    loadDetail("/objects/" + encodeURIComponent(uid), function (body, data) {
      var result = data.result || {}, attrs = result.attributes || {}, location = result.robot_pose;
      body.replaceChildren(h("p", { class: "num" }, uid));
      body.appendChild(h("p", {}, data.result ? "숙성도 " + attributeLabel(attrs.ripeness, "ripeness") +
        " · 병해 " + attributeLabel(attrs.disease, "disease") : "확정 결과 대기 중"));
      if (data.result) {
        body.appendChild(h("p", {}, result.pose_valid && location ?
          "관측 당시 차량 위치 · " + (result.coordinate_frame || "좌표계 미상") + " · " +
          ["x", "y", "yaw"].map(function (key) { return key + " " + (location[key] ?? "—"); }).join(" · ") :
          "관측 당시 차량 위치 확인 불가"));
        body.appendChild(h("p", { class: "muted" }, [result.robot_id ? "차량 " + result.robot_id : null,
          result.camera_side ? "카메라 " + result.camera_side : null,
          result.capture_timestamp ? "촬영 " + new Date(result.capture_timestamp * 1000).toLocaleString("ko-KR") : null,
          result.pose_timestamp ? "위치 메시지 " + new Date(result.pose_timestamp * 1000).toLocaleString("ko-KR") : null
        ].filter(Boolean).join(" · ")));
      }
      var roles = { representative: "대표 크롭", alternate: "예비 크롭", selected: "추가 관측 크롭" };
      body.appendChild(h("div", { class: "strawberry-crops" }, data.observations.map(function (obs) {
        var used = ["ripeness", "disease"].filter(function (kind) {
          return attrs[kind] && attrs[kind].result && attrs[kind].result.observation_id === obs.observation_id;
        });
        return h("figure", { class: "strawberry-crop" }, [
          h("img", { src: cropUrl(sessionUrl(), uid, obs.observation_id), alt: roles[obs.role] }),
          h("figcaption", {}, roles[obs.role] + (used.length ? " · " + used.map(function (kind) { return names[kind]; }).join(", ") + " 판정에 사용" : ""))
        ]);
      })));
      body.appendChild(h("button", { class: "btn sm", onclick: showResults.bind(null, 0) }, "결과 목록"));
    });
  }

  $("#strawberry-session").addEventListener("change", function (event) {
    cancelPoll();
    session = event.target.value;
    pinned = true;
    resetData("검사 세션 확인 중");
    refresh();
  });
  $("#strawberry-video").addEventListener("error", function () {
    stopVideo();
    var message = $("#strawberry-video-message");
    message.hidden = false;
    message.textContent = "영상 연결 재시도 중";
  });
  $("#strawberry-results").addEventListener("click", showResults.bind(null, 0));
  $("#strawberry-detail").addEventListener("close", function () {
    if (this.open) return;
    if (detail) detail.abort();
    detail = null;
    $("#strawberry-detail-body").replaceChildren();
  });
  return { show: show };
})();
