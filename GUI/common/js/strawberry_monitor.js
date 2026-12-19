/* Reuse the patrol camera and finished report for the strawberry AI outputs. */
var StrawberryMonitor = (function () {
  var $ = UI.$, h = UI.h, base = "/api/strawberry";
  var camera = null, detail = null;
  var names = {
    ripe: "완숙", semiripe: "반숙", unripe: "미숙", uncertain: "미판정",
    failed: "검사 실패", not_inspected: "검사 미수행", ripeness: "숙성도", disease: "병해"
  };
  var finished = { COMPLETED: "검사 종료", FAILED: "검사 실패 · 저장된 결과", CANCELLED: "검사 취소 · 저장된 결과" };

  var phases = {
    STARTING: "검사 준비 중", RUNNING: "딸기 검사 중", STOPPING: "잔여 검사 처리 중",
    STOP_TIMEOUT: "검사 종료 시간 초과 · 확인 재시도 중", TRANSFERRING: "AI 결과 확정 · FM 저장 중",
    TRANSFER_RETRY: "결과 전송 실패 · 재시도 중", STORED: "FM 저장 완료", FAILED: "검사 실패"
  };
  var outcomes = { completed: "검사 종료", partial: "부분 완료", failed: "검사 실패", timed_out: "시간 초과" };

  function status(item) {
    return item ? (item.phase === "STORED" ? (outcomes[item.completion] || finished[item.status]) + " · FM 저장 완료"
      : phases[item.phase] || finished[item.status] || phases[item.status] || "검사 상태 확인 중")
      : "재배지 진입 대기";
  }

  function sessionUrl(session) { return base + "/sessions/" + encodeURIComponent(session); }
  function taskSessions(task, signal) {
    return API.get(base + "/sessions?task_id=" + encodeURIComponent(task), signal);
  }
  function cropUrl(url, id, observation) {
    return url + "/crops/" + encodeURIComponent(id) + "/" + encodeURIComponent(observation);
  }
  function watch(task, robot, renderCamera) {
    if (camera && camera.task === task && camera.robot === robot) return;
    if (camera) {
      camera.abort.abort();
      clearTimeout(camera.timer);
      camera = null;
    }
    renderCamera(robot, null, robot && API.mode === "server" ? "딸기 검사 상태 확인 중" : "");
    if (!robot || API.mode !== "server") return;
    var request = { task: task, robot: robot, abort: new AbortController(), timer: null };
    camera = request;
    var signal = request.abort.signal;

    async function poll() {
      try {
        var list = await taskSessions(task, signal);
        var item = list.sessions.find(function (row) {
          return String(row.robot_id).replace(/^mate/, "") === String(robot);
        });
        var active = item && item.status === "RUNNING" && item;
        var url = active && sessionUrl(active.session);
        var data = url && await API.get(url + "/monitor?view=video", signal);
        if (camera === request) {
          renderCamera(robot, data && data.video.live && data.video.overlay === "boxes" ? url + "/preview.mjpg" : null, status(item));
        }
      } catch (error) {
        if (camera === request) renderCamera(robot, null, "검사 서버 연결 실패");
      } finally {
        if (camera === request) request.timer = setTimeout(poll, 2000);
      }
    }
    poll();
  }

  function distributions(group, complete) {
    var headings = ["ripeness", "disease"].map(function (kind) {
      return h("section", {}, [h("h4", {}, names[kind]), h("dl", { class: "strawberry-counts" },
        Object.entries(group.attributes[kind]).flatMap(function (entry) {
          var ratio = group.ratios && group.ratios[kind][entry[0]];
          return [h("dt", {}, names[entry[0]] || entry[0]),
            h("dd", { class: "num" }, entry[1] + "개" + (ratio == null ? "" : " · " + (ratio * 100).toFixed(1) + "%"))];
        }))]);
    });
    return [h("p", {}, [h("strong", {}, group.finalized_count + "개"),
      complete ? " · 병해 정상 " + group.normal_count + "개 · 두 항목 판정 " + group.completed_count +
        "개 · 실패 " + group.failed_count + "개 · 미판정 " + group.uncertain_count +
        "개 · 미수행 " + group.not_inspected_count + "개" : ""]),
      h("div", { class: "strawberry-final-groups" }, headings)];
  }

  function renderPatrolReport(task, el, data, map) {
    var listUrl = base + "/report/objects?task_id=" + encodeURIComponent(task);
    var open = function (query) { showResults(listUrl + query, 0, true); };
    var detailButton = function (title, query) {
      return h("button", { class: "btn sm", type: "button", onclick: function () { open(query); } }, title);
    };
    var stateLabel = { unconfigured: "위치 확인 필요", inspected: "검사 영상 처리 완료",
      not_inspected: "미검사", partial: "검사 부분 완료", partial_coverage: "일부 면 검사" };
    el.hidden = false;
    var farm = h("div", { class: "strawberry-farm" }, [
      h("h3", {}, "농장 전체 검사 현황"),
      h("p", { class: "muted" }, data.sessions.map(status).join(" · ")),
      ...data.sessions.filter(function (session) { return session.error; }).map(function (session) {
        return h("p", { class: "muted" }, session.error);
      }),
      ...(data.sessions.some(function (session) { return session.phase === "STORED"; }) ? [
        ...distributions(data.farm, true),
        h("p", {}, "위치 미분류 " + data.unclassified.finalized_count + "개"),
        detailButton("객체별 결과 보기", ""),
        data.unclassified.finalized_count ? detailButton("미분류 결과", "&unclassified=true") : null,
        detailButton("병해 증거 이미지", "&disease=true")
      ] : [])
    ]);
    var rackRows = data.racks.map(function (rack) {
      var rackQuery = "&rack=" + encodeURIComponent(rack.id);
      return h("details", { class: "strawberry-rack" }, [
        h("summary", {}, rack.label + " · " + rack.finalized_count + "개 · " + stateLabel[rack.inspection_status]),
        ...distributions(rack, true),
        h("div", { class: "strawberry-faces" }, rack.faces.map(function (face) {
          var query = rackQuery + "&face=" + encodeURIComponent(face.id);
          var paths = data.paths.filter(function (lane) { return lane.rack_id === rack.id && lane.face_id === face.id; });
          return h("section", {}, [
            h("h4", {}, face.label + " · " + stateLabel[face.inspection_status]),
            face.frames ? h("p", { class: "muted" }, face.frames + " 프레임 처리") : null,
            ...distributions(face, true),
            detailButton("이 면 결과", query),
            detailButton("병해 증거", query + "&disease=true"),
            map && paths.length ? h("button", { class: "btn sm", type: "button", onclick: function () {
              map.inspection(paths);
              map.svg.scrollIntoView({ block: "nearest" });
            } }, "지도에서 보기") : null
          ]);
        }))
      ]);
    });
    el.replaceChildren(farm, ...rackRows);
    if (data.racks.length && !data.verified_layout) {
      el.insertBefore(h("p", { class: "muted" }, "현장 확인 전 후보 검사 구간입니다. 객체는 위치 미분류로 집계합니다."), rackRows[0]);
    }
    if (map) map.inspection(data.paths);
  }

  async function report(task, el, live, map) {
    if (API.mode !== "server" || !el.isConnected || el.closest("[data-view][hidden]")) return;
    try {
      var patrol = await API.get(base + "/report?task_id=" + encodeURIComponent(task));
      if (!el.isConnected) return;
      if (patrol.sessions.length) {
        var busy = patrol.sessions.some(function (session) { return !finished[session.status]; });
        if (live && !patrol.sessions.some(function (session) { return session.phase === "STORED"; })) return;
        renderPatrolReport(task, el, patrol, map);
        if (busy && !live) setTimeout(function () { report(task, el, false, map); }, 3000);
        return;
      }
      var response = await taskSessions(task);
      if (!el.isConnected) return;
      if (!response.sessions.length) {
        if (!live) el.textContent = "이 순찰의 딸기 검사 기록이 없습니다";
        return;
      }
      var pending = response.sessions.find(function (item) { return !finished[item.status]; });
      if (pending) {
        if (live) return;
        el.textContent = status(pending);
        setTimeout(function () { report(task, el, false, map); }, 3000);
        return;
      }
      el.hidden = false;
      var selection = h("select", { "aria-label": "딸기 검사 세션" }, response.sessions.map(function (item) {
        return h("option", { value: item.session }, (item.location_id || "구역 미지정") + " · " + item.session.slice(4, 12));
      }));
      var content = h("div", {});
      el.replaceChildren(h("h3", {}, "딸기 검사 확정 결과"));
      if (response.sessions.length > 1) el.appendChild(h("label", {}, ["검사 세션 ", selection]));
      el.appendChild(content);

      async function selectSession() {
        var session = selection.value, url = sessionUrl(session);
        content.textContent = "검사 결과 조회 중";
        try {
          var data = await API.get(url + "/monitor?view=summary");
          if (!el.isConnected || selection.value !== session) return;
          if (!data.summary) {
            content.textContent = status(data.session) + (data.session.error ? " · " + data.session.error : "");
            return;
          }
          var groups = ["ripeness", "disease"].map(function (kind) {
            return h("section", {}, [h("h4", {}, names[kind]),
              h("dl", { class: "strawberry-counts" }, Object.entries(data.summary.attributes[kind]).flatMap(function (entry) {
                return [h("dt", {}, names[entry[0]] || entry[0]), h("dd", { class: "num" }, entry[1] + "개")];
              }))]);
          });
          content.replaceChildren(
            h("p", {}, [h("strong", {}, data.summary.finalized_count + "개"), " · " + status(data.session)]),
            ...(data.session.error ? [h("p", { class: "muted" }, data.session.error)] : []),
            h("div", { class: "strawberry-final-groups" }, groups),
            h("button", { class: "btn sm", type: "button", onclick: showResults.bind(null, url, 0) }, "객체별 결과 보기")
          );
        } catch (error) {
          if (el.isConnected && selection.value === session) content.textContent = "딸기 검사 결과 조회 실패";
        }
      }
      selection.addEventListener("change", selectSession);
      selectSession();
    } catch (error) {
      if (el.isConnected) el.textContent = "딸기 검사 결과 조회 실패";
    }
  }

  function closeDetail() {
    if (detail) detail.abort();
    detail = null;
    var box = $("#strawberry-detail");
    if (box.open) box.close();
    $("#strawberry-detail-body").replaceChildren();
  }
  async function loadDetail(url, path, renderDetail) {
    if (detail) detail.abort();
    var request = new AbortController();
    detail = request;
    var dialog = $("#strawberry-detail"), body = $("#strawberry-detail-body");
    if (!dialog.open) dialog.showModal();
    body.replaceChildren(h("p", { role: "status" }, "조회 중"));
    try {
      var data = await API.get(url + path, request.signal);
      if (detail === request && dialog.open) renderDetail(body, data);
    } catch (error) {
      if (detail === request && dialog.open) body.textContent = error.message;
    }
  }
  function showResults(url, offset, patrol) {
    var limit = 20;
    var back = function () { showResults(url, offset, patrol); };
    loadDetail(url, (patrol ? "&" : "/results?") + "limit=" + limit + "&offset=" + offset, function (body, data) {
      body.replaceChildren(...data.results.map(function (row) {
        var attrs = row.result.attributes || {};
        return h("p", { class: "strawberry-result-row" }, [
          h("button", { class: "btn sm num", type: "button",
            onclick: openObject.bind(null, patrol ? sessionUrl(row.session) : url, row.object_uuid, back) }, row.object_uuid.slice(0, 8)),
          h("span", {}, attributeLabel(attrs.ripeness, "ripeness") + " · " + attributeLabel(attrs.disease, "disease"))
        ]);
      }));
      if (!data.results.length) body.appendChild(h("p", {}, "이 페이지에 확정 결과가 없습니다"));
      if (offset) body.appendChild(h("button", { class: "btn sm", onclick: showResults.bind(null, url, offset - limit, patrol) }, "이전"));
      if (patrol ? data.more : data.results.length === limit) {
        body.appendChild(h("button", { class: "btn sm", onclick: showResults.bind(null, url, offset + limit, patrol) }, "다음"));
      }
    });
  }
  function attributeLabel(item, kind) {
    if (!item || item.inspection_executed === false) return names.not_inspected;
    if (item.state === "FAILED") return names.failed;
    var attrs = item.result && item.result.attributes;
    if (item.state !== "COMPLETED" || !attrs) return names.uncertain;
    return kind === "ripeness" ? names[(attrs.ripeness || {}).label] || names.uncertain : attrs.class_name || names.uncertain;
  }
  function openObject(url, uid, back) {
    loadDetail(url, "/objects/" + encodeURIComponent(uid), function (body, data) {
      var result = data.result || {}, attrs = result.attributes || {}, location = result.robot_pose;
      body.replaceChildren(h("p", { class: "num" }, uid));
      body.appendChild(h("p", {}, data.result ? "숙성도 " + attributeLabel(attrs.ripeness, "ripeness") +
        " · 병해 " + attributeLabel(attrs.disease, "disease") : "확정 결과 대기 중"));
      if (data.result) {
        body.appendChild(h("p", {}, data.location ? data.location.rack_label + " · " + data.location.face_label : "검사 위치 미분류"));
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
          h("img", { src: cropUrl(url, uid, obs.observation_id), alt: roles[obs.role] }),
          h("figcaption", {}, roles[obs.role] + (used.length ? " · " + used.map(function (kind) { return names[kind]; }).join(", ") + " 판정에 사용" : ""))
        ]);
      })));
      body.appendChild(h("button", { class: "btn sm", onclick: back }, "결과 목록"));
    });
  }

  $("#strawberry-detail").addEventListener("close", function () {
    if (!this.open) closeDetail();
  });
  return { watch: watch, report: report };
})();
