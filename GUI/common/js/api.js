/* 서버와 이야기하는 곳은 이 파일 하나다.
   - 모의 모드(기본): 가짜 서버(fm_sim.js)에 묻는다. 탭끼리 같은 서버를 보도록 SharedWorker, 안 되면 페이지 안에서
   - 서버 모드: 주소 뒤에 ?server=1 → 진짜 Web Service 에 fetch (정의서 v4 4장 주소 그대로)
   화면 코드는 API.get('/api/state?after=3') 처럼 정의서 주소만 쓴다. */
var API = (function () {
  var SERVER = /[?&]server=1/.test(location.search);
  // 모의 모드에서는 쿠키 대신 이걸로 '누가' 요청하는지 알린다. '이 기기 기억'이면 localStorage(30일 쿠키 흉내), 아니면 탭이 닫힐 때까지
  var store = {
    get: function (k) { try { return JSON.parse(sessionStorage.getItem(k) || localStorage.getItem(k)); } catch (e) { return null; } },
    set: function (k, v, keep) {
      try { sessionStorage.removeItem(k); localStorage.removeItem(k); if (v != null) (keep ? localStorage : sessionStorage).setItem(k, JSON.stringify(v)); } catch (e) {}
    }
  };
  var me = store.get("fm_me");
  var ADMIN_PAGE = /admin/.test(location.pathname);

  var send;
  if (SERVER) {
    send = function (req) {
      return fetch(req.path, { method: req.method, credentials: "same-origin", signal: req.signal,
        headers: req.body ? { "Content-Type": "application/json" } : {}, body: req.body ? JSON.stringify(req.body) : undefined })
        .then(function (r) { return r.status === 204 ? { status: 204, body: null } : r.json().then(function (b) { return { status: r.status, body: b }; }, function () { return { status: r.status, body: {} }; }); })
        .catch(function (err) { if (err.name === "AbortError") throw err; return { status: 503, body: { detail: "Web Service 에 연결할 수 없습니다" } }; });
    };
  } else {
    var port = null, wait = {}, nid = 0, local = null;
    try {
      if (typeof SharedWorker !== "undefined" && location.protocol !== "file:" && !/[?&]shot/.test(location.search)) {   // 캡처 모드는 페이지 안에서
        port = new SharedWorker("js/fm_worker.js").port;
        port.onmessage = function (m) { var f = wait[m.data.id]; delete wait[m.data.id]; f && f(m.data.res); };
        port.start();
      }
    } catch (e) { port = null; }
    function goLocal() {
      if (local) return; local = createFMSim(FARM); setInterval(local.tick, 100);
      Object.keys(wait).forEach(function (id) { var w = wait[id]; delete wait[id]; w(local.handle(w.req)); });
    }
    if (!port) goLocal();
    else setTimeout(function () { if (!answered) goLocal(); }, 1500);    // SharedWorker 가 답이 없으면 이 페이지 안에서
    var answered = false;
    if (port) port.addEventListener("message", function () { answered = true; });
    send = function (req) {
      req.user = me && me.user_id; req.user_name = me && me.nick_name;
      if (local) return Promise.resolve(JSON.parse(JSON.stringify(local.handle(req))));
      return new Promise(function (res) { var id = ++nid; res.req = req; wait[id] = res; port.postMessage({ id: id, req: req }); });
    };
  }

  function call(method, path, body, signal) {
    return send({ method: method, path: path, body: body, signal: signal }).then(function (r) {
      if (r.status >= 200 && r.status < 300) return r.body;
      if (r.status === 401 && SERVER && !/\/login/.test(path)) { me = null; store.set("fm_me", null); }      // 서버 로그인이 끝났으면 기억도 지운다 (안 그러면 두 화면을 끝없이 오감)
      if (r.status === 401 && !/\/login/.test(path) && !/index\.html$|\/$/.test(location.pathname))
        location.href = "index.html" + (SERVER ? "?server=1" : "") + (ADMIN_PAGE ? "#admin" : "");
      var e = new Error((r.body && r.body.detail) || ("오류 " + r.status)); e.status = r.status; throw e;
    });
  }
  return {
    mode: SERVER ? "server" : "mock",
    me: function () { return me; },
    // [LG] 작업자 입장: 이름 + 생년월일 6자리. keep = 이 기기 기억 (서버는 30일 쿠키)
    login: function (name, birth, keep) {
      return call("POST", "/login", { nick_name: name, birth: birth, remember: !!keep }).then(function (u) { me = u; store.set("fm_me", u, keep); return u; });
    },
    // [LA] 관리자 입장: 이름 + 관리자 키
    adminLogin: function (name, key) {
      return call("POST", "/login/admin", { nick_name: name, key: key }).then(function (u) { me = u; store.set("fm_me", u); return u; });
    },
    logout: function () { return call("POST", "/logout").catch(function () {}).then(function () { me = null; store.set("fm_me", null); }); },
    get: function (p, signal) { return call("GET", p, undefined, signal); },
    post: function (p, b) { return call("POST", p, b || {}); },
    patch: function (p, b) { return call("PATCH", p, b); },
    del: function (p) { return call("DELETE", p); },
    // CM 카메라: 서버면 MJPEG 주소, 모의면 null (화면이 그림을 그림)
    cameraUrl: function (kind, id) { return SERVER ? "/camera/" + kind + "/" + id : null; },
    suffix: SERVER ? "?server=1" : ""
  };
})();
