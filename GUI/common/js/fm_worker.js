/* SharedWorker: 탭 여러 개(관리자 · 작업자)가 같은 가짜 서버를 본다 */
importScripts("farm_data.js", "fm_sim.js");
var sim = createFMSim(FARM);
setInterval(sim.tick, 100);
onconnect = function (e) {
  var port = e.ports[0];
  port.onmessage = function (m) { port.postMessage({ id: m.data.id, res: sim.handle(m.data.req) }); };
};
