/* Browser alerts for newly committed events; old database rows never trigger audio. */
(function (root) {
'use strict';
const messages = {
  'wild pig': '멧돼지가 감지되었습니다. 접근에 주의하세요.',
  'person': '사람이 감지되었습니다. 출입을 확인하세요.'
};
function create(options) {
  const seen = new Set();
  return {accept(events) {
    const fresh = [];
    for (const e of events) {
      const key = e.camera_id + ':' + e.event_id;
      if (seen.has(key)) continue;
      seen.add(key);
      if (seen.size > 1000) seen.delete(seen.values().next().value);
      if (messages[e.object] && Number.isFinite(e.alert_age_s) && e.alert_age_s <= 15) fresh.push(e);
    }
    if (!fresh.length) return;
    const e = fresh[fresh.length - 1];
    options.notify(e, messages[e.object], fresh.length);
  }};
}
root.CctvAlerts = {create, messages};
if (typeof document === 'undefined') return;
const $ = id => document.getElementById(id);
let audioEnabled = false, context, lastAudio = -Infinity;
function beep() {
  if (!audioEnabled || !context || context.state !== 'running') return;
  const osc = context.createOscillator(), gain = context.createGain();
  osc.connect(gain); gain.connect(context.destination);
  osc.frequency.value = 880;
  gain.gain.setValueAtTime(.08, context.currentTime);
  gain.gain.exponentialRampToValueAtTime(.001, context.currentTime + .35);
  osc.start(); osc.stop(context.currentTime + .35);
}
$('audioToggle').addEventListener('click', async () => {
  audioEnabled = !audioEnabled;
  $('audioToggle').setAttribute('aria-pressed', String(audioEnabled));
  $('audioToggle').textContent = audioEnabled ? '소리 알림 끄기' : '소리 알림 켜기';
  if (!audioEnabled) {
    $('audioStatus').textContent = '화면 알림만 사용 중'; return;
  }
  try {
    const Audio = root.AudioContext || root.webkitAudioContext;
    if (Audio) { context = context || new Audio(); await context.resume(); }
    beep();
    $('audioStatus').textContent = context && context.state === 'running' ? '경고음 알림 사용 중' : '경고음 기능 없음 · 화면 알림 사용 중';
  } catch (_) { $('audioStatus').textContent = '소리 재생 실패 · 화면 알림 사용 중'; }
});
$('alertDismiss').addEventListener('click', () => {
  $('alertBox').hidden = true;
});
$('alertTest').addEventListener('click', () => {
  show({camera_id: Number($('cid').value), object: 'wild pig'}, '[시험] 멧돼지 감지 경고입니다. 실제 탐지 기록은 생성하지 않습니다.', 1, true);
});
function show(e, message, count, test) {
  $('alertBox').hidden = false;
  $('alertTitle').textContent = (test ? '알림 시험' : (e.object === 'wild pig' ? '멧돼지 감지 경고' : '사람 감지 알림')) + ' · CCTV ' + e.camera_id;
  $('alertMessage').textContent = message;
  $('alertTime').textContent = (test ? '시험 알림 · DB 저장 없음' : '탐지 시각: ' + e.timestamp) + (count > 1 ? ' · 새 탐지 ' + count + '건' : '');
  // Coalesce warning sounds during repeated reacquisition.
  if (test || Date.now() - lastAudio >= 5000) { lastAudio = Date.now(); beep(); }
}
root.cctvAlerts = create({notify: show});
})(typeof window === 'undefined' ? globalThis : window);
