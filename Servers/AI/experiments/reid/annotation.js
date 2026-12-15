"use strict";

const get = id => document.getElementById(id);
const form = get("review");
const fields = form.elements;
const token = document.querySelector('meta[name="annotation-token"]').content;
const scenarioNames = {crossing:"Crossing",reappearance:"Reappearance",robot_moving:"Robot Moving",
  static:"Static",forward_backward:"Forward / Backward",left_right:"Left / Right",rotation:"Rotation",negative:"Negative"};
const directions = {front:"정면",side:"측면",back:"후면"};
const statuses = {verified:"확인",false_positive:"오검출",unknown:"판정 불가"};
const digits = "1234567890".split("");
const videoRows = new Map();
const rowsById = new Map();
const cardsById = new Map();
const excludedByVideo = new Map();
const selected = new Set();
const selectedGroups = new Set();
const compareRows = (a,b) => +a.frame_index - +b.frame_index || +a.detection_index - +b.detection_index;
let labels = {}, undoByVideo = {};
let focused = null, anchor = null, busy = false;

function persistent(key, fallback) {
  try { return JSON.parse(localStorage.getItem(key)) ?? fallback; }
  catch { return fallback; }
}
function remember(key, value) {
  try { localStorage.setItem(key, JSON.stringify(value)); }
  catch { /* The same controls remain available for this session. */ }
}
let shortcuts = persistent("reid-review-shortcuts", {});
fields.reviewer.value = persistent("reid-reviewer-v2", "");
get("hideReviewed").checked = persistent("reid-hide-reviewed", false);

function video() { return get("video").value; }
function currentRows() { return videoRows.get(video()) || []; }
function exclusions() {
  if (!excludedByVideo.has(video())) excludedByVideo.set(video(), new Set());
  return excludedByVideo.get(video());
}
function knownFalse(row) { return labels[row.crop_id]?.annotation_status === "false_positive"; }
function selectable(row) { return !exclusions().has(row.crop_id) && !knownFalse(row); }
function currentGroups() {
  const byGroup = new Map();
  for (const row of currentRows()) {
    if (!byGroup.has(row.review_group)) byGroup.set(row.review_group, []);
    byGroup.get(row.review_group).push(row);
  }
  return byGroup;
}
function visibleRows() {
  const filterGroups = get("groupOnly").checked && selectedGroups.size;
  return currentRows().filter(row =>
    (!get("hideReviewed").checked || !labels[row.crop_id]) && (!filterGroups || selectedGroups.has(row.review_group)));
}

function showMessage(value) { get("message").textContent = value; }
function count(rows) { return rows.reduce((count, row) => count + (labels[row.crop_id] ? 1 : 0), 0); }
function videoName(row) {
  if (row.category === "static") return row.distance_cm + " cm · " + (directions[row.direction] || row.direction);
  return scenarioNames[row.scenario] || row.scenario;
}
function allowedVideos() {
  return [...videoRows].filter(([, [row]]) =>
    (!get("scenario").value || row.scenario === get("scenario").value) &&
    (!get("distance").value || row.distance_cm === get("distance").value) &&
    (!get("direction").value || row.direction === get("direction").value));
}
function options(select, values, label, transform = value => value) {
  const previous = select.value;
  select.replaceChildren(new Option(label, ""), ...values.map(value => new Option(transform(value),value)));
  if (values.includes(previous)) select.value = previous;
}
function fillFilters() {
  const values = key => [...new Set([...videoRows.values()].map(([row]) => row[key]).filter(Boolean))];
  options(get("scenario"), values("scenario"), "전체", value => scenarioNames[value] || value);
  options(get("distance"), values("distance_cm").sort((a,b) => +a-+b), "전체", value => value+" cm");
  options(get("direction"), values("direction"), "전체", value => directions[value] || value);
}
function renderVideoOptions(preferred) {
  const filtered = allowedVideos();
  const control = get("video");
  control.replaceChildren(...filtered.map(([path, rows]) =>
    new Option(videoName(rows[0])+" · "+count(rows)+"/"+rows.length+" · "+path.split("/").at(-1), path)));
  if (!filtered.length) control.append(new Option("조건에 맞는 영상 없음",""));
  if (filtered.some(([path]) => path === preferred)) control.value = preferred;
  get("nextVideo").disabled = busy || !filtered.some(([, rows]) => count(rows) < rows.length);
}
function showProgress(bar, text, rows) {
  get(bar).max = Math.max(1, rows.length);
  get(bar).value = count(rows);
  get(text).textContent = count(rows).toLocaleString("ko-KR") + " / " + rows.length.toLocaleString("ko-KR");
}
function renderProgress() {
  const rows = [...rowsById.values()];
  const scenario = currentRows()[0]?.scenario || get("scenario").value;
  const scoped = scenario ? rows.filter(row => row.scenario === scenario) : rows;
  get("overall").textContent = "전체 " + count(rows).toLocaleString("ko-KR") + " / " +
    rows.length.toLocaleString("ko-KR") + " 검토 완료";
  get("scenarioLabel").textContent = scenarioNames[scenario] || scenario || "전체";
  showProgress("videoProgress", "videoCount", currentRows());
  showProgress("scenarioProgress", "scenarioCount", scoped);
}

function focusCrop(row, loadSaved = false) {
  focused = row;
  if (row) {
    const frame = get("frame");
    if (frame.dataset.crop !== row.crop_id) {
      frame.dataset.crop = row.crop_id;
      frame.src = "/frame/" + row.crop_id;
    }
    get("frameLabel").textContent = "프레임 " + row.frame_index + " · 검출 " + row.detection_index +
      (row.tracker_id ? " · Track " + row.tracker_id : "");
    if (loadSaved) {
      const saved = labels[row.crop_id];
      fields.person_id.value = saved?.person_id || "";
      fields.visibility.value = saved?.visibility || "full";
      fields.image_quality.value = saved?.image_quality || "unknown";
      fields.body_coverage.value = saved?.body_coverage || "unknown";
      fields.annotation_status.value = saved?.annotation_status || "verified";
      fields.confirmed.checked = false;
    }
  } else {
    get("frame").removeAttribute("src");
    delete get("frame").dataset.crop;
    get("frameLabel").textContent = "";
  }
}
function renderSelection() {
  const current = currentRows();
  const active = visibleRows();
  const group = focused && currentGroups().get(focused.review_group);
  const head = undoByVideo[video()];
  get("selection").textContent = active.length + "개 표시 · " + selected.size + "개 선택";
  get("save").disabled = busy || !selected.size;
  get("undo").disabled = busy || !head;
  get("undo").title = head?.description || "이 영상에 취소할 작업이 없습니다.";
  get("merge").disabled = busy || selectedGroups.size < 2;
  get("selectGroupCrops").disabled = busy || !selectedGroups.size;
  get("split").disabled = busy || !group || group[0].crop_id === focused.crop_id;
  get("excludeCrop").disabled = busy || !focused;
  get("excludeCrop").textContent = focused && exclusions().has(focused.crop_id) ? "현재 Crop 제외 해제" : "현재 Crop을 선택에서 제외";
  for (const [key, item] of cardsById) {
    const excluded = exclusions().has(key);
    item.box.checked = selected.has(key);
    item.box.disabled = busy || excluded;
    item.card.classList.toggle("selected", selected.has(key));
    item.card.classList.toggle("excluded", excluded);
    item.card.classList.toggle("focused", focused?.crop_id === key);
    const label = labels[key];
    item.status.textContent = excluded ? "선택 제외" : label ?
      [statuses[label.annotation_status], label.person_id].filter(Boolean).join(" ") : "미검토";
  }
  for (const id of ["scenario","distance","direction","video","refresh","hideReviewed","groupOnly"]) get(id).disabled = busy;
  get("selectAll").disabled = busy || !active.length;
  get("clear").disabled = busy || !selected.size;
  get("excludeFalse").disabled = busy || !selected.size;
  get("staticAll").disabled = busy || !current.length;
  get("nextVideo").disabled = busy || !allowedVideos().some(([, rows]) => count(rows) < rows.length);
}
function onSelect(row, checked, shift) {
  const active = visibleRows();
  if (shift && anchor) {
    const start = active.findIndex(item => item.crop_id === anchor);
    const end = active.indexOf(row);
    if (start >= 0 && end >= 0) {
      for (const item of active.slice(Math.min(start,end), Math.max(start,end)+1)) {
        if (!checked) selected.delete(item.crop_id);
        else if (selectable(item)) selected.add(item.crop_id);
      }
    }
  }
  if (checked) selected.add(row.crop_id); else selected.delete(row.crop_id);
  anchor = row.crop_id;
  fields.confirmed.checked = false;
  renderSelection();
}
function renderCards() {
  const active = visibleRows();
  const visibleIds = new Set(active.map(row => row.crop_id));
  for (const key of selected) if (!visibleIds.has(key)) selected.delete(key);
  if (!focused || !visibleIds.has(focused.crop_id)) focusCrop(active[0] || null);
  get("empty").hidden = !!active.length;
  const container = get("cards");
  const fragment = document.createDocumentFragment();
  const next = new Map();
  for (const row of active) {
    let item = cardsById.get(row.crop_id);
    if (!item) {
      const card = document.createElement("article"); card.className = "crop";
      const button = document.createElement("button");
      const img = document.createElement("img"); img.loading = "lazy"; img.decoding = "async";
      img.src = "/crop/" + row.crop_id; img.alt = "프레임 " + row.frame_index + " 검출 " + row.detection_index;
      button.append(img, row.frame_index + " / " + row.detection_index);
      button.onclick = () => { focusCrop(row, !selected.size && !!labels[row.crop_id]); renderSelection(); };
      const box = document.createElement("input"); box.type = "checkbox";
      box.onclick = event => onSelect(row, box.checked, event.shiftKey);
      const label = document.createElement("label"); label.append(box, "선택");
      const status = document.createElement("small");
      card.append(button,label,status);
      item = {card,box,status};
    }
    next.set(row.crop_id,item);
    fragment.append(item.card);
  }
  container.replaceChildren(fragment);
  cardsById.clear();
  for (const [key,item] of next) cardsById.set(key,item);
  renderSelection();
}
function renderGroupList() {
  const host = get("groupList");
  host.replaceChildren();
  if (!get("groupPanel").open) return;
  const groups = currentGroups();
  const fragment = document.createDocumentFragment();
  for (const [key, rows] of groups) {
    const tracks = [...new Set(rows.map(row => row.tracker_id).filter(Boolean))];
    const input = document.createElement("input"); input.type = "checkbox"; input.checked = selectedGroups.has(key);
    input.onchange = () => {
      if (busy) { input.checked = selectedGroups.has(key); return; }
      if (input.checked) selectedGroups.add(key); else selectedGroups.delete(key);
      fields.confirmed.checked = false;
      if (get("groupOnly").checked) renderCards(); else renderSelection();
    };
    const caption = document.createElement("label");
    caption.append(input, (tracks.length ? "T"+tracks.join(", T") : "미연결") + " · " + rows.length +
      "개 · 프레임 " + rows[0].frame_index + "–" + rows.at(-1).frame_index);
    caption.title = key;
    fragment.append(caption);
  }
  host.append(fragment);
}
function switchVideo() {
  remember("reid-review-video", video());
  currentRows().sort(compareRows);
  selected.clear(); selectedGroups.clear(); anchor = null;
  get("groupOnly").checked = false;
  fields.confirmed.checked = false;
  focusCrop(null);
  const rows = currentRows(), row = rows[0];
  get("staticAll").hidden = row?.category !== "static";
  get("boardTitle").textContent = row ? videoName(row) + " · 시간순 Crop" : "시간순 Crop";
  renderProgress(); renderGroupList(); renderCards();
}
function selectionAction(rows) {
  for (const row of rows) if (selectable(row)) selected.add(row.crop_id);
  fields.confirmed.checked = false;
  renderSelection();
}
async function refresh() {
  if (busy) return;
  const prior = video() || persistent("reid-review-video", "");
  try {
    const response = await fetch("/manifest");
    const data = await response.json();
    if (!response.ok) throw Error(data.error);
    labels = data.labels;
    undoByVideo = data.undo || {};
    videoRows.clear(); rowsById.clear(); cardsById.clear();
    for (const row of data.groups.flat()) {
      if (!videoRows.has(row.video)) videoRows.set(row.video, []);
      videoRows.get(row.video).push(row);
      rowsById.set(row.crop_id,row);
    }
    const ready = data.state === "ready";
    get("work").hidden = get("navigation").hidden = !ready;
    get("waiting").hidden = ready;
    if (!ready) {
      get("overall").textContent = "검토 대기";
      get("waitingText").textContent = (data.state === "awaiting_consent" ? "참가자 동의 목록 대기" : "Crop 추출 대기") +
        " · 검출 후보 " + (data.planned_candidates || 0);
      return;
    }
    fillFilters(); renderVideoOptions(prior); switchVideo();
  } catch (error) {
    get("waiting").hidden = false;
    get("waitingText").textContent = error.message;
  }
}
async function send(route, payload, success) {
  if (busy || !video()) return;
  const current = video();
  busy = true; renderSelection();
  try {
    const response = await fetch(route,{method:"POST",headers:{"Content-Type":"application/json","X-Annotation-Token":token},
      body:JSON.stringify({video:current,...payload})});
    const result = await response.json();
    if (!response.ok) throw Error(result.error);
    for (const [key,value] of Object.entries(result.labels || {})) {
      if (value) labels[key] = value; else delete labels[key];
    }
    for (const [key,value] of Object.entries(result.groups || {})) rowsById.get(key).review_group = value;
    undoByVideo[current] = result.undo;
    selected.clear(); anchor = null; fields.confirmed.checked = false;
    if (result.groups) {
      selectedGroups.clear();
      get("groupOnly").checked = false;
    }
    renderVideoOptions(current); renderProgress(); renderGroupList(); renderCards();
    showMessage(success);
  } catch(error) { showMessage(error.message); }
  finally { busy = false; renderSelection(); }
}

function useShortcut(digit) {
  if (!(digit in shortcuts) || busy) return false;
  fields.person_id.value = shortcuts[digit];
  fields.annotation_status.value = "verified";
  fields.confirmed.checked = false;
  showMessage(digit + " 키 · " + shortcuts[digit] + " 선택됨");
  return true;
}
function shortcutButtons() {
  get("shortcuts").replaceChildren(...digits.filter(digit => digit in shortcuts).map(digit => {
    const button = document.createElement("button"); button.type = "button";
    button.textContent = digit + " · " + shortcuts[digit]; button.onclick = () => useShortcut(digit);
    return button;
  }));
}
get("shortcutSlot").replaceChildren(...digits.map(digit=>new Option(digit,digit)));
get("registerId").onclick = () => {
  const identity = fields.person_id.value.trim(), digit = get("shortcutSlot").value;
  if (!/^P[0-9]{3,8}$/.test(identity)) { showMessage("P001 형식의 익명 Person ID를 입력하세요."); return; }
  shortcuts[digit] = identity;
  remember("reid-review-shortcuts",shortcuts); shortcutButtons(); showMessage(digit + " 키에 " + identity + " 등록됨");
};
get("removeId").onclick = () => {
  delete shortcuts[get("shortcutSlot").value];
  remember("reid-review-shortcuts",shortcuts); shortcutButtons();
};
document.addEventListener("keydown",event => {
  if (event.repeat || event.ctrlKey || event.altKey || event.metaKey ||
      event.target.closest("input:not([type=checkbox]),textarea,select,[contenteditable]")) return;
  if (digits.includes(event.key) && useShortcut(event.key)) event.preventDefault();
});
for (const id of ["scenario","distance","direction"]) get(id).onchange = () => {
  if (id === "scenario" && get("scenario").value !== "static") {
    get("distance").value = ""; get("direction").value = "";
  }
  if (id !== "scenario" && (get("distance").value || get("direction").value)) get("scenario").value = "static";
  renderVideoOptions(video()); switchVideo();
};
get("video").onchange = switchVideo;
get("nextVideo").onclick = () => {
  const items = allowedVideos(), at = items.findIndex(([path])=>path===video());
  const next = [...items.slice(at+1),...items.slice(0,at+1)].find(([,rows])=>count(rows)<rows.length);
  if (next) { get("video").value = next[0]; switchVideo(); }
};
get("hideReviewed").onchange = () => {
  remember("reid-hide-reviewed",get("hideReviewed").checked); fields.confirmed.checked = false; renderCards(); 
};
get("groupPanel").ontoggle = renderGroupList;
get("groupOnly").onchange = () => { fields.confirmed.checked = false; renderCards(); };
get("selectAll").onclick = () => selectionAction(visibleRows());
get("clear").onclick = () => { selected.clear(); anchor = null; fields.confirmed.checked = false; renderSelection(); };
get("excludeFalse").onclick = () => {
  for (const row of currentRows()) if (!selectable(row)) selected.delete(row.crop_id);
  fields.confirmed.checked = false; renderSelection();
};
get("excludeCrop").onclick = () => {
  if (!focused) return;
  const blocked = exclusions(), key = focused.crop_id;
  if (blocked.has(key)) blocked.delete(key);
  else { blocked.add(key); selected.delete(key); }
  fields.confirmed.checked = false; renderSelection();
};
get("staticAll").onclick = () => {
  get("hideReviewed").checked = false; get("groupOnly").checked = false;
  fields.annotation_status.value = "verified";
  selected.clear(); renderCards(); selectionAction(currentRows());
};
get("selectGroupCrops").onclick = () => selectionAction(visibleRows().filter(row => selectedGroups.has(row.review_group)));
get("merge").onclick = () => send("/merge-groups",{group_ids:[...selectedGroups]},"선택한 Track Group을 병합했습니다.");
get("split").onclick = () => {
  if (focused) send("/split-group",{group_id:focused.review_group,start_crop:focused.crop_id},"그룹을 분할했습니다.");
};
get("undo").onclick = () => {
  const action = undoByVideo[video()];
  if (action) send("/undo",{action_id:action.id},"이 영상의 직전 변경을 취소했습니다.");
};
get("refresh").onclick = refresh;
form.addEventListener("input",event => { if (event.target !== fields.confirmed) fields.confirmed.checked = false; });
form.onsubmit = event => {
  event.preventDefault();
  const values = Object.fromEntries(new FormData(form));
  if (values.annotation_status === "verified" && !/^P[0-9]{3,8}$/.test(values.person_id)) {
    showMessage("P001 형식의 익명 Person ID를 입력하세요."); return;
  }
  remember("reid-reviewer-v2",values.reviewer);
  send("/review",{...values,ids:[...selected],confirmed:fields.confirmed.checked},selected.size+"개 라벨을 저장했습니다.");
};
shortcutButtons();
refresh();
