/* FarmMate 테스트베드 지도 — 최종 MAP 도면(2026-11-29 캡처, 전체 3070 × 2960 mm) 기준
   - 도면 좌표: mm, 원점 = 외곽 왼쪽 위, x 오른쪽 · y 아래 (도면의 "설치 기준점"과 같음)
   - 서버 · 로봇 좌표(정의서 3.1): m, 원점 = 외곽 왼쪽 아래, y 위 (ROS map 과 같은 방향)  →  x_m = x/1000, y_m = (2960 - y)/1000
   - 도면에서 잰 값이라 ±30 mm 정도 차이가 날 수 있다. 실제 제작 치수가 나오면 여기 숫자만 고친다 */
var FARM = (function () {
  var W = 3070, H = 2960;
  function m(p) { return [+(p[0] / 1000).toFixed(3), +((H - p[1]) / 1000).toFixed(3)]; }

  // ---------- 로봇이 다니는 길 (도면 mm) ----------
  // 노드 종류: 길(교차로 · 통로) / 지점 / 충전소 / 도킹(칸 안 · 칸 앞에 서는 자리, 이름이 DK_ 또는 WH_LOAD_)
  // 도킹 노드로 가는 마지막 한 칸은 Nav2 가 아니라 '직진 도킹'(바로 앞 길 노드에서 칸 쪽으로 곧게 들어가고, 나올 땐 뒤로)
  var mm = {
    // 충전소 C1 ~ C4 와 그 앞
    PAD_1: [1758, 170], PAD_2: [1940, 170], PAD_3: [2123, 170], PAD_4: [2306, 170],
    PAD_1F: [1758, 470], PAD_2F: [1940, 470], PAD_3F: [2123, 470], PAD_4F: [2306, 470],
    CHG_HUB: [1499, 470],
    // 중앙 통로 (온실 오른쪽 벽 1277 ~ 창고 왼쪽 벽 1721, 폭 440) = 2차선, 우측통행
    //   남쪽으로 = 서쪽 차선 x 1390 (CW_*),  북쪽(충전소)으로 = 동쪽 차선 x 1610 (CE_*).  두 차선 중심 220 mm
    //   R_C = 서쪽 차선 가운데(호출 지점 "중앙 통로"), WH_OUT = 동쪽 차선의 창고 문 앞
    R_N: [1420, 200], R_S: [1499, 2760],
    CW_1: [1390, 700], R_C: [1390, 1300], CW_WH: [1390, 1866], CW_2: [1390, 2400],
    CE_2: [1610, 2400], WH_OUT: [1610, 1866], CE_C: [1610, 1300], CE_1: [1610, 700],
    // 외곽 (울타리 안쪽을 한 바퀴): 서쪽 = 온실 벽 바깥(폭 203), 동쪽 = 창고 벽 바깥(폭 206), 남쪽 = 창고 아래(폭 202)
    O_NW: [105, 200], O_W: [105, 1450], O_SW: [105, 2760],
    O_NE: [2967, 470], O_E: [2967, 1866], O_SE: [2967, 2859], O_S: [2130, 2859],
    // 온실: 북문 · 남문 (x 640 ~ 840), 위 · 아래 가로 통로, 세로 통로 4개
    GH_N_OUT: [740, 200], GH_N_IN: [740, 500], GH_S_OUT: [740, 2760], GH_S_IN: [740, 2410],
    T1: [320, 500], T2: [600, 500], T3: [880, 500], T4: [1160, 500],
    AISLE_1: [320, 1450], AISLE_2: [600, 1450], AISLE_3: [880, 1450], AISLE_4: [1160, 1450],
    B1: [320, 2410], B2: [600, 2410], B3: [880, 2410], B4: [1160, 2410],
    // 창고 안 길: 입구(WH_IN) → 왼쪽 세로 길(x 1885) → 위 가로 길(y 1229, 선반 1069 와 가운데 선반 1389 사이)
    //            입구 → 아래 가로 길(y 1900, 가운데 선반 1710 과 아래 칸 2090 사이) → 동쪽 빈 곳
    WH_IN: [1885, 1900], WH_W: [1885, 1550], WH_TOP: [1885, 1229],
    WH_U1: [2131, 1229], WH_U2: [2294, 1229], WH_U3: [2456, 1229], WH_U4: [2619, 1229],
    WH_C1: [2131, 1900], WH_C2: [2297, 1900], WH_C3: [2465, 1900], WH_E: [2700, 1900],
    // 창고 도킹 자리 (칸마다 하나)
    //  위 선반 칸 R0 ~ R4 (선반 앞면 y 1069 → 80 mm 앞), 가운데 선반 북쪽 칸 M1 ~ M4 (앞면 1389), 남쪽 칸 S1 ~ S3 (앞면 1710)
    DK_R0: [1887, 1150], DK_R1: [2131, 1150], DK_R2: [2294, 1150], DK_R3: [2456, 1150], DK_R4: [2619, 1150],
    DK_M1: [2131, 1309], DK_M2: [2294, 1309], DK_M3: [2456, 1309], DK_M4: [2619, 1309],
    DK_S1: [2131, 1790], DK_S2: [2297, 1790], DK_S3: [2465, 1790],
    //  아래 칸 (칸막이 사이로 들어가 섬): 기둥 사이 칸 = 상하차 A, 칸 1 ~ 3 / 넓은 상하차 구역 = 상하차 B
    WH_LOAD_A: [1887, 2230], WH_LOAD_1: [2130, 2210], WH_LOAD_2: [2297, 2210], WH_LOAD_3: [2468, 2210],
    WH_LOAD_B: [2710, 2550]
  };
  var edges = [
    ["PAD_1", "PAD_1F"], ["PAD_2", "PAD_2F"], ["PAD_3", "PAD_3F"], ["PAD_4", "PAD_4F"],
    ["PAD_1F", "PAD_2F"], ["PAD_2F", "PAD_3F"], ["PAD_3F", "PAD_4F"], ["PAD_1F", "CHG_HUB"],
    ["R_N", "CHG_HUB"],
    // 중앙 통로 2차선: 일방통행 간선은 아래 oneway (여기 edges 는 양방향)
    ["R_C", "CE_C"], ["CW_WH", "WH_OUT"],                                  // 차선 바꾸기 (가운데 · 창고 문 앞)
    ["GH_N_OUT", "R_N"], ["GH_N_OUT", "GH_N_IN"], ["GH_S_OUT", "R_S"], ["GH_S_OUT", "GH_S_IN"],
    ["T1", "T2"], ["T3", "T4"], ["GH_N_IN", "T2"], ["GH_N_IN", "T3"],     // GH_N_IN 이 T2–T3 위에 있으므로 그 간선은 둘로 나눔
    ["B1", "B2"], ["B3", "B4"], ["GH_S_IN", "B2"], ["GH_S_IN", "B3"],     // GH_S_IN 도 같음
    ["T1", "AISLE_1"], ["AISLE_1", "B1"], ["T2", "AISLE_2"], ["AISLE_2", "B2"],
    ["T3", "AISLE_3"], ["AISLE_3", "B3"], ["T4", "AISLE_4"], ["AISLE_4", "B4"],
    // 외곽: 북쪽은 온실 북문 앞길과 이어지고, 남쪽은 온실 남문 앞길 · 중앙 통로 남쪽 끝과 이어짐
    ["GH_N_OUT", "O_NW"], ["O_NW", "O_W"], ["O_W", "O_SW"], ["O_SW", "GH_S_OUT"],
    ["PAD_4F", "O_NE"], ["O_NE", "O_E"], ["O_E", "O_SE"], ["O_SE", "O_S"], ["O_S", "R_S"],
    // 창고 안
    ["WH_OUT", "WH_IN"], ["WH_IN", "WH_W"], ["WH_W", "WH_TOP"],
    ["WH_TOP", "WH_U1"], ["WH_U1", "WH_U2"], ["WH_U2", "WH_U3"], ["WH_U3", "WH_U4"],
    ["WH_IN", "WH_C1"], ["WH_C1", "WH_C2"], ["WH_C2", "WH_C3"], ["WH_C3", "WH_E"],
    // 도킹 (길 노드 → 칸)
    ["WH_TOP", "DK_R0"], ["WH_U1", "DK_R1"], ["WH_U2", "DK_R2"], ["WH_U3", "DK_R3"], ["WH_U4", "DK_R4"],
    ["WH_U1", "DK_M1"], ["WH_U2", "DK_M2"], ["WH_U3", "DK_M3"], ["WH_U4", "DK_M4"],
    ["WH_C1", "DK_S1"], ["WH_C2", "DK_S2"], ["WH_C3", "DK_S3"],
    ["WH_IN", "WH_LOAD_A"], ["WH_C1", "WH_LOAD_1"], ["WH_C2", "WH_LOAD_2"], ["WH_C3", "WH_LOAD_3"], ["WH_E", "WH_LOAD_B"]
  ];
  // 일방통행 간선 (앞 → 뒤 방향으로만): 중앙 통로 2차선
  var oneway = [
    ["CHG_HUB", "CW_1"], ["CW_1", "R_C"], ["R_C", "CW_WH"], ["CW_WH", "CW_2"], ["CW_2", "R_S"],     // 서쪽 차선 ↓ 남
    ["R_S", "CE_2"], ["CE_2", "WH_OUT"], ["WH_OUT", "CE_C"], ["CE_C", "CE_1"], ["CE_1", "CHG_HUB"]  // 동쪽 차선 ↑ 북
  ];
  var docks = ["DK_R0", "DK_R1", "DK_R2", "DK_R3", "DK_R4", "DK_M1", "DK_M2", "DK_M3", "DK_M4", "DK_S1", "DK_S2", "DK_S3",
               "WH_LOAD_A", "WH_LOAD_1", "WH_LOAD_2", "WH_LOAD_3"];      // 상하차 B 는 넓은 구역이라 Nav2 로 바로 감
  var nodes = {}; Object.keys(mm).forEach(function (k) { nodes[k] = m(mm[k]); });

  // 순찰: 외곽 한 바퀴(동 → 남 → 서 → 북) → 온실 북문으로 들어가 통로 4개 지그재그 → 창고 안 두 길
  var patrolNodes = ["O_NE", "O_E", "O_SE", "O_S", "O_SW", "O_W", "O_NW", "GH_N_IN",
                     "T1", "AISLE_1", "B1", "B2", "AISLE_2", "T2", "T3", "AISLE_3", "B3", "B4", "AISLE_4", "T4",
                     "WH_IN", "WH_TOP", "WH_U4", "WH_E"];

  // 정의서 v4 3.5 지점 (도면에 맞춰: 통로는 4개, 온실 문은 북 · 남)
  var locations = [
    { id: "WH_LOAD_A", name: "창고 상하차 A", uses: ["load"] },
    { id: "WH_LOAD_B", name: "창고 상하차 B", uses: ["load"] },
    { id: "WH_LOAD_1", name: "창고 칸 1", uses: ["load"] },
    { id: "WH_LOAD_2", name: "창고 칸 2", uses: ["load"] },
    { id: "WH_LOAD_3", name: "창고 칸 3", uses: ["load"] },
    { id: "AISLE_1", name: "온실 1번 통로", uses: ["load", "call"] },
    { id: "AISLE_2", name: "온실 2번 통로", uses: ["load", "call"] },
    { id: "AISLE_3", name: "온실 3번 통로", uses: ["load", "call"] },
    { id: "AISLE_4", name: "온실 4번 통로", uses: ["load", "call"] },
    { id: "WH_OUT", name: "창고 입구", uses: ["call"] },
    { id: "GH_N_OUT", name: "온실 북문", uses: ["call"] },
    { id: "GH_S_OUT", name: "온실 남문", uses: ["call"] },
    { id: "R_C", name: "중앙 통로", uses: ["call"] }
  ];
  locations.forEach(function (l) { l.x = nodes[l.id][0]; l.y = nodes[l.id][1]; l.yaw = 0; });
  var points = patrolNodes.map(function (n, i) {
    return { id: "P_" + (i < 9 ? "0" : "") + (i + 1), name: "순찰 " + (i + 1), uses: ["patrol"], node: n, x: nodes[n][0], y: nodes[n][1], yaw: 0 };
  });
  var pads = [1, 2, 3, 4].map(function (i) {
    var id = "PAD_" + i; return { id: id, name: "충전소 C" + i, uses: ["charger"], x: nodes[id][0], y: nodes[id][1], yaw: 1.57 };
  });

  // ---------- 그림 (도면 mm, 화면이 그대로 그린다) ----------
  var drawing = {
    size: [W, H],
    walls: [                         // 굵은 벽 (선)
      [[203, 339], [639, 339]], [[842, 339], [1277, 339]],                 // 온실 위 벽 + 북문
      [[203, 2554], [588, 2554]], [[893, 2554], [1277, 2554]],             // 온실 아래 벽 + 남문
      [[203, 339], [203, 2554]], [[1277, 339], [1277, 2554]],
      [[1721, 914], [2864, 914]], [[2864, 914], [2864, 2758]], [[1721, 2758], [2864, 2758]],   // 창고
      [[1721, 914], [1721, 1742]], [[1721, 1991], [1721, 2758]],          // 창고 왼쪽 벽 + 개구부 250
      [[2210, 2090], [2210, 2758]], [[2384, 2090], [2384, 2758]], [[2552, 2090], [2552, 2330]]   // 아래 칸막이
    ],
    beds: [[430, 647, 62, 1603], [708, 647, 62, 1603], [989, 647, 62, 1603]],          // 화단 x, y, w, h
    racks: [[1721, 914, 1143, 155], [2050, 1389, 814, 321]],                           // 선반
    posts: [[1721, 2090, 89, 267], [1964, 2090, 86, 267], [1721, 914, 89, 155], [1964, 914, 86, 155], [2700, 914, 164, 155], [2700, 1389, 164, 160]],  // 기둥 · 막힌 칸
    dashed: [[[2584, 1710], [2584, 2090]], [[1721, 2090], [2864, 2090]], [[1721, 2330], [2864, 2330]]],
    zones: [ { name: "상하차 구역", x: 1721, y: 2330, w: 1143, h: 428 } ],
    charger: { x: 1496, y: 0, w: 901, h: 337, cells: [[1496, "POWER"], [1667, "C1"], [1849, "C2"], [2031, "C3"], [2215, "C4"]] },
    labels: [ { text: "온실", x: 420, y: 300 }, { text: "창고", x: 2300, y: 1250 }, { text: "중앙 통로", x: 1530, y: 760, v: true } ]
  };

  return {
    nodes: nodes, edges: edges, oneway: oneway, docks: docks, drawing: drawing, toMm: function (x, y) { return [x * 1000, H - y * 1000]; },
    config: {
      map: { image: null, resolution: 0.001, origin: [0, 0], width_m: W / 1000, height_m: H / 1000 },
      locations: locations.concat(points, pads),
      routes: [{ id: "ALL", points: points.map(function (p) { return p.id; }) }],
      robots: [1, 2, 3, 4].map(function (i) { return { id: i, name: "mate" + i }; }),
      farms: [{ id: 1, name: "온실 앞쪽" }, { id: 2, name: "온실 뒤쪽" }],
      cctvs: [{ id: 1, name: "창고" }, { id: 2, name: "온실" }],
      battery: { low: 30, full: 80 }
    }
  };
})();
if (typeof module !== "undefined") module.exports = FARM;
