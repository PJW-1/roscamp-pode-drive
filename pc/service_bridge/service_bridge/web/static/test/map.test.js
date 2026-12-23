// ---- admin/map.js 시험 (Task 3이 같은 파일에 DOM 시험을 더함) ----
import { test, eq, ok } from "./harness.js";
import { MAP, mapPoint, mapView, mapLive } from "../admin/map.js";
const near = (a, b, m) => ok(Math.abs(a - b) < 1e-6, `${m}: 기대 ${b}, 실제 ${a}`);
const pod = (id, o = {}) => ({ robot_id: id, kind: "POD", fsm_state: "IDLE", fault: "NONE", fault_reason: "",
  battery: 80, x: 0.12, y: 0.103, yaw: Math.PI / 2, trip_id: "", ...o });
const drop = (r, k) => { const c = { ...r }; delete c[k]; return c; };

test("map: mapPoint 원점 · 오른쪽 위 끝 · 충전 자리", () => {
  for (const [x, y, px, py] of [[-0.15, -0.15, 0, 128], [2.13, 1.13, 228, 0],
      [0.12, 0.103, 27, 102.7], [0.38, 0.103, 53, 102.7], [0.64, 0.103, 79, 102.7]]) {
    const p = mapPoint(x, y, 0); near(p.px, px, `px ${x}`); near(p.py, py, `py ${y}`);
  }
});
test("map: mapPoint 회전", () => {
  for (const [yaw, deg] of [[0, 0], [Math.PI / 2, -90], [-Math.PI / 2, 90], [Math.PI, -180], [-Math.PI, 180]])
    near(mapPoint(0, 0, yaw).deg, deg, `yaw ${yaw}`);
  const a = mapPoint(0, 0, Math.PI).deg * Math.PI / 180, b = mapPoint(0, 0, -Math.PI).deg * Math.PI / 180;
  near(Math.cos(a), Math.cos(b), "cos"); near(Math.sin(a), Math.sin(b), "sin");   // ±π 같은 방향(왼쪽)
});
const MISSING = [
  ["상태 빈 칸", pod("p", { fsm_state: "" })], ["위치 확인 중", pod("p", { fsm_state: "LOCALIZING" })],
  ["셋 다 0", pod("p", { x: 0, y: 0, yaw: 0 })], ["서비스 제외", pod("p", { fault: "OUT_OF_SERVICE" })],
  ["null", pod("p", { yaw: null })], ["yaw 칸 없음", drop(pod("p"), "yaw")], ["x 칸 없음", drop(pod("p"), "x")],
  ["y 칸 없음", drop(pod("p"), "y")], ["NaN", pod("p", { x: NaN })],
  ["+Infinity", pod("p", { y: Infinity })], ["-Infinity", pod("p", { yaw: -Infinity })],
  ["그림 밖 동", pod("p", { x: 2.14 })], ["그림 밖 남", pod("p", { y: -0.16 })],
  ["비상정지 + 셋 다 0", pod("p", { fsm_state: "ESTOP", x: 0, y: 0, yaw: 0 })],
  ["오류 + 셋 다 0", pod("p", { fault: "ERROR", x: 0, y: 0, yaw: 0 })],
];
for (const [name, r] of MISSING) test(`map: 뺌 — ${name}`, () => {
  const v = mapView([r]); eq(v.markers, []); eq(v.missing, ["p"]);
});
test("map: 경계는 안", () => {
  eq(mapView([pod("a", { x: -0.15, y: -0.15 }), pod("b", { x: 2.13, y: 1.13 })]).missing, []);
});
test("map: 또렷 — 비상정지 · 바구니 확인 대기 · 평소", () => {
  const v = mapView([pod("a", { fsm_state: "ESTOP" }), pod("b", { fault_reason: "BASKET_CHECK" }), pod("c")]);
  eq(v.markers.map(m => [m.robotId, m.dim]), [["a", false], ["b", false], ["c", false]]);
  eq(v.markers[1].tone, "bad");   // robotWord와 같은 색
});
test("map: D-1 고장 셋은 흐림", () => {
  const v = mapView(["ERROR", "COMM_LOST", "RECOVERING"].map((f, i) => pod(`p${i}`, { fault: f })));
  eq(v.markers.map(m => m.dim), [true, true, true]); eq(v.missing, []);
});
test("map: 뺌은 D-1보다 먼저", () => {   // Review Focus 5
  const v = mapView([pod("a", { fault: "COMM_LOST", fsm_state: "LOCALIZING" }),
                     pod("b", { fault: "COMM_LOST", fsm_state: "" }), pod("c", { fault: "ERROR", x: 9 })]);
  eq(v.markers, []); eq(v.missing, ["a", "b", "c"]);
});
test("map: 같은 robot_id 두 줄 — 뒤 줄이 뺌이면 뺌", () => {   // Review Focus 3
  const v = mapView([pod("p1"), pod("p1", { fsm_state: "LOCALIZING" })]);
  eq(v.markers, []); eq(v.missing, ["p1"]);
});
test("map: ARM 없음 · robot_id 순 · 3대 · 0대", () => {
  const arm = { robot_id: "arm_ship", kind: "ARM", fsm_state: "IDLE", fault: "NONE", x: 0.5, y: 0.5, yaw: 0 };
  const v = mapView([pod("pode3"), arm, pod("pode1"), pod("pode2")]);
  eq(v.markers.map(m => m.robotId), ["pode1", "pode2", "pode3"]); eq(v.empty, false);
  eq(mapView([arm]).empty, true); eq(mapView([]).empty, true);
});
test("map: 섞인 입력 — 정상 · 그림 밖 · ARM", () => {
  const arm = { robot_id: "arm_left", kind: "ARM", fsm_state: "ERROR", fault: "ERROR", x: 0, y: 0, yaw: Math.PI / 2 };
  const v = mapView([pod("pode1"), pod("pode2", { x: 3.4 }), arm]);
  eq(v.markers.map(m => m.robotId), ["pode1"]); eq(v.missing, ["pode2"]);
});
test("map: mapLive — 연결됨이고 이번 연결에서 스냅샷을 받았을 때만", () => {
  eq([[true, true], [true, false], [false, true], [false, false]].map(([conn, fresh]) => mapLive({ conn, fresh })),
     [true, false, false, false]);
});
