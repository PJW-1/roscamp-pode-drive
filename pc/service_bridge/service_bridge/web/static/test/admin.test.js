// ---- admin/state.js 시험 ----
import { test, eq, ok } from "./harness.js";
import { initialState, applyMessage, columns, robotCards, stockLine, centralBadge,
  startCommand, applyCommandReply, applyCommandCheck, commandView, commandRetry, commandsToCheck,
  runModeButton, runModeBadge, runModeRequest, applyRunModeReply, alertItems,
  tripButtons, remainingOf, markMissingForm, canSend, confirmOf } from "../admin/state.js";
import { CONFIRM_TEXT } from "../common/words.js";
import { SCENES } from "../common/demo_scenes.js";

const P = [
  { product_id: 1, name: "미니멘토스", stock_qty: 12 },
  { product_id: 2, name: "과즙팡", stock_qty: 5 },
];
const trip = (trip_id, order_id, status, robot_id = null) =>
  ({ trip_id, order_id, status, robot_id, items: [{ product_id: 1, qty_ordered: 2, qty_placed: 0, qty_missing: 0 }] });
const snap = (data) => ({ type: "snapshot", data: { orders: [], trips: [], robots: [], work_state: { system_mode: "NORMAL", central: "RUNNING" }, stock: { items: P }, ...data } });
const ids = (cards) => cards.map(c => c.tripId);

test("admin: 칸 나누기", () => {
  const m = SCENES.many.init("admin");
  const s = applyMessage(initialState(), { type: "snapshot", data: m.data });
  const c = columns(s);
  eq(c.action.map(x => x.statusText), ["담기 일시 중지", "주문 처리 보류"]);
  eq(c.done.map(x => x.statusText), ["출고됨"]);
  eq(c.received.length, 1); eq(c.progress.length, 1);
  eq(s.mode, "NORMAL");
});

test("admin: trip_changed로 칸 옮김", () => {
  let s = applyMessage(initialState(), snap({
    orders: [{ order_id: "O-1", status: "RECEIVED", created_at: "2026-11-26T09:00:00+09:00" }],
    trips: [trip("O-1-1", "O-1", "RECEIVED")],
  }));
  eq(ids(columns(s).received), ["O-1-1"]);
  s = applyMessage(s, { type: "trip_changed", data: trip("O-1-1", "O-1", "ASSIGNED", "pode1") });
  eq(columns(s).received.length, 0);
  eq(columns(s).progress[0].robotId, "pode1");
  eq(columns(s).progress[0].statusText, "배정됨");
});

test("admin: 운반 건 없는 주문도 카드", () => {
  const s = applyMessage(initialState(), snap({
    orders: [{ order_id: "O-9", status: "RECEIVED", created_at: "x", items: [{ product_id: 2, qty: 3 }] }],
  }));
  const c = columns(s).received;
  eq(c.length, 1); eq(c[0].tripId, null); eq(c[0].orderId, "O-9");
  ok(c[0].itemsText.includes("과즙팡"));
  const s2 = applyMessage(s, { type: "order_changed", data: { order_id: "O-9", status: "CANCELLED" } });
  eq(columns(s2).done.length, 1);
});

test("admin: 모르는 상태 값은 진행 중 칸에 원래 값으로", () => {
  const s = applyMessage(initialState(), snap({ orders: [{ order_id: "O-1", status: "NEW" }], trips: [trip("O-1-1", "O-1", "NEW")] }));
  eq(columns(s).progress.map(c => c.statusText), ["NEW"]);
});

test("admin: 주문 시각 · 운반 번호 순", () => {
  const s = applyMessage(initialState(), snap({
    orders: [{ order_id: "B", status: "X", created_at: "2" }, { order_id: "A", status: "X", created_at: "1" }],
    trips: [trip("B-1", "B", "FILLING"), trip("A-2", "A", "FILLING"), trip("A-1", "A", "FILLING")],
  }));
  eq(ids(columns(s).progress), ["A-1", "A-2", "B-1"]);
});

test("admin: robots 0대면 빈 목록", () => eq(robotCards(initialState()), []));

test("admin: 오류 로봇 카드", () => {
  let s = applyMessage(initialState(), snap({ robots: [
    { robot_id: "pode1", fsm_state: "IDLE", fault: "NONE", battery: 82, trip_id: "" },
    { robot_id: "pode2", fsm_state: "MOVING", fault: "ERROR", battery: 30, trip_id: "O-1-1" },
  ] }));
  const r = robotCards(s);
  eq(r[0], { robotId: "pode1", text: "대기", tone: "ok", sub: "배터리 82%" });
  eq(r[1].tone, "bad"); eq(r[1].sub, "O-1-1"); eq(r[1].text, "오류");
  s = applyMessage(s, { type: "robots", data: { robots: [] } });
  eq(robotCards(s), []);
});

test("admin: 재고 한 줄", () => {
  let s = applyMessage(initialState(), snap({}));
  eq(stockLine(s), "미니멘토스 12 · 과즙팡 5");
  s = applyMessage(s, { type: "stock", data: { items: [{ product_id: 7, stock_qty: 1 }] } });
  eq(stockLine(s), "상품 7 1");
});

test("admin: 배터리는 반올림, 숫자가 아니면 —", () => {
  const s = applyMessage(initialState(), snap({ robots: [
    { robot_id: "a", fsm_state: "IDLE", fault: "NONE", battery: 86.30000305175781, trip_id: "" },
    { robot_id: "b", fsm_state: "IDLE", fault: "NONE", battery: null, trip_id: "" },
    { robot_id: "c", fsm_state: "IDLE", fault: "NONE", trip_id: "" },
  ] }));
  eq(robotCards(s).map(r => r.sub), ["배터리 86%", "배터리 —", "배터리 —"]);
});

test("admin: central 표시 네 값 (스냅샷 · work_state)", () => {
  const want = {
    CONNECTING: { text: "central: 연결 중", tone: "warn" },
    SYNCING: { text: "central: 주문판 갱신 중", tone: "warn" },
    RUNNING: { text: "central: 실행 중", tone: "ok" },
    LOST: { text: "central: 연결 안 됨", tone: "bad" },
  };
  for (const [v, w] of Object.entries(want)) {
    const s = applyMessage(initialState(), snap({ work_state: { system_mode: "NORMAL", central: v } }));
    eq(centralBadge(s), w);
  }
  let s = applyMessage(initialState(), snap({}));
  eq(s.central, "RUNNING");
  s = applyMessage(s, { type: "work_state", data: { system_mode: "NORMAL", central: "SYNCING" } });
  eq(centralBadge(s), want.SYNCING);
  eq(s.mode, "NORMAL");
  ok(Object.keys(s.trips).length === 0);
  s = applyMessage(s, { type: "work_state", data: { system_mode: "NORMAL", central: "LOST" } });
  eq(centralBadge(s), want.LOST);
});

test("admin: central 칸이 없으면 표시 없음", () => {
  eq(centralBadge(initialState()), null);
  const s = applyMessage(initialState(), snap({ work_state: { system_mode: "NORMAL" } }));
  eq(centralBadge(s), null);
});

test("admin: 데모 장면에도 central 값", () => {
  for (const name of ["many", "maintenance"]) {
    const m = SCENES[name].init("admin");
    eq(m.data.work_state.central, "RUNNING");
  }
});

// ---- 관리 명령 버튼 · 결과 (로드맵 #5) ----
const held = () => applyMessage(initialState(), snap({ trips: [trip("T-1", "O-1", "HELD")] }));
const sent = (s = held()) => applyCommandReply(startCommand(s, "T-1", "force_partial", "R-1"), "T-1", 202, { request_id: "R-1" });
const cmsg = (request_id, result, reason = "") => ({ type: "command_result", data: { request_id, command: "force_partial", target: "T-1", result, reason, detail: "" } });

test("admin: 버튼은 HELD 운반 건에만", () => {
  const s = held();
  eq(commandView(s, "T-1", "trip", "HELD").show, true);
  eq(commandView(s, "T-1", "trip", "FILLING").show, false);
  eq(commandView(s, "T-1", "trip", "HELD").label, "일부 출고 강제 처리");
  eq(commandView(s, "T-1", "trip", "HELD").command, "force_partial");
});
test("admin: 기다리는 동안 버튼 꺼짐", () => {
  let s = startCommand(held(), "T-1", "force_partial", "R-1");
  let v = commandView(s, "T-1", "trip", "HELD");
  eq(v.enabled, false); eq(v.text, "보내는 중…");
  s = applyCommandReply(s, "T-1", 202, { request_id: "R-1" });
  v = commandView(s, "T-1", "trip", "HELD");
  eq(v.enabled, false); eq(v.text, "보내는 중…");
});
test("admin: command_result 반영 · 다른 번호 무시", () => {
  let s = sent();
  const same = applyMessage(s, cmsg("R-X", "ACCEPTED"));
  eq(commandView(same, "T-1", "trip", "HELD").text, "보내는 중…");
  s = applyMessage(s, cmsg("R-1", "ACCEPTED"));
  const v = commandView(s, "T-1", "trip", "HELD");
  eq(v.text, "처리됨"); eq(v.enabled, true);
});
test("admin: 거절 사유 말", () => {
  let s = applyMessage(sent(), cmsg("R-1", "REJECTED", "ORDER_STATE"));
  eq(commandView(s, "T-1", "trip", "HELD").text, "거절: 상태가 맞지 않음(ORDER_STATE)");
  s = applyMessage(sent(), cmsg("R-1", "REJECTED", ""));
  eq(commandView(s, "T-1", "trip", "HELD").text, "거절: fleet 연결 안 됨");
});
test("admin: UNCONFIRMED는 결과 모름", () => {
  const s = applyMessage(sent(), cmsg("R-1", "UNCONFIRMED"));
  eq(commandView(s, "T-1", "trip", "HELD").text, "결과 모름 (확인 필요)");
  eq(commandView(applyMessage(sent(), cmsg("R-1", "TIMEOUT")), "T-1", "trip", "HELD").text, "결과 모름 (확인 필요)");
});
test("admin: 30초 확인", () => {
  const txt = (view) => commandView(applyCommandCheck(sent(), "T-1", view), "T-1", "trip", "HELD").text;
  eq(txt({ result: "ACCEPTED", final_result: null }), "fleet이 받음 · 결과 기다림");
  eq(txt({ result: "SENT", final_result: null }), "결과 모름 (확인 필요)");
  eq(txt({ result: "REJECTED", final_result: "REJECTED", reason: "NOT_FOUND" }), "거절: 운반 건 없음(NOT_FOUND)");
  eq(txt({ result: "ACCEPTED", final_result: "ACCEPTED" }), "처리됨");
  // 그 사이 command_result가 먼저 왔으면 확인 결과로 덮지 않음
  const done = applyMessage(sent(), cmsg("R-1", "ACCEPTED"));
  eq(commandView(applyCommandCheck(done, "T-1", { result: "SENT", final_result: null }), "T-1", "trip", "HELD").text, "처리됨");
});
test("admin: 202가 아니면 보내지 못함", () => {
  const s = applyCommandReply(startCommand(held(), "T-1", "force_partial", "R-1"), "T-1", 503, { code: "BUSY" });
  const v = commandView(s, "T-1", "trip", "HELD");
  eq(v.text, "보내지 못함: BUSY"); eq(v.enabled, true);
  const n = applyCommandReply(startCommand(held(), "T-1", "force_partial", "R-1"), "T-1", 0, null);
  eq(commandView(n, "T-1", "trip", "HELD").text, "보내지 못함: 0");
});
test("admin: HELD를 벗어난 운반 건도 기다리던 결과 글은 남음", () => {
  let s = sent();
  s = applyMessage(s, { type: "trip_changed", data: trip("T-1", "O-1", "FILLING", "pode1") });
  const v = commandView(s, "T-1", "trip", s.trips["T-1"].status);
  eq(v.show, false); eq(v.text, "보내는 중…");
  ok(applyMessage(s, { type: "snapshot", data: { trips: [] } }).commands["T-1"], "스냅샷이 기다리던 명령을 지우지 않음");
});
test("admin: 팔 ERROR 카드에만 장애 처리 완료", () => {
  const s = initialState();
  const v = commandView(s, "arm_left", "robot", "ERROR");
  eq(v.show, true); eq(v.label, "장애 처리 완료"); eq(v.command, "fault_resolved"); eq(v.text, null);
  eq(commandView(s, "pode1", "robot", "ERROR").show, false);
  eq(commandView(s, "arm_right", "robot", "ERROR").show, true);
  eq(commandView(s, "arm_ship", "robot", "ERROR").show, false); // fleet이 늘 거절하는 대상
  eq(commandView(s, "arm_left", "robot", "IDLE").show, false);
});

test("admin: 결과가 202보다 먼저 와도 결과를 지킴", () => {
  for (const [res, reason, text] of [["REJECTED", "ORDER_STATE", "거절: 상태가 맞지 않음(ORDER_STATE)"], ["ACCEPTED", "", "처리됨"], ["UNCONFIRMED", "", "결과 모름 (확인 필요)"]]) {
    let s = applyMessage(startCommand(held(), "T-1", "force_partial", "R-1"), cmsg("R-1", res, reason));
    s = applyCommandReply(s, "T-1", 202, { request_id: "R-1" });
    const v = commandView(s, "T-1", "trip", "HELD");
    eq(v.text, text); eq(v.enabled, true);
  }
});
test("admin: 30초 확인이 실패하면 결과 모름", () => {
  for (const view of [null, undefined]) {
    const v = commandView(applyCommandCheck(sent(), "T-1", view), "T-1", "trip", "HELD");
    eq(v.text, "결과 모름 (확인 필요)"); eq(v.enabled, true);
  }
  // 이미 끝난 항목은 실패한 확인으로 덮지 않음
  const done = applyMessage(sent(), cmsg("R-1", "ACCEPTED"));
  eq(commandView(applyCommandCheck(done, "T-1", null), "T-1", "trip", "HELD").text, "처리됨");
});
test("admin: 망 오류 · 503은 같은 창에서 다시 보내기, 그 밖은 창을 닫음", () => {
  const f = (status, body) => commandRetry(applyCommandReply(startCommand(held(), "T-1", "force_partial", "R-1"), "T-1", status, body), "T-1");
  eq(f(0, null), true); eq(f(503, { code: "BUSY" }), true);
  eq(f(409, { code: "X" }), false); eq(f(403, { code: "FORBIDDEN" }), false); eq(f(404, { code: "NOT_FOUND" }), false);
  eq(f(202, {}), false);
  eq(commandRetry(initialState(), "T-1"), false);
});
test("admin: 스냅샷 뒤 확인이 필요한 항목은 waiting뿐", () => {
  let s = startCommand(held(), "T-1", "force_partial", "R-1");
  eq(commandsToCheck(s), []);
  s = applyCommandReply(s, "T-1", 202, {});
  s = applyMessage(s, snap({ trips: [trip("T-1", "O-1", "HELD")] }));
  eq(commandsToCheck(s), [{ key: "T-1", requestId: "R-1" }]);
  eq(commandsToCheck(applyCommandCheck(s, "T-1", null)), []);
});

// ---- 작업 모드 (로드맵 #9) ----
const wsOf = (run_mode, run_mode_applied = true) =>
  applyMessage(initialState(), snap({ work_state: { system_mode: "NORMAL", central: "RUNNING", run_mode, run_mode_applied } }));

test("admin: 작업 모드 버튼 글", () => {
  eq(runModeButton(wsOf("RUN")), { label: "서비스 정지", mode: "PAUSE", confirm: true });
  eq(runModeButton(wsOf("PAUSE")), { label: "작업 시작", mode: "RUN", confirm: false });
  eq(runModeButton(applyMessage(initialState(), snap())), null);   // 칸 없음
  eq(runModeButton(initialState()), null);
  // work_state 사건으로도 바뀜 (칸이 없으면 지난 값)
  const s = applyMessage(wsOf("RUN"), { type: "work_state", data: { system_mode: "NORMAL", central: "RUNNING", run_mode: "PAUSE", run_mode_applied: false } });
  eq(runModeButton(s).mode, "RUN");
  eq(applyMessage(s, { type: "work_state", data: { system_mode: "NORMAL", central: "LOST" } }).runMode, "PAUSE");
});

test("admin: 정지 배지 · 반영 대기", () => {
  eq(runModeBadge(wsOf("PAUSE", true)).text, "서비스 정지");
  eq(runModeBadge(wsOf("PAUSE", false)).text, "서비스 정지 · central 반영 대기");
  eq(runModeBadge(wsOf("RUN", false)).text, "central 반영 대기");
  eq(runModeBadge(wsOf("RUN", true)), null);
  eq(runModeBadge(initialState()), null);
});

test("admin: 확인 창 취소면 요청 없음", () => {
  eq(runModeRequest(wsOf("RUN"), () => false), null);
  eq(runModeRequest(wsOf("RUN"), () => true), { mode: "PAUSE" });
  let called = 0;
  eq(runModeRequest(wsOf("PAUSE"), () => { called++; return false; }), { mode: "RUN" });
  eq(called, 0);
  eq(runModeRequest(initialState(), () => true), null);
});

test("admin: 202 답이 버튼을 바꿈", () => {
  const s = applyRunModeReply(wsOf("RUN"), 202, { run_mode: "PAUSE", changed: true, applied: false });
  eq(runModeButton(s).label, "작업 시작");
  eq(s.runModeApplied, false);
  eq(s.runModeError, "");
});

test("admin: 202 답이 WS보다 늦어도 WS의 반영 값을 되돌리지 않음", () => {
  // WS가 먼저 PAUSE(applied=true)를 알린 뒤 202 본문(applied:false)이 도착
  const s = applyRunModeReply(wsOf("PAUSE", true), 202, { run_mode: "PAUSE", changed: true, applied: false });
  eq(s.runMode, "PAUSE");
  eq(s.runModeApplied, true);
});

test("admin: central LOST여도 작업 모드 버튼은 있음", () => {
  const s = applyMessage(wsOf("RUN"), { type: "work_state", data: { system_mode: "NORMAL", central: "LOST" } });
  eq(s.central, "LOST");
  ok(runModeButton(s) !== null, "LOST에서 버튼 null");
});

test("admin: 작업 모드 보내기 실패는 사람 말", () => {
  for (const [st, b] of [[0, null], [503, { code: "BUSY" }], [403, { code: "NOT_ADMIN" }],
    [400, { code: "INVALID_REQUEST" }], [404, { code: "NOT_FOUND" }], [409, { code: "IDEMPOTENCY_CONFLICT" }]]) {
    const s = applyRunModeReply(wsOf("RUN"), st, b);
    eq(s.runMode, "RUN"); ok(s.runModeError.length > 0, String(st));
  }
});

// ---- 열린 알림 · 보류 사유 (S10) ----
const al = (alert_id, code, created_at, level = "WARN") =>
  ({ alert_id, level, code, message: `m${alert_id}`, order_id: null, trip_id: null, robot_id: null, product_id: null, detail: null, created_at });

test("admin: 스냅샷 알림 최근 순", () => {
  const s = applyMessage(initialState(), snap({ alerts: [
    al(1, "LATE_REPORT", "2026-12-02T09:00:00+09:00", "INFO"),
    al(3, "NEGATIVE_STOCK", "2026-12-02T11:00:00+09:00", "ERROR"),
    al(2, "LOW_STOCK", "2026-12-02T10:00:00+09:00"),
    al(4, "LATE_REPORT", "2026-12-02T11:00:00+09:00", "INFO"),
  ] }));
  const a = alertItems(s);
  eq(a.map(x => x.alertId), [4, 3, 2, 1]);
  eq(a[1].title, "재고 부족 출고");
  eq(a.map(x => x.tone), ["ok", "bad", "warn", "ok"]);
  eq(a[1].text, "m3");
  eq(alertItems(applyMessage(initialState(), snap({}))), []);
});

test("admin: alert_raised 위에 더함 · 같은 번호 무시", () => {
  let s = applyMessage(initialState(), snap({ alerts: [al(1, "LOW_STOCK", "2026-12-02T09:00:00+09:00")] }));
  s = applyMessage(s, { type: "alert_raised", data: al(2, "NEGATIVE_STOCK", "2026-12-02T10:00:00+09:00", "ERROR") });
  eq(alertItems(s).map(x => x.alertId), [2, 1]);
  s = applyMessage(s, { type: "alert_raised", data: al(2, "NEGATIVE_STOCK", "2026-12-02T10:00:00+09:00", "ERROR") });
  eq(alertItems(s).length, 2);
});

test("admin: alert_resolved로 뺌", () => {
  let s = applyMessage(initialState(), snap({ alerts: [al(1, "LOW_STOCK", "2026-12-02T09:00:00+09:00"), al(2, "LATE_REPORT", "2026-12-02T10:00:00+09:00")] }));
  s = applyMessage(s, { type: "alert_resolved", data: { alert_id: 2, code: "LATE_REPORT", resolved_at: "2026-12-02T11:00:00+09:00" } });
  eq(alertItems(s).map(x => x.alertId), [1]);
  s = applyMessage(s, { type: "alert_resolved", data: { alert_id: 99, code: "X", resolved_at: "" } });
  eq(alertItems(s).length, 1);
});

test("admin: 보류 사유 말", () => {
  const hold = (status, hold_reason) => applyMessage(initialState(), snap({
    orders: [{ order_id: "O-1", status, created_at: "2026-12-02T09:00:00+09:00" }],
    trips: [{ ...trip("T-1", "O-1", status), hold_reason }],
  }));
  const card = (s) => [].concat(...Object.values(columns(s))).find(c => c.tripId === "T-1");
  eq(card(hold("HELD", "ARM_FAULT")).holdText, "보류 · 팔 장애");
  eq(card(hold("HELD", "X")).holdText, "보류");
  eq(card(hold("HELD", null)).holdText, "보류");
  eq(card(hold("FILLING", "ARM_FAULT")).holdText, null);
});

test("admin: 결과 모름은 카드와 알림 목록 둘 다, 거절은 카드만", () => {
  let s = applyMessage(initialState(), snap({ trips: [trip("T-1", "O-1", "HELD"), trip("T-2", "O-2", "HELD")] }));
  s = applyCommandReply(startCommand(s, "T-1", "force_partial", "R-1"), "T-1", 202, {});
  s = applyCommandReply(startCommand(s, "T-2", "force_partial", "R-2"), "T-2", 202, {});
  s = applyMessage(s, { type: "command_result", data: { request_id: "R-1", command: "force_partial", target: "T-1", result: "UNCONFIRMED", reason: "", detail: "" } });
  s = applyMessage(s, { type: "alert_raised", data: al(5, "COMMAND_UNCONFIRMED", "2026-12-02T10:00:00+09:00") });
  eq(commandView(s, "T-1", "trip", "HELD").text, "결과 모름 (확인 필요)");
  eq(alertItems(s).length, 1);
  eq(alertItems(s)[0].title, "관리 명령 결과 모름");
  s = applyMessage(s, { type: "command_result", data: { request_id: "R-2", command: "force_partial", target: "T-2", result: "REJECTED", reason: "ORDER_STATE", detail: "" } });
  ok(commandView(s, "T-2", "trip", "HELD").text.startsWith("거절: "));
  eq(alertItems(s).length, 1);
});

test("demo: 장면 held 스냅샷에 알림 하나, many의 HELD에 hold_reason", () => {
  const h = applyMessage(initialState(), { type: "snapshot", data: SCENES.held.init("admin").data });
  eq(alertItems(h).map(x => x.title), ["재고 부족 출고"]);
  const m = SCENES.many.init("admin").data.trips.find(t => t.status === "HELD");
  eq(m.hold_reason, "ARM_FAULT");
});

// ---- C-03: 담기 일시 중지 · 재배정 대기 · 팔 상태 모름 · 가용 재고 (설계 4-5) ----
const PM = [
  { product_id: 1, name: "멘토스", stock_qty: 12, available_qty: 12 },
  { product_id: 2, name: "초코바", stock_qty: 5, available_qty: 5 },
];
const ptrip = (robot_id, placed = [0, 0], extra = {}) => ({
  trip_id: "T-9", order_id: "O-9", status: "FILLING_PAUSE", robot_id, pause_reason: "RECOGNITION_ERROR",
  items: [{ product_id: 1, qty_ordered: 3, qty_placed: placed[0], qty_missing: 0 },
          { product_id: 2, qty_ordered: 1, qty_placed: placed[1], qty_missing: 0 }],
  ...extra,
});
const pst = (t, robots = []) => applyMessage(initialState(), snap({
  stock: { items: PM }, orders: [{ order_id: "O-9", status: t.status, created_at: "1" }], trips: [t], robots,
}));
const cardOf = (s, id = "T-9") => [].concat(...Object.values(columns(s))).find(c => c.tripId === id);
const labels = (s, id = "T-9") => tripButtons(s, cardOf(s, id)).map(b => b.label);
const armRow = (robot_id, fault, trip_id) => ({ robot_id, fsm_state: "ERROR", fault, battery: 100, trip_id });

test("admin: 재배정 대기 카드", () => {
  for (const rid of [null, ""]) {
    const s = pst(ptrip(rid));
    const c = cardOf(s);
    eq(c.headText, "재배정 대기 · Pode 풀림");
    eq(c.sideText, "인식 오류");
    eq(c.placedText, "담음 0");
    eq(labels(s), ["담기 재개", "보충 불가"]);
    eq(tripButtons(s, c).map(b => [b.command, b.kind]), [["resume_fill", "resume_fill"], ["resume_fill", "mark_missing"]]);
    eq(columns(s).action.map(x => x.tripId), ["T-9"]);
  }
});

test("admin: 작업대 대기 카드", () => {
  const s = pst(ptrip("pode_2", [1, 1]));
  const c = cardOf(s);
  eq(c.headText, "담기 일시 중지 · pode_2 작업대 대기");
  eq(c.placedText, "담음 2");
  eq(labels(s), ["담기 재개", "보충 불가"]);
  eq(c.statusText, "담기 일시 중지");   // 칸 색(data-status)은 그대로
});

test("admin: pause_reason 없으면 사유 글 없음, 다른 상태 카드는 머리 글 = 상태 글", () => {
  eq(cardOf(pst(ptrip(null, [0, 0], { pause_reason: null }))).sideText, null);
  const c = cardOf(pst({ ...ptrip("pode1"), status: "TRANSPORTING" }));
  eq(c.headText, "운반 중"); eq(c.sideText, null); eq(c.placedText, null);
});

test("admin: 두 버튼은 같은 명령 칸, 보내는 중이면 둘 다 꺼짐", () => {
  let s = pst(ptrip(null));
  let v = commandView(s, "T-9", "trip", "FILLING_PAUSE");
  eq(v.show, true); eq(v.buttons.map(b => b.label), ["담기 재개", "보충 불가"]); eq(v.enabled, true);
  s = startCommand(s, "T-9", "resume_fill", "R-1", "mark_missing");
  v = commandView(s, "T-9", "trip", "FILLING_PAUSE");
  eq(v.enabled, false); eq(v.buttons.length, 2);
});

test("admin: 팔 상태 모름 버튼", () => {
  const filling = ptrip("pode_1", [0, 0], { status: "FILLING", pause_reason: null });
  let s = pst(filling, [armRow("arm_left", "COMM_LOST", "T-9")]);
  eq(labels(s), ["일부 출고 강제 처리"]);
  eq(tripButtons(s, cardOf(s))[0].command, "force_partial");
  eq(cardOf(s).sideText, "팔 상태 모름");
  eq(commandView(s, "T-9", "trip", "FILLING").show, true);
  s = pst(filling, [armRow("arm_right", "COMM_LOST", "T-9")]);
  eq(labels(s), ["일부 출고 강제 처리"]);
  // 다른 운반 건 · 장애 없음 · 팔이 아닌 로봇이면 없음
  for (const r of [armRow("arm_left", "COMM_LOST", "T-OTHER"), armRow("arm_left", "NONE", "T-9"), armRow("pode_1", "COMM_LOST", "T-9")]) {
    const x = pst(filling, [r]);
    eq(labels(x), []); eq(cardOf(x).sideText, null);
    eq(commandView(x, "T-9", "trip", "FILLING").show, false);
  }
});

test("admin: HELD 카드는 그대로 [일부 출고 강제 처리] 하나", () => {
  const s = pst({ ...ptrip("pode1"), status: "HELD", hold_reason: "ARM_FAULT" });
  eq(tripButtons(s, cardOf(s)).map(b => [b.command, b.label, b.kind]), [["force_partial", "일부 출고 강제 처리", "force_partial"]]);
});

test("admin: 남은 수 (주문 − 담음 − 못 담음)", () => {
  const t = ptrip(null);
  t.items[0].qty_placed = 1; t.items[0].qty_missing = 1;
  eq(remainingOf(t, PM), [{ productId: 1, name: "멘토스", remaining: 1 }, { productId: 2, name: "초코바", remaining: 1 }]);
  eq(remainingOf(t), [{ productId: 1, name: "상품 1", remaining: 1 }, { productId: 2, name: "상품 2", remaining: 1 }]);
});

test("admin: 남은 0인 상품은 입력 칸 없음", () => {
  const t = ptrip("pode_2", [3, 0]);
  eq(remainingOf(t, PM).map(r => r.productId), [2]);
  const f = markMissingForm(pst(t), "T-9", { 1: 1 });
  eq(f.rows.map(r => r.productId), [2]);
  eq(f.valid, false);   // 칸 없는 상품의 입력은 보지 않음
});

test("admin: [보충 불가] 검사", () => {
  const s = pst(ptrip(null));
  let f = markMissingForm(s, "T-9", {});
  eq(f.rows.map(r => [r.productId, r.name, r.remaining, r.value, r.ok]), [[1, "멘토스", 3, 0, true], [2, "초코바", 1, 0, true]]);
  eq(f.total, 0); eq(f.valid, false);
  eq(markMissingForm(s, "T-9", { 1: 4 }).valid, false);            // 남은 수 초과
  eq(markMissingForm(s, "T-9", { 1: 4 }).rows[0].ok, false);
  eq(markMissingForm(s, "T-9", { 1: -1, 2: 1 }).valid, false);     // 음수
  eq(markMissingForm(s, "T-9", { 1: 1.5 }).valid, false);          // 정수가 아님
  eq(markMissingForm(s, "T-9", { 1: "abc" }).valid, false);
  f = markMissingForm(s, "T-9", { 1: 1 });
  eq(f.total, 1); eq(f.valid, true); eq(f.items, [{ product_id: 1, qty: 1 }]);
  f = markMissingForm(s, "T-9", { 1: "3", 2: "1" });               // 입력 칸 글자
  eq(f.total, 4); eq(f.valid, true); eq(f.items, [{ product_id: 1, qty: 3 }, { product_id: 2, qty: 1 }]);
  eq(markMissingForm(s, "T-9", { 1: "", 2: "1" }).valid, true);    // 빈 칸은 0
  eq(markMissingForm(s, "NO-TRIP", { 1: 1 }), { rows: [], total: 0, valid: false, preview: "", items: [] });
});

test("admin: 보낸 뒤 글 세 갈래", () => {
  eq(markMissingForm(pst(ptrip(null)), "T-9", { 1: 1 }).preview, "멘토스 2 · 초코바 1 다시 배정해 담음");
  eq(markMissingForm(pst(ptrip(null)), "T-9", {}).preview, "멘토스 3 · 초코바 1 다시 배정해 담음");
  eq(markMissingForm(pst(ptrip("pode_2")), "T-9", { 1: 1 }).preview, "멘토스 2 · 초코바 1 마저 담음");
  eq(markMissingForm(pst(ptrip("pode_2")), "T-9", { 2: 1 }).preview, "멘토스 3 마저 담음");
  eq(markMissingForm(pst(ptrip(null)), "T-9", { 1: 3, 2: 1 }).preview, "담을 것이 없어 주문이 취소됩니다(결품).");
  eq(markMissingForm(pst(ptrip("pode_2", [1, 0])), "T-9", { 1: 2, 2: 1 }).preview, "담은 만큼 출고합니다(일부 출고).");
  eq(markMissingForm(pst(ptrip(null)), "T-9", { 1: 9 }).preview, "");   // 범위 밖이면 글 없음
});

test("admin: [담기 재개] 글", () => {
  const re = confirmOf("resume_fill", cardOf(pst(ptrip(null))));
  ok(re.lines.includes("남은 상품을 다시 담습니다."));
  ok(re.lines.includes("접수됨으로 돌아가 다시 배정됩니다."));
  ok(!re.lines.includes("팔을 복구한 뒤 누르세요."));
  eq(re.check, null);
  const bench = confirmOf("resume_fill", cardOf(pst(ptrip("pode_2"))));
  ok(bench.lines.includes("남은 상품을 다시 담습니다.") && !bench.lines.includes("접수됨으로 돌아가 다시 배정됩니다."));
  const arm = confirmOf("resume_fill", cardOf(pst(ptrip("pode_2", [0, 0], { pause_reason: "ARM_FAULT" }))));
  ok(arm.lines.includes("팔을 복구한 뒤 누르세요."));
  eq(arm.check, null);
  eq(confirmOf("force_partial", cardOf(pst(ptrip("pode_2")))), { lines: CONFIRM_TEXT.force_partial.lines, check: CONFIRM_TEXT.force_partial.check });
  eq(confirmOf("mark_missing", cardOf(pst(ptrip(null)))).check, null);
});

test("admin: canSend", () => {
  const s = pst(ptrip(null));
  const c = cardOf(s);
  const fp = confirmOf("force_partial", c);
  eq(canSend({ confirm: fp, checked: false }), false);   // C-04 확인 상자 체크 전
  eq(canSend({ confirm: fp, checked: true }), true);
  eq(canSend({ confirm: fp, checked: true, sending: true }), false);
  eq(canSend({ confirm: confirmOf("fault_resolved", null), checked: false }), false);
  eq(canSend({ confirm: confirmOf("resume_fill", c), checked: false }), true);   // 확인 상자 없음
  const mm = confirmOf("mark_missing", c);
  eq(canSend({ confirm: mm, checked: false, missing: markMissingForm(s, "T-9", {}) }), false);
  eq(canSend({ confirm: mm, checked: false, missing: markMissingForm(s, "T-9", { 1: 1 }) }), true);
  eq(canSend(null), false);
});

test("admin: [보충 불가] 받아들여진 뒤 반출 안내 한 줄", () => {
  const NOTE = "DB 재고가 실제보다 많으면 반출로 바로잡으세요(재고 화면 준비 중)";
  const res = (variant, result, reason = "") => {
    let s = startCommand(pst(ptrip(null)), "T-9", "resume_fill", "R-1", variant);
    s = applyCommandReply(s, "T-9", 202, {});
    s = applyMessage(s, { type: "command_result", data: { request_id: "R-1", command: "resume_fill", target: "T-9", result, reason, detail: "" } });
    return commandView(s, "T-9", "trip", "FILLING_PAUSE");
  };
  eq(res("mark_missing", "ACCEPTED").note, NOTE);
  eq(res("mark_missing", "ACCEPTED").text, "처리됨");
  eq(res("mark_missing", "REJECTED", "ORDER_STATE").note, null);
  eq(res(undefined, "ACCEPTED").note, null);
  eq(res(undefined, "REJECTED", "팔 재시작 뒤 [복구]를 먼저 누르세요").text, "거절: 팔 재시작 뒤 [복구]를 먼저 누르세요");
  eq(res(undefined, "REJECTED", "INVALID_REQUEST").text, "거절: 요청이 맞지 않음(INVALID_REQUEST)");
});

test("admin: 재고 줄 가용", () => {
  const s = applyMessage(initialState(), snap({ stock: { items: [
    { product_id: 1, name: "미니멘토스", stock_qty: 12, available_qty: 2 },
    { product_id: 2, name: "과즙팡", stock_qty: 5, available_qty: 5 },
  ] } }));
  eq(stockLine(s), "미니멘토스 12 (가용 2) · 과즙팡 5");
  eq(stockLine(applyMessage(s, { type: "stock", data: { items: [{ product_id: 1, name: "미니멘토스", stock_qty: 12, available_qty: 12 }] } })), "미니멘토스 12");
});
