// ---- common/source.js · common/live.js 시험 ----
import { test, eq, ok } from "./harness.js";
import { readParams, makeSeqFilter, backoffMs } from "../common/source.js";
import { wsUrl, snapshotPath, reloadPath, fetchLimited, LEDGER_TIMEOUT_MS } from "../common/live.js";

test("source: 주소 인자", () => {
  eq(readParams("?account=3&demo=busy"), {demo: "busy", account: 3});
  eq(readParams("?account=abc"), {demo: null, account: null});
});
test("source: seq 거르기", () => {
  const f = makeSeqFilter();
  ok(f.accept({type: "order_changed", seq: 5})); ok(!f.accept({type: "order_changed", seq: 5}));
  ok(f.accept({type: "stock"})); ok(f.accept({type: "snapshot"})); ok(f.accept({type: "order_changed", seq: 1}));
});
test("source: 다시 연결 간격", () => eq([0, 1, 2, 7].map(backoffMs), [1000, 2000, 5000, 5000]));
test("live: WS 주소", () => {
  eq(wsUrl({protocol: "http:", host: "h:8000"}, "customer", 1), "ws://h:8000/ws/customer?account_id=1");
  eq(wsUrl({protocol: "https:", host: "h"}, "admin", null), "wss://h/ws/admin");
});
test("live: 스냅샷 주소는 관리자에도 계정 번호를 붙임(역할 읽기)", () => {
  eq(snapshotPath("admin", 3), "/api/snapshot?view=admin&account_id=3");
  eq(snapshotPath("admin", null), "/api/snapshot?view=admin");
  eq(snapshotPath("customer", 1), "/api/snapshot?view=customer&account_id=1");
});
test("live: 다시 읽기 주소 — 관리자는 계정 없이(없는 계정 404로 건너뛰지 않음), 고객은 계정 붙임", () => {
  eq(reloadPath("admin", 3), "/api/snapshot?view=admin");
  eq(reloadPath("customer", 1), "/api/snapshot?view=customer&account_id=1");
});
test("live: 재고 이력 읽기 시간 한도 10초, 답이 없으면 한도 뒤 실패로 끝남", async () => {
  eq(LEDGER_TIMEOUT_MS, 10000);
  const real = globalThis.fetch;
  // 답하지 않는 서버: signal이 끊을 때만 끝남
  globalThis.fetch = (url, opt) => new Promise((_, rej) => opt.signal.addEventListener("abort", () => rej(opt.signal.reason)));
  try {
    let failed = false;
    try { await fetchLimited("/x", 30); } catch { failed = true; }
    ok(failed);
  } finally { globalThis.fetch = real; }
});
