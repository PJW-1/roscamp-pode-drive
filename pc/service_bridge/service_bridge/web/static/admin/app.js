// ---- 관리자 현황 화면: 상태 하나를 들고, 메시지마다 state.js를 불러 다시 그림 ----
import { readParams, openSource, makeUuid } from "../common/source.js";
import { modeText } from "../common/words.js";
import { initialState, applyMessage, columns, robotCards, stockLine, centralBadge,
  startCommand, applyCommandReply, applyCommandCheck, commandView, commandRetry, commandsToCheck, COMMAND_WAIT_MS,
  runModeButton, runModeBadge, runModeRequest, applyRunModeReply, alertItems,
  confirmOf, markMissingForm, canSend } from "./state.js";

const $ = (id) => document.getElementById(id);
function h(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text != null) e.textContent = text;
  return e;
}

const params = readParams(location.search);
let s = initialState();
let gotState = false;
let connText = "연결 중", connTone = "wait";
let source = null;
// 관리자 계정: 주소의 ?account=, 데모면 1. 없으면 버튼 대신 안내
const accountId = params.account || (params.demo ? 1 : null);
// 열린 확인 창: {key, target("trip" · "robot"), command, kind(창 종류), card, requestId(창을 열 때 만든 UUID),
//   confirm(confirmOf), inputs({상품 id: 입력 값}, 수량 창만), locked(한 번 보낸 뒤 수량 고정), sending}
let dlg = null;

const COLS = [
  ["action", "조치 필요", "c-action"],
  ["progress", "진행 중", "c-progress"],
  ["received", "접수됨", "c-received"],
  ["done", "완료", "c-done"],
];

// ---- 명령 버튼 · 결과 글 (카드 안에 붙임). 버튼은 state.js가 고름(한 키에 여럿이면 함께 꺼짐) ----
function commandBox(key, target, status, head, card = null) {
  const v = commandView(s, key, target, status);
  if (!v.show && v.text === null) return null;
  const box = h("div", "cmd");
  if (v.show) {
    if (accountId === null) box.append(h("div", "cmd-note", "주소에 ?account=번호를 붙여 주세요"));
    else {
      const row = h("div", "cmd-btns");
      for (const bt of v.buttons) {
        const b = h("button", "cmd-btn", bt.label);
        b.type = "button"; b.disabled = !v.enabled;
        b.onclick = () => openConfirm({ key, target, command: bt.command, kind: bt.kind, label: bt.label, head, card });
        row.append(b);
      }
      box.append(row);
    }
  }
  if (v.text !== null) {
    const t = h("div", "cmd-text", v.text);
    t.dataset.cmd = key;
    box.append(t);
  }
  if (v.note) box.append(h("div", "cmd-stock-note", v.note));
  return box;
}

// ---- 확인 창: 열 때 키 하나, [보내기]를 다시 눌러도 같은 키, 닫았다 열면 새 키 ----
function openConfirm(d) {
  const confirm = confirmOf(d.kind, d.card);
  dlg = { ...d, confirm, inputs: {}, locked: false, sending: false, requestId: makeUuid(globalThis.crypto) };
  $("dlg-title").textContent = d.label;
  $("dlg-head").textContent = d.head;
  $("dlg-lines").replaceChildren(...confirm.lines.map(t => h("li", null, t)));
  $("dlg-check-box").hidden = !confirm.check;
  $("dlg-check-text").textContent = confirm.check || "";
  $("dlg-check").checked = false;
  buildMissingRows();
  $("dlg-error").hidden = true;
  refreshDialog();
  $("dlg").showModal();
}
function closeConfirm() { dlg = null; $("dlg").close(); }

// [보충 불가] 수량 칸: 남은 수가 있는 상품만, 기본 0, 범위 0 ~ 남은 수
function buildMissingRows() {
  const box = $("dlg-rows");
  const missing = dlg.kind === "mark_missing";
  box.hidden = !missing;
  $("dlg-preview").hidden = !missing;
  if (!missing) { box.replaceChildren(); return; }
  const form = markMissingForm(s, dlg.key, dlg.inputs);
  box.replaceChildren(...form.rows.map(r => {
    const row = h("label", "dlg-row");
    const input = h("input", "dlg-num");
    input.type = "number"; input.min = "0"; input.max = String(r.remaining); input.step = "1"; input.value = "0";
    input.dataset.product = String(r.productId);
    input.oninput = () => { dlg.inputs[r.productId] = input.value; refreshDialog(); };
    row.append(h("span", "dlg-row-name", r.name), input, h("span", "dlg-row-max", `/ 남은 ${r.remaining}`));
    return row;
  }));
}

// 창의 [보내기] 켜짐 · "보낸 뒤" 글 · 범위 밖 칸 표시. 판단은 state.js(canSend · markMissingForm)
function dialogForm() {
  const missing = dlg.kind === "mark_missing" ? markMissingForm(s, dlg.key, dlg.inputs) : null;
  return { confirm: dlg.confirm, checked: $("dlg-check").checked, missing, sending: dlg.sending };
}
function refreshDialog() {
  if (!dlg) return;
  const form = dialogForm();
  if (form.missing) {
    $("dlg-preview").textContent = form.missing.preview ? `보낸 뒤: ${form.missing.preview}` : "0 ~ 남은 수 안의 정수를 넣으세요.";
    const okOf = Object.fromEntries(form.missing.rows.map(r => [String(r.productId), r.ok]));
    for (const input of $("dlg-rows").querySelectorAll("input")) {
      input.classList.toggle("bad", okOf[input.dataset.product] === false);
      input.disabled = dlg.locked;
    }
  }
  $("dlg-send").disabled = !canSend(form);
}

async function checkCommand(key, requestId) {
  const c = s.commands[key];
  if (!c || c.phase !== "waiting" || c.requestId !== requestId) return;
  const g = await source.getCommand(requestId);
  s = applyCommandCheck(s, key, g.status === 200 ? g.body : null);
  render();
}

// 202나 확정 거절(4xx)이면 창을 닫고, 망 오류 · 503이면 창을 열어 둔 채 같은 키로 다시 보내게 함.
// [보충 불가]는 본문에 mark_missing([{product_id, qty}])을 싣고, 한 번 보낸 뒤에는 수량을 고정(같은 키 = 같은 본문)
async function sendCommand() {
  if (!dlg || !source) return;
  const form = dialogForm();
  if (!canSend(form)) return;
  const d = dlg;
  const { key, target, command, kind, requestId } = d;
  const body = { account_id: accountId, [target === "trip" ? "trip_id" : "robot_id"]: key, via: "button" };
  if (kind === "mark_missing") body.mark_missing = form.missing.items;
  d.sending = true; d.locked = kind === "mark_missing";
  refreshDialog();
  $("dlg-error").hidden = true;
  s = startCommand(s, key, command, requestId, kind === "mark_missing" ? "mark_missing" : null);
  render();
  const res = await source.postCommand(command, body, requestId);
  d.sending = false;
  s = applyCommandReply(s, key, res.status, res.body);
  render();
  if (commandRetry(s, key)) {
    if (dlg !== d) return;   // 그 사이 창을 닫았으면 그대로
    $("dlg-error").textContent = s.commands[key].phase === "error" ? `보내지 못함: ${s.commands[key].reason} (같은 창에서 다시 보내세요)` : "";
    $("dlg-error").hidden = false;
    refreshDialog();
    return;
  }
  if (dlg === d) closeConfirm();
  if (res.status === 202) setTimeout(() => checkCommand(key, requestId), COMMAND_WAIT_MS);
}

// 작업 모드 버튼: 누를 때마다 새 키. 보내기 실패면 오류를 버튼 옆에 남기고 다시 누르게 함
let runModeSending = false;
async function onRunModeClick() {
  if (!source || runModeSending) return;
  const req = runModeRequest(s, (text) => window.confirm(text));
  if (!req) return;
  runModeSending = true;
  render();
  const res = await source.postRunMode({ account_id: accountId, mode: req.mode }, makeUuid(globalThis.crypto));
  runModeSending = false;
  s = applyRunModeReply(s, res.status, res.body);
  render();
}

// ---- 그리기 ----
function render() {
  $("conn").className = "conn " + connTone;
  $("conn-text").textContent = connText;

  const mode = $("mode");
  mode.hidden = !gotState;
  $("mode-text").textContent = s.mode ? modeText(s.mode) : "";
  mode.className = "mode" + (s.mode === "NORMAL" ? " ok" : " warn");

  const cb = centralBadge(s);
  const central = $("central");
  central.hidden = !gotState || cb === null;
  $("central-text").textContent = cb ? cb.text : "";
  central.className = "mode central " + (cb ? cb.tone : "warn");

  const rmb = runModeButton(s);
  $("run-mode").disabled = !gotState || rmb === null || runModeSending || accountId === null;
  if (rmb) $("run-mode").textContent = rmb.label;
  const rmBadge = runModeBadge(s);
  $("run-mode-badge").hidden = !gotState || rmBadge === null;
  $("run-mode-badge-text").textContent = rmBadge ? rmBadge.text : "";
  $("run-mode-badge").className = "mode " + (rmBadge ? rmBadge.tone : "warn");
  // 계정이 없으면 버튼이 꺼진 까닭을 보임(명령 버튼과 같은 안내). 보내기 오류가 있으면 그것을 먼저
  const rmNote = s.runModeError ? `${s.runModeError} 다시 누르세요.`
    : (gotState && accountId === null ? "주소에 ?account=번호를 붙여 주세요" : "");
  $("run-mode-error").hidden = !rmNote;
  $("run-mode-error").textContent = rmNote;

  const rb = $("robots");
  rb.replaceChildren();
  for (const r of robotCards(s)) {
    const c = h("div", "robot " + r.tone);
    c.append(h("div", "r-bar"), h("div", "r-name", r.robotId), h("div", "r-state", r.text), h("div", "r-sub", r.sub));
    const fsm = (s.robots.find(x => x.robot_id === r.robotId) || {}).fsm_state;
    const cb2 = commandBox(r.robotId, "robot", fsm, `팔 ${r.robotId} · ${r.text}`);
    if (cb2) c.append(cb2);
    rb.append(c);
  }

  const cols = columns(s);
  const box = $("cols");
  box.replaceChildren();
  for (const [key, title, cls] of COLS) {
    const col = h("div", "col " + cls);
    const head = h("div", "c-head");
    head.append(h("span", null, title), h("span", "c-n", ` ${cols[key].length}`));
    col.append(head);
    for (const c of cols[key]) {
      const status = c.statusText;
      const card = h("div", "tcard");
      card.dataset.status = status;
      const title = h("div", "t-title", c.headText);
      // 상태 글이 이미 "보류"이므로 사유만 덧붙임 (holdText "보류 · 팔 장애" → "팔 장애")
      const holdWhy = c.holdText ? c.holdText.replace(/^보류( · )?/, "") : "";
      if (holdWhy) title.append(h("span", "t-hold", ` · ${holdWhy}`));
      // 오른쪽 글: 담기 일시 중지 사유(인식 오류 등) · 팔 상태 모름
      if (c.sideText) title.append(h("span", "t-side", c.sideText));
      card.append(title);
      card.append(h("div", "t-no", c.tripId || c.orderId));
      // 담기 일시 중지는 로봇이 머리 글에 있으므로 빼고 "담음 n"을 붙임
      const paused = c.placedText !== null;
      const sub = [paused ? null : c.robotId, c.itemsText, c.placedText].filter(Boolean).join(" · ");
      if (sub) card.append(h("div", "t-sub", sub));
      if (c.tripId) {
        const where = paused ? "" : ` · ${c.robotId || "로봇 없음"}`;
        const why = c.sideText ? ` · ${c.sideText}` : "";
        const cmd = commandBox(c.tripId, "trip", c.status, `운반 건 ${c.tripId}${where} · ${c.headText}${why}`, c);
        if (cmd) card.append(cmd);
      }
      col.append(card);
    }
    box.append(col);
  }

  const al = $("alerts");
  al.replaceChildren();
  const items = alertItems(s);
  if (!items.length) al.append(h("p", "none", "열린 알림 없음"));
  for (const a of items) {
    const e = h("div", "alert " + a.tone);
    e.append(h("div", "a-title", a.title), h("div", "a-text", a.text), h("div", "a-at", a.at));
    al.append(e);
  }

  $("stock").textContent = s.products.length ? `재고: ${stockLine(s)}` : "";
  refreshDialog();   // 창이 열려 있으면 새 상태로 켜짐 · "보낸 뒤" 글을 다시 셈
}

// ---- 메시지 · 연결 상태 ----
function onMessage(msg) {
  if (msg.type === "snapshot") gotState = true;
  s = applyMessage(s, msg);
  render();
  // 재연결 스냅샷 뒤: 타이머 없이 기다리던 항목은 바로 GET으로 확인
  if (msg.type === "snapshot") for (const c of commandsToCheck(s)) checkCommand(c.key, c.requestId);
}
function onState(st) {
  if (st === "open") { connText = "연결됨"; connTone = "ok"; }
  else if (st === "reconnecting") { connText = "다시 연결 중"; connTone = "wait"; }
  else { connText = "연결 중"; connTone = "wait"; }
  render();
}

// ---- 시작 ----
render();
$("dlg-check").onchange = refreshDialog;
$("dlg-send").onclick = sendCommand;
$("run-mode").onclick = onRunModeClick;
$("dlg-cancel").onclick = closeConfirm;
$("dlg").addEventListener("cancel", () => { dlg = null; });   // Esc
source = await openSource({ view: "admin", accountId: null, demo: params.demo });
source.onMessage(onMessage);
source.onState(onState);
