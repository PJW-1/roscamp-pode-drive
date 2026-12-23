// ---- 관리자 지도: 좌표 변환 · 위치 믿음 판단 (TT-123, 설계 4-2 · 4-3) ----
import { robotWord } from "../common/words.js";

// 지도 상수는 이 한 곳에만 둔다(브리지 설정으로 바꾸지 않음)
export const MAP = Object.freeze({ w: 228, h: 128, res: 0.01, ox: -0.15, oy: -0.15 });

const EPS = 1e-6;                                   // 부동소수 비교 · 그림 경계 허용
const DIM_FAULTS = ["ERROR", "COMM_LOST", "RECOVERING"];   // D-1: 고장은 흐리게

// 실제 좌표(m, rad) -> 그림 좌표(px)와 화면 회전(도). 반 픽셀 보정 없음, 화살표 기본은 오른쪽(yaw 0)
export function mapPoint(x, y, yaw, map = MAP) {
  return {
    px: (x - map.ox) / map.res,
    py: map.h - (y - map.oy) / map.res,
    deg: (-yaw * 180) / Math.PI,
  };
}

// 그릴 수 없는 줄이면 true(위치를 믿을 수 없음). 판단 차례는 설계 4-3 그대로
function notTrusted(r, map) {
  if (!r.fsm_state || r.fsm_state === "LOCALIZING") return true;
  if (r.x === 0 && r.y === 0 && r.yaw === 0) return true;
  if (r.fault === "OUT_OF_SERVICE") return true;
  if (![r.x, r.y, r.yaw].every(Number.isFinite)) return true;
  const { px, py } = mapPoint(r.x, r.y, r.yaw, map);
  return px < -EPS || px > map.w + EPS || py < -EPS || py > map.h + EPS;
}

// robots 줄 -> 지도에 그릴 표식과 "지도에 없는 Pode" 이름. POD만 보고, 같은 robot_id는 뒤 줄을 쓴다
export function mapView(robots, map = MAP) {
  const last = new Map();
  for (const r of robots) if (r.kind === "POD") last.set(r.robot_id, r);
  const ids = [...last.keys()].sort();
  const markers = [];
  const missing = [];
  for (const id of ids) {
    const r = last.get(id);
    if (notTrusted(r, map)) { missing.push(id); continue; }
    markers.push({
      robotId: id, ...mapPoint(r.x, r.y, r.yaw, map),
      tone: robotWord(r).tone, dim: DIM_FAULTS.includes(r.fault),
    });
  }
  return { markers, missing, empty: ids.length === 0 };
}

// 연결됨이고 이번 연결에서 스냅샷을 받았을 때만 "지금 위치"
export function mapLive({ conn, fresh }) {
  return Boolean(conn && fresh);
}
