-- 사용: docker compose -f design/logdb/compose.yaml exec -T db psql -U log_reader -d ifp_log -v ON_ERROR_STOP=1 [-v from=2026-12-04T10:00+09 -v to=2026-12-04T12:00+09] -f - < tools/logdb/queries/02_robot_state_changes.sql
-- 기본은 최근 1시간. 자세히는 README.md.
\if :{?from}
\else
  SELECT (now() - interval '1 hour')::text AS "from" \gset
\endif
\if :{?to}
\else
  SELECT now()::text AS "to" \gset
\endif

-- 로봇별 상태(data->>'state')가 바뀐 순서. 앞 줄과 같은 값은 뺀다.
SELECT ts, topic, prev_state, state
FROM (
  SELECT ts, topic, data->>'state' AS state,
         lag(data->>'state') OVER (PARTITION BY topic ORDER BY ts) AS prev_state
  FROM topic_log
  WHERE (topic ~ '^/pode[0-9]+/state$' OR topic ~ '^/arm_[^/]+/state$')
    AND ts >= :'from'::timestamptz AND ts < :'to'::timestamptz
) t
WHERE state IS DISTINCT FROM prev_state
ORDER BY topic, ts;
