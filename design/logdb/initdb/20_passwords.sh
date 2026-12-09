#!/usr/bin/env bash
# 빈 볼륨으로 처음 뜰 때만 돈다. 두 계정에 로그인을 켜고 비밀번호를 건다. 비밀번호는 찍지 않는다.
set -euo pipefail
for role in log_writer log_reader; do
  pw="$(tr -d '\r\n' < "/run/secrets/${role}_password")"
  # -c는 변수를 펼치지 않으므로 표준 입력으로 준다
  printf 'ALTER ROLE %s WITH LOGIN PASSWORD :'"'"'pw'"'"';\n' "$role" |
    psql -v ON_ERROR_STOP=1 -v pw="$pw" --username "$POSTGRES_USER" --dbname "$POSTGRES_DB"
done
