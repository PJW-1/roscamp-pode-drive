#!/usr/bin/env python3
"""LLM 키가 받아들여지는지만 본다: key_check.py <.env 폴더>. 모델 목록 요청이라 비용이 없다. 키 값은 찍지 않는다.
관제(advisor.py)와 같은 차례로 읽고 같은 방식(api_key)으로 보낸다. exit 0 = 받아들여짐, 7 = 거절(판을 시작하지 않는다), 1 = 물어보지 못함."""
import os
import sys
from pathlib import Path

import anthropic
from dotenv import load_dotenv


def main():
    load_dotenv(Path(sys.argv[1]) / ".env", override=False)
    key = os.environ.get("ANTHROPIC_API_KEY", "").strip()
    if not key:
        print("no ANTHROPIC_API_KEY")
        return 7
    try:
        anthropic.Anthropic(api_key=key, max_retries=1, timeout=10).models.list(limit=1)
    except anthropic.APIStatusError as e:
        print(f"the API refused the key: {e.status_code} {type(e).__name__}")
        return 7 if e.status_code in (401, 402, 403) else 1
    except anthropic.APIConnectionError as e:
        print(f"could not reach the API: {type(e).__name__}")
        return 1
    print("the API accepts the key (credit is not checked)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
