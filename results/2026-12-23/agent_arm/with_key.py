#!/usr/bin/env python3
"""<.env 폴더>의 키를 환경 변수로 올린 채 파이썬 프로그램을 돈다: with_key.py <.env 폴더> <프로그램.py> [인자 ...]
key_check.py · 관제와 같은 차례로 읽는다(이미 있는 환경 변수가 앞선다). 파일을 셸로 실행하지 않고, 값은 찍지 않는다."""
import runpy
import sys
from pathlib import Path

from dotenv import load_dotenv

load_dotenv(Path(sys.argv[1]) / ".env", override=False)
sys.argv = sys.argv[2:]
runpy.run_path(sys.argv[0], run_name="__main__")
