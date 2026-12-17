#!/usr/bin/env python3
"""판 동안 로봇마다 검출 노드의 CPU(한 코어 %) · 메모리 · GPU를 CSV로 적는다. 끝내는 신호를 받을 때까지 돈다.

    python3 vision_load.py <나올 파일.csv> pode1 pode2 pode3
"""
import csv
import subprocess
import sys
import time

import psutil

EVERY_S = 2.0


def detectors(names, known):
    """로봇마다 검출 노드 프로세스. 아는 것이 살아 있으면 그대로 쓴다(CPU %는 같은 객체로 이어 재야 맞다)."""
    out = {n: p for n, p in known.items() if p.is_running() and p.status() != psutil.STATUS_ZOMBIE}
    if len(out) == len(names):
        return out
    for p in psutil.process_iter(["cmdline"]):
        line = " ".join(p.info["cmdline"] or [])
        for n in names:
            if n not in out and "lib/pode_vision/detector" in line and f"__ns:=/{n}" in line:
                p.cpu_percent()
                out[n] = p
    return out


def gpu_by_pid(text):
    """nvidia-smi pmon 글에서 {pid: (GPU %, 메모리 MB)}. 값이 '-'면 0."""
    out, head = {}, []
    for line in text.splitlines():
        if line.startswith("# gpu"):
            head = line[1:].split()
        elif head and not line.startswith("#"):
            row = dict(zip(head, line.split(), strict=False))
            out[int(row["pid"])] = tuple(float(row[k]) if row.get(k, "-") != "-" else 0.0 for k in ("sm", "fb"))
    return out


def ask(*args):
    try:
        return subprocess.run(["nvidia-smi", *args], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ""


def main():
    path, names, procs = sys.argv[1], sys.argv[2:], {}
    with open(path, "w", newline="", encoding="utf-8") as f:
        out = csv.writer(f)
        out.writerow(["time", "robot", "cpu_pct_one_core", "rss_mb", "gpu_pct", "gpu_mem_mb", "gpu_all_pct", "gpu_all_mem_mb"])
        while True:
            time.sleep(EVERY_S)
            procs = detectors(names, procs)
            mine = gpu_by_pid(ask("pmon", "-c", "1", "-s", "um"))
            whole = [v.strip() for v in ask("--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits").split(",")]
            for n, p in procs.items():
                try:
                    cpu, rss = p.cpu_percent(), p.memory_info().rss / 1e6
                except psutil.Error:
                    continue
                out.writerow([f"{time.time():.1f}", n, f"{cpu:.1f}", f"{rss:.0f}", *mine.get(p.pid, (0.0, 0.0)), *whole])
            f.flush()


if __name__ == "__main__":
    main()
