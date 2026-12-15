"""로봇에서 ssh 표준 입력으로 돈다(로봇에 남기지 않음). A3g 블록 두 값만 바꾸기 · 되돌리기.
  python3 - patch DIS VEL < robot_patch.py
  python3 - restore < robot_patch.py
원본은 /tmp/rot1215/nav_ctl_blocks.yaml.orig(처음 한 번 복사, 배포 md5와 같을 때만)."""
import hashlib, os, shutil, sys
import yaml

F = os.path.expanduser("~/nav2fleet_ws/src/pode/pode_nav_config/params/nav_ctl_blocks.yaml")
D = "/tmp/rot1215"
ORIG = D + "/nav_ctl_blocks.yaml.orig"
MD5 = "2c87f213d552749635ee36f5da630ac3"  # 8e95427a 배포본
BLK = "FollowPathMPPI_G_settle_A3_e_f_g"
KEYS = ("angular_disengage_threshold", "rotate_to_heading_angular_vel")


def md5(p):
    return hashlib.md5(open(p, "rb").read()).hexdigest()


def block(d):
    return d["controller_server"]["ros__parameters"][BLK]


if sys.argv[1] == "restore":
    if os.path.exists(ORIG):
        shutil.copy2(ORIG, F)
    got = md5(F)
    print(f"restore: {got} ({'ok' if got == MD5 else 'MISMATCH'})")
    sys.exit(0 if got == MD5 else 1)

dis, vel = float(sys.argv[2]), float(sys.argv[3])
os.makedirs(D, exist_ok=True)
if not os.path.exists(ORIG):
    if md5(F) != MD5:
        sys.exit(f"patch: {F} md5 {md5(F)} != {MD5}, not touched")
    shutil.copy2(F, ORIG)
lines = open(ORIG, encoding="utf-8").read().split("\n")
start = lines.index(f"    {BLK}:")
end = next(i for i in range(start + 1, len(lines)) if lines[i].startswith("    ") and lines[i][4] != " ")
want = {KEYS[0]: dis, KEYS[1]: vel}
hits = {k: 0 for k in KEYS}
for i in range(start + 1, end):
    for k in KEYS:
        if lines[i].startswith(f"      {k}:"):
            lines[i] = f"      {k}: {want[k]}"
            hits[k] += 1
if any(v != 1 for v in hits.values()):
    sys.exit(f"patch: key count {hits}, not touched")
text = "\n".join(lines)
a, b = yaml.safe_load(open(ORIG, encoding="utf-8")), yaml.safe_load(text)
ba, bb = dict(block(a)), block(b)
diff = sorted(k for k in set(ba) | set(bb) if ba.get(k) != bb.get(k))
if [k for k in diff if k not in KEYS]:
    sys.exit(f"patch: unexpected diff {diff}, not touched")
block(a).update(want)
if a != b:
    sys.exit("patch: other blocks changed, not touched")
with open(F, "w", encoding="utf-8") as fh:
    fh.write(text)
print(f"patch: {BLK} {KEYS[0]}={bb[KEYS[0]]} {KEYS[1]}={bb[KEYS[1]]} (was {ba[KEYS[0]]}, {ba[KEYS[1]]}), md5 {md5(F)}")
