# bag 녹화기 SIGINT 무시 재현 (12-09 16:0x)

- `bash outer.sh <빈 폴더>`: 사슬처럼 `setsid bash inner.sh … &`로 띄운 셸 아래에서 녹화기를 두 번 띄운다(도메인 97, localhost, Gazebo 없음).
  - `orig`: `( ros2 bag record … ) &` 그대로. 녹화기 SigIgn에 INT(0x2)가 있어 INT 뒤 15 s에도 살아 있고, KILL 뒤 metadata.yaml이 없다.
  - `fix`: `env --default-signal=INT`를 붙임. INT 뒤 2 s에 끝나고 metadata.yaml이 남는다.
- 12-09 결과: `orig recorder SigIgn 0000000001001006 … still alive after INT+15s`, `fix recorder SigIgn 0000000001001004 … exited after 2s`, metadata.yaml 있음.
