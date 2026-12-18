# it1218_1 로봇 bag

풀기: `zstd -d 파일.mcap.zst`. `.part00`처럼 나뉜 것은 `cat 파일.mcap.zst.part* | zstd -d > 파일.mcap`. 원본 해시는 `sha256_원본.txt`, 로봇과 PC의 시계 차이는 `clock.json`.
