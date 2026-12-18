# it1218_2 로봇 bag

풀기: `zstd -d 파일.mcap.zst`. `.part00`처럼 나뉜 것은 `cat 파일.mcap.zst.part* | zstd -d > 파일.mcap`. 모두 푼 뒤 이 폴더에서 `sha256sum -c sha256_원본.txt`로 원본과 같은지 본다. 로봇과 PC의 시계 차이는 `clock.json`.
