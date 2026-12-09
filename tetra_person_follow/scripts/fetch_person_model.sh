#!/usr/bin/env bash
# 사람 검출 모델(MobileNet-SSD, Caffe, MIT 라이선스, github.com/chuanqi305/MobileNet-SSD)을 받는다.
# 23 MB 라 패키지·git 에 넣지 않았다. 없으면 사람 따라가기는 라이다만 쓴다 (자동 모드).
#   사용: fetch_person_model.sh [저장 폴더]   (기본 ~/.local/share/tetra/person_detector)
# 받은 뒤 sha256 을 확인하고, 맞지 않으면 지운다.
set -euo pipefail

TARGET_DIR="${1:-$HOME/.local/share/tetra/person_detector}"
BASE_RAW="https://raw.githubusercontent.com/chuanqi305/MobileNet-SSD/master"
BASE_BIN="https://github.com/chuanqi305/MobileNet-SSD/raw/master"

declare -A URLS=(
  [deploy.prototxt]="$BASE_RAW/deploy.prototxt"
  [mobilenet_iter_73000.caffemodel]="$BASE_BIN/mobilenet_iter_73000.caffemodel"
  [LICENSE]="$BASE_RAW/LICENSE"
)
declare -A SHA256=(
  [deploy.prototxt]="2d180f723b3109e21f8287f6b3c691390d07b60eed998327cd3259ffa0e50608"
  [mobilenet_iter_73000.caffemodel]="52eed8be80522c152a17fb56740de705b79881bde1a167e0e747310523685fc7"
)

mkdir -p "$TARGET_DIR"
for name in deploy.prototxt mobilenet_iter_73000.caffemodel LICENSE; do
  tmp="$TARGET_DIR/.$name.part"
  echo "받는 중: $name"
  curl -fsSL --retry 3 -o "$tmp" "${URLS[$name]}"
  expected="${SHA256[$name]:-}"
  if [[ -n "$expected" ]]; then
    actual="$(sha256sum "$tmp" | cut -d' ' -f1)"
    if [[ "$actual" != "$expected" ]]; then
      rm -f "$tmp"
      echo "sha256 가 다릅니다: $name ($actual). 받지 않았습니다." >&2
      exit 1
    fi
  fi
  mv -f "$tmp" "$TARGET_DIR/$name"
done
echo "완료: $TARGET_DIR (사람 따라가기를 다시 시작하면 카메라를 쓴다)"
