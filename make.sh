#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$ROOT_DIR/build"
CMAKE_FILE="$ROOT_DIR/CMakeLists.txt"
JOBS="$(nproc)"

usage() {
  cat <<'EOF'
用法:
  ./make.sh
  ./make.sh xxx.cpp
  ./make.sh path/to/xxx.cpp
  ./make.sh xxx
  ./make.sh xxx.cpp yyy.cpp

说明:
  - 不传参数: 配置并编译所有目标
  - 传参数: 仅编译对应 cpp 所属的 CMake target
  - 参数支持 target 名、cpp 文件名、或相对路径
EOF
}

resolve_target() {
  local query="$1"
  local normalized="$query"
  local basename_query
  local stem_query
  local line
  local target
  local source
  local base
  local stem

  normalized="${normalized#./}"
  basename_query="$(basename "$normalized")"
  stem_query="${basename_query%.cpp}"

  while IFS= read -r line; do
    target="$(printf '%s\n' "$line" | sed -E 's/.*add_executable\(([A-Za-z0-9_]+)[[:space:]]+([^ )]+\.cpp)\).*/\1/')"
    source="$(printf '%s\n' "$line" | sed -E 's/.*add_executable\(([A-Za-z0-9_]+)[[:space:]]+([^ )]+\.cpp)\).*/\2/')"
    base="$(basename "$source")"
    stem="${base%.cpp}"

    if [[ "$normalized" == "$target" || "$normalized" == "$source" || "$normalized" == "$base" || "$normalized" == "$stem" ]]; then
      printf '%s\n' "$target"
      return 0
    fi
  done < <(grep -E 'add_executable\([A-Za-z0-9_]+[[:space:]]+[^ )]+\.cpp\)' "$CMAKE_FILE")

  return 1
}

cd "$ROOT_DIR"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

echo "[make.sh] cmake -B build"
cmake -B build

if [[ $# -eq 0 ]]; then
  echo "[make.sh] make -C build/ -j$JOBS"
  make -C "$BUILD_DIR" -j"$JOBS"
  exit 0
fi

declare -a targets=()
declare -A seen=()

for arg in "$@"; do
  if ! target="$(resolve_target "$arg")"; then
    target=""
  fi
  if [[ -z "$target" ]]; then
    echo "[make.sh] 未找到与参数对应的 target: $arg" >&2
    echo "[make.sh] 可传 target 名、cpp 文件名或相对路径，例如: sentry_bp / sentry_bp.cpp / src/sentry_bp.cpp" >&2
    exit 1
  fi

  if [[ -z "${seen[$target]:-}" ]]; then
    targets+=("$target")
    seen["$target"]=1
  fi
done

echo "[make.sh] 将编译目标: ${targets[*]}"
for target in "${targets[@]}"; do
  echo "[make.sh] make -C build/ $target -j$JOBS"
  make -C "$BUILD_DIR" "$target" -j"$JOBS"
done
