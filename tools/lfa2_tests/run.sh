#!/usr/bin/env bash
# lfa2 tests with the real native modules. Shows only the failures that upstream's own code does not have.
#   tools/lfa2_tests/run.sh WORKDIR [test files...]     without files: everything that runs on a PC
# Every failing file also runs on the upstream commit that lfa2 contains. The same failure there is counted, not listed.
# Nothing is skipped silently: the last lines give the number of upstream failures and the log folder.
set -euo pipefail
trap 'kill 0' INT TERM
ROOT=$(git -C "$(dirname "$0")" rev-parse --show-toplevel); HERE=$ROOT/tools/lfa2_tests
W=$(mkdir -p "$1" && realpath "$1"); shift
cd "$ROOT"
MERGED=$(git rev-parse -q --verify MERGE_HEAD || echo HEAD)   # a merge that is not committed yet counts too
BASE=${UPSTREAM:-$(git merge-base "$MERGED" upstream/carrot-wip)}

if [ ! -e "$W/venv/ok" ]; then
  SUDO=$([ "$(id -u)" = 0 ] || echo sudo)
  $SUDO apt-get install -y -q libeigen3-dev libcapnp-dev capnproto libzmq3-dev libzstd-dev libbz2-dev libjpeg-dev libyuv-dev \
    libavformat-dev libavcodec-dev libavutil-dev libswresample-dev > "$W/apt.log"
  python3 -m venv "$W/venv"
  # The versions that matter for results are the ones in uv.lock.
  "$W/venv/bin/pip" install -q Cython==3.2.9 setuptools scons pytest pytest-subtests pytest-mock pytest-asyncio numpy==2.5.3 pycapnp==2.1.0 \
    opencv-python-headless==4.13.0.92 comma-deps-acados==0.2.2.post103 comma-deps-json11==20170411.0.post103 \
    comma-deps-raylib==6.0.0.1.post103 'hypothesis==6.47.*' cffi setproctitle requests pycryptodome zstandard pyserial parameterized \
    jeepney pyzmq tqdm sentry-sdk aiohttp psutil brotli qrcode pillow PyJWT json-rpc websocket_client xattr pyusb libusb1 sympy jinja2 onnx aiortc crcmod
  touch "$W/venv/ok"
fi

# Separate copies, so that no built file ever lands in the repository. Ours includes uncommitted changes.
sync_tree() {  # name, file list on stdin comes from git
  rm -rf "$W/$1.new"; mkdir -p "$W/$1.new"; tar xf - -C "$W/$1.new"
  local key; key=$(cd "$W/$1.new" && find . -type f \( -name '*.cc' -o -name '*.h' -o -name '*.pyx' -o -name '*.pxd' -o -name '*.capnp' -o -name '*.dbc' \
    -o -name 'SCons*' -o -name '*_mpc.py' -o -name '*_kf.py' -o -name 'services.py' -o -name '_parser_update.py' \) -print0 | sort -z | xargs -0 cat "$HERE/build.sh" | sha1sum)
  if [ "$(cat "$W/$1.key" 2>/dev/null)" != "$key" ]; then
    rm -rf "${W:?}/$1" "$W/$1.key"; mv "$W/$1.new" "$W/$1"
    "$HERE/build.sh" "$W/$1" "$W/venv" > "$W/$1.build.log" 2>&1 || { tail -20 "$W/$1.build.log"; echo "빌드 실패: $W/$1.build.log"; exit 2; }
    echo "$key" > "$W/$1.key"
  else
    # Same native sources: replace the Python files only, and drop the ones that are gone.
    (cd "$W/$1" && find . -name '*.py' -not -path '*/c_generated_code/*' -not -path '*/generated/*' -delete)
    (cd "$W/$1.new" && tar cf - --exclude='*_generated.dbc' .) | tar xf - -C "$W/$1"; rm -rf "$W/$1.new"
  fi
}
{ git ls-files -z -co --exclude-standard | tar cf - --null -T - 2> /dev/null || true; } | sync_tree ours  # tar reports deleted files, no problem
git archive "$BASE" | sync_tree upstream

run_list() {  # tree, list file, out folder
  rm -rf "$3"; mkdir -p "$3"; : > "$3/bad"
  (cd "$W/$1"; export O=$3 HERE PATH="$W/venv/bin:$PATH" HOME="$W/home" PYTHONPATH="$PWD:$PWD/opendbc_repo:$PWD/tools/jetlink:$HERE"
   mkdir -p "$HOME"; printf '[pytest]\npython_files = test_*.py\n' > "$O/pytest.ini"
   one() {
     d=$(mktemp -d "$O/tmpXXXXXX"); k=lfa2_$(basename "$d"); mkdir -p "/dev/shm/msgq_$k"; n=$(echo "$1" | tr / _); r=0
     OPENPILOT_PREFIX=$k timeout -k 3 90 python -m pytest -p gc_like_card -q -c "$O/pytest.ini" --rootdir . \
       -p no:cacheprovider --tb=short "$1" > "$O/$n.log" 2>&1 < /dev/null || r=$?
     [ $r = 124 ] && echo "FAILED $1::시간초과" >> "$O/$n.log"
     [ $r != 0 ] && [ $r != 5 ] && { echo "$1" >> "$O/bad"; grep -qE '^(FAILED|ERROR) ' "$O/$n.log" || echo "ERROR $1" >> "$O/$n.log"; }
     rm -rf "$d" "/dev/shm/msgq_$k"
   }; export -f one
   xargs -a "$2" -r -P"${JOBS:-$(nproc)}" -I{} bash -c 'one {}' || true)
  (grep -hE '^(FAILED|ERROR) ' "$3"/*.log || true) | sed 's/ - .*//' | sort -u > "$3/failures"
}

if [ $# -gt 0 ]; then printf '%s\n' "$@" > "$W/list"; else
  # Left out: needs a connected panda, downloads routes, or measures a real device.
  git ls-files -co --exclude-standard 'openpilot/*test_*.py' 'opendbc_repo/opendbc/car/hyundai/tests/test_*.py' 'opendbc_repo/opendbc/can/tests/test_*.py' 'tools/*test_*.py' |
    grep -vE 'pandad/tests/|process_replay|car/tests/test_models|selfdrive/test/|test_onroad|hardware/|camerad/|modeld/tests/test_(modeld|parallax_early)' | sort -u > "$W/list"
fi
echo "시험 파일 $(wc -l < "$W/list")개"
run_list ours "$W/list" "$W/log_ours"
run_list upstream "$W/log_ours/bad" "$W/log_upstream"
comm -23 "$W/log_ours/failures" "$W/log_upstream/failures" > "$W/new"
if [ -s "$W/new" ]; then
  # Tests with time limits can fail while four processes share the PC. Alone, a real failure comes back.
  sed 's/^[A-Z]* //; s/::.*//' "$W/new" | sort -u > "$W/list_again"
  JOBS=1 run_list ours "$W/list_again" "$W/log_again"
  comm -12 "$W/new" "$W/log_again/failures" > "$W/new.real"
  comm -23 "$W/new" "$W/log_again/failures" | sed 's/^/혼자 돌리면 통과(시간 제한 시험): /'
  mv "$W/new.real" "$W/new"
fi
echo "통과 $(grep -hoE '[0-9]+ passed' "$W"/log_ours/*.log | awk '{s+=$1} END {print s+0}')건"
echo "원작자 코드에서도 똑같이 실패: $(comm -12 "$W/log_ours/failures" "$W/log_upstream/failures" | wc -l)건 (목록: $W/log_upstream/failures)"
if [ -s "$W/new" ]; then echo "우리 쪽에서만 실패: $(wc -l < "$W/new")건 (로그: $W/log_ours)"; cat "$W/new"; exit 1; fi
echo "우리 쪽에서만 실패: 0건"
