#!/usr/bin/env bash
# Build or self-heal the reference MuJoCo 4.0.1 environment for this skill.
#
#   env/setup_mujoco_401.sh [--venv DIR] [--python PY] [--borrow SITE_PACKAGES | --no-borrow] [--heal]
#
# Exit: 0 ready (already passing, built, or self-healed), 2 bad arguments,
# 3 environment missing, lock busy, or verification failed.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKILL="$(dirname "$HERE")"
REQS="$HERE/requirements-mujoco-401.txt"
BORROWED_SPEC="$HERE/borrowed-training.json"
PTH_NAME="zz-borrowed-training.pth"
readonly HERE SKILL REQS BORROWED_SPEC PTH_NAME
readonly EXIT_USAGE=2 EXIT_ENV=3 LOCK_STALE_S=1800
VENV="/root/vector-mujoco-401"
PY=""
BORROW=""
HEAL=0
LOCK_DIR=""
LOCK_HELD=0

log() { printf '%s setup_mujoco_401: %s\n' "$(date -u +%FT%TZ)" "$*" >&2; }

parse_args() {
  local n=0
  BORROW="${VECTOR_TRAINING_SITE:-}"
  while [[ $# -gt 0 ]]; do
    (( ++n <= 16 )) || { log "too many arguments"; exit "$EXIT_USAGE"; }
    case "$1" in
      --venv) [[ $# -ge 2 ]] || { log "--venv needs a directory"; exit "$EXIT_USAGE"; }; VENV="$2"; shift 2 ;;
      --python) [[ $# -ge 2 ]] || { log "--python needs an interpreter"; exit "$EXIT_USAGE"; }; PY="$2"; shift 2 ;;
      --borrow) [[ $# -ge 2 ]] || { log "--borrow needs a directory"; exit "$EXIT_USAGE"; }; BORROW="$2"; shift 2 ;;
      --no-borrow) BORROW=""; shift ;;
      --heal) HEAL=1; shift ;;
      *) log "unknown argument: $1"; exit "$EXIT_USAGE" ;;
    esac
  done
  [[ "$VENV" == /* ]] || { log "--venv must be an absolute path: $VENV"; exit "$EXIT_USAGE"; }
  [[ -f "$REQS" && -f "$BORROWED_SPEC" ]] || { log "missing $REQS or $BORROWED_SPEC"; exit "$EXIT_ENV"; }
}

resolve_python() {
  local cands=("$PY")
  if [[ -z "$PY" ]]; then
    cands=(python3.11 python3.12 python3.13 python3.14 python3)
  fi
  local cand
  for cand in "${cands[@]}"; do
    [[ -n "$cand" ]] || continue
    if command -v "$cand" >/dev/null 2>&1; then
      if "$cand" -I -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)' >/dev/null 2>&1; then
        PY="$cand"
        return 0
      fi
    fi
  done
  log "no usable Python >= 3.10 interpreter found (${PY:-auto})"
  exit "$EXIT_ENV"
}

lock_is_stale() {
  local pid="" mtime now age=0
  [[ -f "${LOCK_DIR}/pid" ]] && pid="$(tr -dc '0-9' < "${LOCK_DIR}/pid" 2>/dev/null || true)"
  if [[ -n "$pid" ]] && ! kill -0 "$pid" 2>/dev/null; then
    return 0
  fi
  mtime="$("$PY" -I -c 'import os,sys; print(int(os.path.getmtime(sys.argv[1])))' "$LOCK_DIR" 2>/dev/null || echo 0)"
  now="$(date +%s)"
  age=$((now - mtime))
  (( age >= LOCK_STALE_S ))
}

acquire_lock() {
  LOCK_DIR="${VENV}.lock"
  mkdir -p "$(dirname "$VENV")"
  local i
  for i in $(seq 1 60); do
    if mkdir "$LOCK_DIR" 2>/dev/null; then
      printf '%s\n' "$$" > "${LOCK_DIR}/pid"
      LOCK_HELD=1
      return 0
    fi
    if lock_is_stale; then
      log "reclaiming stale lock $LOCK_DIR"
      rm -rf "$LOCK_DIR" 2>/dev/null || true
      continue
    fi
    sleep 0.5
  done
  log "lock busy: $LOCK_DIR"
  exit "$EXIT_ENV"
}

release_lock() {
  if [[ "$LOCK_HELD" -eq 1 && -n "$LOCK_DIR" ]]; then
    rm -rf "$LOCK_DIR" 2>/dev/null || true
    LOCK_HELD=0
  fi
}

site_packages() {
  "$1/bin/python" -I -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'
}

verify_venv() {
  local target="$1"
  [[ -x "$target/bin/python" ]] || return 1
  local args=()
  [[ -n "$BORROW" ]] && args=(--borrowed "$BORROWED_SPEC")
  (cd "$SKILL" && "$target/bin/python" -m simulacrum.mujoco_pin "${args[@]}")
}

build_into() {
  local target="$1"
  log "creating $target with $("$PY" -V 2>&1)"
  rm -rf "$target"
  "$PY" -m venv "$target"
  # Write borrowed .pth after pinned install so pip installs mujoco-core into target first.
  "$target/bin/python" -m pip install -q --disable-pip-version-check --require-hashes --no-deps -r "$REQS"
  if [[ -n "$BORROW" ]]; then
    [[ -d "$BORROW" ]] || { log "no such directory to borrow from: $BORROW"; exit "$EXIT_ENV"; }
    printf '%s\n' "$BORROW" > "$(site_packages "$target")/$PTH_NAME"
    log "training packages read from $BORROW (checked against $BORROWED_SPEC)"
  fi
}

heal_venv() {
  local stage="${VENV}.stage.$$"
  local backup="${VENV}.broken.$$"
  log "self-healing broken $VENV via $stage"
  if ! build_into "$stage" || ! verify_venv "$stage"; then
    rm -rf "$stage"
    log "self-heal build/verify failed for $VENV"
    exit "$EXIT_ENV"
  fi
  rm -rf "$backup"
  if [[ -e "$VENV" ]]; then
    mv "$VENV" "$backup"
  fi
  mv "$stage" "$VENV"
  rm -rf "$backup"
  log "self-healed: $VENV"
}

main() {
  parse_args "$@"
  resolve_python
  acquire_lock
  trap release_lock EXIT
  if [[ -e "$VENV" ]]; then
    if verify_venv "$VENV"; then
      log "ready: $VENV"
      return 0
    fi
    if [[ "$HEAL" -eq 1 ]]; then
      heal_venv
      return 0
    fi
    log "$VENV does not match the pin; re-run with --heal or move it aside"
    exit "$EXIT_ENV"
  fi
  build_into "$VENV"
  verify_venv "$VENV" || { log "$VENV failed verification after build"; exit "$EXIT_ENV"; }
  log "ready: $VENV"
}

main "$@"
