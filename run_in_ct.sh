#!/usr/bin/env bash
# Copy this skill into a target container, SSH host list, or local staging dir
# and run a file under pinned MuJoCo 4.0.1 (simulacrum/mujoco_pin.py).
#
# Modes:
#   1. Proxmox jump-host (default): CAULDRON_JUMP_HOST, CAULDRON_NODE, CAULDRON_CTID, CAULDRON_PYTHON
#   2. Multi-target SSH failover: CAULDRON_SSH_TARGETS="host1,host2" (retries only on ssh=255 or busy=75)
#   3. Local self-contained staging: CAULDRON_MODE=local
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly HERE
readonly EXIT_BUSY=75 EXIT_USAGE=2
readonly CONTAINER_MUJOCO_VERSION="3.11.0"
MODE="${CAULDRON_MODE:-auto}"
SSH_TARGETS="${CAULDRON_SSH_TARGETS:-}"
JUMP_HOST="${CAULDRON_JUMP_HOST:-}"
NODE="${CAULDRON_NODE:-}"
CTID="${CAULDRON_CTID:-930}"
CONTAINER_PYTHON="${CAULDRON_PYTHON:-}"
MUJOCO_SIDE="${VECTOR_MUJOCO:-pinned}"
TRAINING_SITE="${VECTOR_TRAINING_SITE:-}"
LOCK_WAIT_S="${CAULDRON_LOCK_WAIT_S:-1800}"
REMOTE_DIR=""
LOCK_FILE=""
MUJOCO_VENV=""
SCRIPT_FILE=""

usage() {
  echo "usage: $0 <file-inside-this-skill> [args...]" >&2
  exit "$EXIT_USAGE"
}

resolve_mode() {
  if [[ "$MODE" == "auto" ]]; then
    if [[ -n "$SSH_TARGETS" ]]; then
      MODE="ssh"
    elif [[ -n "$JUMP_HOST" ]]; then
      MODE="proxmox"
    else
      MODE="local"
    fi
  fi
  local tmp_base="${TMPDIR:-/tmp}"
  tmp_base="${tmp_base%/}"
  if [[ "$MODE" == "local" ]]; then
    REMOTE_DIR="${CAULDRON_REMOTE_DIR:-${tmp_base}/vector-simulacrum-run}"
    LOCK_FILE="${CAULDRON_LOCK_FILE:-${tmp_base}/vector-simulacrum-run.lock}"
    MUJOCO_VENV="${VECTOR_MUJOCO_VENV:-${HOME}/.cache/vector-simulacrum/mujoco-401}"
  else
    REMOTE_DIR="${CAULDRON_REMOTE_DIR:-/root/vector-simulacrum}"
    LOCK_FILE="${CAULDRON_LOCK_FILE:-/root/.vector-simulacrum-run.lock}"
    MUJOCO_VENV="${VECTOR_MUJOCO_VENV:-/root/vector-mujoco-401}"
  fi
}

validate_config() {
  [[ "$MODE" == "proxmox" || "$MODE" == "ssh" || "$MODE" == "local" ]] || { echo "invalid CAULDRON_MODE: $MODE" >&2; exit 2; }
  [[ "$REMOTE_DIR" =~ ^(/[A-Za-z0-9._-]+)+$ ]] || { echo "invalid CAULDRON_REMOTE_DIR: $REMOTE_DIR" >&2; exit 2; }
  [[ "$MUJOCO_VENV" =~ ^(/[A-Za-z0-9._-]+)+$ ]] || { echo "invalid VECTOR_MUJOCO_VENV: $MUJOCO_VENV" >&2; exit 2; }
  [[ "$MUJOCO_SIDE" == "pinned" || "$MUJOCO_SIDE" == "container" ]] || { echo "VECTOR_MUJOCO must be pinned or container: $MUJOCO_SIDE" >&2; exit 2; }
  [[ -z "$TRAINING_SITE" || "$TRAINING_SITE" =~ ^/[A-Za-z0-9_./-]+$ ]] || { echo "invalid VECTOR_TRAINING_SITE: $TRAINING_SITE" >&2; exit 2; }
  [[ "$LOCK_WAIT_S" =~ ^[0-9]{1,5}$ ]] || { echo "CAULDRON_LOCK_WAIT_S must be whole seconds: $LOCK_WAIT_S" >&2; exit 2; }
  if [[ "$MODE" == "proxmox" ]]; then
    [[ -n "$JUMP_HOST" && -n "$NODE" && -n "$CONTAINER_PYTHON" ]] || { echo "proxmox mode needs CAULDRON_JUMP_HOST, CAULDRON_NODE, CAULDRON_PYTHON" >&2; exit 2; }
  elif [[ "$MUJOCO_SIDE" == "container" && -z "$CONTAINER_PYTHON" ]]; then
    echo "VECTOR_MUJOCO=container requires CAULDRON_PYTHON" >&2
    exit 2
  fi
  if [[ -n "$CONTAINER_PYTHON" && ! "$CONTAINER_PYTHON" =~ ^[A-Za-z0-9_./][A-Za-z0-9_./\ -]*$ ]]; then
    echo "CAULDRON_PYTHON must be a plain command: $CONTAINER_PYTHON" >&2
    exit 2
  fi
}

lock_lines() {
  printf 'mkdir -p %q\n' "$(dirname "$LOCK_FILE")"
  printf 'LOCK_DIR=%q; LOCK_HELD=0\n' "${LOCK_FILE}.d"
  printf 'cleanup_lock() { [[ "$LOCK_HELD" -eq 1 ]] && rm -rf "$LOCK_DIR" 2>/dev/null || true; }\n'
  printf 'if command -v flock >/dev/null 2>&1; then\n'
  printf '  exec 9>%q\n' "$LOCK_FILE"
  printf '  if ! flock -n 9; then echo "waiting for %s" >&2; flock -w %d 9 || exit %d; fi\n' "$LOCK_FILE" "$LOCK_WAIT_S" "$EXIT_BUSY"
  printf 'else\n  trap cleanup_lock EXIT\n  acquired=0\n'
  printf '  for _i in $(seq 1 %d); do\n' "$(( (LOCK_WAIT_S > 0 ? LOCK_WAIT_S : 1) ))"
  printf '    if mkdir "$LOCK_DIR" 2>/dev/null; then printf "%%s\\n" "$$" > "$LOCK_DIR/pid"; LOCK_HELD=1; acquired=1; break; fi\n'
  printf '    pid=""; [ -f "$LOCK_DIR/pid" ] && pid="$(tr -dc 0-9 < "$LOCK_DIR/pid" 2>/dev/null || true)"\n'
  printf '    if [ -n "$pid" ] && ! kill -0 "$pid" 2>/dev/null; then rm -rf "$LOCK_DIR" 2>/dev/null || true; continue; fi\n'
  printf '    sleep 1\n  done\n  [ "$acquired" -eq 1 ] || exit %d\nfi\n' "$EXIT_BUSY"
}

interpreter_lines() {
  if [[ "$MUJOCO_SIDE" == "container" ]]; then
    printf 'export VECTOR_MUJOCO_EXPECT=%q\n' "$CONTAINER_MUJOCO_VERSION"
    printf '%s' "$CONTAINER_PYTHON"
    return 0
  fi
  if [[ -n "$TRAINING_SITE" ]]; then
    printf 'bash env/setup_mujoco_401.sh --venv %q --borrow %q --heal >&2 || exit 3\n' "$MUJOCO_VENV" "$TRAINING_SITE"
  else
    printf 'bash env/setup_mujoco_401.sh --venv %q --no-borrow --heal >&2 || exit 3\n' "$MUJOCO_VENV"
  fi
  printf 'unset VECTOR_MUJOCO_EXPECT\n'
  if [[ -z "$CONTAINER_PYTHON" ]]; then
    printf '%q' "$MUJOCO_VENV/bin/python"
    return 0
  fi
  printf 'MJ_ENV=()\n'
  printf 'while IFS= read -r -d %q kv; do MJ_ENV+=("$kv"); done < <(%s -I -c %q)\n' "" "$CONTAINER_PYTHON" \
    'import os, sys; sys.stdout.write("".join(k + "=" + v + "\0" for k, v in os.environ.items() if k.startswith("MUJOCO")))'
  printf '%s\n' '[[ ${#MJ_ENV[@]} -gt 0 ]] || { echo "the container Python gave no MUJOCO_* environment" >&2; exit 3; }'
  printf 'env "${MJ_ENV[@]}" %q' "$MUJOCO_VENV/bin/python"
}

build_script() {
  local target="$1"
  shift
  local tar_flags=(-czf - -C "$HERE" --exclude './.git' --exclude '__pycache__' --exclude '.DS_Store' \
    --exclude './web/node_modules' --exclude './web/dist' --exclude './web/public/robot/sdk' --exclude './web/public/robot/firmware')
  [[ "$(uname -s)" == "Darwin" ]] && tar_flags=(--no-xattrs "${tar_flags[@]}")
  printf 'set -euo pipefail\n'
  lock_lines
  printf 'mkdir -p %q\n' "$REMOTE_DIR"
  printf 'find %q -mindepth 1 -delete\n' "$REMOTE_DIR"
  printf 'base64 -d <<'"'"'VECTOR_SIMULACRUM_TAR'"'"' | tar -xzf - -C %q\n' "$REMOTE_DIR"
  COPYFILE_DISABLE=1 tar "${tar_flags[@]}" . | base64
  printf 'VECTOR_SIMULACRUM_TAR\n'
  printf 'cd %q\n' "$REMOTE_DIR"
  interpreter_lines
  printf ' pinned_run.py %q' "$target"
  local arg
  for arg in "$@"; do printf ' %q' "$arg"; done
  printf '\n'
}

run_ssh_failover() {
  local targets=()
  IFS=',' read -r -a targets <<< "$SSH_TARGETS"
  [[ ${#targets[@]} -gt 0 && ${#targets[@]} -le 8 ]] || { echo "CAULDRON_SSH_TARGETS must list 1..8 hosts" >&2; exit 2; }
  local rc=1 target
  for target in "${targets[@]}"; do
    target="${target// /}"
    [[ -n "$target" ]] || continue
    set +e
    ssh -o BatchMode=yes -o ConnectTimeout=15 "$target" bash -s < "$SCRIPT_FILE"
    rc=$?
    set -e
    if [[ "$rc" -ne 255 && "$rc" -ne "$EXIT_BUSY" ]]; then
      return "$rc"
    fi
    echo "run_in_ct: target $target returned $rc; failing over" >&2
  done
  return "$rc"
}

main() {
  [[ $# -ge 1 ]] || usage
  [[ -f "$HERE/$1" ]] || { echo "no such file in this skill: $1" >&2; exit 2; }
  resolve_mode
  validate_config
  SCRIPT_FILE="$(mktemp -t vector-simulacrum-ct.XXXXXX)"
  trap 'rm -f "$SCRIPT_FILE"' EXIT
  build_script "$@" > "$SCRIPT_FILE"
  if [[ "$MODE" == "local" ]]; then
    bash "$SCRIPT_FILE"
    return $?
  fi
  if [[ "$MODE" == "ssh" ]]; then
    run_ssh_failover
    return $?
  fi
  local remote
  remote="$(printf 'ssh %q "pct exec %q -- bash -s"' "$NODE" "$CTID")"
  ssh -o BatchMode=yes -o ConnectTimeout=15 "$JUMP_HOST" "$remote" < "$SCRIPT_FILE"
}

main "$@"
