branch=stable
set -euo pipefail
umask 022
export LC_ALL=C GIT_TERMINAL_PROMPT=0 GIT_LFS_SKIP_SMUDGE=1
repo=https://github.com/DuskyProjects/AviatorPilot.git
data="${AVIATOR_INSTALL_DATA:-/data}"

git_safe() {
  git --no-optional-locks -c gc.auto=0 -c maintenance.auto=false -c credential.helper= "$@"
}
fail() {
  printf 'AviatorPilot installation failed: %s\n' "$1" >&2
  exit 1
}

exec 9>"$data/.aviatorpilot-install.lock"
flock -n 9 || fail "another installer is running"
destination="$data/openpilot"
handoff="$data/continue.sh"
cache="$data/.openpilot_cache"
[[ ! -e "$handoff" && ! -L "$handoff" ]] || fail "a startup script already exists"
if [[ -e "$destination" || -L "$destination" ]]; then
  [[ -f "$cache" && -d "$destination/.git" && ! -L "$destination" ]] ||
    fail "an existing installation is present"
  case "$(git_safe -C "$destination" config --local --get remote.origin.url)" in
    https://github.com/commaai/openpilot|https://github.com/commaai/openpilot.git) ;;
    *) fail "existing checkout is not a comma factory cache" ;;
  esac
fi

scratch=$(mktemp -d "$data/.aviatorpilot-install.XXXXXXXX")
placed=0
cleanup() {
  if [[ ! -e "$handoff" ]]; then
    if (( placed )); then
      mv -T -- "$destination" "$scratch/checkout" || return
    fi
    if [[ -d "$scratch/factory-cache" ]]; then
      mv -T -- "$scratch/factory-cache" "$destination" || return
    fi
  fi
  rm -rf -- "$scratch"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

printf 'Installing AviatorPilot %s from %s\n' "$branch" "$repo"
timeout 30 git --no-optional-locks -c credential.helper= ls-remote --exit-code "$repo" "refs/heads/$branch" >/dev/null ||
  fail "branch $branch not found at $repo"
timeout -k 10 1800 git --no-optional-locks -c credential.helper= -c http.lowSpeedLimit=1024 -c http.lowSpeedTime=90 \
  clone --progress --depth 1 --single-branch --no-tags --no-recurse-submodules --branch "$branch" "$repo" "$scratch/checkout" ||
  fail "git clone failed"
[[ -x "$scratch/checkout/launch_openpilot.sh" ]] || fail "missing executable launch_openpilot.sh"
[[ -f "$scratch/checkout/prebuilt" ]] || fail "missing prebuilt marker"
(cd "$scratch/checkout" && python3 tools/vendor/check.py) || fail "vendor layout check failed"

cat > "$scratch/continue.sh" <<'START'
#!/usr/bin/env bash
cd /data/openpilot || exit 1
exec ./launch_openpilot.sh
START
chmod 755 "$scratch/continue.sh"
if [[ -d "$destination" ]]; then
  mv -T -- "$destination" "$scratch/factory-cache"
fi
mv -T -- "$scratch/checkout" "$destination"
placed=1
rm -f -- "$cache"
sync -f "$data"
ln -- "$scratch/continue.sh" "$handoff"
sync -f "$data"
printf 'AviatorPilot %s is ready to start.\n' "$branch"
