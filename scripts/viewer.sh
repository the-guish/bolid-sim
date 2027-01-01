#!/usr/bin/env bash
# Runs the viewer on this computer in Docker and prints its address. Needs
# only Docker (with Compose v2).
#
#   scripts/viewer.sh         build and start (or update) it
#   scripts/viewer.sh down    stop it
#   scripts/viewer.sh logs    follow its log
#
# Settings (environment): PORT (8123), EXTRA_CA (a PEM file to trust during
# the build, for TLS-inspecting proxies).
set -euo pipefail

VIEWER="$(cd "$(dirname "${BASH_SOURCE[0]}")/../viewer" && pwd)"
compose() { docker compose -f "$VIEWER/compose.yaml" --project-directory "$VIEWER" "$@"; }

die() { echo "error: $*" >&2; exit 1; }

wait_ready() {
  local url="$1"
  for _ in $(seq 1 30); do
    if curl -fsSL --max-time 2 -o /dev/null "$url" 2>/dev/null; then return 0; fi
    sleep 1
  done
  compose ps
  die "the viewer did not answer at $url. Check: scripts/viewer.sh logs"
}

command -v docker >/dev/null 2>&1 || die "Docker is not installed (https://docs.docker.com/get-docker/)."
docker compose version >/dev/null 2>&1 || die "Docker Compose v2 is missing (the 'docker compose' command)."

case "${1:-up}" in
  up)
    docker info >/dev/null 2>&1 || die "Docker is not running. Start Docker Desktop (or the docker service) and try again."
    if [[ -n "${EXTRA_CA:-}" ]]; then [[ -s "$EXTRA_CA" ]] || die "EXTRA_CA=$EXTRA_CA is not a file"; fi
    echo "Building and starting (the first run downloads images, a few minutes)..."
    compose up -d --build --remove-orphans
    url="http://localhost:${PORT:-8123}/"
    wait_ready "$url"
    printf '\n  The viewer is running: %s\n  Stop it: scripts/viewer.sh down\n\n' "$url"
    ;;
  down) compose down ;;
  logs) compose logs -f ;;
  -h | --help | help) sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//' ;;
  *) die "unknown command '$1' (try: up, down, logs)" ;;
esac
