#!/usr/bin/env bash
# Opens SSH to the bench box (public IP changes on every start).
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/common.sh

id="$(instance_id)"
state="$(instance_state "${id}")"
if [[ "${state}" != "running" ]]; then
  echo "instance is ${state}; run scripts/start.sh first" >&2
  exit 1
fi
ip="$(public_ip "${id}")"
exec ssh -o StrictHostKeyChecking=accept-new "ubuntu@${ip}" "$@"
