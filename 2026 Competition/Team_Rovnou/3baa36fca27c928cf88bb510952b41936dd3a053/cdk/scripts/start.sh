#!/usr/bin/env bash
# Starts the (stopped) bench box and prints its fresh public IP.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/common.sh

id="$(instance_id)"
echo "starting ${id} in ${REGION}..."
aws ec2 start-instances --region "${REGION}" --instance-ids "${id}" >/dev/null
aws ec2 wait instance-running --region "${REGION}" --instance-ids "${id}"
echo "running. public IP: $(public_ip "${id}")"
echo "note: spot starts can fail on capacity; retry later or redeploy with SPOT=false"
