#!/usr/bin/env bash
# Stops the bench box. While stopped, billing is the EBS volume only.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/common.sh

id="$(instance_id)"
echo "stopping ${id} in ${REGION}..."
aws ec2 stop-instances --region "${REGION}" --instance-ids "${id}" >/dev/null
aws ec2 wait instance-stopped --region "${REGION}" --instance-ids "${id}"
echo "stopped. billing now: EBS only (~\$8/month for 100 GiB gp3)"
