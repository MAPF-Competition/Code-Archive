#!/usr/bin/env bash
# Prints the bench box state, lifecycle (spot/on-demand), IP, and uptime.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/common.sh

id="$(instance_id)"
aws ec2 describe-instances \
  --region "${REGION}" \
  --instance-ids "${id}" \
  --query 'Reservations[0].Instances[0].{Id:InstanceId,Type:InstanceType,State:State.Name,Lifecycle:InstanceLifecycle,PublicIp:PublicIpAddress,Az:Placement.AvailabilityZone,LaunchTime:LaunchTime}' \
  --output table
