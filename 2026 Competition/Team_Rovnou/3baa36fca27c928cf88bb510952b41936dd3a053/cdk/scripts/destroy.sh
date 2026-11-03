#!/usr/bin/env bash
# Tears EVERYTHING down and verifies nothing bills afterwards.
#
# Order matters: a persistent spot request that is still open when its
# instance is terminated will re-launch a new instance outside of
# CloudFormation's control. Cancel it first, then destroy, then verify.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/common.sh

echo "== 1/3 cancel persistent spot requests =="
id="$(instance_id 2>/dev/null || true)"
if [[ -n "${id}" && "${id}" != "None" ]]; then
  requests="$(aws ec2 describe-spot-instance-requests \
    --region "${REGION}" \
    --filters "Name=instance-id,Values=${id}" "Name=state,Values=open,active" \
    --query 'SpotInstanceRequests[].SpotInstanceRequestId' \
    --output text)"
  if [[ -n "${requests}" ]]; then
    echo "cancelling: ${requests}"
    # shellcheck disable=SC2086
    aws ec2 cancel-spot-instance-requests --region "${REGION}" \
      --spot-instance-request-ids ${requests} >/dev/null
  else
    echo "no open/active spot requests"
  fi
else
  echo "stack has no instance output (already gone?)"
fi

echo "== 2/3 cdk destroy =="
npx cdk destroy --force \
  -c region="${REGION}" \
  -c myIp="127.0.0.1/32" \
  -c sshPubKey="ssh-ed25519 AAAA destroy-placeholder"

echo "== 3/3 verify nothing is left billing =="
leftover_instances="$(aws ec2 describe-instances \
  --region "${REGION}" \
  --filters "Name=tag:Project,Values=${PROJECT_TAG}" \
  "Name=instance-state-name,Values=pending,running,stopping,stopped" \
  --query 'Reservations[].Instances[].InstanceId' --output text)"
leftover_volumes="$(aws ec2 describe-volumes \
  --region "${REGION}" \
  --filters "Name=tag:Project,Values=${PROJECT_TAG}" \
  --query 'Volumes[].VolumeId' --output text)"
leftover_requests="$(aws ec2 describe-spot-instance-requests \
  --region "${REGION}" \
  --filters "Name=state,Values=open,active" \
  --query 'SpotInstanceRequests[].SpotInstanceRequestId' --output text)"

status=0
for pair in "instances:${leftover_instances}" "volumes:${leftover_volumes}" "spot-requests:${leftover_requests}"; do
  kind="${pair%%:*}"
  value="${pair#*:}"
  if [[ -n "${value}" ]]; then
    echo "FAIL: leftover ${kind}: ${value}"
    status=1
  else
    echo "OK: no leftover ${kind}"
  fi
done

if ((status == 0)); then
  echo "PASS: nothing left billing in ${REGION} (only the cdk bootstrap S3 bucket remains, ~\$0/month)"
fi
exit "${status}"
