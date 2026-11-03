#!/usr/bin/env bash
# Deploys the bench box. Auto-detects the caller IP and SSH public key.
#
#   REGION=us-east-1 SPOT=true scripts/deploy.sh
#   REGION=ap-northeast-1 scripts/deploy.sh        # Tokyo (spot currently cheapest)
#   SPOT=false scripts/deploy.sh                   # on-demand for a critical 6h run
#   BUDGET_EMAIL=me@example.com scripts/deploy.sh  # enable the monthly budget alert
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/common.sh

MY_IP="$(curl -fsS https://checkip.amazonaws.com)/32"
PUBKEY_PATH="${PUBKEY_PATH:-${HOME}/.ssh/id_ed25519.pub}"
SPOT="${SPOT:-true}"
BUDGET_EMAIL="${BUDGET_EMAIL:-}"

if [[ ! -f "${PUBKEY_PATH}" ]]; then
  echo "ERROR: SSH public key not found at ${PUBKEY_PATH} (set PUBKEY_PATH)" >&2
  exit 1
fi

echo "deploy: region=${REGION} spot=${SPOT} myIp=${MY_IP} key=${PUBKEY_PATH}"
npx cdk deploy \
  -c region="${REGION}" \
  -c myIp="${MY_IP}" \
  -c sshPubKey="$(cat "${PUBKEY_PATH}")" \
  -c spot="${SPOT}" \
  -c instanceType="${INSTANCE_TYPE:-g5.8xlarge}" \
  -c budgetEmail="${BUDGET_EMAIL}" \
  "$@"
