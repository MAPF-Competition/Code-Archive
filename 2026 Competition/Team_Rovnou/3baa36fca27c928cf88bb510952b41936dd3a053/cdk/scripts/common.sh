#!/usr/bin/env bash
# Shared helpers for the GPU bench box lifecycle scripts.
set -euo pipefail

REGION="${REGION:-us-east-1}"
STACK_NAME="${STACK_NAME:-LorrGpuBench}"
PROJECT_TAG="lorr-gpu-bench"

instance_id() {
  aws cloudformation describe-stacks \
    --region "${REGION}" \
    --stack-name "${STACK_NAME}" \
    --query "Stacks[0].Outputs[?OutputKey=='InstanceId'].OutputValue" \
    --output text
}

public_ip() {
  aws ec2 describe-instances \
    --region "${REGION}" \
    --instance-ids "$1" \
    --query 'Reservations[0].Instances[0].PublicIpAddress' \
    --output text
}

instance_state() {
  aws ec2 describe-instances \
    --region "${REGION}" \
    --instance-ids "$1" \
    --query 'Reservations[0].Instances[0].State.Name' \
    --output text
}
