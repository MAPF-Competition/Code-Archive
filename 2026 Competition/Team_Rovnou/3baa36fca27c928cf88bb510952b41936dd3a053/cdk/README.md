# LORR GPU Bench Box (CDK)

Cost-minimized `g5.8xlarge` (32 vCPU / 128 GiB / NVIDIA A10G — same hardware as
the competition eval host) reachable over SSH from your Mac, with a hard
guarantee that everything can be deleted in one command.

## Cost design

| Decision | Effect |
|---|---|
| Persistent **spot** (stop on interruption) by default | us-east-1 ~$1.04/hr vs $2.448 on-demand; Tokyo spot currently ~$0.86/hr |
| No NAT gateway, public subnets only | avoids ~$32/month + data charges |
| No Elastic IP | avoids idle IPv4 billing; IP is re-fetched by `scripts/ssh.sh` |
| Idle auto-stop watchdog (30 min, no session + low load) | a forgotten box decays to EBS-only billing |
| Encrypted gp3 root, `DeleteOnTermination` | nothing survives a destroy |
| No custom-resource lambdas | fast, clean `cdk destroy` |

Steady-state costs: **running** spot ≈ $1.0/hr (us-east-1) — **stopped** ≈ $8/month
(100 GiB gp3 only) — **destroyed** $0 (only the CDK bootstrap bucket remains).

## Prerequisites

- AWS CLI v2 with credentials (`aws sts get-caller-identity` works)
- Node.js 20+
- One-time per account/region: `npx cdk bootstrap aws://<ACCOUNT_ID>/us-east-1`

## Usage

```sh
npm install
npm test                       # 25 assertions over the synthesized template

scripts/deploy.sh              # us-east-1, spot (auto-detects your IP + ~/.ssh/id_ed25519.pub)
SPOT=false scripts/deploy.sh   # on-demand, for an uninterruptible 6h run
REGION=ap-northeast-1 scripts/deploy.sh          # Tokyo (2 AZs only; check spot price first)
BUDGET_EMAIL=you@example.com scripts/deploy.sh   # adds a $50/month budget alert

scripts/ssh.sh                 # SSH as ubuntu@<current public IP>
scripts/stop.sh                # stop now -> EBS-only billing
scripts/start.sh               # start again (spot start can fail on capacity)
scripts/status.sh              # state, lifecycle, IP, AZ

scripts/destroy.sh             # cancel spot request -> cdk destroy -> verify $0
```

Overridable context: `-c instanceType=g5.8xlarge -c volumeGb=100 -c budgetUsd=50`.
`PUBKEY_PATH=/path/to/key.pub` selects a different public key.

## Notes

- AMI is the Deep Learning **Base** OSS Nvidia Driver AMI (Ubuntu 22.04),
  resolved at deploy via the public SSM parameter — driver + CUDA, no
  framework bloat. SSH user is `ubuntu`.
- The idle watchdog only counts a round as idle when there is no logged-in
  session **and** the 5-min load average is < 1.0, so detached tmux benchmark
  runs keep the box alive. `touch /var/tmp/keep-alive` pauses it.
- Persistent spot requests re-launch instances that get terminated while the
  request is still open — `scripts/destroy.sh` cancels the request **before**
  `cdk destroy` and then verifies zero leftover instances/volumes/requests.
- Spot capacity for g5 fluctuates (>20% interruption band). For a
  must-finish run, use `SPOT=false`.
- SSM Session Manager is available as an SSH fallback if your IP changes:
  `aws ssm start-session --target <instance-id>`.
