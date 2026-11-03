import * as fs from 'node:fs';
import * as path from 'node:path';
import { CfnOutput, Stack, StackProps, Tags } from 'aws-cdk-lib';
import * as budgets from 'aws-cdk-lib/aws-budgets';
import * as ec2 from 'aws-cdk-lib/aws-ec2';
import { Construct } from 'constructs';

export interface GpuBenchStackProps extends StackProps {
  /** Owner IP in /32 CIDR form; the only source allowed to SSH. */
  readonly myIpCidr: string;
  /** OpenSSH public key material imported as the instance key pair. */
  readonly sshPublicKey: string;
  /** Launch as a persistent spot request (stop on interruption) instead of on-demand. */
  readonly spot: boolean;
  /** EC2 instance type name, e.g. g5.8xlarge. */
  readonly instanceTypeName: string;
  /** Root gp3 volume size in GiB. */
  readonly volumeGb: number;
  /** Monthly cost budget in USD (alerting requires budgetEmail). */
  readonly budgetUsd: number;
  /** Email for budget alerts; empty string disables the budget resource. */
  readonly budgetEmail: string;
}

export const PROJECT_TAG = 'lorr-gpu-bench';

/** Deep Learning Base OSS Nvidia Driver GPU AMI (Ubuntu 22.04): driver + CUDA, no frameworks. */
const DLAMI_SSM_PARAMETER =
  '/aws/service/deeplearning/ami/x86_64/base-oss-nvidia-driver-gpu-ubuntu-22.04/latest/ami-id';

/** The base DLAMI root snapshot needs this much headroom. */
const MIN_VOLUME_GB = 80;

/**
 * Cost-minimized GPU bench box.
 *
 * Every dollar sink is designed out: no NAT gateway, no EIP, no custom-resource
 * lambdas, EBS dies with the instance, and the box stops itself when idle.
 * Everything is deleted by a single `cdk destroy` (plus a persistent-spot-request
 * cancel handled by scripts/destroy.sh).
 */
export class GpuBenchStack extends Stack {
  constructor(scope: Construct, id: string, props: GpuBenchStackProps) {
    super(scope, id, props);
    validateProps(props);

    // Public subnets only: a NAT gateway would bill ~$32/month for nothing.
    const vpc = new ec2.Vpc(this, 'Vpc', {
      maxAzs: 2,
      natGateways: 0,
      // Keep false: true adds a Lambda-backed custom resource that slows destroy.
      restrictDefaultSecurityGroup: false,
      subnetConfiguration: [
        { name: 'public', subnetType: ec2.SubnetType.PUBLIC, cidrMask: 24 },
      ],
    });

    const sshSecurityGroup = new ec2.SecurityGroup(this, 'SshSecurityGroup', {
      vpc,
      description: 'SSH from the owner IP only',
      allowAllOutbound: true,
    });
    sshSecurityGroup.addIngressRule(
      ec2.Peer.ipv4(props.myIpCidr),
      ec2.Port.tcp(22),
      'SSH from owner IP',
    );

    // Import the owner's public key; the private key never leaves the Mac.
    const keyPair = new ec2.KeyPair(this, 'KeyPair', {
      publicKeyMaterial: props.sshPublicKey,
    });

    // The launch template carries what AWS::EC2::Instance cannot express:
    // spot market options and the IMDSv2 requirement.
    const launchTemplate = new ec2.LaunchTemplate(this, 'LaunchTemplate', {
      requireImdsv2: true,
      spotOptions: props.spot
        ? {
            requestType: ec2.SpotRequestType.PERSISTENT,
            interruptionBehavior: ec2.SpotInstanceInterruption.STOP,
          }
        : undefined,
    });

    const userData = ec2.UserData.custom(
      fs.readFileSync(path.join(__dirname, 'user-data.sh'), 'utf8'),
    );

    const instance = new ec2.Instance(this, 'BenchBox', {
      vpc,
      vpcSubnets: { subnetType: ec2.SubnetType.PUBLIC },
      securityGroup: sshSecurityGroup,
      associatePublicIpAddress: true,
      instanceType: new ec2.InstanceType(props.instanceTypeName),
      machineImage: ec2.MachineImage.fromSsmParameter(DLAMI_SSM_PARAMETER, {
        os: ec2.OperatingSystemType.LINUX,
      }),
      keyPair,
      userData,
      // SSH fallback when the owner IP changes: aws ssm start-session --target <id>.
      ssmSessionPermissions: true,
      blockDevices: [
        {
          deviceName: '/dev/sda1',
          volume: ec2.BlockDeviceVolume.ebs(props.volumeGb, {
            volumeType: ec2.EbsDeviceVolumeType.GP3,
            deleteOnTermination: true,
            encrypted: true,
          }),
        },
      ],
    });

    const cfnInstance = instance.node.defaultChild as ec2.CfnInstance;
    cfnInstance.launchTemplate = {
      launchTemplateId: launchTemplate.launchTemplateId,
      version: launchTemplate.latestVersionNumber,
    };
    if (!props.spot) {
      // On-demand: the watchdog's `shutdown -h` must stop, not terminate.
      // (Persistent spot requests get stop behavior from the launch template.)
      cfnInstance.instanceInitiatedShutdownBehavior = 'stop';
    }

    if (props.budgetEmail !== '') {
      new budgets.CfnBudget(this, 'MonthlyBudget', {
        budget: {
          budgetName: `${PROJECT_TAG}-monthly`,
          budgetType: 'COST',
          timeUnit: 'MONTHLY',
          budgetLimit: { amount: props.budgetUsd, unit: 'USD' },
        },
        notificationsWithSubscribers: [
          {
            notification: {
              notificationType: 'ACTUAL',
              comparisonOperator: 'GREATER_THAN',
              threshold: 80,
              thresholdType: 'PERCENTAGE',
            },
            subscribers: [
              { subscriptionType: 'EMAIL', address: props.budgetEmail },
            ],
          },
          {
            notification: {
              notificationType: 'FORECASTED',
              comparisonOperator: 'GREATER_THAN',
              threshold: 100,
              thresholdType: 'PERCENTAGE',
            },
            subscribers: [
              { subscriptionType: 'EMAIL', address: props.budgetEmail },
            ],
          },
        ],
      });
    }

    Tags.of(this).add('Project', PROJECT_TAG);

    new CfnOutput(this, 'InstanceId', { value: instance.instanceId });
    new CfnOutput(this, 'AvailabilityZone', {
      value: instance.instanceAvailabilityZone,
    });
    new CfnOutput(this, 'SshUser', { value: 'ubuntu' });
  }
}

/** Fails synth early with actionable messages instead of failing at deploy. */
function validateProps(props: GpuBenchStackProps): void {
  if (props.myIpCidr === '') {
    throw new Error(
      'myIp context is required, e.g. -c myIp=203.0.113.10/32 (scripts/deploy.sh auto-detects it)',
    );
  }
  if (!/^\d{1,3}(\.\d{1,3}){3}\/32$/.test(props.myIpCidr)) {
    throw new Error(
      `myIp must be a single-host /32 CIDR, got "${props.myIpCidr}"`,
    );
  }
  if (props.sshPublicKey === '' || !props.sshPublicKey.startsWith('ssh-')) {
    throw new Error(
      'sshPubKey context must be OpenSSH public key material, e.g. -c sshPubKey="$(cat ~/.ssh/id_ed25519.pub)"',
    );
  }
  if (!Number.isFinite(props.volumeGb) || props.volumeGb < MIN_VOLUME_GB) {
    throw new Error(
      `volumeGb must be >= ${MIN_VOLUME_GB} (DLAMI root snapshot size), got ${props.volumeGb}`,
    );
  }
  if (!Number.isFinite(props.budgetUsd) || props.budgetUsd <= 0) {
    throw new Error(`budgetUsd must be a positive number, got ${props.budgetUsd}`);
  }
}
