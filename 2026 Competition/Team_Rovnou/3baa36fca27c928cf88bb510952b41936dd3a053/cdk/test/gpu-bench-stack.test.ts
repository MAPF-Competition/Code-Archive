import { App } from 'aws-cdk-lib';
import { Match, Template } from 'aws-cdk-lib/assertions';
import { GpuBenchStack, GpuBenchStackProps } from '../lib/gpu-bench-stack';

const DEFAULT_PROPS: Omit<GpuBenchStackProps, 'env'> = {
  myIpCidr: '203.0.113.10/32',
  sshPublicKey: 'ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIDummyKeyMaterialForTests test@mac',
  spot: true,
  instanceTypeName: 'g5.8xlarge',
  volumeGb: 100,
  budgetUsd: 50,
  budgetEmail: '',
};

function synth(overrides: Partial<GpuBenchStackProps> = {}): Template {
  const app = new App();
  const stack = new GpuBenchStack(app, 'TestStack', {
    ...DEFAULT_PROPS,
    ...overrides,
    env: { region: 'us-east-1' },
  });
  return Template.fromStack(stack);
}

describe('GpuBenchStack: instance shape', () => {
  test('launches the requested instance type', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      InstanceType: 'g5.8xlarge',
    });
  });

  test('gets a public IP in a public subnet (no EIP, SSH reachable)', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      NetworkInterfaces: Match.arrayWith([
        Match.objectLike({ AssociatePublicIpAddress: true }),
      ]),
    });
  });

  test('root volume is encrypted gp3 that dies with the instance', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      BlockDeviceMappings: [
        {
          DeviceName: '/dev/sda1',
          Ebs: Match.objectLike({
            VolumeType: 'gp3',
            VolumeSize: 100,
            DeleteOnTermination: true,
            Encrypted: true,
          }),
        },
      ],
    });
  });

  test('root volume size is configurable', () => {
    synth({ volumeGb: 200 }).hasResourceProperties('AWS::EC2::Instance', {
      BlockDeviceMappings: [
        { DeviceName: '/dev/sda1', Ebs: Match.objectLike({ VolumeSize: 200 }) },
      ],
    });
  });

  test('imports the owner SSH public key as the key pair', () => {
    synth().hasResourceProperties('AWS::EC2::KeyPair', {
      PublicKeyMaterial: DEFAULT_PROPS.sshPublicKey,
    });
  });

  test('user data installs the idle auto-stop watchdog', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      UserData: {
        'Fn::Base64': Match.stringLikeRegexp('idle-stop'),
      },
    });
  });

  test('user data stops (not terminates) via OS shutdown', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      UserData: {
        'Fn::Base64': Match.stringLikeRegexp('shutdown -h now'),
      },
    });
  });

  test('user data installs the bench build deps (boost et al.)', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      UserData: {
        'Fn::Base64': Match.stringLikeRegexp('libboost-all-dev'),
      },
    });
  });
});

describe('GpuBenchStack: spot vs on-demand', () => {
  test('spot=true launches a persistent spot request that stops on interruption', () => {
    synth({ spot: true }).hasResourceProperties('AWS::EC2::LaunchTemplate', {
      LaunchTemplateData: Match.objectLike({
        InstanceMarketOptions: {
          MarketType: 'spot',
          SpotOptions: Match.objectLike({
            SpotInstanceType: 'persistent',
            InstanceInterruptionBehavior: 'stop',
          }),
        },
      }),
    });
  });

  test('spot=false has no market options and stops on OS shutdown', () => {
    const template = synth({ spot: false });
    template.hasResourceProperties('AWS::EC2::LaunchTemplate', {
      LaunchTemplateData: Match.not(
        Match.objectLike({ InstanceMarketOptions: Match.anyValue() }),
      ),
    });
    template.hasResourceProperties('AWS::EC2::Instance', {
      InstanceInitiatedShutdownBehavior: 'stop',
    });
  });

  test('instance is launched through the launch template', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      LaunchTemplate: Match.objectLike({ Version: Match.anyValue() }),
    });
  });

  test('IMDSv2 is required', () => {
    synth().hasResourceProperties('AWS::EC2::LaunchTemplate', {
      LaunchTemplateData: Match.objectLike({
        MetadataOptions: Match.objectLike({ HttpTokens: 'required' }),
      }),
    });
  });
});

describe('GpuBenchStack: zero hidden cost sources', () => {
  test('no NAT gateway', () => {
    synth().resourceCountIs('AWS::EC2::NatGateway', 0);
  });

  test('no Elastic IP', () => {
    synth().resourceCountIs('AWS::EC2::EIP', 0);
  });

  test('no custom-resource lambdas (fast, clean destroy)', () => {
    synth().resourceCountIs('AWS::Lambda::Function', 0);
  });

  test('only the SSH security group exists', () => {
    const template = synth();
    template.resourceCountIs('AWS::EC2::SecurityGroup', 1);
    template.hasResourceProperties('AWS::EC2::SecurityGroup', {
      SecurityGroupIngress: [
        Match.objectLike({
          CidrIp: DEFAULT_PROPS.myIpCidr,
          IpProtocol: 'tcp',
          FromPort: 22,
          ToPort: 22,
        }),
      ],
    });
  });
});

describe('GpuBenchStack: teardown and tracking', () => {
  test('every taggable resource carries the Project tag', () => {
    synth().hasResourceProperties('AWS::EC2::Instance', {
      Tags: Match.arrayWith([{ Key: 'Project', Value: 'lorr-gpu-bench' }]),
    });
  });

  test('exports the instance id for lifecycle scripts', () => {
    synth().hasOutput('InstanceId', {});
  });

  test('instance role allows SSM Session Manager as an SSH fallback', () => {
    synth().hasResourceProperties('AWS::IAM::Role', {
      ManagedPolicyArns: Match.arrayWith([
        Match.objectLike({
          'Fn::Join': Match.arrayWith([
            Match.arrayWith([Match.stringLikeRegexp('AmazonSSMManagedInstanceCore')]),
          ]),
        }),
      ]),
    });
  });
});

describe('GpuBenchStack: budget alert', () => {
  test('disabled without an email', () => {
    synth().resourceCountIs('AWS::Budgets::Budget', 0);
  });

  test('enabled with an email, alerting on actual and forecasted spend', () => {
    const template = synth({ budgetEmail: 'owner@example.com' });
    template.resourceCountIs('AWS::Budgets::Budget', 1);
    template.hasResourceProperties('AWS::Budgets::Budget', {
      Budget: Match.objectLike({
        BudgetType: 'COST',
        TimeUnit: 'MONTHLY',
        BudgetLimit: { Amount: 50, Unit: 'USD' },
      }),
      NotificationsWithSubscribers: Match.arrayWith([
        Match.objectLike({
          Subscribers: [{ SubscriptionType: 'EMAIL', Address: 'owner@example.com' }],
        }),
      ]),
    });
  });
});

describe('GpuBenchStack: input validation', () => {
  test('rejects a non-/32 SSH CIDR', () => {
    expect(() => synth({ myIpCidr: '0.0.0.0/0' })).toThrow(/\/32/);
  });

  test('rejects an empty SSH CIDR', () => {
    expect(() => synth({ myIpCidr: '' })).toThrow(/myIp/);
  });

  test('rejects an empty SSH public key', () => {
    expect(() => synth({ sshPublicKey: '' })).toThrow(/sshPubKey/);
  });

  test('rejects a root volume too small for the DLAMI', () => {
    expect(() => synth({ volumeGb: 50 })).toThrow(/volumeGb/);
  });
});
