#!/usr/bin/env node
import { App } from 'aws-cdk-lib';
import { GpuBenchStack } from '../lib/gpu-bench-stack';

const app = new App();

/** Reads a string context value, falling back when unset or empty. */
function ctx(key: string, fallback: string): string {
  const value = app.node.tryGetContext(key);
  return value === undefined || value === '' ? fallback : String(value);
}

new GpuBenchStack(app, 'LorrGpuBench', {
  env: { region: ctx('region', 'us-east-1') },
  description: 'Cost-minimized GPU bench box (g5.8xlarge / A10G) with SSH access',
  myIpCidr: ctx('myIp', ''),
  sshPublicKey: ctx('sshPubKey', ''),
  spot: ctx('spot', 'true') !== 'false',
  instanceTypeName: ctx('instanceType', 'g5.8xlarge'),
  volumeGb: Number(ctx('volumeGb', '100')),
  budgetUsd: Number(ctx('budgetUsd', '50')),
  budgetEmail: ctx('budgetEmail', ''),
});
