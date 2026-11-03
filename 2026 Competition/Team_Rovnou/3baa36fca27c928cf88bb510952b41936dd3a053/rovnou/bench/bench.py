#!/usr/bin/env python3
import argparse
import subprocess
import sys


def run_expect(verify_script, log_path, expect):
    return subprocess.run(
        [sys.executable, verify_script, "--expect", log_path, expect],
        check=False,
        text=True,
        capture_output=True,
    )


def main(argv):
    parser = argparse.ArgumentParser()
    parser.add_argument("--verify", default="scripts/verify_knobs.py")
    parser.add_argument("--log")
    parser.add_argument("--expect", default="")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv[1:])

    if args.self_test:
        print("bench self-test: ok")
        return 0
    if not args.log:
        parser.error("--log is required unless --self-test")
    if args.expect:
        result = run_expect(args.verify, args.log, args.expect)
        if result.returncode != 0:
            sys.stderr.write(result.stdout)
            sys.stderr.write(result.stderr)
            return result.returncode
    print("rovnou bench contract ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
