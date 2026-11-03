#!/usr/bin/env python3
"""Local protected-file guard for LoRR Start-Kit repositories.

This tool reads Evaluation_Environment.md when present, extracts protected or
unmodifiable file paths for a selected track policy, and compares those paths
against a configured Git baseline reference when comparison data is available.

It is a local guard only. Passing this check is not a guarantee of official rule
compliance, because the competition rules also prohibit indirect interference
with protected functionality and the organizers' authoritative baseline may be
different from the local reference used here.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence


DEFAULT_BASELINE_CANDIDATES = (
    "upstream/main",
    "origin/main",
    "official/main",
    "main",
    "master",
)
TRACK_CHOICES = ("combined", "scheduler", "executor", "all", "strict")
PATH_TOKEN_RE = re.compile(r"^[A-Za-z0-9_./+@=-]+\.(?:cpp|cc|cxx|c|h|hpp|hh|py|json)$")


@dataclass(frozen=True)
class GitResult:
    returncode: int
    stdout: str
    stderr: str


def run_git(args: Sequence[str], repo_root: Path | None = None) -> GitResult:
    proc = subprocess.run(
        ["git", *args],
        cwd=str(repo_root) if repo_root else None,
        text=True,
        capture_output=True,
        check=False,
    )
    return GitResult(proc.returncode, proc.stdout, proc.stderr)


def find_repo_root(start: Path) -> Path:
    result = run_git(["rev-parse", "--show-toplevel"], start)
    if result.returncode == 0 and result.stdout.strip():
        return Path(result.stdout.strip()).resolve()
    return start.resolve()


def section_between(text: str, start_marker: str, end_markers: Sequence[str]) -> str:
    start = text.find(start_marker)
    if start == -1:
        return ""
    end_candidates = [text.find(marker, start + len(start_marker)) for marker in end_markers]
    end_candidates = [idx for idx in end_candidates if idx != -1]
    end = min(end_candidates) if end_candidates else len(text)
    return text[start:end]


def sections_for_track(text: str, track: str) -> list[str]:
    """Return protected-file markdown sections for the requested track policy.

    Evaluation_Environment.md lists files protected in any track plus extra
    files protected only for Scheduler or Executor tracks. Combined-track work
    may edit scheduler/planner/executor wrapper files through their public APIs,
    so --track combined includes only the any-track section. Use --track all
    or --track strict to include every listed section when the relevant track is
    unknown.
    """
    any_section = section_between(
        text,
        "In **any track**",
        ("In the **executor track**", "In the **scheduler track**", "This restriction is broader"),
    )
    executor_section = section_between(
        text,
        "In the **executor track**",
        ("In the **scheduler track**", "This restriction is broader"),
    )
    scheduler_section = section_between(
        text,
        "In the **scheduler track**",
        ("This restriction is broader",),
    )

    if not any_section:
        marker = "## Unmodified Files"
        start = text.find(marker)
        if start == -1:
            return [text]
        end_marker = "This restriction is broader"
        end = text.find(end_marker, start)
        return [text[start:] if end == -1 else text[start:end]]

    sections = [any_section]
    if track == "executor":
        sections.append(executor_section)
    elif track == "scheduler":
        sections.append(scheduler_section)
    elif track in {"all", "strict"}:
        sections.extend([executor_section, scheduler_section])
    return [section for section in sections if section]


def fenced_blocks(text: str) -> Iterable[str]:
    in_block = False
    block: list[str] = []
    for line in text.splitlines():
        if line.strip().startswith("```"):
            if in_block:
                yield "\n".join(block)
                block = []
                in_block = False
            else:
                in_block = True
            continue
        if in_block:
            block.append(line)


def paths_from_markdown(markdown: str) -> list[str]:
    paths: list[str] = []
    for block in fenced_blocks(markdown):
        normalized = block.replace(",", "\n")
        for raw in normalized.splitlines():
            token = raw.strip().strip("` ")
            if not token or ":" in token or " " in token or "\t" in token:
                continue
            token = token.lstrip("./")
            if "/" not in token:
                continue
            if PATH_TOKEN_RE.match(token):
                paths.append(token)
    return paths


def parse_protected_paths(eval_path: Path, track: str = "combined") -> tuple[list[str], list[str]]:
    if track not in TRACK_CHOICES:
        track = "combined"
    if not eval_path.exists():
        return [], [f"{eval_path.name} not found; no official local protected path list was available."]

    text = eval_path.read_text(encoding="utf-8")
    paths: list[str] = []
    warnings: list[str] = []
    for section in sections_for_track(text, track):
        paths.extend(paths_from_markdown(section))

    deduped: list[str] = []
    seen: set[str] = set()
    for path in paths:
        if path not in seen:
            seen.add(path)
            deduped.append(path)

    if not deduped:
        warnings.append(f"No protected paths could be parsed from {eval_path} for track policy {track!r}.")
    return deduped, warnings


def git_ref_exists(repo_root: Path, ref: str) -> bool:
    return run_git(["rev-parse", "--verify", f"{ref}^{{commit}}"], repo_root).returncode == 0


def choose_baseline_ref(repo_root: Path, requested: str | None) -> tuple[str | None, list[str]]:
    notes: list[str] = []
    if requested:
        if git_ref_exists(repo_root, requested):
            return requested, notes
        notes.append(f"Requested baseline ref {requested!r} was not found.")
        return None, notes

    env_ref = os.environ.get("LORR_PROTECTED_BASELINE_REF") or os.environ.get("BASELINE_REF")
    if env_ref:
        if git_ref_exists(repo_root, env_ref):
            return env_ref, notes
        notes.append(f"Configured baseline ref {env_ref!r} was not found.")
        return None, notes

    head_sha = run_git(["rev-parse", "--verify", "HEAD^{commit}"], repo_root).stdout.strip()
    for ref in DEFAULT_BASELINE_CANDIDATES:
        if not git_ref_exists(repo_root, ref):
            continue
        ref_sha = run_git(["rev-parse", "--verify", f"{ref}^{{commit}}"], repo_root).stdout.strip()
        if ref.startswith(("upstream/", "origin/", "official/")) or (head_sha and ref_sha != head_sha):
            return ref, notes

    notes.append(
        "No configured baseline ref or upstream snapshot was found. "
        "Working-tree-vs-HEAD checks are limited and cannot prove branch-vs-baseline compliance."
    )
    if git_ref_exists(repo_root, "HEAD"):
        return "HEAD", notes
    return None, notes


def changed_paths(repo_root: Path, baseline_ref: str, protected_paths: Sequence[str]) -> list[str]:
    if not protected_paths:
        return []
    diff = run_git(["diff", "--name-only", "--diff-filter=ACDMRTUXB", baseline_ref, "--", *protected_paths], repo_root)
    if diff.returncode != 0:
        detail = diff.stderr.strip() or diff.stdout.strip() or "git diff failed without details"
        raise RuntimeError(detail)
    changed = {line.strip() for line in diff.stdout.splitlines() if line.strip()}
    untracked = run_git(["ls-files", "--others", "--exclude-standard", "--", *protected_paths], repo_root)
    if untracked.returncode == 0:
        changed.update(line.strip() for line in untracked.stdout.splitlines() if line.strip())
    protected_set = set(protected_paths)
    return sorted(path for path in changed if path in protected_set)


def print_explain(repo_root: Path, protected_paths: Sequence[str], parse_warnings: Sequence[str], track: str) -> None:
    print("protected_diff_check.py")
    print("Purpose: local guard for protected/unmodifiable Start-Kit files.")
    print(f"Repository root: {repo_root}")
    print(f"Evaluation file: {repo_root / 'Evaluation_Environment.md'}")
    print(f"Track policy: {track}")
    print(f"Parsed protected paths: {len(protected_paths)}")
    for warning in parse_warnings:
        print(f"Warning: {warning}")
    print("Baseline selection order: --baseline-ref, LORR_PROTECTED_BASELINE_REF, BASELINE_REF, upstream/main, origin/main, official/main, main, master.")
    print("Track policy notes: combined includes only files protected in any track; scheduler/executor add their track-specific sections; all/strict include every listed section.")
    print("Limitations: this is a local guard, not a guarantee of official rule compliance; it cannot detect indirect interference with protected behavior and depends on the chosen Git baseline ref.")
    if protected_paths:
        print("First protected paths:")
        for path in protected_paths[:20]:
            print(f"  {path}")
        if len(protected_paths) > 20:
            print(f"  ... {len(protected_paths) - 20} more")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Compare LoRR protected Start-Kit files against a Git baseline reference.",
        epilog=(
            "This is a local guard, not a guarantee of official rule compliance. "
            "Use --baseline-ref origin/main or another known-good Start-Kit snapshot when available."
        ),
    )
    parser.add_argument("--baseline-ref", help="Git ref for the known-good baseline branch, tag, or commit.")
    parser.add_argument(
        "--track",
        choices=TRACK_CHOICES,
        default=os.environ.get("LORR_PROTECTED_TRACK", "combined"),
        help="Track policy for track-specific protected sections (default: combined, or LORR_PROTECTED_TRACK).",
    )
    parser.add_argument("--repo-root", type=Path, default=Path.cwd(), help="Repository root or subdirectory (default: current directory).")
    parser.add_argument("--explain", action="store_true", help="Explain parsed protected paths, comparison policy, and limitations.")
    args = parser.parse_args(argv)

    repo_root = find_repo_root(args.repo_root)
    protected_paths, parse_warnings = parse_protected_paths(repo_root / "Evaluation_Environment.md", args.track)

    if args.explain:
        print_explain(repo_root, protected_paths, parse_warnings, args.track)
        return 0

    for warning in parse_warnings:
        print(f"Warning: {warning}", file=sys.stderr)

    if not protected_paths:
        print("ERROR: no protected paths available; cannot perform protected-file check.", file=sys.stderr)
        return 2

    if run_git(["rev-parse", "--is-inside-work-tree"], repo_root).returncode != 0:
        print("ERROR: not inside a Git work tree; cannot compare protected files.", file=sys.stderr)
        return 2

    baseline_ref, notes = choose_baseline_ref(repo_root, args.baseline_ref)
    for note in notes:
        print(f"Warning: {note}", file=sys.stderr)

    if baseline_ref is None:
        print("ERROR: no baseline ref is available; protected-file check cannot pass silently.", file=sys.stderr)
        return 2

    limited_to_head = baseline_ref == "HEAD" and not (args.baseline_ref or os.environ.get("LORR_PROTECTED_BASELINE_REF") or os.environ.get("BASELINE_REF"))

    try:
        changed = changed_paths(repo_root, baseline_ref, protected_paths)
    except RuntimeError as exc:
        print(f"ERROR: git diff failed for protected files: {exc}", file=sys.stderr)
        return 2

    if changed:
        print(f"Protected-file check FAILED against {baseline_ref} for track policy {args.track}:", file=sys.stderr)
        for path in changed:
            print(f"- {path}", file=sys.stderr)
        return 1

    if limited_to_head:
        print(
            "LIMITED: no configured baseline ref was available; compared protected files against HEAD only. "
            "Re-run with --baseline-ref <known-good-ref> for branch-vs-baseline validation.",
            file=sys.stderr,
        )
        return 2

    print(f"Protected-file check passed against {baseline_ref} for track policy {args.track} ({len(protected_paths)} protected paths).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
