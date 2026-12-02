#!/usr/bin/env python3
"""Own generated output explicitly; legacy build/evidence is never disposable."""
import argparse
import json
import shutil
import subprocess
from pathlib import Path

MARKER = '.ball-bounce-output-owner.json'

def validate(repo, root):
    repo = repo.resolve()
    raw = root.absolute()
    if any(p.is_symlink() for p in [raw, *raw.parents]):
        raise ValueError('Refusing symlink output path')
    root = raw.resolve()
    # Allow checkout-local build children or a fresh temporary task directory.
    local = repo / 'build'
    temporary = Path('/private/tmp')
    if not ((root.is_relative_to(local) and root != local) or
            (root.is_relative_to(temporary) and root != temporary)):
        raise ValueError('Output must be a child of checkout build/ or /private/tmp; legacy build/ is protected')
    expected = {'program': 'ball_bounce_sim', 'repo': str(repo), 'root': str(root)}
    marker = root / MARKER
    if root.exists():
        if not root.is_dir(): raise ValueError('Output root is not a directory')
        if marker.is_file():
            if json.loads(marker.read_text()) != expected: raise ValueError('Output ownership mismatch')
        elif any(root.iterdir()):
            raise ValueError('Refusing nonempty unowned output root')
    return root, expected

def claim(root, owner):
    root.mkdir(parents=True, exist_ok=True)
    marker = root / MARKER
    if not marker.exists():
        with marker.open('x') as f: json.dump(owner, f, sort_keys=True)

def inactive(root):
    # A failed process inspection refuses removal rather than guessing.
    import os
    processes = subprocess.check_output(['ps', '-axo', 'pid=,ppid=,command='], text=True)
    rows = [line.strip().split(None, 2) for line in processes.splitlines()]
    parents = {int(row[0]): int(row[1]) for row in rows if len(row) == 3}
    ancestors = set()
    pid = os.getpid()
    while pid and pid not in ancestors:
        ancestors.add(pid)
        pid = parents.get(pid, 0)
    for row in rows:
        if len(row) != 3 or int(row[0]) in ancestors: continue
        if str(root) in row[2]: raise ValueError('Output has an active consumer: ' + row[0])

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--repo', type=Path, required=True)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('operation', choices=['check', 'claim', 'reset', 'clean'])
    p.add_argument('--child', type=Path, nargs='+', default=[])
    a = p.parse_args()
    try:
        root, owner = validate(a.repo, a.root)
        if a.operation == 'check': return
        if a.operation == 'claim': claim(root, owner); return
        if a.operation == 'clean':
            if not root.exists(): return
            if not (root / MARKER).is_file(): raise ValueError('Refusing to clean unowned root')
            inactive(root)
            shutil.rmtree(root)
            return
        children = []
        for child in a.child:
            raw = child.absolute()
            if any(p.is_symlink() for p in [raw, *raw.parents]): raise ValueError('Refusing symlink child')
            child = raw.resolve()
            if child == root or not child.is_relative_to(root): raise ValueError('Reset child escapes owned output root')
            children.append(child)
        claim(root, owner)
        for child in children:
            if child.exists():
                inactive(child)
                if child.is_dir(): shutil.rmtree(child)
                else: child.unlink()
    except (ValueError, OSError, subprocess.SubprocessError) as e:
        raise SystemExit('Output guard: ' + str(e))

if __name__ == '__main__': main()
