"""Swap a validated installer and its pinned runtime atomically, only at startup."""
import ctypes
import os
from pathlib import Path
import subprocess
import sys


def git(root, *args):
  return subprocess.check_output(['git', *args], cwd=root, text=True).strip()


def activate(root, staging):
  candidate = staging / 'finalized'
  backup = staging / 'old_openpilot'
  marker = candidate / '.overlay_consistent'
  init = root / '.overlay_init'
  parent = candidate / '.ars-parent'
  if not (marker.is_file() and init.is_file() and parent.is_file()) or backup.exists():
    return False
  if parent.read_text().strip() != git(root, 'rev-parse', 'HEAD'):
    return False
  if any(f.stat().st_mtime_ns > init.stat().st_mtime_ns for f in (root / '.git').rglob('*') if f.is_file()):
    return False
  if git(candidate, 'branch', '--show-current') != 'ars510-bsm' or not (candidate / 'runtime/.git/ars510-ready').is_file():
    return False
  if git(candidate, 'remote', 'get-url', 'origin') != git(root, 'remote', 'get-url', 'origin'):
    return False
  if git(candidate, 'status', '--porcelain', '-uno') or git(root, 'status', '--porcelain', '-uno'):
    return False
  # Linux renameat2 RENAME_EXCHANGE leaves the original untouched on failure.
  libc = ctypes.CDLL(None, use_errno=True)
  if libc.renameat2(-100, os.fsencode(root), -100, os.fsencode(candidate), 2):
    raise OSError(ctypes.get_errno(), 'ARS update swap failed')
  candidate.rename(backup)
  return True


if __name__ == '__main__':
  root = Path(__file__).resolve().parent
  try:
    changed = activate(root, Path(os.environ.get('UPDATER_STAGING_ROOT', '/data/safe_staging')))
  except Exception as exc:
    print(f'ARS update activation error: {exc}', file=sys.stderr)
    changed = not Path.cwd().samefile(root)
  sys.exit(42 if changed else 0)
