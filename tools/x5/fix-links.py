"""Keep absolute target symlinks inside the SDK rather than following host paths."""
import os
import pathlib
import sys
root = pathlib.Path(sys.argv[1]).resolve()
for directory, dirs, files in os.walk(root):
    for name in dirs + files:
        p = pathlib.Path(directory, name)
        if p.is_symlink():
            dest = os.readlink(p)
            if dest.startswith('/'):
                p.unlink()
                p.symlink_to(os.path.relpath(root / dest.lstrip('/'), p.parent))
