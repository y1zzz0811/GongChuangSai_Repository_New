"""Verify the saved raw_fast baseline, then atomically install changed files.

Run on the Pi with --apply only after candidate tests pass. Does not restart
processes, touch serial devices, or copy the old calibration over the live one.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile


def digest(data):
    return hashlib.sha256(data).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live',type=Path,default=Path('/home/string/Documents'))
    parser.add_argument('--apply',action='store_true')
    parser.add_argument('--baseline',default='baseline_manifest.json',
                        choices=['baseline_manifest.json','update_from_A52_manifest.json','update_from_A54_manifest.json',
                                 'update_from_A55_manifest.json','update_from_A56_manifest.json',
                                 'update_from_A57_manifest.json','update_from_A60_manifest.json'])
    args=parser.parse_args()
    source=Path(__file__).resolve().parent
    manifest=json.loads((source/args.baseline).read_text(encoding='utf-8'))['sha256']
    root=args.live.resolve()
    changes=[]
    for name,old_hash in manifest.items():
        target=root/name
        if not target.resolve().is_relative_to(root):
            raise RuntimeError('Target escapes live Documents: '+name)
        if not target.is_file() or digest(target.read_bytes())!=old_hash:
            raise RuntimeError('Live file changed since backup; refusing overwrite: '+name)
    program=[source/'c667_raw_fast.py',*(source/'backups/vision_c667_raw_fast').iterdir()]
    for path in program:
        if not path.is_file() or path.suffix in ('.pyc','.dll'):
            continue
        name=path.relative_to(source).as_posix()
        data=path.read_bytes()
        if manifest.get(name)==digest(data):
            continue
        target=root/name
        if not target.resolve().is_relative_to(root):
            raise RuntimeError('Target escapes live Documents: '+name)
        if name not in manifest and target.exists():
            raise RuntimeError('New target unexpectedly exists: '+name)
        changes.append((name,target,data))
    # Launcher is installed last. A running process keeps its loaded version.
    changes.sort(key=lambda item:(item[0]=='c667_raw_fast.py',item[0]))
    for name,_,data in changes:
        print('INSTALL' if args.apply else 'WOULD_INSTALL',name,digest(data))
    if not args.apply:
        return
    originals={target:target.read_bytes() if target.exists() else None for _,target,_ in changes}
    def atomic_write(target,data):
        mode=stat.S_IMODE(target.stat().st_mode) if target.exists() else 0o644
        handle,temp=tempfile.mkstemp(prefix='.'+target.name+'.a52-',dir=target.parent)
        try:
            with os.fdopen(handle,'wb') as stream:
                stream.write(data);stream.flush();os.fsync(stream.fileno())
            os.chmod(temp,mode)
            os.replace(temp,target)
        finally:
            if Path(temp).exists():Path(temp).unlink()
    try:
        for _,target,data in changes:
            atomic_write(target,data)
        for name,target,data in changes:
            if digest(target.read_bytes())!=digest(data):
                raise RuntimeError('Post-write hash mismatch: '+name)
    except Exception:
        for target,data in originals.items():
            if data is None:
                if target.exists():target.unlink()
            else:atomic_write(target,data)
        raise
    print('DEPLOYED',len(changes),'files; existing configuration/atlas unchanged; no process restarted')


if __name__=='__main__':
    main()
