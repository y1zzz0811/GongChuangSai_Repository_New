"""Build/test A61 on Pi; --apply atomically installs, never starts vision."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import subprocess
import sys


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply',action='store_true')
    parser.add_argument('--live',type=Path,default=Path('/home/string/Documents'))
    args=parser.parse_args()
    if sys.platform!='linux':parser.error('Run this script on the Raspberry Pi/Linux')
    root=Path(__file__).resolve().parent
    sources=json.loads((root/'A61_source_manifest.json').read_text(encoding='utf-8'))['sha256']
    for name,expected in sources.items():
        path=(root/name).resolve()
        if not path.is_relative_to(root) or hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            raise RuntimeError('Candidate source hash mismatch: '+name)
    folder=root/'backups/vision_c667_raw_fast'
    pending=folder/'_raw_edge_score.pending.so'
    subprocess.run(['gcc','-O3','-ffp-contract=off','-std=c11','-Wall','-Wextra','-Werror',
                    '-shared','-fPIC',str(folder/'raw_edge_score.c'),'-lm','-o',str(pending)],check=True)
    os.replace(pending,folder/'_raw_edge_score.so')
    subprocess.run([sys.executable,'-B','-m','unittest','discover','-s','tests','-p','test_a*.py'],cwd=root,check=True)
    command=[sys.executable,'-B','deploy_a52.py','--baseline','update_from_A60_manifest.json','--live',str(args.live)]
    subprocess.run(command,cwd=root,check=True)
    subprocess.run([sys.executable,'-B','tests/benchmark_a60.py','--baseline',
        str(args.live.resolve()/'backups/vision_c667_raw_fast'),'--repeats','3','--labels','A60','A61'],cwd=root,check=True)
    subprocess.run([sys.executable,'-B','tests/benchmark_a61_motion.py'],cwd=root,check=True)
    files=[root/'c667_raw_fast.py',*(p for p in folder.iterdir() if p.is_file() and p.suffix not in ('.pyc','.dll'))]
    hashes={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (root/'A61_prepared_manifest.json').write_text(json.dumps({'sha256':hashes},indent=2),encoding='utf-8')
    if args.apply:
        subprocess.run(command+['--apply'],cwd=root,check=True)
        for name,expected in hashes.items():
            if hashlib.sha256((args.live/name).read_bytes()).hexdigest()!=expected:
                raise RuntimeError('Live hash mismatch: '+name)
        print('A61 installed and verified; current program NOT restarted')
    else:print('A61 compiled/tested; dry-run only, no live files changed')


if __name__=='__main__':main()
