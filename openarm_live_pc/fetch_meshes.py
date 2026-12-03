"""Materialize the exact visual and collision meshes used by the V2 dual arm."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import sys
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parent
COMMIT = '846a82d8baf64efdbb7f55c7f64b9b004939061b'
ORIGIN = f'https://raw.githubusercontent.com/enactic/openarm_description/{COMMIT}/'


def digest(path):
    checksum = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            checksum.update(chunk)
    return checksum.hexdigest()


def materialize(relative, expected, cache, check):
    target = ROOT / 'src/openarm_description' / relative
    if target.is_file() and digest(target) == expected:
        return
    if check:
        raise ValueError(f'缺失或 SHA-256 不符：{target}')
    target.parent.mkdir(parents=True, exist_ok=True)
    source = (cache / relative).open('rb') if cache else urlopen(ORIGIN + relative, timeout=60)
    temp = None
    try:
        with source, NamedTemporaryFile(dir=target.parent, delete=False) as dest:
            temp = Path(dest.name)
            shutil.copyfileobj(source, dest)
        if digest(temp) != expected:
            raise ValueError(f'SHA-256 不符：{relative}')
        temp.chmod(0o644)
        temp.replace(target)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, default=os.environ.get('OPENARM_MODEL_CACHE'),
                        help='离线 openarm_description 源码目录，内含 assets/')
    parser.add_argument('--check', action='store_true', help='校验当前模型文件')
    args = parser.parse_args()
    entries = (ROOT / 'meshes.sha256').read_text().splitlines()
    try:
        for entry in entries:
            expected, relative = entry.split('  ', 1)
            materialize(relative, expected, args.cache, args.check)
    except (OSError, ValueError) as exc:
        parser.exit(1, f'模型资源准备失败：{exc}\n')
    print(f'已核验 {len(entries)} 个模型网格（SHA-256）')


if __name__ == '__main__':
    main()
