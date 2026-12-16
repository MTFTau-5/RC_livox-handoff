"""Vendor pinned BTC sources and SC++ T-RO reference functions with Git blob checks."""
from pathlib import Path
import json
from hashlib import sha1
from concurrent.futures import ThreadPoolExecutor
from fetch_fastlio import get


def fetch(repo, commit, prefixes):
    directory = Path(__file__).resolve().parents[1] / 'third_party' / repo.split('/')[1]
    tree = json.loads(get(f'https://api.github.com/repos/{repo}/git/trees/{commit}?recursive=1'))
    if tree['truncated'] or tree['sha'] != commit:
        raise RuntimeError('unexpected upstream tree')

    def download(item):
        name = item['path']
        if item['type'] != 'blob' or not name.startswith(prefixes):
            return
        path = directory / name
        if not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError(name)
        data = path.read_bytes() if path.exists() else get(
            f'https://raw.githubusercontent.com/{repo}/{commit}/{name}')
        if sha1(b'blob %d\0' % len(data) + data).hexdigest() != item['sha']:
            raise ValueError(f'checksum mismatch or local edits to {path}')
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)

    with ThreadPoolExecutor(5) as pool:
        list(pool.map(download, tree['tree']))
    print(repo, commit, 'verified', flush=True)


if __name__ == '__main__':
    fetch('hku-mars/btc_descriptor', '742af157036144edad9a8350330c0158ea1a40d5',
          ('README', 'LICENSE', 'package.xml', 'CMakeLists', 'config/', 'include/', 'src/', 'example/'))
    fetch('gisbi-kim/scancontext_tro', 'b463bb7159a883ae8c36b5825547299c5bbded26',
          ('README', 'LICENSE', 'tro2022/scancontext/', 'tro2022/batch_processor/makeAugmentedExperienceTreeMerge.m',
           'tro2022/batch_processor/SingleTestInfo.m', 'tro2022/batch_processor/makeExperience.m'))
