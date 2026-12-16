"""Fetch pinned upstream ROS2 package (omit media) and verify Git blob IDs."""
from pathlib import Path
from urllib.request import urlopen
from hashlib import sha1
from concurrent.futures import ThreadPoolExecutor
import json
import time

root = Path(__file__).resolve().parents[1] / 'third_party/FAST_LIO'


def get(url):
    for attempt in range(4):
        try:
            with urlopen(url, timeout=45) as response:
                return response.read()
        except OSError:
            if attempt == 3:
                raise
            time.sleep(2 ** attempt)


def fetch(repo, revision, directory):
    tree = json.loads(get(f'https://api.github.com/repos/hku-mars/{repo}/git/trees/{revision}?recursive=1'))
    if tree['truncated'] or tree['sha'] != revision:
        raise RuntimeError('unexpected upstream tree')

    def download(item):
        name = item['path']
        if item['type'] != 'blob' or name.startswith(('doc/', '.github/')):
            return
        path = directory / name
        if not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError(name)
        data = path.read_bytes() if path.exists() else get(
            f'https://raw.githubusercontent.com/hku-mars/{repo}/{revision}/{name}')
        if sha1(b'blob %d\0' % len(data) + data).hexdigest() != item['sha']:
            raise ValueError(f'checksum mismatch or local edits to {path}')
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)

    with ThreadPoolExecutor(4) as pool:
        list(pool.map(download, tree['tree']))
    print(repo, revision, 'verified')


if __name__ == '__main__':
    fetch('FAST_LIO', 'cc3c9e8b1469b33b8072764d6db2348ed6dc597f', root)
    fetch('ikd-Tree', 'e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4', root / 'include/ikd-Tree')
