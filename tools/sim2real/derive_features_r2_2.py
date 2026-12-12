#!/usr/bin/env python3
"""試行3（R2-2）用に、試行1（R2-1）の特徴へ高さチャンネルを付加した特徴を作る。

高さチャンネルはグリッドの h 寸法だけから決定的に作れるため、特徴抽出は再実行しない。
値 = (h_index + 0.5) / H（h_index は 0 始まり、軸順は (u, h, v) で h は第2軸）。
元の7チャンネルは無変更でコピーし、付加後に元配列と完全一致することを確認する。
"""
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

HOME = Path.home()
SRC = HOME / 'occupancy-net-trial' / 'runs-r2' / 'r2-1' / 'features'
DST = HOME / 'occupancy-net-trial' / 'runs-r2' / 'r2-2' / 'features'
SCENES = ['vegetation', 'library', 'redwoods2']
CHANNELS = ['mean_r', 'mean_g', 'mean_b', 'std_r', 'std_g', 'std_b',
            'view_count', 'height']


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    DST.mkdir(parents=True, exist_ok=True)
    for name in SCENES:
        src_npy = SRC / f'{name}_features.npy'
        src_info = json.loads((SRC / f'{name}_features.json').read_text(encoding='utf-8'))
        values = np.load(src_npy)
        assert values.ndim == 4 and values.shape[0] == 7, (name, values.shape)
        h_size = values.shape[2]
        hcol = ((np.arange(h_size, dtype=np.float32) + 0.5) / h_size).astype(np.float32)
        hchan = np.broadcast_to(hcol[None, None, :, None], (1,) + values.shape[1:])
        derived = np.concatenate([values, hchan], axis=0).astype(np.float32)
        # 元の7チャンネルが無変更であることを確認する。
        assert np.array_equal(derived[:7], values), name
        out = DST / f'{name}_features.npy'
        np.save(out, derived)
        info = {
            'scene': name,
            'created_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
            'derived_from': str(src_npy),
            'derived_from_sha256': sha256(src_npy),
            'source_channels': src_info['channels'],
            'source_created_at': src_info['created_at'],
            'channels': CHANNELS,
            'shape': list(derived.shape),
            'dtype': str(derived.dtype),
            'frame_count': src_info['frame_count'],
            'height_channel': {
                'definition': '(h_index + 0.5) / H, h_index は 0 始まり、軸順 (u, h, v) の第2軸',
                'grid_h_size': int(h_size),
                'note': 'グリッド形状だけから決定的に作るため特徴抽出は再実行していない',
            },
            'first7_channels_unchanged': True,
        }
        (DST / f'{name}_features.json').write_text(
            json.dumps(info, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        print(name, 'src', list(values.shape), '-> derived', list(derived.shape),
              'height min/max', float(derived[7].min()), float(derived[7].max()),
              flush=True)


if __name__ == '__main__':
    main()
