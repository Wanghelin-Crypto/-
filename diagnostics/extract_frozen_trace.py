"""Download a disabled MCU's frozen ring through the unmodified variable skill.

Each bounded read is sequential. Raw stdout is preserved without terminal truncation;
failures stop extraction without automatically repeating probe operations.
"""
import argparse
import json
import subprocess
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--folder', type=Path, required=True)
    args = parser.parse_args()
    workspace = Path(__file__).resolve().parent.parent
    folder = args.folder.resolve()
    meta = json.loads((folder / 'metadata.json').read_text(encoding='utf-8-sig'))
    values = meta['values']
    assert values['chassis_move.start_flag']['value'] == 0
    counts = []
    for side in ('right', 'left'):
        assert values[f'chassis_trace_{side}.active']['value'] == 0
        counts.append(values[f'chassis_trace_{side}.count']['value'])
    assert counts[0] == counts[1] and 0 < counts[0] <= 512
    count = counts[0]
    for start in range(0, count, 14):
        end = min(start + 14, count)
        path = folder / f'short_chunk_{start:03}_{end:03}.json'
        pending_path = path.with_suffix('.json.pending')
        error_path = path.with_suffix('.stderr.txt')
        names = ','.join(f'chassis_trace_{side}.samples[{start}:{end}]'
                         for side in ('right', 'left'))
        with pending_path.open('w', encoding='utf-8') as output, error_path.open('w', encoding='utf-8') as error:
            result = subprocess.run(
                ['node', str(workspace / '.agents/skills/mcu-variables/scripts/read.js'),
                 '--workspace', str(workspace), '--variables', names],
                cwd=workspace, stdout=output, stderr=error, check=False)
        if result.returncode:
            raise RuntimeError(f'Read failed: {path.name}; {error_path.read_text(encoding="utf-8")[-5000:]}')
        data = json.loads(pending_path.read_text(encoding='utf-8-sig'))
        assert data['elf']['sha256'] == meta['elf']['sha256'], path
        for value in data['values'].values():
            assert len(value['tree']['elements']) == end - start, path
        pending_path.replace(path)
        print(f'Saved {start:03}:{end:03} ({start // 14 + 1}/{(count+13)//14})', flush=True)


if __name__ == '__main__':
    main()
