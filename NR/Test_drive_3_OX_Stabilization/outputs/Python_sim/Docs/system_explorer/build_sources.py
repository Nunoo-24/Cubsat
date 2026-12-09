"""Build the offline reader bundle from the committed English source snapshots.

Only files below this application's sources directory are read. No local planning
folder, network connection or Python dependency is required. SHA-256 values use
UTF-8 text with LF line endings to remain stable across Git checkout settings.
"""
import argparse
import hashlib
import json
from pathlib import Path

APP = Path(__file__).resolve().parent
SOURCES = APP / 'sources'


def render():
    manifest = json.loads((SOURCES / 'manifest.json').read_text(encoding='utf-8'))
    bundle = {}
    for key, spec in manifest.items():
        path = (SOURCES / spec['file']).resolve()
        if not path.is_relative_to(SOURCES.resolve()):
            raise ValueError(f'Source outside the snapshot directory: {key}')
        content = path.read_text(encoding='utf-8-sig')
        bundle[key] = {
            'title': spec['title'],
            'path': f"Docs/system_explorer/sources/{spec['file']}",
            'original_path': spec['original_path'],
            **({'source_commit': spec['source_commit']} if 'source_commit' in spec else {}),
            'original_sha256': spec['original_sha256'],
            'treatment': spec['treatment'],
            'category': spec['category'],
            'description': spec['description'],
            'sha256': hashlib.sha256(content.encode('utf-8')).hexdigest(),
            'content': content,
        }
    return ('// Offline English reader bundle. Rebuild with build_sources.py.\n'
            'window.ADCS_SOURCES = '
            + json.dumps(bundle, ensure_ascii=False, indent=2) + ';\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Fail if sources.js needs rebuilding.')
    args = parser.parse_args()
    output = APP / 'sources.js'
    expected = render()
    if args.check:
        if not output.exists() or output.read_text(encoding='utf-8') != expected:
            raise SystemExit('sources.js is out of date; run build_sources.py.')
        print('Offline source bundle matches the committed snapshots.')
    else:
        output.write_text(expected, encoding='utf-8', newline='\n')
        print('Offline English source bundle rebuilt.')


if __name__ == '__main__':
    main()
