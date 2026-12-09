"""Build the offline planner bundle from reviewed data and human-owned notes."""
import argparse
import json
from pathlib import Path

APP = Path(__file__).resolve().parent


def render():
    planner = json.loads((APP / 'planner.json').read_text(encoding='utf-8'))
    notes = json.loads((APP / 'planner-notes.json').read_text(encoding='utf-8'))
    if planner['schemaVersion'] != 1 or notes['schemaVersion'] != 1:
        raise ValueError('Unsupported planner/notes schema')
    planner['teamNotes'] = notes['notes']
    return ('// Offline planner bundle. Edit planner.json or planner-notes.json and rebuild.\n'
            'window.ADCS_PLANNER = ' + json.dumps(planner, ensure_ascii=False, indent=2) + ';\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    target = APP / 'planner-data.js'
    expected = render()
    if args.check:
        if not target.exists() or target.read_text(encoding='utf-8') != expected:
            raise SystemExit('planner-data.js is out of date; run build_planner.py.')
        print('Planner bundle matches reviewed data and team notes.')
    else:
        target.write_text(expected, encoding='utf-8', newline='\n')
        print('Offline planner bundle rebuilt.')


if __name__ == '__main__':
    main()
