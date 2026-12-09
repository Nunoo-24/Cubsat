"""Read-only evidence collection for a planner review; never fetches or edits files.

Run after a successful fetch. Compares an exact commit against the planner's last
reviewed commit. Its report is input for review, not an automatic task classifier.
"""
import argparse
import json
import re
import subprocess
from pathlib import Path

APP = Path(__file__).resolve().parent
ROOT = APP.parents[1]


def git(*args, check=True):
    return subprocess.run(['git', '-C', str(ROOT), *args], check=check,
                          capture_output=True, text=True, encoding='utf-8')


def collect(ref, previous):
    head = git('rev-parse', '--verify', '--end-of-options', f'{ref}^{{commit}}').stdout.strip()
    if previous and not re.fullmatch(r'[0-9a-f]{40}', previous):
        raise ValueError('Previous reviewed commit must be a full SHA-1.')
    if previous:
        result = git('merge-base', '--is-ancestor', previous, head, check=False)
        if result.returncode != 0:
            raise ValueError('Previous review is not an ancestor of the selected ref; inspect history before updating the planner.')
        paths = git('diff', '--name-only', previous, head, '--').stdout.splitlines()
        records = git('log', '--format=%H%x09%aI%x09%s', f'{previous}..{head}').stdout.splitlines()
    else:
        paths, records = [], []
    explorer = [path for path in paths if path.startswith('Docs/system_explorer/')]
    engineering = [path for path in paths if path.startswith(('Cube_Firmware/', 'Ground_Station/ground_station/', 'Simulator/', 'Tests/')) or path == 'tmtc_protocol.py']
    other = [path for path in paths if path not in explorer and path not in engineering]
    return {
        'schemaVersion': 1, 'reviewedCommit': head, 'previousReviewedCommit': previous,
        'baselineOnly': previous is None,
        'commits': [dict(zip(('sha', 'authoredAt', 'subject'), line.split('\t', 2))) for line in records],
        'changedPaths': paths, 'engineeringPaths': engineering, 'explorerPaths': explorer,
        'otherPathsToReview': other,
        'explorerOnlyFileChanges': bool(paths) and len(paths) == len(explorer),
        'integratedFiles': git('ls-tree', '-r', '--name-only', head).stdout.splitlines(),
        'limits': ['No issue, pull-request or branch activity is queried by this script.',
                   'Path classification is a review aid, not proof of implementation or validation.',
                   'No files were changed and no network requests were made.'],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ref', default='origin/main', help='Ref already fetched by the reviewer.')
    parser.add_argument('--previous', help='Override the previous reviewed SHA recorded in planner.json.')
    args = parser.parse_args()
    planner = json.loads((APP / 'planner.json').read_text(encoding='utf-8'))
    previous = args.previous or planner['repository']['analyzedCommit']
    try:
        report = collect(args.ref, previous)
    except (ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(f'Repository review could not be collected: {error}') from error
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
