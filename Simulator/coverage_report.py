"""Per-angle GCC gcov reporting for ECE118 (no Python packages required).

Called by test_all_angles.py immediately after each angle's SimHost_CoverageDump.
Each angle is measured independently; only per-angle TXT and summary.csv are retained.
"""
import argparse
from pathlib import Path
import re
import subprocess
import sys

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent / 'ECE118_Final.X'
OUT = HERE / 'coverage_angles'
SOURCES = {'SimHost.c', 'Navigation.c', 'TapeSensor.c', 'Opponent.c', 'Tower.c', 'BeaconDetector.c'}
LINE_RE = re.compile(r'^\s*(?P<count>[^:]+):\s*(?P<line>\d+):(?P<code>.*)$')
FUNC_RE = re.compile(r'^function (?P<name>.*?) called (?P<count>\d+)')
BRANCH_RE = re.compile(r'^branch\s+(?P<id>\d+)\s+(?:taken\s+(?P<count>\d+)|(?P<never>never executed))')


def collect_file(path):
    source = None
    current_line = 0
    lines = {}
    functions = {}
    branches = {}
    for raw in path.read_text(encoding='utf-8', errors='replace').splitlines():
        match = LINE_RE.match(raw)
        if match:
            line = int(match['line'])
            code = match['code'].strip()
            count = match['count'].strip()
            if line == 0 and code.startswith('Source:'):
                source = code[7:]
            if line > 0:
                current_line = line
                # '-' is not executable; ##### / ===== indicates zero execution.
                if count != '-':
                    lines[str(line)] = {'hit': count not in ('#####', '=====', '0') and not count.startswith('='), 'code': code}
            continue
        match = FUNC_RE.match(raw.strip())
        if match:
            functions[match['name']] = int(match['count']) > 0
        match = BRANCH_RE.match(raw.strip())
        if match and current_line:
            key = f"{current_line}:{match['id']}"
            branches[key] = bool(match['count'] and int(match['count']) > 0)
    return source, {'lines': lines, 'functions': functions, 'branches': branches}


def scan():
    notes = sorted(HERE.glob('sim_robot.dll-*.gcno'))
    data = sorted(HERE.glob('sim_robot.dll-*.gcda'))
    if not notes or not data:
        raise RuntimeError('Missing .gcno or .gcda files; instrumented DLL must dump counters after this angle')
    for old in HERE.glob('*.gcov'):
        old.unlink()
    proc = subprocess.run(['gcov', '-b', '-c', '-f', *[p.name for p in notes]],
                          cwd=HERE, capture_output=True, text=True)
    if proc.returncode:
        raise RuntimeError('gcov failed:\n' + (proc.stderr or proc.stdout))
    files = {}
    for file in sorted(HERE.glob('*.gcov')):
        source, content = collect_file(file)
        if source and Path(source).name in SOURCES:
            files[Path(source).name] = content
    if not files:
        raise RuntimeError('No C source coverage found. Check matching GCC/gcov versions.')
    return files


def render(run, cumulative=False):
    label = 'ALL COMPLETED ANGLES (union of coverage)' if cumulative else f"LOCATION {run['location']}, ANGLE {run['angle']} degrees"
    out = [f'ECE118 C COVERAGE - {label}',
           'Executed means this code was reached at least once in the selected run(s).',
           'Branch identifiers come from gcov; not every branch corresponds to a separate if.',
           'Unexecuted does NOT mean unnecessary. Simulator-only coverage cannot prove PIC32 usage.',
           '']
    if cumulative:
        out.append('Completed angles: ' + ', '.join(f"L{r['location']}:{r['angle']}°({r['status']})" for r in run['runs']))
    else:
        out.append(f"Test result: {run['status']}; final state: {run['final_state']}; sim time: {run['sim_time']} s")
    for name, f in sorted(run['files'].items()):
        lines = f['lines']
        funcs = f['functions']
        branches = f['branches']
        done = sum(v['hit'] for v in lines.values())
        total = len(lines)
        out.extend(['', '=' * 70, f'{name}: EXECUTED LINES {done}/{total} ({100*done/total:.1f}%)' if total else f'{name}: no executable lines',
                    f'EXECUTED FUNCTIONS ({sum(funcs.values())}):'])
        out.extend('  ' + key for key, val in sorted(funcs.items()) if val) if any(funcs.values()) else out.append('  (none)')
        out.append(f'NOT CALLED FUNCTIONS ({sum(not v for v in funcs.values())}):')
        out.extend('  ' + key for key, val in sorted(funcs.items()) if not val) if not all(funcs.values()) else out.append('  (none)')
        out.append(f'EXECUTED LINES ({done}):')
        out.extend(f"  L{key}: {val['code'][:130]}" for key, val in sorted(lines.items(), key=lambda pair: int(pair[0])) if val['hit']) if done else out.append('  (none)')
        out.append(f'NOT EXECUTED LINES ({total-done}):')
        out.extend(f"  L{key}: {val['code'][:130]}" for key, val in sorted(lines.items(), key=lambda pair: int(pair[0])) if not val['hit']) if done < total else out.append('  (none)')
        out.append(f'TAKEN BRANCHES ({sum(branches.values())}/{len(branches)}):')
        out.extend('  L' + key.replace(':', ' branch ') for key, val in sorted(branches.items()) if val) if any(branches.values()) else out.append('  (none)')
        out.append(f'NOT TAKEN BRANCHES ({sum(not v for v in branches.values())}):')
        out.extend('  L' + key.replace(':', ' branch ') for key, val in sorted(branches.items()) if not val) if not all(branches.values()) else out.append('  (none)')
    if cumulative:
        compiled = set(run['files']) - {'SimHost.c'}
        extra = sorted(p.name for p in PROJECT.glob('*.c') if p.name not in compiled)
        out.extend(['', '=' * 70, 'NOT COMPILED INTO THE SIMULATOR DLL (cannot measure here):'])
        out.extend('  ' + name for name in extra) if extra else out.append('  (none)')
    return '\n'.join(out) + '\n'


def summarize_txt(path):
    """Extract CSV metrics from the human-readable per-angle report."""
    match = re.fullmatch(r'location_(\d+)_angle_(\d+)\.txt', path.name)
    if not match:
        return None
    content = path.read_text(encoding='utf-8', errors='replace')
    meta = re.search(r'^Test result: (.*?); final state: (.*?); sim time: (.*?) s$', content, re.M)
    if meta is None:
        raise ValueError('Missing test metadata')
    lines = re.findall(r'^.+?: EXECUTED LINES (\d+)/(\d+) \(.*?%\)$', content, re.M)
    functions_run = re.findall(r'^EXECUTED FUNCTIONS \((\d+)\):$', content, re.M)
    functions_not = re.findall(r'^NOT CALLED FUNCTIONS \((\d+)\):$', content, re.M)
    branches = re.findall(r'^TAKEN BRANCHES \((\d+)/(\d+)\):$', content, re.M)
    if not lines or len(lines) != len(functions_run) or len(lines) != len(functions_not) or len(lines) != len(branches):
        raise ValueError('Incomplete per-file coverage metrics')
    total_lines = sum(int(pair[1]) for pair in lines)
    hit_lines = sum(int(pair[0]) for pair in lines)
    hit_functions = sum(map(int, functions_run))
    total_functions = hit_functions + sum(map(int, functions_not))
    hit_branches = sum(int(pair[0]) for pair in branches)
    total_branches = sum(int(pair[1]) for pair in branches)
    return [int(match[1]), int(match[2]), *meta.groups(),
            hit_lines, total_lines, hit_functions, total_functions, hit_branches, total_branches]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--angle', type=int)
    parser.add_argument('--location', type=int)
    parser.add_argument('--status', default='UNKNOWN')
    parser.add_argument('--state', default='UNKNOWN')
    parser.add_argument('--sim-time', default='')
    parser.add_argument('--summary-only', action='store_true')
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True)
    if args.angle is not None and args.location is not None and not args.summary_only:
        files = scan()
        run = {'location': args.location, 'angle': args.angle, 'status': args.status,
               'final_state': args.state, 'sim_time': args.sim_time, 'files': files}
        stem = f'location_{args.location}_angle_{args.angle:03d}'
        (OUT / (stem + '.txt')).write_text(render(run), encoding='utf-8')
        print(f'[COVERAGE] Angle {args.angle} saved: coverage_angles/{stem}.txt')
    records = []
    for file in sorted(OUT.glob('location_*_angle_*.txt')):
        try:
            record = summarize_txt(file)
            if record:
                records.append(record)
        except (ValueError, OSError) as exc:
            print(f'[COVERAGE] Warning: cannot read {file.name}: {exc}')
    if not records:
        print('[COVERAGE] No completed angles with coverage data yet.')
        return 1
    records.sort(key=lambda row: (row[0], row[1]))
    summary = ['Location,Angle,Status,Final state,Sim time,Executed lines,Total lines,Executed functions,Total functions,Taken branches,Total branches']
    for row in records:
        summary.append(','.join(str(value) for value in row))
    (OUT / 'summary.csv').write_text('\n'.join(summary) + '\n', encoding='utf-8-sig')
    print(f'[COVERAGE] Summary of {len(records)} angles: {OUT / "summary.csv"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
