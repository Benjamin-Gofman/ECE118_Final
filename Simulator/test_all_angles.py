"""Run all starting headings with the same C navigation and bridge.py."""
import contextlib
import ctypes
import io
import os
import subprocess
import sys
import time
from pathlib import Path

from bridge import get_remote_client, main

# Enable ANSI status colors on Windows 10+ without external dependencies.
# If colors are unsupported or output is redirected, retain plain readable logs.
def _enable_colors():
    if not sys.stdout.isatty() or os.environ.get('NO_COLOR') is not None:
        return False
    if os.name != 'nt':
        return True
    try:
        import ctypes
        kernel = ctypes.windll.kernel32
        handle = kernel.GetStdHandle(-11)
        mode = ctypes.c_ulong()
        if not kernel.GetConsoleMode(handle, ctypes.byref(mode)):
            return False
        return bool(kernel.SetConsoleMode(handle, mode.value | 0x0004))
    except (AttributeError, OSError):
        return False


_USE_COLORS = _enable_colors()


def styled(message, code):
    return f'\033[{code}m{message}\033[0m' if _USE_COLORS else message


# The bridge itself colors each navigation state name.  Do not recolor the
# whole line here: preserve the exact same STATE and sensor output as bridge.py.

CUSTOM_OFFSET = 0.40
STEP_DEGREES = 10
POSITIONS = {
    1: (-CUSTOM_OFFSET, +CUSTOM_OFFSET),
    2: (-CUSTOM_OFFSET, -CUSTOM_OFFSET),
    3: (+CUSTOM_OFFSET, +CUSTOM_OFFSET),
    4: (+CUSTOM_OFFSET, -CUSTOM_OFFSET),
}


def ask_location():
    print(styled('Locations (top view):', '1;36'))
    print('  +---------+')
    print('  | 1  | 3  |')
    print('  |----+----|')
    print('  | 2  | 4  |')
    print('  +---------+')
    try:
        location = int(input('Enter location (1-4): ').strip())
    except (EOFError, ValueError):
        location = 1
    return location if location in POSITIONS else 1


class AngleLog(io.TextIOBase):
    """Mirror every bridge.py line and retain the log for test diagnostics.

    CoppeliaSim runs are redirected through this stream so the angle test can
    capture them.  Report the real console's TTY status to bridge.py so its
    existing per-state ANSI colors remain enabled on Windows.
    """
    def __init__(self, output):
        self.output = output
        self.pending = ''
        self.lines = []

    def writable(self):
        return True

    def isatty(self):
        return self.output.isatty()

    def write(self, value):
        self.pending += value
        while '\n' in self.pending:
            line, self.pending = self.pending.split('\n', 1)
            self.lines.append(line)
            # Print precisely what bridge.py prints, including the already
            # colored state names, brightness, bumpers, PWM and diagnostics.
            self.output.write(line + '\n')
            self.output.flush()
        return len(value)

    def flush(self):
        self.output.flush()


def wait_until_stopped(sim, timeout=15):
    deadline = time.monotonic() + timeout
    while sim.getSimulationState() != sim.simulation_stopped:
        if time.monotonic() > deadline:
            raise RuntimeError('CoppeliaSim has not stopped; press Stop in the simulator')
        time.sleep(0.1)


def main_test():
    location = ask_location()
    x, y = POSITIONS[location]
    # Optional positional range: test_all_angles.bat 80 360 tests
    # 80, 90, ..., 350 degrees; 360 is exclusive (not a duplicate 0).
    # With no arguments, keep the original all-36-angle sweep and location menu.
    if len(sys.argv) == 3:
        try:
            start_angle, end_angle = (int(value) for value in sys.argv[1:3])
        except ValueError as exc:
            raise ValueError('Start and end angles must be integers') from exc
        if not (0 <= start_angle < end_angle <= 360):
            raise ValueError('Required: 0 <= start < end <= 360')
        if start_angle % STEP_DEGREES or end_angle % STEP_DEGREES:
            raise ValueError('Start and end must be multiples of 10 degrees')
        angles = list(range(start_angle, end_angle, STEP_DEGREES))
    elif len(sys.argv) == 1:
        only = os.environ.get('ECE118_ONLY_ANGLES', '').strip()
        angles = ([int(value.strip()) for value in only.split(',') if value.strip()]
                  if only else list(range(0, 360, STEP_DEGREES)))
    else:
        raise ValueError('Usage: test_all_angles.bat [start end], e.g. 80 360')
    if not angles or any(angle < 0 or angle >= 360 for angle in angles):
        raise ValueError('Angles must be in the range 0..359')

    sim = get_remote_client().require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError('Press Stop in CoppeliaSim before starting the angle sweep')
    if not (Path(__file__).parent / 'sim_robot.dll').is_file():
        raise RuntimeError('Missing sim_robot.dll; use test_all_angles.bat')

    print(styled(f'\nTesting location {location} at x={x:+.2f}, y={y:+.2f}', '1;36'))
    print(f'Angles: {angles}; maximum simulation time per run: 120 s')

    results = []
    coverage_dll = None
    if os.environ.get('ECE118_COVERAGE') == '1':
        try:
            coverage_dll = ctypes.CDLL(str(Path(__file__).resolve().parent / 'sim_robot.dll'))
            for name in ('SimHost_CoverageDump', 'SimHost_CoverageReset'):
                fn = getattr(coverage_dll, name)
                fn.argtypes = []
                fn.restype = None
        except (OSError, AttributeError) as exc:
            print(f'[COVERAGE] DLL counter functions unavailable: {exc}')
            coverage_dll = None
    try:
        for i, angle in enumerate(angles, 1):
            wait_until_stopped(sim)
            print(styled(f'[{i:02d}/{len(angles)}] location={location} angle={angle:3d} degrees', '1;34'), flush=True)
            log = AngleLog(sys.stdout)
            started = time.monotonic()
            try:
                with contextlib.redirect_stdout(log):
                    data = main(start_pose=(x, y, angle), verbose=True)
                status = 'PASS' if data['done'] else 'TIME_LIMIT'
                final_state = data['state']
                sim_time = f"{data['time']:.2f}"
                error = ''
            except KeyboardInterrupt:
                print('Interrupted by user.')
                break
            except Exception as exc:
                status = 'ERROR'
                final_state = 'UNKNOWN'
                sim_time = ''
                error = f'{type(exc).__name__}: {exc}'
                if isinstance(exc, OSError) and 'sim_robot.dll' in str(exc):
                    print('  DLL LOAD HELP: A DLL dependency may be missing, or Python and GCC architectures may differ.')
                    print('  Check the [INFO] Runtime DLL dependencies listed during build.')
                    print('  Verify both Python and MinGW GCC are 64-bit, and close any process locking sim_robot.dll.')
                print(styled('  ERROR: ' + error, '1;31'), flush=True)
                try:
                    sim.stopSimulation()
                except Exception:
                    pass
            results.append([location, x, y, angle, status, final_state, sim_time, error])
            color = {'PASS': '1;32', 'TIME_LIMIT': '1;33', 'ERROR': '1;31'}[status]
            print(styled(f'  {status}: state={final_state}, sim_time={sim_time}s, '
                         f'real_time={time.monotonic()-started:.1f}s', color), flush=True)
            # Save independent coverage for this angle before moving to the next.
            # Reset counters only AFTER gcov has analyzed the just-dumped values.
            if coverage_dll is not None:
                try:
                    coverage_dll.SimHost_CoverageDump()
                    report = subprocess.run([
                        sys.executable, str(Path(__file__).parent / 'coverage_report.py'),
                        '--location', str(location), '--angle', str(angle),
                        '--status', status, '--state', str(final_state),
                        '--sim-time', sim_time,
                    ], check=False)
                    if report.returncode:
                        print(f'[COVERAGE] Could not analyze angle {angle}.')
                    # Keep only TXT/CSV reports. gcov's .gcda counter data
                    # and textual .gcov intermediates are temporary.
                    for pattern in ('sim_robot.dll-*.gcda', '*.gcov'):
                        for temporary in Path(__file__).parent.glob(pattern):
                            temporary.unlink()
                    coverage_dll.SimHost_CoverageReset()
                except (OSError, AttributeError) as exc:
                    print(f'[COVERAGE] Counter export failed: {exc}')
            if status == 'ERROR':
                print('Stopping sweep due to setup/runtime error.')
                break
            print()
    finally:
        print('Summary:', ', '.join(styled(f'{state}={sum(r[4] == state for r in results)}',
                                             {'PASS': '1;32', 'TIME_LIMIT': '1;33', 'ERROR': '1;31'}[state])
                                  for state in ('PASS', 'TIME_LIMIT', 'ERROR')))
        print('PASS means C navigation reached DONE; it does not verify real ball hits.')


if __name__ == '__main__':
    main_test()
