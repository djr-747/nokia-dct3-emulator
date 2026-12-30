#!/usr/bin/env python3
"""Read-only GDB checks at real native GUI ownership boundaries.

Run explicitly via make threaded-gui-boundary-test. Uses normal SDL reset
input, no inferior calls or guest writes; debugger timing is not a speed test.
"""
import argparse
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
SCRIPT = r"""
set pagination off
set confirm off
set debuginfod enabled off
python
import gdb
checks = {}
class JoinedBoundary(gdb.Breakpoint):
    def __init__(self, name, spec):
        self.label = name
        super().__init__(spec, internal=True)
    def stop(self):
        try:
            mach = gdb.parse_and_eval('g_gui_cosim.machine')
            if not int(mach):
                return False
            run = mach.dereference()['domain_rt']
            if int(run) and self.label == 'GUI teardown':
                raise RuntimeError('GUI teardown before domain detach')
            if int(run):
                run = run.cast(gdb.lookup_type('DspDomainRun').pointer()).dereference()
                if int(run['worker']):
                    worker = run['worker'].dereference()
                    issued, done = int(run['issued']), int(worker['done'])
                    rtc = int(mach.dereference()['mad2']['rtc_mono'])
                    horizon = int(run['frontier_rtc'])
                    if issued != done or horizon < rtc:
                        raise RuntimeError('%s issued=%d done=%d rtc=%d horizon=%d' %
                                           (self.label,issued,done,rtc,horizon))
            checks[self.label] = checks.get(self.label,0) + 1
        except Exception as error:
            print('GUI-BOUNDARY FAIL: ' + str(error))
            gdb.execute('quit 3')
        return False
for name, spec in @@BOUNDARIES@@:
    JoinedBoundary(name, spec)
end
run
python
print('GUI-BOUNDARY CHECKS: ' + str(checks))
if int(gdb.parse_and_eval('$_exitcode')) != 0:
    gdb.execute('quit 5')
for name in ('gui_frame', 'cosim_console_service', 'cosim_console_snapshot',
             'gui_shutdown', 'GUI teardown'):
    if checks.get(name,0) == 0:
        print('GUI-BOUNDARY FAIL: missing ' + name)
        gdb.execute('quit 4')
print('GUI-BOUNDARY PASS: ' + str(checks))
end
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", default="build/dct3_boot_trace_gui")
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    if not shutil.which("gdb") or not FIRMWARE.exists():
        raise SystemExit("GDB and pinned 3310 firmware required")
    with tempfile.TemporaryDirectory(prefix="threaded-gui-boundary-") as directory:
        work = Path(directory)
        script = work / "boundary.gdb"
        binary = (ROOT / args.gui).resolve()
        names = ('gui_frame', 'cosim_console_try_attach', 'cosim_console_service',
                 'cosim_console_snapshot', 'gui_shutdown')
        # LTO can retain only a .constprop/.part clone. Bind the actual text
        # symbols, not a declaration DIE that has no executable location.
        symbols = [line.split()[-1] for line in subprocess.check_output(
            ['nm', '--defined-only', str(binary)], text=True).splitlines()
            if len(line.split()) >= 3 and line.split()[-2] in ('t','T')]
        boundaries = [(name, "'" + symbol + "'") for name in names for symbol in symbols
                      if symbol == name or symbol.startswith(name + '.')]
        assert all(any(label == name for label, spec in boundaries) for name in names)
        source = (ROOT / 'tools/boot_trace.c').read_text()
        reset = source.index('static BootTracePhase boot_trace_phase_warm_reboot(')
        clear = source.index('memset(run->c->ram, 0, run->prof->mem.flash_base);', reset)
        # Destructors can be fully inlined by LTO. Observe the real RAM
        # teardown statement before any backend storage can be released.
        boundaries.append(('GUI teardown', 'tools/boot_trace.c:' +
                           str(source.count('\n', 0, clear) + 1)))
        script.write_text(SCRIPT.replace('@@BOUNDARIES@@', repr(boundaries)))
        library = work / "reset.so"
        cflags = shlex.split(subprocess.check_output(["sdl2-config", "--cflags"], text=True))
        subprocess.run(shlex.split(args.cc) + ["-shared", "-fPIC", "-Wall"] + cflags +
                       [str(ROOT / "tests/fixtures/gui_threaded_reboot.c"), "-ldl",
                        "-o", str(library)], check=True)
        env = {"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "HOME": str(work),
               "LANG": "C.UTF-8", "DEBUGINFOD_URLS": "", "GUI": "1", "GUICOSIM": "1",
               "GUIAUDIO": "0", "DSP54_COSIM": "1", "DSP54_EXEC": "threaded",
               "DSP54_THREAD_SCHED": "parallel", "DSP54_THREAD_WINDOW": "8192",
               "SDL_VIDEODRIVER": "dummy", "SDL_AUDIODRIVER": "dummy",
               "GUI_RENDERER": "software", "GUIVSYNC": "0", "GUIREALTIME": "0",
               "GUIQUITAT": "5000000", "LD_PRELOAD": str(library),
               "TMPDIR": str(work), "GSM_LINK": "0", "SIM_OUT": str(work / "sim.d3sim"),
               "LCDOUT": str(work / "lcd.pgm")}
        # Keep the SDL fixture out of GDB itself; set it only on the inferior.
        preload = env.pop("LD_PRELOAD")
        command = ["gdb", "-nx", "-q", "-batch", "-ex", "set environment LD_PRELOAD " + preload,
                   "-x", str(script), "--args", str((ROOT / args.gui).resolve()),
                   str(FIRMWARE), "5000000"]
        result = subprocess.run(command, cwd=ROOT, env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, timeout=90)
        details = '\n'.join(line for line in result.stdout.splitlines()
                            if any(key in line for key in ('GUI-BOUNDARY', 'warm reboot',
                                                           'Error', 'Traceback', 'reset-')))
        assert result.returncode == 0, details + '\n' + result.stdout[-1000:]
        assert "GUI-BOUNDARY PASS:" in result.stdout, result.stdout[-5000:]
        assert "=== GUI: warm reboot" in result.stdout, "normal reset input did not reboot"
        print(next(line for line in result.stdout.splitlines() if "GUI-BOUNDARY PASS:" in line))


if __name__ == "__main__":
    main()
