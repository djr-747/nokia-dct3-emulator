"""Real GCC proof: filename relocation alone loses static-function profiles."""
import hashlib
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/perf'))
import profile_bundle


SOURCES = {
    'src/a/unit.c': '''typedef unsigned (*Fn)(unsigned);
static __attribute__((noinline,noclone)) unsigned step(unsigned x) {
    volatile unsigned value=x; return (value^0x12345678u)*2654435761u;
}
Fn take_a(void) { return step; }
''',
    'src/b/unit.c': '''typedef unsigned (*Fn)(unsigned);
static __attribute__((noinline,noclone)) unsigned step(unsigned x) {
    volatile unsigned value=x; return (value+0x87654321u)*2246822519u;
}
Fn take_b(void) { return step; }
''',
    'src/main.c': '''#include <stdio.h>
typedef unsigned (*Fn)(unsigned);
extern Fn take_a(void), take_b(void);
int main(void) {
    Fn a=take_a(), b=take_b(); unsigned v=1;
    for (unsigned i=0;i<12000;++i) { v=a(v+i); v=b(v^i); }
    printf("%08x\\n",v); return 0;
}
''',
}


class ProfileIdentityTests(unittest.TestCase):
    def test_cross_root_static_indirect_calls_and_duplicate_basenames(self):
        cc = os.environ.get('CC', 'cc')
        try:
            compiler = profile_bundle.compiler_info(cc)
        except (ValueError, FileNotFoundError) as exc:
            self.skipTest(str(exc))
        if int(compiler['version'].split('.')[0]) < 11:
            self.skipTest('GCC 11+ auxiliary-name options required')
        argv = shlex.split(cc)
        flags = ['-std=gnu11', '-O2', '-flto=auto', '-g']
        env = dict(os.environ, LC_ALL='C')

        def run(command, root, *, check=True):
            result = subprocess.run([str(arg) for arg in command], cwd=root,
                                    env=env, text=True, capture_output=True, timeout=30)
            if check:
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            return result

        def tree(parent, name):
            root = parent / name
            for relative, source in SOURCES.items():
                path = root / relative
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(source)
            return root

        def build(root, mode):
            objects = []
            profiles = root / 'profiles'
            options = (['-fprofile-generate=' + str(profiles), '-fprofile-update=atomic']
                       if mode == 'generate' else
                       ['-fprofile-use=' + str(profiles), '-Werror=missing-profile',
                        '-Werror=coverage-mismatch'])
            for relative in SOURCES:
                obj = root / 'obj' / Path(relative).with_suffix('.o')
                obj.parent.mkdir(parents=True, exist_ok=True)
                # Same canonical auxiliary identity as the GUI Make recipe.
                identity = ['-dumpdir', '', '-dumpbase', str(Path(relative).with_suffix('')),
                            '-fprofile-prefix-path=' + str(root)]
                run([*argv, *flags, *options, *identity, '-c', relative, '-o', obj], root)
                objects.append(obj)
            binary = root / 'program'
            run([*argv, *flags, *options, *objects, '-o', binary], root)
            return run([binary], root).stdout

        with tempfile.TemporaryDirectory(prefix='pgo-identity-') as directory:
            parent = Path(directory)
            producer = tree(parent, 'producer-long-prefix')
            expected = build(producer, 'generate')
            self.assertEqual(expected, '9dd38e61\n')
            counts = {str(p.relative_to(producer / 'profiles')): p
                      for p in (producer / 'profiles').rglob('*.gcda')}
            self.assertEqual(set(counts), {'src#a#unit.gcda', 'src#b#unit.gcda', 'src#main.gcda'})
            hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest()
                      for name, path in counts.items()}
            consumer = tree(parent, 'consumer-different-prefix')
            for relative in SOURCES:
                obj = str(Path(relative).with_suffix('.o'))
                destination = profile_bundle.consumed_profile(consumer / 'obj', consumer / 'profiles', obj)
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(counts[destination.name], destination)
            self.assertEqual(build(consumer, 'use'), expected)

            # Put the real gcda at the filename GCC requests without canonical
            # auxiliary options. It finds the file but cannot find static step.
            negative = tree(parent, 'filename-only-relocation')
            obj = negative / 'obj/src/a/unit.o'
            obj.parent.mkdir(parents=True)
            profiles = negative / 'profiles'
            target = profiles / obj.with_suffix('.gcda').relative_to(obj.anchor)
            target.parent.mkdir(parents=True)
            shutil.copyfile(counts['src#a#unit.gcda'], target)
            result = run([*argv, *flags, '-fprofile-use=' + str(profiles),
                          '-Werror=missing-profile', '-Werror=coverage-mismatch',
                          '-c', 'src/a/unit.c', '-o', obj], negative, check=False)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('profile for function', result.stderr)
            self.assertIn('not found in profile data', result.stderr)
            self.assertNotIn('profile count data file not found', result.stderr)
            self.assertEqual(hashes, {name: hashlib.sha256(path.read_bytes()).hexdigest()
                                      for name, path in counts.items()})


if __name__ == '__main__':
    unittest.main()
