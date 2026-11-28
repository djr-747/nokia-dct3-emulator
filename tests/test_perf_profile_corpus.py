#!/usr/bin/env python3
"""Real GCC arc counts prove weighting; no private firmware is required."""
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/perf"))
from profile_corpus import blend_profiles, profile_inventory, verify_corpora


class ProfileCorpusTest(unittest.TestCase):
    def setUp(self):
        self.compiler = shutil.which("gcc-15") or shutil.which("gcc")
        if not self.compiler:
            self.skipTest("GCC is unavailable")
        self.version = subprocess.check_output([self.compiler, "-dumpfullversion"], text=True).strip()
        self.dump = shutil.which("gcov-dump-" + self.version.split(".")[0])
        if not self.dump or not (shutil.which("gcov-tool-" + self.version.split(".")[0]) or
                                 shutil.which("gcov-tool")):
            self.skipTest("matching GCC profile tools are unavailable")
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        source = self.root / "counter.c"
        source.write_text("__attribute__((noinline)) int a(int x){return x+1;}"
                          "__attribute__((noinline)) int b(int x){return x+2;}"
                          "int main(int argc,char **argv){volatile int x=argc>1;"
                          "int (*volatile f)(int)=x?b:a;"
                          "volatile int y=f(argc);return y==7;}\n")
        self.binary = self.root / "counter"
        active = self.root / "active"
        subprocess.run([self.compiler, "-O0", "-fprofile-generate=" + str(active),
                        str(source), "-o", str(self.binary)], check=True, timeout=30)
        subprocess.run([self.binary], check=True, timeout=10)
        self.local = self.root / "local"
        active.rename(self.local)
        subprocess.run([self.binary, "network"], check=True, timeout=10)
        self.network = self.root / "network"
        active.rename(self.network)
        self.output = self.root / "merged"

    def run_merge(self, command):
        subprocess.run(command, check=True, timeout=30, stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, text=True)

    def counters(self, directory, kind):
        counts = list(directory.rglob("*.gcda"))
        self.assertEqual(len(counts), 1)
        text = subprocess.check_output([self.dump, "-l", counts[0]], text=True, timeout=10)
        result, current, arcs = {}, None, False
        for line in text.splitlines():
            function = re.search(r"FUNCTION ident=(\d+)", line)
            if function:
                current = function[1]
            if "COUNTERS " in line:
                arcs = "COUNTERS " + kind + " " in line
                if arcs:
                    result[current] = []
            elif arcs:
                values = re.search(r":\s+\d+:\s+([0-9 ]+)\s*$", line)
                if values:
                    result[current].extend(map(int, values[1].split()))
        self.assertTrue(result)
        return result

    def arcs(self, directory):
        return self.counters(directory, "arcs")

    def test_real_merge_weights_both_branches_and_preserves_raw_counts(self):
        before = (profile_inventory(self.local), profile_inventory(self.network))
        local, network = self.arcs(self.local), self.arcs(self.network)
        self.assertNotEqual(local, network)
        record = blend_profiles(self.local, self.network, self.output, self.version, self.run_merge)
        merged = self.arcs(self.output)
        self.assertEqual(merged, {name: [left + 4 * right for left, right in
                                        zip(values, network[name], strict=True)]
                                  for name, values in local.items()})
        # TOPN stores total, cardinality, then (target identity, count) pairs.
        # Weight counts, never cardinality or target identities.
        targets = lambda directory: next(values for values in
            self.counters(directory, "indirect_call").values() if values)
        left, right, combined = map(targets, (self.local, self.network, self.output))
        self.assertEqual((left[:2], right[:2]), ([1, 1], [1, 1]))
        self.assertNotEqual(left[2], right[2])
        self.assertEqual(combined[:2], [5, 2])
        self.assertEqual(dict(zip(combined[2::2], combined[3::2], strict=True)),
                         {left[2]: left[3], right[2]: 4 * right[3]})
        self.assertEqual(before, (profile_inventory(self.local), profile_inventory(self.network)))
        verify_corpora(record, self.local, self.network, self.output)
        path = next(self.network.rglob("*.gcda"))
        path.write_bytes(path.read_bytes() + b"changed")
        with self.assertRaisesRegex(ValueError, "network profile corpus changed"):
            verify_corpora(record, self.local, self.network, self.output)

    def test_output_and_compiler_mismatch_fail_before_merging(self):
        self.output.mkdir()
        with self.assertRaises(ValueError):
            blend_profiles(self.local, self.network, self.output, self.version, self.run_merge)
        self.output.rmdir()
        with self.assertRaisesRegex(ValueError, "version mismatch"):
            blend_profiles(self.local, self.network, self.output,
                           self.version.split(".")[0] + ".999.0", self.run_merge)
        self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
