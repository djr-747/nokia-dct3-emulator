#!/usr/bin/env python3
"""Android 3410-HLE source-closure check (work piece 2 smoke test).

Verifies, without the NDK:
  1. Every manifest source the Android build needs still exists
     (catches relocation residue: stale src/mad2/*.c paths fail here).
  2. android/app/src/main/cpp/CMakeLists.txt lists EXACTLY the 3410-HLE
     subset of mk/components/{web,gsm}.mk — no drift in either direction.
  3. The whole closure (manifest sources + dct3_engine.c, with
     -DDCT3_MODEL_3410_ONLY) compiles and links for the host with a stub
     main, proving symbol closure for the HLE composition.
  4. On Linux the host engine also checks the 3410 battery clock using
     linker observation and the CCONT serial interface, with no firmware.

dct3_jni.c is NDK-only (needs jni.h) and is compile-checked by the NDK build,
not here. tools/mbus_bridge.c is intentionally NOT in the Android composition
(host-pty serial harness the frontend never drives); the NDK build is the
only thing this script cannot do — if no NDK is found it reports
"NDK validation: PENDING" and still runs checks 1-3.

Usage:  ./android/check_android_closure.py [--no-build]
Exit 0 = all checks pass (possibly with NDK pending); exit 1 = failure.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CMAKE = os.path.join(ROOT, "android/app/src/main/cpp/CMakeLists.txt")
SHARED_MK = os.path.join(ROOT, "mk/components/web.mk")
GSM_MK = os.path.join(ROOT, "mk/components/gsm.mk")
ENGINE = os.path.join(ROOT, "android/app/src/main/cpp/dct3_engine.c")

# Manifest vars that form the shared composition; the Android build takes all
# of these verbatim (see the deltas documented in CMakeLists.txt).
WHOLE_VARS = [
    "COMP_CORE", "COMP_MACHINE", "COMP_MAD2", "COMP_MAD2_DSP",
    "COMP_HARNESS", "COMP_SERVICES",
    "GSM_L1", "GSM_L2", "GSM_L3", "GSM_BTS", "GSM_SIM_SRCS", "GSM_FR_CODEC_SRCS",
]
# Trim the model registry to 3410. Include the native peer adapter, shared
# keypad router and SIM reader used by the non-browser composition.
ANDROID_EXTRA = [
    "src/harness/scenarios/gsm_live_peer_link.c",
    "src/hw/extui/extui.c",
    "src/models/battery_pack.c",
    "src/models/sha1.c",
    "src/models/dsp_image_catalog.c",
    "src/models/board.c",
    "src/models/model.c",
    "src/models/3410/profile.c",
    # The shared EXT-UI reader links these tables even with a 3410-only registry.
    "src/models/5510/profile.c",
    "src/models/5510/keymap.c",
    "src/models/mad2_sigs.c",
    "tools/sim_bridge.c",
]
# Deliberately ABSENT from the Android composition (documented deltas; the drift
# check fails if any of these appears in CMakeLists.txt):
# - The mobile HLE front end does not expose native machine snapshots.
ANDROID_EXCLUDED = [
    "src/harness/snapshot.c",
]
# Android-frontend-owned TUs (live next to CMakeLists.txt, not in mk/components;
# expected in CMake, excluded from the manifest comparison). dct3_jni.c needs
# jni.h so only the host-buildable ones join the compile smoke.
ANDROID_LOCAL = [
    "dct3_engine.c",
]
ANDROID_JNI_ONLY = [
    "dct3_jni.c",
]

failures = []


def fail(msg):
    failures.append(msg)
    print(f"FAIL: {msg}")


def parse_make_vars(path, want):
    """Parse VAR := and VAR += source list blocks (backslash-continued)."""
    out = {}
    text = open(path).read().splitlines()
    i = 0
    while i < len(text):
        m = re.match(r"^([A-Z0-9_]+)\s*[:+]=\s*(.*)$", text[i])
        if m and m.group(1) in want:
            body = m.group(2)
            while body.rstrip().endswith("\\"):
                body = body.rstrip()[:-1]
                i += 1
                body += " " + text[i]
            prefix = re.fullmatch(r"\$\(addprefix\s+([^,]+),\s*([^)]+)\)", body)
            if prefix:
                sources = [prefix.group(1) + name for name in prefix.group(2).split()]
            else:
                sources = re.findall(r"(?:src|tools)/\S+\.c", body)
            out.setdefault(m.group(1), []).extend(sources)
        i += 1
    return out


def parse_cmake_list(path):
    """Source entries only (they all end in .c, no globs) — skips the include-dir
    entries and the mgba file(GLOB ...). Local TUs may carry trailing comments."""
    lines = [ln for ln in open(path).read().splitlines()
             if "NOT EXISTS" not in ln]   # repo-root guard, not a source entry
    body = "\n".join(lines)
    manifest_refs = re.findall(r'"\$\{EMU_ROOT\}/([^"*]+\.c)"', body)
    local_refs = re.findall(r"^\s+(\w+\.c)\b", body, re.M)
    return manifest_refs, local_refs


def check_power(cc, cflags, objs, tmp):
    if not sys.platform.startswith("linux"):
        print("check 4 (Android power): SKIPPED (requires GNU ld wrapping)")
        return
    exe = os.path.join(tmp, "android_power")
    fixture = os.path.join(tmp, "blank.bin")
    with open(fixture, "wb") as out:
        out.write(b"\0")
    build = subprocess.run(
        [cc, *cflags, "android/tests/test_power.c", *objs, "-o", exe,
         "-Wl,--wrap=machine_init_with_image_request", "-lpthread", "-lm"],
        cwd=ROOT, capture_output=True, text=True)
    if build.returncode:
        fail(f"Android power test link failed:\n{build.stderr[-1500:]}")
        return
    log = os.path.join(tmp, "power.log")
    env = dict(PATH=os.environ["PATH"], HOME=tmp, TMPDIR=tmp,
               SIM_OUT=os.path.join(tmp, "power.sim"),
               RTC_SYSTEM_TIME="1", RTC_SYSTEM_TIME_SECONDS="45296")
    run = subprocess.run(["tools/cap.sh", "-m", "2", log, "--", exe, fixture],
                         cwd=ROOT, env=env, timeout=45)
    if run.returncode:
        with open(log, errors="replace") as stream:
            fail(f"Android power test failed:\n{stream.read()[-800:]}")
    else:
        print("check 4 (Android power): manual wake, replay, RTC and battery passed")


def main():
    do_build = "--no-build" not in sys.argv[1:]

    shared = parse_make_vars(SHARED_MK, set(WHOLE_VARS))
    gsm = parse_make_vars(GSM_MK, set(WHOLE_VARS))
    manifest = {**shared, **gsm}
    missing_vars = [v for v in WHOLE_VARS if v not in manifest]
    if missing_vars:
        fail(f"could not parse manifest vars: {missing_vars}")
        manifest = {v: manifest.get(v, []) for v in WHOLE_VARS}

    expected = set()
    for v in WHOLE_VARS:
        expected.update(manifest[v])
    expected.update(ANDROID_EXTRA)
    expected.difference_update(ANDROID_EXCLUDED)

    cmake_refs, cmake_local = parse_cmake_list(CMAKE)
    cmake_set = set(cmake_refs)
    dupes = sorted({p for p in cmake_refs if cmake_refs.count(p) > 1})
    if dupes:
        fail(f"CMakeLists.txt contains duplicate source entries: {dupes}")

    # --- check 1: no stale relocation residue, everything exists ---
    stale = sorted(p for p in cmake_set if p.startswith("src/mad2/"))
    if stale:
        fail(f"stale src/mad2/ paths in CMakeLists.txt: {stale}")
    gone = sorted(p for p in expected if not os.path.isfile(os.path.join(ROOT, p)))
    if gone:
        fail(f"manifest sources missing from tree: {gone}")
    gone_local = [f for f in ANDROID_LOCAL + ANDROID_JNI_ONLY
                  if not os.path.isfile(os.path.join(ROOT, "android/app/src/main/cpp", f))]
    if gone_local:
        fail(f"Android-local sources missing: {gone_local}")
    mgba_dir = os.path.join(ROOT, "third_party/mgba-arm/src/arm")
    mgba_srcs = sorted(f for f in os.listdir(mgba_dir) if f.endswith(".c")) \
        if os.path.isdir(mgba_dir) else []
    if not mgba_srcs:
        fail("vendored mgba ARM core has no sources (glob would be empty)")
    print(f"check 1 (existence): {len(expected)} manifest sources + "
          f"{len(ANDROID_LOCAL) + len(ANDROID_JNI_ONLY)} Android-local TUs + "
          f"{len(mgba_srcs)} mgba TUs present, "
          f"no src/mad2/ residue" if not stale and not gone and not gone_local
          else "check 1 (existence): FAILED")

    # --- check 2: CMake list == manifest 3410-HLE subset (drift either way) ---
    missing = sorted(expected - cmake_set)
    extra = sorted(cmake_set - expected)
    if missing:
        fail(f"CMakeLists.txt missing manifest sources: {missing}")
    if extra:
        fail(f"CMakeLists.txt lists sources outside mk/components manifests: {extra}")
    excluded_present = sorted(set(ANDROID_EXCLUDED) & cmake_set)
    if excluded_present:
        fail(f"deliberately-excluded sources present in CMakeLists.txt: {excluded_present}")
    missing_local = sorted(set(ANDROID_LOCAL + ANDROID_JNI_ONLY) - set(cmake_local))
    if missing_local:
        fail(f"Android-local TUs missing from add_library: {missing_local}")
    print(f"check 2 (drift): CMake lists {len(cmake_set)} manifest sources + "
          f"{len(cmake_local)} local TUs; "
          f"{'IN SYNC with mk/components' if not missing and not extra and not excluded_present and not missing_local else 'FAILED'}")

    # --- check 3: host compile + link smoke ---
    if do_build:
        cc = os.environ.get("CC", "cc")
        if not shutil.which(cc):
            fail(f"C compiler '{cc}' not found")
        else:
            tmp = tempfile.mkdtemp(prefix="android-closure-")
            objs = []
            cflags = ["-std=gnu11", "-O1", "-Wall",
                      "-Isrc", "-Itools", "-Ithird_party/mgba-arm/include",
                      "-Iandroid/app/src/main/cpp",
                      "-DDCT3_MODEL_3410_ONLY", "-DDCT3_HLE_ONLY", "-DC54X_DIAGNOSTIC_BUILD=0"]
            n_ok = 0
            host_srcs = (sorted(expected)
                         + [os.path.join("third_party/mgba-arm/src/arm", f)
                            for f in mgba_srcs]
                         + [os.path.join("android/app/src/main/cpp", f)
                            for f in ANDROID_LOCAL])
            # NOTE: dct3_jni.c is NDK-only (jni.h); the NDK build checks it.
            for src in host_srcs:
                obj = os.path.join(tmp, src.replace("/", "_") + ".o")
                cmd = [cc] + cflags + ["-c", os.path.join(ROOT, src), "-o", obj]
                r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
                if r.returncode != 0:
                    fail(f"host compile failed for {src}:\n{r.stderr[-3000:]}")
                else:
                    objs.append(obj)
                    n_ok += 1
            if objs:
                stub = os.path.join(tmp, "stub_main.c")
                open(stub, "w").write(
                    'int dct3and_boot(const char *p);\n'
                    'int main(void) { return dct3and_boot("/nonexistent") == -1 ? 0 : 1; }\n')
                stub_o = os.path.join(tmp, "stub_main.o")
                r = subprocess.run([cc, "-c", stub, "-o", stub_o],
                                   capture_output=True, text=True)
                if r.returncode != 0:
                    fail(f"stub compile failed:\n{r.stderr[-1000:]}")
                else:
                    exe = os.path.join(tmp, "android_closure_smoke")
                    r = subprocess.run(
                        [cc] + objs + [stub_o, "-o", exe, "-lpthread", "-lm"],
                        cwd=ROOT, capture_output=True, text=True)
                    if r.returncode != 0:
                        fail(f"host link failed:\n{r.stderr[-3000:]}")
                    else:
                        print(f"check 3 (host compile+link): {n_ok} TUs compiled, "
                              f"linked OK -> {exe}")
                        rr = subprocess.run([exe], capture_output=True, text=True)
                        if rr.returncode != 0:
                            fail(f"smoke binary returned {rr.returncode} "
                                 f"(expected 0 = clean -1 path)")
                        else:
                            print("check 3 (smoke run): stub boot with bad path "
                                  "returns -1 as expected")
            if n_ok == len(host_srcs):
                check_power(cc, cflags, objs, tmp)
            shutil.rmtree(tmp, ignore_errors=True)
    else:
        print("check 3 (host compile+link): SKIPPED (--no-build)")

    # --- NDK status (informational; pending is not a failure) ---
    ndk = (os.environ.get("ANDROID_NDK_HOME")
           or os.environ.get("ANDROID_NDK_ROOT")
           or (shutil.which("ndk-build") and "<ndk-build on PATH>")
           or None)
    if ndk and os.path.isdir(str(ndk)):
        print(f"NDK validation: AVAILABLE at {ndk} (NDK build not run by this script)")
    else:
        print("NDK validation: PENDING (no NDK in this environment; "
              "run the Gradle build on a machine with the NDK to complete it)")

    if failures:
        print(f"\n{len(failures)} FAILURE(S)")
        return 1
    print("\nALL CHECKS PASS (NDK validation pending — see above)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
