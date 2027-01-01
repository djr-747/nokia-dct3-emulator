#!/usr/bin/env python3
"""Build and check the documented firmware-free native release surface.

Run inside tools/safe_run.sh on the development host. Full device/firmware
tests and native call/SMS qualification are separate, required release evidence;
this command never claims to run them without their user-supplied images.
"""
import argparse
import os
from pathlib import Path
import platform
import shutil
import subprocess

from check_public_release import check_empty_firmware_layout

ROOT = Path(__file__).resolve().parents[1]
# These source checks run before every handset registration test. Exercise
# them after the export transforms, even without user-supplied firmware.
SOURCE_CHECKS = (
    'check_fw_addresses.py', 'check_bridge_header_hygiene.py',
    'guards/check_private_observations.py', 'guards/check_tx_provenance.py',
    'check_source_size.py',
)
UNITS = (
    'dsp_domain_worker', 'gsm_link_wire', 'gsm_link_agent',
    '6090_mbus', '6090_lcd', 'boot_trace_config', 'v110', 'fax_page', 'fax_bcs', 'gsm_ss',
)
PYTHON_CHECKS = (
    'test_link_acceptance_config.py', 'test_generated_audio.py',
    'test_take_to_fr.py', 'test_6090_prepare.py',
    'test_quic_address_format.py', 'test_gui_pgo_selection.py',
    'test_link_sms_acceptance.py', 'test_link_sms_voice_recovery.py',
)


def python_check_environment(env):
    # ctypes on Apple Silicon does not search Homebrew's library directory.
    # Use only the installed codec's prefix in the isolated Python processes.
    if platform.system() == 'Darwin' and shutil.which('brew'):
        prefix = subprocess.check_output(['brew', '--prefix', 'libgsm'], text=True).strip()
        lib = Path(prefix) / 'lib'
        if lib.is_absolute() and (lib / 'libgsm.dylib').is_file():
            return {**env, 'DYLD_FALLBACK_LIBRARY_PATH': str(lib)}
    return env


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--make', default='gmake' if platform.system() == 'Darwin' else 'make')
    args = parser.parse_args()
    if (ROOT/'flash').exists() or (ROOT/'flash').is_symlink():
        parser.error('remove the flash directory before running the firmware-free check')
    try:
        check_empty_firmware_layout(ROOT)
    except ValueError as error:
        parser.error(str(error))
    for check in SOURCE_CHECKS:
        subprocess.run(['python3', ROOT/'tools'/check], cwd=ROOT, check=True)
    targets = ['gui', 'build/dct3_link_peer', 'build/dct3_link_sms_peer', 'build/sim_card',
               *('build/dct3_test_'+unit for unit in UNITS)]
    subprocess.run([args.make, '-j2', *targets], cwd=ROOT, check=True)
    # Runtime checks must not inherit diagnostic/mutation settings or user
    # firmware overrides from a shell or systemd service manager.
    env = {key: os.environ[key] for key in ('HOME', 'PATH', 'LANG', 'TMPDIR') if key in os.environ}
    for unit in UNITS:
        subprocess.run([ROOT/'build'/('dct3_test_'+unit)], cwd=ROOT, env=env, check=True)
    env = python_check_environment(env)
    for check in PYTHON_CHECKS:
        subprocess.run(['python3', ROOT/'tests'/check], cwd=ROOT, env=env, check=True)
    print('Native firmware-free release checks passed; handset boot/call/SMS qualification is separate.')


if __name__ == '__main__':
    main()
