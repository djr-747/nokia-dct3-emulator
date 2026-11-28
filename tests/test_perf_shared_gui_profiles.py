"""Shared counts require the same source, build and measured count identity."""
import copy
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/perf'))
import profile_bundle
import shared_gui_profiles as shared
from test_perf_pgo_qualification import valid

def fixture():
    inputs={'Makefile':'rules','src/hot.c':'source',
            'build/sysroot-openssl/usr/include/openssl/ssl.h':'header',
            'build/sysroot-openssl/usr/lib/x86_64-linux-gnu/libcrypto.so.3':'library'}
    compiler={'version':'15.2.0','target':'x86_64-linux-gnu','description':'fixture'}
    build={'sources':[name[:-2]+'.c' for name in profile_bundle.HOT_OBJECTS],
           'variant':'lean','cflags':['-O2','-flto'], 'dsp_flags':['-O3'],'libs':['-lcrypto'],
           'bridge_tick_flags':['-fno-reorder-blocks-and-partition'],
           'profile_identity':profile_bundle.PROFILE_IDENTITY}
    profiles={name:{'sha256':str(i)*64} for i,name in enumerate(profile_bundle.HOT_OBJECTS)}
    proof=dict(valid(),inputs=copy.deepcopy(inputs),profile_compiler=copy.deepcopy(compiler),
               profile_build=copy.deepcopy(build),
               profile_sha256={name:value['sha256'] for name,value in profiles.items()})
    manifest=dict(inputs=inputs,compiler=compiler,build=build,profiles=profiles,qualification=proof)
    return manifest,dict(inputs=copy.deepcopy(inputs),compiler=copy.deepcopy(compiler),build=copy.deepcopy(build))

class SharedProfileTests(unittest.TestCase):
    def test_qualified_identity_and_sdk_materialization(self):
        manifest,current=fixture()
        shared.validate_origin(manifest,**current)
        current['inputs']={name:value for name,value in current['inputs'].items() if not name.startswith('build/')}
        shared.validate_origin(manifest,sdk_ready=False,**current)
        with self.assertRaisesRegex(ValueError,'source/build inputs'):
            shared.validate_origin(manifest,**current)

    def test_source_compiler_flags_and_sdk_drift_reject(self):
        for change in ('source','compiler','flags','sdk','new-source','identity','tick-flags'):
            manifest,current=fixture()
            if change=='source': current['inputs']['src/hot.c']='changed'
            if change=='compiler': current['compiler']['version']='13.3.0'
            if change=='flags': current['build']['dsp_flags']=[]
            if change=='sdk': current['inputs']['build/sysroot-openssl/usr/include/openssl/ssl.h']='other'
            if change=='new-source': current['inputs']['src/added.h']='new'
            if change=='identity': current['build']['profile_identity']='absolute-path-sensitive'
            if change=='tick-flags': current['build']['bridge_tick_flags']=[]
            with self.subTest(change=change),self.assertRaises(ValueError):
                shared.validate_origin(manifest,**current)

    def test_measured_proof_cannot_be_reused_for_different_counts_or_build(self):
        for change in ('counts','proof-counts','proof-source','proof-compiler','proof-flags','network'):
            manifest,current=fixture();proof=manifest['qualification']
            if change=='counts': manifest['profiles'][profile_bundle.HOT_OBJECTS[0]]['sha256']='f'*64
            if change=='proof-counts': proof['profile_sha256']={}
            if change=='proof-source': proof['inputs']={}
            if change=='proof-compiler': proof['profile_compiler']={}
            if change=='proof-flags': proof['profile_build']={}
            if change=='network': proof['network']={'skipped':'compiled out'}
            with self.subTest(change=change),self.assertRaises(ValueError):
                shared.validate_origin(manifest,**current)

    def test_every_imported_object_must_exist_in_the_real_build(self):
        manifest,current=fixture()
        manifest['profiles']['src/not-built.o']={'sha256':'f'*64}
        with self.assertRaisesRegex(ValueError,'build inventory'):
            shared.validate_origin(manifest,**current)
        manifest,current=fixture()
        manifest['profiles'].pop(profile_bundle.HOT_OBJECTS[0])
        with self.assertRaisesRegex(ValueError,'build inventory'):
            shared.validate_origin(manifest,**current)

    def test_make_config_preserves_structured_flags_without_shell_interpretation(self):
        env=dict(PGO_CONFIG_CC='ccache gcc-15',PGO_CONFIG_VARIANT='lean',
                 PGO_CONFIG_CFLAGS='-O2 -flto -DNAME="two words"',
                 PGO_CONFIG_LIBS="-lcrypto -Wl,-rpath,'$ORIGIN/sysroot-openssl'",
                 PGO_CONFIG_SOURCES='src/a.c src/b.c',
                 PGO_CONFIG_DSP_FLAGS='-O3 -fno-reorder-blocks-and-partition',
                 PGO_CONFIG_TICK_FLAGS='-fno-reorder-blocks-and-partition',
                 PGO_CONFIG_IDENTITY=profile_bundle.PROFILE_IDENTITY)
        with patch.dict(os.environ,env): result=shared.make_config()
        self.assertEqual(result['cflags'],['-O2','-flto','-DNAME=two words'])
        self.assertEqual(result['libs'][-1],'-Wl,-rpath,$ORIGIN/sysroot-openssl')
        self.assertEqual(result['compiler_command'],'ccache gcc-15')
        self.assertEqual(result['profile_identity'],profile_bundle.PROFILE_IDENTITY)
        self.assertEqual(result['bridge_tick_flags'],['-fno-reorder-blocks-and-partition'])

if __name__=='__main__': unittest.main()
