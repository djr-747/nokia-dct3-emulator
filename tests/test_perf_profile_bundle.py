"""Canonical counts stay distinct and reject incompatible or corrupt imports."""
from pathlib import Path
import gzip,hashlib,io,json,sys,tarfile,tempfile,unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/perf'))
import profile_bundle as bundle

class BundleTests(unittest.TestCase):
    def test_execution_audit_ignores_nonzero_summary_and_time_profiler(self):
        path=bundle.consumed_profile(self.objects,self.profiles,self.names[0])
        sample=("fixture:data:magic `gcda':version `B52*'\n"
                "fixture:OBJECT_SUMMARY runs=3, sum_max=999\n"
                "fixture:COUNTERS arcs 2 counts\nfixture: 0: 0 0\n"
                "fixture:COUNTERS time_profiler 1 counts\nfixture: 0: 999\n")
        for arc,expected in (('0 0',False),('0 123',True)):
            result=bundle.subprocess.CompletedProcess([],0,
                stdout=sample.replace('0 0',arc),stderr='')
            with patch.object(bundle.subprocess,'run',return_value=result):
                self.assertEqual(bundle.has_executed_arcs(path,'gcov-dump-fixture'),expected)

    def test_execution_audit_rejects_gcov_version_warnings(self):
        path=bundle.consumed_profile(self.objects,self.profiles,self.names[0])
        result=bundle.subprocess.CompletedProcess([],0,stdout="`gcda'\n",stderr='version mismatch')
        with patch.object(bundle.subprocess,'run',return_value=result),self.assertRaises(ValueError):
            bundle.has_executed_arcs(path,'gcov-dump-fixture')

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name); self.objects=self.root/'producer/objects'; self.profiles=self.root/'producer/profiles'
        self.settings=dict(inputs={'src/hot.c':'source-sha'},compiler={'version':'15.2.0','target':'x86_64-linux-gnu','description':'fixture'},
                           build={'lean':True,'flags':'-O2 -flto'},qualification={'network':{'mo':1.1,'mt':1.1}})
        self.names=(*bundle.HOT_OBJECTS,'src/models/3310/profile.o','src/models/5110/profile.o')
        for index,name in enumerate(self.names):
            obj=self.objects/name; obj.parent.mkdir(parents=True,exist_ok=True); obj.write_bytes(b'object-fixture')
            profile=bundle.consumed_profile(self.objects,self.profiles,name)
            profile.parent.mkdir(parents=True,exist_ok=True); profile.write_bytes(b'adcg-fixture'+bytes([index]))
        self.archive=self.root/'counts.tar.gz'

    def write(self):
        return bundle.write_bundle(self.archive,self.objects,self.profiles,**self.settings)

    def restore(self,**changes):
        settings={key:self.settings[key] for key in ('inputs','compiler','build')}; settings.update(changes)
        return bundle.restore_bundle(self.archive,self.root/'consumer-other-root/objects',self.root/'restored',**settings)

    def rewrite(self,mutate):
        with tarfile.open(self.archive,'r:gz') as archive:
            members=[(m.name,archive.extractfile(m).read()) for m in archive]
        members=mutate(members)
        with tarfile.open(self.archive,'w:gz') as archive:
            for name,data in members:
                item=tarfile.TarInfo(name); item.size=len(data); archive.addfile(item,io.BytesIO(data))

    def test_canonical_cross_root_mapping_and_duplicate_basenames(self):
        manifest=self.write(); self.restore()
        for name in self.names:
            source=bundle.consumed_profile(self.objects,self.profiles,name)
            target=bundle.consumed_profile(self.root/'consumer-other-root/objects',self.root/'restored',name)
            self.assertEqual(source.name,target.name)
            self.assertEqual(source.parent,self.profiles)
            self.assertEqual(target.read_bytes(),source.read_bytes())
        self.assertEqual(bundle.consumed_profile(self.objects,self.profiles,'src/models/3310/profile.o').name,
                         'src#models#3310#profile.gcda')
        self.assertNotEqual(manifest['profiles']['src/models/3310/profile.o']['sha256'],manifest['profiles']['src/models/5110/profile.o']['sha256'])

    def test_path_sensitive_legacy_counts_are_not_imported(self):
        self.write()
        def legacy(members):
            result=[]
            for name,raw in members:
                if name=='manifest.json':
                    manifest=json.loads(raw)
                    manifest.update(schema=1,format='gcc-absolute-object-counts')
                    raw=json.dumps(manifest).encode()
                result.append((name,raw))
            return result
        self.rewrite(legacy)
        with self.assertRaisesRegex(ValueError,'unsupported profile schema'): self.restore()
        self.assertFalse((self.root/'restored').exists())

    def test_reproducible_archive_ignores_source_counts_mtime(self):
        self.write(); first=self.archive.read_bytes(); self.write(); self.assertEqual(first,self.archive.read_bytes())

    def test_every_integrity_and_compatibility_input_is_required(self):
        self.write()
        for change in ({'inputs':{}},{'compiler':{'version':'13.3.0','target':'x86_64-linux-gnu'}},
                       {'compiler':{'version':'15.2.0','target':'aarch64-linux-gnu'}},{'build':{'lean':False}}):
            with self.assertRaises(ValueError): self.restore(**change)
            self.assertFalse((self.root/'restored').exists())

    def test_restore_refuses_existing_graph(self):
        self.write(); (self.root/'restored').mkdir()
        with self.assertRaises(FileExistsError): self.restore()

    def test_missing_hot_profile_never_exports(self):
        bundle.consumed_profile(self.objects,self.profiles,bundle.HOT_OBJECTS[0]).unlink()
        with self.assertRaisesRegex(ValueError,'hot profile missing'): self.write()

    def test_corruption_duplicate_unlisted_or_unsafe_payload_never_imports(self):
        changes=(lambda m:m+[m[0]], lambda m:m+[('../outside',b'bad')],
                 lambda m:m+[('unlisted',b'bad')],
                 lambda m:[(name,data+b'corrupt' if name.startswith('counts/') else data) for name,data in m])
        for change in changes:
            self.write(); self.rewrite(change)
            with self.assertRaises(ValueError): self.restore()
            self.assertFalse((self.root/'restored').exists())

    def test_canonical_object_names(self):
        for name in ('/abs.o','../up.o','a/../up.o','./x.o','a//x.o','a\\x.o','wrong.gcda','',
                     'a b.o','a\nb.o','$(shell bad).o','a%b.o','a:b.o',None,42):
            with self.assertRaises(ValueError): bundle.relative_object(name)

    def test_missing_compiler_identity_is_not_compatible(self):
        for saved,current in (({},{}),([],{}),({'version':'15.2.0'}, {'version':'15.2.0'}),
                              ({'version':'','target':'x'}, {'version':'','target':'x'})):
            self.assertFalse(bundle.compatible(saved,current))

    def test_gcc_probe_rejects_clang_even_when_gnuc_is_defined(self):
        with patch.object(bundle.subprocess,'check_output',return_value='#define __GNUC__ 4\n#define __clang__ 1\n'):
            with self.assertRaisesRegex(ValueError,'GCC compiler'): bundle.compiler_info('cc')

    def test_frozen_archive_is_independent_of_later_source_changes(self):
        expected=self.write()
        frozen=self.root/'frozen.tar.gz'
        self.assertEqual(bundle.freeze_bundle(self.archive,frozen),expected)
        self.archive.write_bytes(b'changed during consumer build')
        self.assertEqual(bundle.read_bundle(frozen)[0],expected)
        with self.assertRaises(FileExistsError): bundle.freeze_bundle(frozen,frozen)

    def test_freeze_and_json_metadata_are_bounded_and_finite(self):
        self.write()
        with patch.object(bundle,'MAX_ARCHIVE_BYTES',16):
            with self.assertRaisesRegex(ValueError,'archive size'):
                bundle.freeze_bundle(self.archive,self.root/'rejected.tar.gz')
        self.assertFalse((self.root/'rejected.tar.gz').exists())
        self.settings['qualification']['bad']=float('nan')
        with self.assertRaises(ValueError): self.write()

    def test_export_binds_the_exact_qualified_counts_before_publication(self):
        manifest=self.write()
        hashes={name:record['sha256'] for name,record in manifest['profiles'].items()}
        changed=bundle.consumed_profile(self.objects,self.profiles,self.names[0])
        changed.write_bytes(b'different-adcg-counts')
        original=self.archive.read_bytes()
        with self.assertRaisesRegex(ValueError,'counts changed'):
            bundle.write_bundle(self.archive,self.objects,self.profiles,
                                expected_profiles=hashes,**self.settings)
        self.assertEqual(self.archive.read_bytes(),original)

    def test_oversized_container_is_rejected_before_decompression_or_receipt_hash(self):
        self.write()
        # Exercise the same boundary without a >128MB sparse file: cap.sh's
        # inherited RLIMIT_FSIZE also applies to fixtures in a bounded run.
        with patch.object(bundle,'MAX_ARCHIVE_BYTES',self.archive.stat().st_size-1), \
             patch.object(bundle.tarfile,'open',side_effect=AssertionError('oversized archive decompressed')), \
             patch.object(bundle,'digest',side_effect=AssertionError('oversized archive hashed')):
            with self.assertRaisesRegex(ValueError,'archive size'):
                self.restore()
        self.assertFalse((self.root/'restored').exists())

if __name__=='__main__': unittest.main()
