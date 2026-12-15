"""Real-GCC path/consumption proof; tiny synthetic TUs, no emulator speed claim.

Run under tools/safe_run.sh in a fresh disk-backed output directory.
"""
import argparse,hashlib,json,os,pathlib,subprocess,sys
ROOT=pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parent))
import profile_bundle as bundle

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=pathlib.Path,required=True)
    args=parser.parse_args()
    work=args.out.resolve(); work.mkdir(mode=0o700)
    names=(*bundle.HOT_OBJECTS,'src/models/3310/profile.o','src/models/5110/profile.o','main.o')
    sources={}
    prototypes=[]; calls=[]
    for i,name in enumerate(names[:-1]):
        fn='unit_'+str(i); prototypes.append('int '+fn+'(int);'); calls.append('sum+='+fn+'(j);')
        sources[str(pathlib.PurePosixPath(name).with_suffix('.c'))]=(
            'static __attribute__((noinline,noclone)) int local(int x){volatile int v=x;return v%%3?v+%d:v-%d;}\nint %s(int x){return local(x);}\n'%(i,i,fn)).encode()
    sources['main.c']=('#include <stdio.h>\n'+'\n'.join(prototypes)+
        '\nint main(void){int sum=0;for(int j=0;j<1000;j++){'+''.join(calls)+'}printf("%d\\n",sum);return 0;}\n').encode()
    for rootname in ('producer','different-checkout'):
        source_root=work/rootname
        for name,raw in sources.items():
            path=source_root/name; path.parent.mkdir(parents=True,exist_ok=True); path.write_bytes(raw)
    a=work/'producer'; b=work/'different-checkout'; common=['-O2','-flto','-fprofile-update=atomic']
    inputs={name:hashlib.sha256(data).hexdigest() for name,data in sources.items()}
    settings={'inputs':inputs,'compiler':bundle.compiler_info('cc'),
              'build':{'common_flags':common,'profile_identity':bundle.PROFILE_IDENTITY},
              'qualification':{'kind':'synthetic-path-consumption-fixture','native_realtime_qualified':False}}
    def identity(root,name):
        return ['-dumpdir','','-dumpbase',str(pathlib.PurePosixPath(name).with_suffix('')),
                '-fprofile-prefix-path='+str(root)]
    def compile(source_root,mode,profiles):
        profile_flag=('-fprofile-generate=' if mode=='generate' else '-fprofile-use=')+str(profiles)
        warnings=[] if mode=='generate' else ['-Werror=missing-profile','-Werror=coverage-mismatch']
        for name in names:
            obj=source_root/'objects'/name; obj.parent.mkdir(parents=True,exist_ok=True)
            src=str(pathlib.PurePosixPath(name).with_suffix('.c'))
            subprocess.run(['cc',*common,profile_flag,*warnings,*identity(source_root,name),
                            '-c',src,'-o',str(obj)],cwd=source_root,check=True,timeout=30)
        binary=source_root/('program-'+mode)
        subprocess.run(['cc',*common,profile_flag,*warnings,*[str(source_root/'objects'/name) for name in names],'-o',str(binary)],cwd=source_root,check=True,timeout=30)
        return binary
    profiles_a=work/'producer-counts'
    generated=compile(a,'generate',profiles_a)
    expected=subprocess.check_output([generated],cwd=a,timeout=10)
    archive=work/'synthetic-counts.tar.gz'
    manifest=bundle.write_bundle(archive,a/'objects',profiles_a,**settings)
    profiles_b=work/'consumer-counts'
    bundle.restore_bundle(archive,b/'objects',profiles_b,**{key:settings[key] for key in ('inputs','compiler','build')})
    optimized=compile(b,'use',profiles_b)
    actual=subprocess.check_output([optimized],cwd=b,timeout=10)
    assert expected==actual
    # A third root with no imported counts must fail under the same flags.
    missing=subprocess.run(['cc',*common,'-fprofile-use='+str(work/'absent'),'-Werror=missing-profile',
        *identity(b,'src/models/3310/profile.o'),'-c','src/models/3310/profile.c',
        '-o',str(b/'objects/missing.o')],cwd=b,capture_output=True,text=True,timeout=30)
    assert missing.returncode and 'missing-profile' in missing.stderr
    # Existing counts with a different CFG must also fail, not silently fall
    # back to an untrained build. Keep the exact restored object lookup path.
    changed=b/'src/models/3310/profile.c'; original=changed.read_bytes()
    index=names.index('src/models/3310/profile.o')
    changed.write_text('int unit_%d(int x){if(x%%7)return x+1;if(x%%11)return x-3;return x*x;}\n'%index)
    try:
        mismatch=subprocess.run(['cc',*common,'-fprofile-use='+str(profiles_b),
            '-Werror=missing-profile','-Werror=coverage-mismatch',*identity(b,'src/models/3310/profile.o'),
            '-c','src/models/3310/profile.c',
            '-o',str(b/'objects/src/models/3310/profile.o')],cwd=b,capture_output=True,text=True,timeout=30)
        assert mismatch.returncode and 'coverage-mismatch' in mismatch.stderr
    finally: changed.write_bytes(original)
    report={'passed':True,'compiler':settings['compiler'],'profiles':len(manifest['profiles']),
            'different_absolute_roots':True,'duplicate_profile_c_basenames':True,'missing_counts_fail_closed':True,
            'cfg_mismatch_fails_closed':True,
            'static_function_counts_preserved':True,
            'qualification':'real GCC synthetic profile consumption only; no native throughput claim'}
    (work/'report.json').write_text(json.dumps(report,indent=2)+'\n'); print(json.dumps(report,indent=2))

if __name__=='__main__': main()
