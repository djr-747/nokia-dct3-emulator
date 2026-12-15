"""GCC counts compiled with a root-independent auxiliary identity.

Counts are indexed by relative object identity, not flattened basenames.
Real compiler consumption is additionally checked by the consumer build.
"""
from __future__ import annotations
import hashlib
import gzip
import io
import json
import os
import re
from pathlib import Path, PurePosixPath
import shlex
import subprocess
import tarfile
import tempfile

SCHEMA=2
FORMAT='gcc-relative-aux-counts'
PROFILE_IDENTITY='canonical-relative-aux-v1'
MAX_FILES=5000
MAX_FILE_BYTES=32*1024*1024
MAX_TOTAL_BYTES=128*1024*1024
MAX_ARCHIVE_BYTES=MAX_TOTAL_BYTES+2*1024*1024
NETWORK_OBJECTS=('src/net/gsm_link_worker.o','src/net/gsm_link_agent.o',
                 'src/net/gsm_link_sms_client.o','src/gsm/bts/gsm_link_endpoint.o')
HOT_OBJECTS=(
    'src/lib/c54/run.o','src/dsp/c54x/chips/baseband/mad2_dsp.o',
    'src/dsp/c54x/dsp54_device.o',
    'src/dsp/c54x/dsp54_bridge_tick.o',
    'src/core/dct3_core.o','src/gsm/radio/gsm_radio_tx_receive.o',
    'src/gsm/radio/gsm_radio_tch_fill.o','src/gsm/bts/gsm_bts.o',
    'src/machine/scheduler.o','src/harness/scenarios/gsm_live_peer.o',
    'src/harness/scenarios/gsm_mo_call_adapter.o',
    'src/harness/scenarios/gsm_call_adapter.o')

def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()

def has_executed_arcs(path: Path, gcov_dump: str) -> bool:
    """Require executed edges, not merely a written zero-count TU or summary."""
    if not 12<=path.stat().st_size<=MAX_FILE_BYTES:
        raise ValueError('invalid network count size')
    result=subprocess.run([gcov_dump,'-l',str(path)],capture_output=True,text=True,
                          timeout=30,check=True)
    if result.stderr or len(result.stdout)>8*1024*1024 or "`gcda'" not in result.stdout:
        raise ValueError('GCC could not read the network counts cleanly')
    arcs=False
    for line in result.stdout.splitlines():
        if 'COUNTERS ' in line:
            arcs='COUNTERS arcs ' in line
        elif arcs:
            values=re.search(r':\s+\d+:\s+([0-9 ]+)\s*$',line)
            if values and any(int(value)>0 for value in values[1].split()):
                return True
    return False

def compiler_info(cc: str='cc') -> dict:
    argv=shlex.split(cc)
    def output(*args):
        return subprocess.check_output([*argv,*args],text=True,timeout=10).strip()
    macros=output('-dM','-E','-x','c',os.devnull)
    if not re.search(r'^#define __GNUC__ [0-9]+$',macros,re.M) or '__clang__' in macros:
        raise ValueError('shared GCC profiles require a GCC compiler')
    return {'version':output('-dumpfullversion'),'target':output('-dumpmachine'),
            'description':output('--version').splitlines()[0]}

def relative_object(name: str) -> PurePosixPath:
    if not isinstance(name,str):
        raise ValueError('noncanonical object path')
    p=PurePosixPath(name)
    if (not re.fullmatch(r'[A-Za-z0-9_./+-]+',name) or
        p.is_absolute() or '..' in p.parts or '.' in p.parts or
        p.suffix!='.o' or str(p)!=name or '\\' in name):
        raise ValueError('noncanonical object path')
    return p

def consumed_profile(obj_root: Path,profile_root: Path,relative: str) -> Path:
    # The GUI recipe uses -dumpdir '' -dumpbase <relative object stem>.
    # GCC also hashes that auxiliary name into static-function profile IDs:
    # relocating only the gcda filename cannot make legacy counts portable.
    p=relative_object(relative)
    return Path(os.path.abspath(profile_root))/str(p.with_suffix('.gcda')).replace('/','#')

def compatible(saved: dict,current: dict) -> bool:
    return (isinstance(saved,dict) and isinstance(current,dict) and
            all(isinstance(saved.get(k),str) and bool(saved[k]) and
                saved[k]==current.get(k) for k in ('version','target')))

def freeze_bundle(source: Path,destination: Path) -> dict:
    """Pin one bounded archive for compatibility checks, restore and receipt."""
    with source.open('rb') as stream:
        raw=stream.read(MAX_ARCHIVE_BYTES+1)
    if not 1<=len(raw)<=MAX_ARCHIVE_BYTES:
        raise ValueError('profile archive size exceeds budget')
    with destination.open('xb') as stream:
        stream.write(raw)
    destination.chmod(0o400)
    manifest,_=read_bundle(destination)
    return manifest

def write_bundle(destination: Path,obj_root: Path,profile_root: Path,*,
                 inputs: dict,compiler: dict,build: dict,qualification: dict,
                 expected_profiles: dict|None=None) -> dict:
    objects=sorted(obj_root.rglob('*.o'))
    if not objects: raise ValueError('missing instrumented object graph')
    files={}
    payload={}
    total=0
    for obj in objects:
        relative=str(obj.relative_to(obj_root))
        path=consumed_profile(obj_root,profile_root,relative)
        if not path.is_file(): continue
        size=path.stat().st_size
        if not 12<=size<=MAX_FILE_BYTES: raise ValueError('invalid profile size')
        raw=path.read_bytes()
        total+=len(raw)
        if total>MAX_TOTAL_BYTES or len(files)>=MAX_FILES: raise ValueError('profile bundle too large')
        member='counts/'+str(relative_object(relative).with_suffix('.gcda'))
        files[relative]={'member':member,'sha256':digest(raw),'size':len(raw)}
        payload[member]=raw
    if any(name not in files for name in HOT_OBJECTS):
        raise ValueError('required hot profile missing')
    if expected_profiles is not None and expected_profiles!={name:record['sha256'] for name,record in files.items()}:
        raise ValueError('counts changed since the qualified profile-use build')
    manifest={'schema':SCHEMA,'format':FORMAT,
              'compiler':compiler,'inputs':inputs,'build':build,
              'qualification':qualification,'profiles':files}
    payload['manifest.json']=(json.dumps(manifest,sort_keys=True,indent=2,allow_nan=False)+'\n').encode()
    destination.parent.mkdir(parents=True,exist_ok=True)
    temporary=None
    try:
        with tempfile.NamedTemporaryFile(dir=destination.parent,delete=False) as f:
            temporary=Path(f.name)
        with temporary.open('wb') as stream:
            with gzip.GzipFile(fileobj=stream,mode='wb',filename='',mtime=0) as compressed:
                with tarfile.open(fileobj=compressed,mode='w') as archive:
                    for name,raw in sorted(payload.items()):
                        info=tarfile.TarInfo(name)
                        info.size=len(raw); info.mode=0o644; info.mtime=0
                        archive.addfile(info,io.BytesIO(raw))
            stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary,destination)
        directory=os.open(destination.parent,os.O_RDONLY|os.O_DIRECTORY)
        try: os.fsync(directory)
        finally: os.close(directory)
    finally:
        if temporary is not None: temporary.unlink(missing_ok=True)
    return manifest

def read_bundle(archive_path: Path) -> tuple[dict,dict[str,bytes]]:
    if not 1<=archive_path.stat().st_size<=MAX_ARCHIVE_BYTES:
        raise ValueError('profile archive size exceeds budget')
    entries={}
    total=0
    with tarfile.open(archive_path,'r:gz') as archive:
        for member in archive:
            p=PurePosixPath(member.name)
            if (not member.isfile() or p.is_absolute() or '..' in p.parts or
                str(p)!=member.name or '\\' in member.name or member.name in entries or
                member.size>MAX_FILE_BYTES or member.size<0 or len(entries)>MAX_FILES):
                raise ValueError('unsafe or duplicate archive member')
            total+=member.size
            if total>MAX_TOTAL_BYTES: raise ValueError('profile bundle too large')
            stream=archive.extractfile(member)
            if stream is None: raise ValueError('missing profile data')
            entries[member.name]=stream.read(member.size+1)
            if len(entries[member.name])!=member.size: raise ValueError('truncated profile data')
    try:
        manifest=json.loads(entries.pop('manifest.json'),parse_constant=lambda value: (_ for _ in ()).throw(ValueError('nonfinite profile metadata')))
        if manifest['schema']!=SCHEMA or manifest['format']!=FORMAT:
            raise ValueError('unsupported profile schema')
        files=manifest['profiles']
        if not isinstance(files,dict) or any(name not in files for name in HOT_OBJECTS):
            raise ValueError('missing required hot profiles')
        expected=set()
        for relative,record in files.items():
            member='counts/'+str(relative_object(relative).with_suffix('.gcda'))
            if record['member']!=member or member in expected: raise ValueError('noncanonical profile member')
            expected.add(member)
            raw=entries[member]
            if len(raw)!=record['size'] or digest(raw)!=record['sha256']:
                raise ValueError('profile integrity mismatch')
        if expected!=set(entries): raise ValueError('unlisted archive payload')
        return manifest,entries
    except (KeyError,TypeError,json.JSONDecodeError) as exc:
        raise ValueError('invalid profile manifest') from exc

def restore_bundle(archive_path: Path,obj_root: Path,profile_root: Path,*,
                   inputs: dict,compiler: dict,build: dict) -> dict:
    manifest,payload=read_bundle(archive_path)
    if manifest.get('inputs')!=inputs: raise ValueError('source/build inputs differ from profile')
    if not compatible(manifest.get('compiler',{}),compiler): raise ValueError('profile compiler/target mismatch')
    if manifest.get('build')!=build: raise ValueError('profile build settings differ')
    # Refuse to overwrite another training graph. The caller chooses a fresh,
    # private build directory; no tar extraction paths are trusted.
    profile_root=Path(os.path.abspath(profile_root))
    profile_root.mkdir(mode=0o700,parents=True,exist_ok=False)
    for relative,record in manifest['profiles'].items():
        path=consumed_profile(obj_root,profile_root,relative)
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_bytes(payload[record['member']])
    receipt={'bundle_sha256':digest(archive_path.read_bytes()),'compiler':compiler,
             'object_root':str(obj_root.resolve()),'profiles':len(manifest['profiles'])}
    (profile_root/'import.json').write_text(json.dumps(receipt,indent=2)+'\n')
    return manifest
