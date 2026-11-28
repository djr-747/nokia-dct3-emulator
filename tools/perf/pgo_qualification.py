"""Publication policy. A skipped network check is never a pass.

This validates measurement structure and thresholds, not the measurements'
truth. The driver must bind them to the exact source and executable hashes.
"""
import math
import re

CHECKS=('rom4','rom4_four_leg','rom6','matched_active','matched_idle','network')
# Explicit user acceptance covers only these executable hashes.
# Future builds stay strict.
# Keep the original identity separate for its legacy early-answer evidence.
ACCEPTED_SPEED_BINARY='b218d699020efa69b8d9f259e9a0eb7b24999dfcac969b4f6231dba2de77ecc6'
RECOVERY_SPEED_BINARY='656ea8e84c7ce856e069ea441bf5ff4385e23ab105695891154fc019d007ade4'
PUBLIC_RELEASE_SPEED_BINARY='3c157401fb3d4cfd295512b29711e451d19dde115f8b8177265c2a66d1eda43e'
REVIEWED_RELEASE_SPEED_BINARY='8d89285fc19eefe93bc4b0153cc65c8ebdbdecba7ccb305c9d67cd5598668d8d'
ACCEPTED_SPEED_POLICIES={
    ACCEPTED_SPEED_BINARY:'user-accepted-current-speed-20261125',
    RECOVERY_SPEED_BINARY:'user-accepted-current-speed-20261126',
    PUBLIC_RELEASE_SPEED_BINARY:'user-accepted-public-release-speed-20261128',
    REVIEWED_RELEASE_SPEED_BINARY:'user-accepted-reviewed-release-speed-20261128',
}

def current_speed_acceptance(binary_sha256):
    if not isinstance(binary_sha256,str) or binary_sha256 not in ACCEPTED_SPEED_POLICIES:
        raise ValueError('current-speed acceptance does not cover this executable')
    return dict(policy=ACCEPTED_SPEED_POLICIES[binary_sha256],binary_sha256=binary_sha256)

def accepts_current_speed(proof):
    acceptance=proof.get('performance_acceptance')
    if acceptance is None: return False
    if acceptance!=current_speed_acceptance(proof.get('binary_sha256')):
        raise ValueError('invalid current-speed acceptance')
    return True

def mapping(value,label):
    if not isinstance(value,dict): raise ValueError('invalid '+label)
    return value

def number(value,label,minimum=0):
    if (isinstance(value,bool) or not isinstance(value,(int,float)) or
        not math.isfinite(value) or value<minimum):
        raise ValueError('invalid '+label)
    return value

def require_qualified(proof):
    mapping(proof,'qualification proof')
    accepted_speed=accepts_current_speed(proof)
    realtime=True
    checks=mapping(proof.get('checks'),'checks')
    if not all(checks.get(name) is True for name in CHECKS):
        raise ValueError('ROM4/ROM6, matched calls/idle and network proof required')
    measurements=mapping(proof.get('measurements'),'measurements')
    if set(measurements)!=set(('ordinary','file','idle')):
        raise ValueError('complete local measurements required')
    gains=[]
    for mode in ('ordinary','file','idle'):
        record=mapping(measurements[mode],mode+' measurement')
        number(record.get('guest_s'),mode+' duration',15 if mode=='idle' else 40)
        rates=mapping(record.get('rates'),mode+' rates')
        normal=number(rates.get('normal'),mode+' normal rate',1e-12)
        optimized=number(rates.get('pgo'),mode+' optimized rate',1e-12)
        if mode=='idle':
            if optimized<0.95*normal: raise ValueError('registered idle regression')
        else:
            repeat=number(rates.get('repeat'),mode+' repeat rate',1e-12)
            if min(optimized,repeat)<1:
                realtime=False
                if not accepted_speed: raise ValueError('local calls below realtime')
            gains.append(min(optimized,repeat)/normal)
    ratio=number(proof.get('active_throughput_ratio'),'throughput ratio',1.05)
    if min(gains)<1.05 or not math.isclose(ratio,min(gains),rel_tol=1e-6):
        raise ValueError('reported gain does not match measured calls')
    pacing=mapping(proof.get('pacing'),'pacing')
    if set(pacing)!=set(('idle','file')): raise ValueError('complete pacing proof required')
    for mode,record in pacing.items():
        mapping(record,mode+' pacing')
        number(record.get('guest_s'),mode+' paced duration',15 if mode=='idle' else 40)
        speed=number(record.get('rate'),mode+' pacing rate',1e-12)
        if speed>1.01 or (speed<0.99 and not accepted_speed):
            raise ValueError('pacing outside realtime tolerance')
        realtime &= speed>=0.99
    network=mapping(proof.get('network'),'network')
    if set(network)!=set(('mo','mt')): raise ValueError('network MO and MT required; cannot skip')
    for kind,record in network.items():
        mapping(record,kind+' network')
        if (record.get('profile_training',False) is not False or
                record.get('runtime_qualified',True) is not True):
            raise ValueError('training captures cannot qualify a runtime')
        number(record.get('guest_s'),kind+' active duration',15)
        speed=number(record.get('rate'),kind+' active rate',1e-12)
        if speed<1:
            realtime=False
            if not accepted_speed: raise ValueError('network calls below realtime')
        number(record.get('decoded_frames'),kind+' decoded frames',200)
        for counter in ('peer_tx','peer_rx'):
            number(record.get(counter),kind+' '+counter,1)
        if record.get('phase_source')!='bts_protocol' or record.get('sms_runtime') is not True:
            raise ValueError('real BTS phase and final SMS-enabled runtime required')
        contention=mapping(record.get('contention'),kind+' contention')
        if contention.get('placement')=='separate-host': continue
        if contention.get('placement')!='same-host': raise ValueError('network contention not accounted')
        for counter in ('relay_cpu_s','peer_cpu_s'):
            number(contention.get(counter),kind+' '+counter)
    if (accepted_speed or 'realtime_target_met' in proof) and proof.get('realtime_target_met') is not realtime:
        raise ValueError('realtime target disclosure does not match measurements')
    require_early_answer(proof)
    return True


def require_early_answer(proof):
    # Preserve the original shipped producer's explicitly older evidence.
    # A newly built executable must pass the regression this release exposed.
    if ('early_mo_answer' not in proof and
            'early_mo_answer' not in proof['checks'] and
            proof.get('binary_sha256')==ACCEPTED_SPEED_BINARY):
        return
    row=mapping(proof.get('early_mo_answer'),'early MO answer')
    if (proof['checks'].get('early_mo_answer') is not True or
            row.get('scenario')!='early-answer' or
            row.get('functional_only') is not True or
            row.get('runtime_qualified') is not False or
            row.get('profile_training') is not False):
        raise ValueError('native early-answer functional proof required')
    for key in ('remote_ring_delay_ms','remote_answer_delay_ms'):
        if type(row.get(key)) is not int or row[key]!=0:
            raise ValueError('early-answer case must use zero-delay remote progress')
    number(row.get('guest_s'),'early-answer duration',15)
    number(row.get('decoded_frames'),'early-answer decoded frames',200)
    number(row.get('rate'),'early-answer rate',1e-12)
    for key in ('peer_tx','peer_rx'):
        number(row.get(key),'early-answer '+key,1)
    native=mapping(row.get('native_runtime'),'early-answer native runtime')
    if (row.get('phase_source')!='bts_protocol' or row.get('sms_runtime') is not True or
            native.get('backend')!='C54x' or native.get('sms') is not True or
            native.get('c16') is not True or
            any(type(native.get(key)) is not int or native[key]!=0
                for key in ('reset_count','reset_reason'))):
        raise ValueError('genuine native early-answer speech required')


def require_shared_build(receipt):
    """A consumed shared profile keeps its publisher's performance provenance.

    This validates a local build receipt, never a locally measured speed.
    The publisher checks the frozen archive and executable before installing.
    """
    from profile_bundle import HOT_OBJECTS,compatible,relative_object
    mapping(receipt,'shared build')
    if receipt.get('kind')!='shared-gcc-profile-build' or receipt.get('local_runtime_qualified') is not False:
        raise ValueError('explicit unmeasured shared-build provenance required')
    reference=mapping(receipt.get('producer_qualification'),'producer qualification')
    require_qualified(reference)
    for key in ('inputs','profile_build'):
        if mapping(receipt.get(key),key)!=reference.get(key):
            raise ValueError('shared build differs from producer '+key)
    compiler=mapping(receipt.get('profile_compiler'),'compiler')
    if not compatible(reference.get('profile_compiler'),compiler):
        raise ValueError('shared build compiler/target differs')
    profiles=mapping(receipt.get('profile_sha256'),'consumed profile hashes')
    if profiles!=reference.get('profile_sha256') or any(name not in profiles for name in HOT_OBJECTS):
        raise ValueError('shared counts differ from qualified counts')
    sources=receipt['profile_build'].get('sources')
    if not isinstance(sources,list) or not all(isinstance(name,str) and name.endswith('.c') for name in sources):
        raise ValueError('missing shared source inventory')
    objects={str(relative_object(name[:-2]+'.o')) for name in sources}
    if any(name not in objects for name in profiles):
        raise ValueError('imported profile has no compiled object')
    for value in (*profiles.values(),*(receipt.get(key) for key in
                 ('binary_sha256','normal_binary_sha256','bundle_sha256','use_log_sha256'))):
        if not isinstance(value,str) or re.fullmatch('[0-9a-f]{64}',value) is None:
            raise ValueError('missing shared build identity')
    if number(receipt.get('profile_files'),'profile count')!=len(profiles):
        raise ValueError('incomplete imported count inventory')
    if (receipt.get('missing_imported_profiles_fatal') is not True or
            receipt.get('cfg_mismatch_fatal') is not True or
            number(receipt.get('use_exit_code'),'compiler exit')!=0):
        raise ValueError('profile-use compilation did not fail closed')
    command=receipt.get('use_command')
    required='PGO_REQUIRE_PROFILES='+' '.join(sorted(profiles))
    if (not isinstance(command,list) or command[-2:]!=['pgo-gui-use','pgo-gui-check'] or
            required not in command or 'C54X_BUILD=lean' not in command or 'THREADED_PGO=1' not in command):
        raise ValueError('missing exact imported-profile compilation command')
    if (not mapping(receipt.get('qualification_inputs'),'qualification tools') or
            receipt['qualification_inputs']!=reference.get('qualification_inputs')):
        raise ValueError('shared qualification tools differ from producer')
    return True
