"""Publication negatives around local/network qualification bypasses."""
import copy,pathlib,sys,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'tools/perf'))
from pgo_qualification import (CHECKS,require_qualified,current_speed_acceptance,
                              ACCEPTED_SPEED_BINARY,RECOVERY_SPEED_BINARY)

def valid_shared():
    from profile_bundle import HOT_OBJECTS
    inputs={'src/hot.c':'a'*64}
    compiler=dict(version='15.2.0',target='x86_64-linux-gnu')
    build=dict(sources=[name[:-2]+'.c' for name in HOT_OBJECTS],variant='lean')
    profiles={name:format(i,'x')*64 for i,name in enumerate(HOT_OBJECTS)}
    tools={'tools/perf/qualify_threaded_gui.py':'b'*64}
    reference=dict(valid(),inputs=inputs,profile_compiler=compiler,profile_build=build,
                   profile_sha256=profiles,qualification_inputs=tools)
    return dict(kind='shared-gcc-profile-build',inputs=inputs,profile_compiler=compiler,
                profile_build=build,profile_sha256=profiles,profile_files=len(profiles),
                binary_sha256='1'*64,normal_binary_sha256='2'*64,bundle_sha256='3'*64,
                use_log_sha256='4'*64,use_exit_code=0,missing_imported_profiles_fatal=True,
                cfg_mismatch_fatal=True,local_runtime_qualified=False,
                producer_qualification=copy.deepcopy(reference),qualification_inputs=tools,
                use_command=['make','-j2','C54X_BUILD=lean','THREADED_PGO=1',
                             'PGO_REQUIRE_PROFILES='+' '.join(sorted(profiles)),
                             'pgo-gui-use','pgo-gui-check'])

def valid():
    network=dict(guest_s=20,rate=1.05,decoded_frames=1000,peer_tx=1000,peer_rx=1000,
                 phase_source='bts_protocol',sms_runtime=True,
                 contention=dict(placement='same-host',relay_cpu_s=0.02,peer_cpu_s=0.04))
    early=dict(network,functional_only=True,runtime_qualified=False,profile_training=False,
               scenario='early-answer',remote_ring_delay_ms=0,remote_answer_delay_ms=0,
               native_runtime=dict(backend='C54x',sms=True,c16=True,reset_count=0,reset_reason=0))
    return dict(checks=dict(dict.fromkeys(CHECKS,True),early_mo_answer=True),active_throughput_ratio=1.25,
                measurements={mode:dict(guest_s=50,rates=dict(normal=0.8,pgo=1.05,repeat=1.0))
                              for mode in ('ordinary','file','idle')},
                pacing={mode:dict(guest_s=50,rate=1.0) for mode in ('idle','file')},
                network={kind:copy.deepcopy(network) for kind in ('mo','mt')},early_mo_answer=early)

def accepted_speed(binary_sha256=ACCEPTED_SPEED_BINARY):
    p=valid()
    for mode in ('ordinary','file'):
        p['measurements'][mode]['rates']=dict(normal=0.7,pgo=0.96,repeat=0.94)
    p['network']['mo']['rate']=0.93
    p['pacing']['file']['rate']=0.95
    p.update(binary_sha256=binary_sha256,
             performance_acceptance=current_speed_acceptance(binary_sha256),
             realtime_target_met=False,active_throughput_ratio=0.94/0.7)
    return p

class QualificationTests(unittest.TestCase):
    def test_recovery_acceptance_keeps_early_answer_required_and_policy_pinned(self):
        p=accepted_speed(RECOVERY_SPEED_BINARY)
        self.assertTrue(require_qualified(p))
        self.assertEqual(p['performance_acceptance']['policy'],
                         'user-accepted-current-speed-20261126')
        for change in ('missing-early-answer','legacy-policy','other-binary','false-realtime'):
            p=accepted_speed(RECOVERY_SPEED_BINARY)
            if change=='missing-early-answer':
                p.pop('early_mo_answer');p['checks'].pop('early_mo_answer')
            if change=='legacy-policy':
                p['performance_acceptance']=current_speed_acceptance(ACCEPTED_SPEED_BINARY)
            if change=='other-binary': p['binary_sha256']='f'*64
            if change=='false-realtime': p['realtime_target_met']=True
            with self.subTest(change=change),self.assertRaises(ValueError):require_qualified(p)
        for identity in (None,[],True,'f'*64):
            with self.subTest(identity=identity),self.assertRaises(ValueError):
                current_speed_acceptance(identity)

    def test_new_build_requires_real_early_answer_even_when_main_speed_is_green(self):
        for change in ('missing','short','training','private','c16-off','reset','delay','bool-delay','unchecked'):
            p=valid();row=p['early_mo_answer']
            if change=='missing': p.pop('early_mo_answer')
            if change=='short': row['guest_s']=14.9
            if change=='training': row['profile_training']=True
            if change=='private': row['phase_source']='handset-private'
            if change=='c16-off': row['native_runtime']['c16']=False
            if change=='reset': row['native_runtime']['reset_count']=1
            if change=='delay': row['remote_answer_delay_ms']=1000
            if change=='bool-delay': row['remote_ring_delay_ms']=False
            if change=='unchecked': p['checks']['early_mo_answer']=False
            with self.subTest(change=change),self.assertRaises(ValueError):require_qualified(p)

    def test_old_shipped_producer_keeps_its_older_evidence_without_granting_new_builds_an_exception(self):
        p=accepted_speed();p.pop('early_mo_answer');p['checks'].pop('early_mo_answer')
        self.assertTrue(require_qualified(p))
        # Give the new build otherwise-fast measurements: only the omitted
        # early-answer proof should distinguish it from a complete proof.
        fresh=valid();fresh.pop('early_mo_answer');fresh['checks'].pop('early_mo_answer')
        with self.assertRaises(ValueError):require_qualified(fresh)

    def test_training_cannot_publish_even_with_qualifying_speed_and_duration(self):
        for direction in ('mo','mt'):
            for marker in (dict(profile_training=True),dict(runtime_qualified=False)):
                p=valid()
                p['network'][direction].update(marker)
                with self.subTest(direction=direction,marker=marker),self.assertRaises(ValueError):
                    require_qualified(p)

    def test_explicit_acceptance_is_exact_build_only_and_discloses_shortfall(self):
        self.assertTrue(require_qualified(accepted_speed()))
        for change in ('missing','other-build','wrong-policy','missing-disclosure','false-claim'):
            p=accepted_speed()
            if change=='missing': p.pop('performance_acceptance')
            if change=='other-build': p['binary_sha256']='0'*64
            if change=='wrong-policy': p['performance_acceptance']['policy']='accept-anything'
            if change=='missing-disclosure': p.pop('realtime_target_met')
            if change=='false-claim': p['realtime_target_met']=True
            with self.subTest(change=change),self.assertRaises(ValueError): require_qualified(p)
        with self.assertRaises(ValueError): current_speed_acceptance('0'*64)

    def test_current_speed_acceptance_preserves_functional_gain_and_clock_limits(self):
        self.check_current_speed_limits(ACCEPTED_SPEED_BINARY)
        self.check_current_speed_limits(RECOVERY_SPEED_BINARY)

    def check_current_speed_limits(self,binary_sha256):
        for change in ('no-network','short-media','wrong-phase','no-sms','no-gain',
                       'idle-regression','runaway-clock','zero-speed'):
            p=accepted_speed(binary_sha256)
            if change=='no-network': p['network']={}
            if change=='short-media': p['network']['mt']['decoded_frames']=199
            if change=='wrong-phase': p['network']['mt']['phase_source']='handset-private'
            if change=='no-sms': p['network']['mo']['sms_runtime']=False
            if change=='no-gain': p['active_throughput_ratio']=1.0
            if change=='idle-regression': p['measurements']['idle']['rates']['pgo']=0.6
            if change=='runaway-clock': p['pacing']['file']['rate']=1.02
            if change=='zero-speed': p['network']['mo']['rate']=0
            with self.subTest(change=change),self.assertRaises(ValueError): require_qualified(p)

    def test_shared_receipt_keeps_accepted_producer_speed_without_local_speed_claim(self):
        from pgo_qualification import require_shared_build
        p=valid_shared()
        p['producer_qualification'].update(accepted_speed())
        self.assertTrue(require_shared_build(p))
        self.assertFalse(p['producer_qualification']['realtime_target_met'])
        self.assertFalse(p['local_runtime_qualified'])

    def test_shared_build_preserves_producer_proof_without_claiming_local_speed(self):
        from pgo_qualification import require_shared_build
        self.assertTrue(require_shared_build(valid_shared()))
        for key,value in (('local_runtime_qualified',True),('profile_sha256',{}),
                          ('use_exit_code',1),('use_exit_code',False),
                          ('missing_imported_profiles_fatal',False),('use_command',[]),
                          ('producer_qualification',{}),('qualification_inputs',{}),
                          ('binary_sha256','not-a-hash')):
            p=valid_shared();p[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):require_shared_build(p)
        p=valid_shared();p['producer_qualification']['network']={'skipped':'old build'}
        with self.assertRaises(ValueError):require_shared_build(p)
    def test_malformed_nested_records_raise_a_controlled_rejection(self):
        for bad in (None,[],True,'qualified'):
            with self.assertRaises(ValueError): require_qualified(bad)
        for field in ('checks','measurements','pacing','network'):
            p=valid(); p[field]=[]
            with self.assertRaises(ValueError): require_qualified(p)
        p=valid(); p['measurements']['file']=None
        with self.assertRaises(ValueError): require_qualified(p)
        p=valid(); p['measurements']['file']['rates']=[]
        with self.assertRaises(ValueError): require_qualified(p)
        p=valid(); p['pacing']['file']=False
        with self.assertRaises(ValueError): require_qualified(p)
        p=valid(); p['network']['mt']=True
        with self.assertRaises(ValueError): require_qualified(p)
        p=valid(); p['network']['mt']['contention']=[]
        with self.assertRaises(ValueError): require_qualified(p)

    def test_complete_proof_and_explicit_remote_placement(self):
        self.assertTrue(require_qualified(valid()))
        p=valid(); p['network']['mo']['contention']={'placement':'separate-host'}
        self.assertTrue(require_qualified(p))

    def test_skip_missing_direction_or_boolean_checkbox_cannot_publish(self):
        for network in ({},{'skipped':'release build'},{'mo':valid()['network']['mo']}):
            p=valid(); p['network']=network
            with self.assertRaises(ValueError): require_qualified(p)
        for value in (False,1,None):
            p=valid(); p['checks']['network']=value
            with self.assertRaises(ValueError): require_qualified(p)

    def test_no_infinite_or_boolean_rates_or_short_idle_tail_speed_claim(self):
        for field,value in (('rate',float('inf')),('rate',float('nan')),('rate',True),
                            ('rate',0.99),('guest_s',14.9),('decoded_frames',199)):
            p=valid(); p['network']['mo'][field]=value
            with self.assertRaises(ValueError): require_qualified(p)

    def test_final_runtime_public_phase_and_contention_are_required(self):
        for field,value in (('sms_runtime',False),('phase_source','cumulative-decoded'),
                            ('contention',{}),('contention',{'placement':'same-host','relay_cpu_s':0})):
            p=valid(); p['network']['mt'][field]=value
            with self.assertRaises(ValueError): require_qualified(p)

    def test_local_repeat_gain_idle_and_pacing_cannot_be_bypassed(self):
        for mode,field,value in (('file','repeat',0.999),('ordinary','pgo',0.99),('idle','pgo',0.75)):
            p=valid(); p['measurements'][mode]['rates'][field]=value
            with self.assertRaises(ValueError): require_qualified(p)
        p=valid(); p['active_throughput_ratio']=1.3
        with self.assertRaises(ValueError): require_qualified(p)
        p=valid(); p['pacing']['file']['rate']=1.02
        with self.assertRaises(ValueError): require_qualified(p)

if __name__=='__main__': unittest.main()
