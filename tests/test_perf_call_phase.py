"""MO/MT qualification requires public BTS protocol facts, including epochs."""
import copy,json,pathlib,sys,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'tools/perf'))
from call_phase import classify

def facts():
    a=dict(valid=1,locked=1,config_frozen=1,channel_type=1,subslot=0,generation=4,config_epoch=9,
           tn=1,tsc=5,bsic=5,arfcn=1,source_seq=17,transaction_seq=31)
    latest={key:a[key] for key in ('tn','subslot','tsc','bsic','arfcn')}
    latest.update(assignment_generation=4,tx_config_epoch=9,source_generation=7,seq=123)
    peer=dict(state=3,mo_owner=1,mo_state=8,mo_active=1,mo_assigned=1,mo_traffic_assigned=1,
              mo_sacch=1,mo_connect_delivered=1,mo_connect_rr_delivered=1,mo_connect_ack_seen=1,
              audio_connected=1,mt_state=0,mt_assigned=0,mt_sacch=0,mt_ack_pending=0,mt_ack_source_seq=0)
    return dict(bts_on=1,frozen=1,epoch=9,resets=0,lu=dict(delivered=1,history_valid=1,seq=4,source_seq=3,cfg_epoch=9),
                assignment=a,assignment_generation=4,latest=latest,peer=peer,decoded=100,sequence=123,
                errors=[0,0,0],overflow=0,count=0)

class PhaseTests(unittest.TestCase):
    def test_mo_epoch_is_not_assignment_generation_and_drained_slot_remains_valid(self):
        self.assertEqual(classify(facts())['phase'],'active')
        f=facts(); f['latest']['tx_config_epoch']=4
        self.assertIsNone(classify(f)['phase'])

    def test_cumulative_speech_after_hangup_cannot_qualify_active_speed(self):
        f=facts(); f['peer'].update(state=0,mo_active=0,audio_connected=0)
        self.assertEqual(classify(f)['phase'],'idle')
        f['peer'].update(state=3,mo_state=7)
        self.assertIsNone(classify(f)['phase'])

    def test_pending_assignment_answer_or_protocol_delivery_is_not_active(self):
        for key in ('mo_active','mo_assigned','mo_traffic_assigned','mo_sacch','mo_connect_delivered',
                    'mo_connect_rr_delivered','mo_connect_ack_seen','audio_connected'):
            f=facts(); f['peer'][key]=0
            self.assertIsNone(classify(f)['phase'],key)
        f=facts(); f['peer']['mo_state']=7
        self.assertIsNone(classify(f)['phase'])

    def test_private_observation_and_unrelated_uplink_do_not_change_identity(self):
        f=facts(); expected=classify(f)
        f.update(private_handset_observation={'sampled':False},mo_latest_source_seq=100)
        self.assertEqual(classify(f),expected)
        f.update(private_handset_observation={'sampled':True,'codec_active':0},mo_latest_source_seq=999)
        self.assertEqual(classify(f),expected)
        f['assignment']['transaction_seq']+=1
        self.assertNotEqual(classify(f)['identity'],expected['identity'])

    def test_stale_or_uninitialised_ul_metadata_is_rejected(self):
        for key,value in (('seq',0),('tx_config_epoch',10),('assignment_generation',5),('source_generation',0),('arfcn',2)):
            f=facts(); f['latest'][key]=value
            self.assertIsNone(classify(f)['phase'],key)
        f=facts(); f['sequence']=0
        self.assertIsNone(classify(f)['phase'])
        for key in ('source_seq','transaction_seq'):
            f=facts(); f['assignment'][key]=0
            self.assertIsNone(classify(f)['phase'],key)

    def test_registration_reset_decode_errors_and_overflow_fail_closed(self):
        for key,value in (('resets',1),('bts_on',0),('frozen',0),('overflow',1),('errors',[0,1,0])):
            f=facts(); f[key]=value
            self.assertIsNone(classify(f)['phase'],key)
        f=facts(); f['lu']['cfg_epoch']=8
        self.assertIsNone(classify(f)['phase'])

    def test_historical_corrected_bits_allow_only_a_stable_clean_span(self):
        f=facts(); f['errors']=[24,0,0]
        first=classify(f)
        self.assertEqual(first['phase'],'active')
        f.update(decoded=150,sequence=173); f['latest']['seq']=173
        self.assertEqual(classify(f)['identity'],first['identity'])
        f['errors'][0]+=1
        self.assertNotEqual(classify(f)['identity'],first['identity'])
        for errors in ([24,1,0],[24,0,1],[-1,0,0],[True,0,0],[0,0]):
            f['errors']=errors
            self.assertIsNone(classify(f)['phase'])

    def test_mt_requires_completed_public_connect_and_matching_speech(self):
        f=facts(); f['peer'].update(state=1,mo_active=0,mt_state=7,mt_assigned=1,mt_sacch=1,mt_ack_source_seq=17)
        self.assertEqual(classify(f)['phase'],'active')
        f['peer']['mt_ack_pending']=1
        self.assertIsNone(classify(f)['phase'])

    def test_legacy_native_mt_mapping_is_rejected(self):
        path=pathlib.Path(__file__).with_name('fixtures')/'perf_bts_mt_active.json'
        f=json.loads(path.read_text())['facts']
        self.assertEqual(f['epoch'],1)
        self.assertEqual(f['latest']['tx_assignment_generation'],13349)
        self.assertIsNone(classify(f)['phase'])

    def test_native_mo_has_matching_config_epoch_and_separate_generation(self):
        path=pathlib.Path(__file__).with_name('fixtures')/'perf_bts_mo_active.json'
        f=json.loads(path.read_text())['facts']
        self.assertEqual(f['epoch'],1)
        self.assertEqual(f['latest']['tx_config_epoch'],1)
        self.assertEqual(f['latest']['assignment_generation'],7535)
        self.assertEqual(classify(f)['phase'],'active')
        f['latest']['tx_config_epoch']=7535
        self.assertIsNone(classify(f)['phase'])
        f['latest']['tx_config_epoch']=1
        f['latest']['assignment_generation']=7536
        self.assertIsNone(classify(f)['phase'])

if __name__=='__main__': unittest.main()
