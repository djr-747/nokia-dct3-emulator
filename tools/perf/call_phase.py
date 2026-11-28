"""BTS-only performance phase classifier; no target calls or handset state.

The GDB collector captures these facts while
all target threads are stopped. Counter continuity is checked by steady_rows.
"""
CHANNEL=('tn','subslot','tsc','bsic','arfcn')

def channel(value):
    return tuple(int(value[key]) for key in CHANNEL)

def classify(f):
    a=f['assignment']; latest=f['latest']; lu=f['lu']; p=f['peer']
    epoch=f['epoch']; generation=a['generation']
    registered=(f['bts_on'] and f['frozen'] and epoch and not f['resets'] and
                all(lu[key] for key in ('delivered','history_valid','seq','source_seq')) and
                lu['cfg_epoch']==epoch)
    row={'phase':None,'identity':[], 'decoded':f['decoded'],'sequence':f['sequence']}
    if not registered: return row
    if p['state']==0 and not p['mo_active'] and not p['audio_connected'] and p['mt_state']==0:
        row.update(phase='idle',identity=[epoch,lu['seq']]); return row
    # The first statistic is the Viterbi correction metric, accumulated over
    # the whole capture. Historical corrections must not poison a later clean
    # measurement span. Bind it into the identity below so any new correction
    # splits that span; tail/CRC failures still reject the sample outright.
    errors=f['errors']
    clean=(len(errors)==3 and all(type(v) is int and v>=0 for v in errors) and
           errors[1:]==[0,0])
    common=(p['audio_connected'] and f['decoded'] and clean and
            not f['overflow'] and all(a[key] for key in ('valid','locked','config_frozen')) and
            a['channel_type']==1 and a['subslot']==0 and generation and
            a['source_seq'] and a['transaction_seq'] and
            a['config_epoch']==epoch and f['assignment_generation']==generation and
            f['sequence'] and latest['seq']==f['sequence'] and latest['source_generation'] and
            latest['assignment_generation']==generation and
            latest.get('tx_config_epoch')==epoch and
            channel(latest)==channel(a))
    if not common: return row
    mt=(p['state']==1 and not p['mo_active'] and p['mt_state']==7 and p['mt_assigned'] and
        p['mt_sacch'] and not p['mt_ack_pending'] and p['mt_ack_source_seq'])
    mo=(p['state']==3 and p['mo_owner']==1 and p['mo_state']==8 and p['mo_active'] and
        p['mo_assigned'] and p['mo_traffic_assigned'] and p['mo_sacch'] and
        p['mo_connect_delivered'] and p['mo_connect_rr_delivered'] and p['mo_connect_ack_seen'])
    if mt or mo:
        row.update(phase='active',identity=['mt' if mt else 'mo',epoch,generation,*channel(a),
                                          a['source_seq'],a['transaction_seq'],errors[0]])
    return row
