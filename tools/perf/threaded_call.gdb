set pagination off
set confirm off
set debuginfod enabled off
set max-value-size 4194304
set python print-stack full
python
import gdb
import json
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path.cwd() / "tools/perf"))
from call_phase import classify

# Sample at the existing ~5s GUI report, while all emulator threads are stopped.
# Measure elapsed host time including observer overhead. No inferior function calls.
output = Path(os.environ["CAPTURE_PREFIX"]).with_suffix(".phase.jsonl")
output.touch(exist_ok=False)

def fields(value, names):
    return tuple(int(value[name]) for name in names.split())

def record(value, names):
    return dict(zip(names.split(), fields(value, names)))

def static_object(name, member):
    value = gdb.parse_and_eval(name)
    try:
        int(value[member])
        return value
    except gdb.error as error:
        if "optimized out" not in str(error):
            raise
        # GCC can retain the DWARF type but privatize the actual LTO symbol.
        address = gdb.parse_and_eval("&'%s.lto_priv.0'" % name)
        return address.cast(value.type.pointer()).dereference()

class Report(gdb.Breakpoint):
    def stop(self):
        wall = time.monotonic_ns()
        frame = gdb.newest_frame()
        if frame.read_var("where").string() != "interval":
            return False
        console = static_object("g_gui_cosim", "machine")
        machine = console["machine"].dereference()
        peer = console["live_peer"].dereference()
        rf = machine["cobba_rf"]
        bts = rf["bts"]
        lu = bts["lu_accept"]
        epoch = int(bts["epoch"])
        assignment = rf["radio"]["rx_assignment"]
        queue = bts["tch_fs_ul"]
        frames = queue["frames"]
        lo, hi = frames.type.range()
        count = int(queue["count"])
        latest = frames[(int(queue["head"]) + count - 1) % (hi - lo + 1)]
        ack = peer["mt_call"]["connect_ack"]
        mt, mo = peer["mt_call"], peer["mo_call"]
        decoded, *errors = fields(static_object("g_a1_tch", "decoded"),
                                  "decoded bit_errors tail_errors crc_errors")
        sequence = int(queue["next_seq"])
        channel = "tn subslot tsc bsic arfcn"
        latest_record=record(latest, "seq assignment_generation source_generation " + channel)
        # Decoded UL frames carry the frozen BTS receiver's configuration
        # epoch. The source-lane stamp was separated at publication by
        # gsm_radio_tx_receive.c; assignment_generation is captured above.
        latest_record['tx_config_epoch']=int(latest['config_epoch'])
        # Capture only BTS-owned facts. In particular, config_epoch and
        # assignment generation are different namespaces. The latest slot
        # remains initialized even after the normal consumer drains the ring.
        facts = dict(
            bts_on=int(rf["bts_on"]), frozen=int(bts["frozen"]), epoch=epoch,
            resets=int(machine["diag"]["reset_total"]), decoded=decoded,
            sequence=sequence, errors=errors, overflow=int(queue["overflow"]),
            assignment_generation=int(bts["assignment_generation"]),
            lu=record(lu, "delivered history_valid seq source_seq cfg_epoch"),
            assignment=record(assignment, "valid locked config_frozen channel_type generation "
                "config_epoch source_seq transaction_seq " + channel),
            latest=latest_record,
            peer=dict(state=int(peer["state"]), mo_owner=int(peer["mo_owner"]),
                audio_connected=int(peer["audio_connected"]), mo_state=int(mo["call"]["state"]),
                mo_active=int(mo["active"]), mo_assigned=int(mo["assigned"]),
                mo_traffic_assigned=int(mo["traffic_assigned"]), mo_sacch=int(mo["sacch_stream_on"]),
                mo_connect_delivered=int(mo["connect_delivered"]),
                mo_connect_rr_delivered=int(mo["connect_rr_delivered"]),
                mo_connect_ack_seen=int(mo["connect_ack_seen"]),
                mt_state=int(mt["mt_call"]["state"]), mt_assigned=int(mt["assigned"]),
                mt_sacch=int(mt["sacch_stream_on"]), mt_ack_pending=int(ack["pending"]),
                mt_ack_source_seq=int(ack["source_sequence"])))
        row = classify(facts)
        row.update(wall=wall, cycles=int(machine["mad2"]["rtc_mono"]),
                   phase_source="bts_protocol", facts=facts)
        with output.open("a") as stream:
            stream.write(json.dumps(row) + "\n")
        return False

observer = Report("gui_perf_report", internal=True)
end
run
