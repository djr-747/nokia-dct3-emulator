# Mixed-chain replay fixture

## Native 3310 and 6150 four-leg replays

`make native-four-leg-test` runs both stock co-simulation and HLE v2 with
the 3310 single-Navi T9 fixture and the 6150 dual-softkey multi-tap fixture.
To substitute the outgoing SMS leg, pass a JSON array of keys for the
chosen handset layout. Each event uses the existing `leg`, `after`,
`key`, and `hold` fields. Set `leg` to `mo-sms-1` and use emulated
cycles relative to that leg's arm time.

```sh
python3 tools/guards/check_native_four_leg.py --binary build/dct3_boot_trace_gui \
  --out build/four-leg-sms-override --mo-sms 3310 multitap /path/to/3310-multitap.json
```

The entry mode selects the exact SMS payload expected by a build with
`GSM_MO_SMS_ENTRY`. The script keeps the other three legs and records
the original fixture, replacement keys, and composed replay hashes.

## Pinned 5110 four-leg reference

On Nokia 5110 NSE-1 v5.30, `mixed-chain-4leg-replay-relative.json`
drives MT call, MO call, MO SMS, then MT SMS. All 37 key events are
relative to their leg's arm cycle. Start from a cold boot with the
legacy mixed coordinator and the MO network-clear policy enabled.

```sh
capture=$(rtk proxy mktemp -d "$PWD/build/5110-four-leg.XXXXXX")
rtk proxy tools/safe_run.sh --kind run --runtime 30m -- \
    env PATH="$PATH" python3 tools/guards/check_5110_four_leg.py --out "$capture"
```

The replay completes both calls and both SMS legs, reports
`FINAL VERDICT=PASS transitions=4 replay=37/37`, and finishes
`REGISTERED` with zero resets on each connector setting. With the BLS-2
pack, both routes span source generations 1189 through 2060 and radio
frames 5148 through 8929.

| Connector setting | Non-silent uplink frames | Codec hash | Errors |
| --- | --- | --- | --- |
| Empty, launcher default | 18 | `54754D39` | `0/0/0` |
| HFU-1 analog handsfree | 18 | `769AEBD3` | `0/0/0` |

The original 17-frame prefixes end at FN 8908 with hashes `3562B5BC`
and `96786252` respectively. The receiver now follows the air exchange
through release. It decodes the speech block spanning FN 8922–8929,
which overlaps Channel Release at FN 8925 and ends before the phone
sends DISC at FN 8931. Both call directions also have independent
earpiece PCM guards. See the NSE-1 connector and survey.

## Ten-leg stress fixtures

`mixed-chain-10leg-replay-relative.json` drives the ten-leg `GSM_MIXED_CHAIN=1`
stress: `mt-call-1 -> mo-call-1 -> mt-sms-1 -> mt-call-2 -> mo-sms-1 ->
mo-call-2 -> mt-sms-2 -> mo-sms-2 -> mt-call-reject -> mt-call-noanswer`
(5 MO + 5 MT, 83 events; both MT-SMS legs and the no-answer leg are
keyless). Legs 1-6 are the original six-leg prefix verbatim plus a user
hangup (`soft1` at +450M) on each MO-call leg: the MMI must end the call
itself to return to standby (forced network-clear leaves it off-standby,
so network-clear stays off under the chain). Leg 8 mirrors
the proven mo-sms-1 key pattern; leg 9 sends one short `c` during ringing
(measured ringing onset is under 30M cycles after provision; the 96M offset
carries 3x margin). The run stops early at chain completion
(`mixed chain complete`) or chain failure (`mixed chain failed`).
Expected tail once the BTS lands negative-leg clearing: ten ordered
`completed ... -> ...` records (legs 9-10 each add a `reject-cleared` /
`timeout-cleared cause=` line), then
`[gsm-mixed] FINAL VERDICT=PASS transitions=10 replay=83/83`.

Negative-leg status: both sides now exist. The phone side is proven (a
short `c` during ringing drives phone-originated `DISCONNECT` cause 17,
observed on air; an unanswered call rings until the network clears it).
The BTS side lands in `gsm_mt_call` + the MT adapter: the cause-17 reject
is answered with RELEASE (cause 17 recorded), and the T301 no-answer timer
originates network `DISCONNECT` cause 19 answered by handset RELEASE,
both closing through the shared RR Channel Release + DISC/UA tail with
the exact clearing cause as the leg's completion evidence.

`mixed-chain-replay-relative.json` is the superseded six-leg bundle (52
events, legs 1-6 only); it can no longer reach DONE on the ten-leg chain.
Each event is relative to the actual arm cycle of its named leg.
The earlier 53-event bundle is superseded: its two trailing MO-call soft-key
events occur after automatic physical network-clear and make a strict replay
invalid. The corrected fixture removes those two events and adds one real
pre-composer `c` press before `menu` (52 events), SHA-256
`109dc465a11c3f05e545971acefbacfc9f8ef782afbe2c84da7e3085a65bebab`. This is
an input identity; the uninterrupted mixed run is still pending and has not
earned a PASS. Event counts are `mt-call-1=2`, `mo-call-1=6`, `mt-call-2=2`,
`mo-sms-1=28`, and `mo-call-2=14`; MT-SMS is internally armed with no keys.

The canonical v5.30 image boots organically with the built-in external 5110
EEPROM and reaches registered standby by the 480M checkpoint.  Capture a local
anchor from that cold run:

```sh
mkdir -p build/mixed-anchor
DSP54_COSIM=1 DSP54_RFMODEL=1 GSM_LIVE_PEER=0 \
  SNAPSHOT_OUT=build/mixed-anchor/pre480.snap \
  SNAPSHOT_AT=480000000 ./build/dct3_boot_trace \
  "firmware/Nokia 5110 NSE-1 v5.30 A.fls" 480000000
```

(`GSM_LIVE_PEER=0` keeps the auto-arming native peer off the anchor run;
its host-side state is not in the machine snapshot and `SNAPSHOT_OUT`
otherwise rejects at the checkpoint.)

The cold trace should show the firmware service latch moving `02 -> 80` around
42M instructions and registered standby by 480M.  The mixed-chain run is
cold (no `SNAPSHOT_IN`): snapshot restore breaks native D2M observation
(the observer never re-primes, so every adapter's `native_last_sequence`
stays 0 and no leg can pass the chain's `stale-source` gate), while a
cold boot flows native D2M from DSP init onward.  `GSM_CALL_P1_AFTER`
delays leg-1 provision to full standby (provisioning at first `80` races
DSP/MMI readiness and stalls setup); it is honored in chain mode.

```sh
DSP54_COSIM=1 DSP54_RFMODEL=1 GSM_MIXED_CHAIN=1 GSM_CALL_P1_AFTER=480000000 \
  REPLAY=tests/fixtures/mixed-chain-10leg-replay-relative.json \
  ./build/dct3_boot_trace "firmware/Nokia 5110 NSE-1 v5.30 A.fls" 3200000000
```

The 3.2B budget covers the 480M cold boot plus ~300M/leg; all legs share
the single boot and the run stops early at chain completion, so the
budget is a bound, not a cost.  (The `SNAPSHOT_OUT` anchor recipe above
remains useful for standalone probes; it cannot drive the chain until
snapshot/observer resume is fixed.)

The parser requires every mixed event to contain `{leg,after,key,hold}`;
events for a leg that advances without delivery fail closed. Each MT-SMS leg
is internally armed by the coordinator after the preceding idle checkpoint
and has no replay keys. After each MO-SMS success screen, the fixture sends
eight short `c` presses (20M..90M relative to the following MO-call arm) to
leave the stock editor and prove the registered home screen before dialing.
BTS identity/configuration is stable; assignment and native configuration
generations must advance strictly across legs (they are not required to
equal the stable BTS epoch). Repeat SMS legs persist into fresh firmware
state: the second MT-SMS lands in EF_SMS record 2, and the second MO-SMS
advances EF_SMSS Last-Used TP-MR to 06.

## 6110 port (NSE-3 v5.48)

`mixed-chain-10leg-replay-6110.json` is the NSM Family-A port: same ten
legs, 68 events. Event counts are `mt-call-1=2`, `mo-call-1=7`,
`mt-call-2=2`, `mo-sms-1=27`, `mo-call-2=15`, `mo-sms-2=14`,
`mt-call-reject=1`; `mt-sms-1`, `mt-sms-2` and `mt-call-noanswer` are
keyless. Model deltas from the 5110 bundle: `send` (green) answers MT
calls and originates MO calls, `end` (red) hangs up and exits screens
(the 5110's Navi `soft1` cannot hang up here); MT legs after an SDCCH
transaction (`mt-call-2`, `mt-call-reject`) answer at +300M because the
page races the prior SDCCH teardown into a BTS repage (measured
repage-case ALERTING ~+210M); MO dial digits use short 1.5M holds (a
6.5M hold long-presses digit 1 into speed-dial); `mo-call-2` sends at
+330M and hangs up at +550M (TCH assignment race). Leg 8 (`mo-sms-2`)
sends the retained leg-5 text: the 6110 MMI keeps "HELLO" in the Write
buffer after the leg-5 send completes, and re-opened Write parks the
cursor at position 0 (delete-left is a no-op there, typed text inserts
at the front), so the leg enters Write and drives Options/Send/12345
with no retype. Status: 9/10 legs green (leg 10 stalls: the 6110 DSP
never delivers the pre-answer T301 DISCONNECT when no UL FACCH was sent
earlier in the call, so no handset RELEASE; standalone repro + T301
sweep (10/30/50M, all stall) + 5110 differential (releases 7 FN after
delivery) in ~/tmpguard. DSP/Cosim-side, out of fixture scope.)

```sh
DSP54_COSIM=1 DSP54_RFMODEL=1 GSM_MIXED_CHAIN=1 GSM_CALL_P1_AFTER=100000000 \
  GSM_HEARTBEAT_STEPS=20000000 \
  REPLAY=tests/fixtures/mixed-chain-10leg-replay-6110.json \
  ./build/dct3_boot_trace "firmware/Nokia 6110 NSE-3 v5.48 A.fls" 3200000000
```

## 6150 port (NSM-1 v5.23)

`mixed-chain-10leg-replay-6150.json` is the 6150 translation: same ten
legs, same 68-event NSM shape (counts/keys/first-anchors pinned identical
to the 6110 bundle — same keypad family, same 84x48 NSM LCD masks, same
`send`/`end` MMI). Two offsets differ, both in `mo-call-1`: `send` at
+280M (was +230M) and `end` at +500M (was +450M), keeping the 220M
talk window. At the 6110 phase the 6150 L2 emits a second TCH SABM
(+13 FN) before the BTS UA round trip completes; the retry rebinds the
adapter's SABM anchor past the already-queued UA, so the UA is rejected
and the leg wedges in `wait-assignment` (ASSIGNMENT COMPLETE arrives
but is never admitted). The +50M shift moves the RACH/SABM FN phase
clear of the double-SABM, and the leg completes like leg 1's
single-SABM establishment. Status: 10/10 green
(`[gsm-mixed] Final VERDICT=PASS transitions=10 replay=68/68`,
reject-cleared cause 17, timeout-cleared cause 19).

```sh
DSP54_COSIM=1 DSP54_RFMODEL=1 GSM_MIXED_CHAIN=1 GSM_CALL_P1_AFTER=100000000 \
  GSM_HEARTBEAT_STEPS=20000000 \
  REPLAY=tests/fixtures/mixed-chain-10leg-replay-6150.json \
  ./build/dct3_boot_trace "firmware/Nokia 6150 NSM-1 v5.23 A.fls" 3200000000
```
