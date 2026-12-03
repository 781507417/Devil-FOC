# Sensorless wire contract, frozen 2026-11-19

All offsets are payload offsets; integers and IEEE754 f32 are little endian.
Framing and CRC16 remain unchanged. Firmware1.5.0. RX<=16, TX<=128.
Legacy INFO5/STATUS88/DIAG47/CAPS20/JOB28/CONFIG24/RESULT48or46 remain unchanged.
`Board/Inc/motor_feedback.h` is the matching value-only board interface.

| Command | ID | Length | Fields in order |
|---|---:|---:|---|
| FEEDBACK_STATUS | 13 | 5 | boot:u32@0, motor:u8@4 |
| FEEDBACK_CFG_BEGIN | 14 | 14 | boot:u32@0,txn:u32@4,revision:u32@8,motor:u8@12,schema:u8@13 |
| FEEDBACK_CFG_FIELD | 15 | 14 | boot:u32@0,txn:u32@4,field:u16@8,value_bits:u32@10 |
| FEEDBACK_CFG_FINISH | 16 | 13 | boot:u32@0,txn:u32@4,op:u8@8,crc:u32@9 |
| FEEDBACK_CFG_QUERY | 17 | 8 | boot:u32@0,txn:u32@4 |
| FEEDBACK_CFG_READ | 18 | 10 | boot:u32@0,revision:u32@4,motor:u8@8,page:u8@9 |
| SENSORLESS_START | 19 | 15 | boot:u32@0,revision:u32@4,motor:u8@8,mode:u8@9,target:f32@10,flags:u8@14 |

IDs in this table are hexadecimal. New valid requests receive 8C/8D/8E;
errors use existing NAK codes (busy1,motor2,command3,value4,revision8,
session9,notfound10). Bad length6 is checked before any board call.
BEGIN/FIELD/FINISH/QUERY return8D; READ returns8E; STATUS/START return8C.
START mode0=current,2=speed; flags bit0=negative direction,bit1=allow
required current calibration; reject all other bits. Actuation is never
automatically retried. Lost START response is resolved with STATUS; lost
COMMIT response with QUERY. Query is never an action.

## Status response8C, exactly84bytes

| Offset | Type | Field |
|---:|---|---|
| 0,4,8 | u32 each | boot, RAM revision, startup run_id |
| 12..18 | u8 each | motor,source,observer,phase,flags,failure_reason,control_mode |
| 19,20 | u8 each | per-axis supported source mask, observer mask |
| 21..23 | 3u8 | zero reserved |
| 24,28 | u32 each | startup elapsed_ms, continuous locked_ms |
| 32..80 | 13f32 | ordered values below |

Floats: estimated electrical angle(rad), estimated signed electrical speed(rad/s),
EMF magnitude(V), flux magnitude(Wb), PLL phase error(rad), predicted current
residual(A), reconstructed v-alpha(V), reconstructed v-beta(V), encoder reference
electrical angle(rad), encoder reference electrical speed(rad/s), estimate-minus-
encoder wrapped angle error(rad), estimate-minus-encoder speed error(rad/s),
relative mechanical angle(rad). All status floats are finite; flags determine
validity. Relative angle has no absolute-position meaning.

Flags bits0..7: estimate valid, locked, reference valid, comparison valid,
relative angle valid, applied voltage valid, startup/drive active, calibrated.
Source0=encoder,1=encoder with observer,2=sensorless.
Observer0=SMO_PLL,1=FLUX_PLL. Source/observer masks use bit(enum value).
Phase0=idle,1=calibrate,2=align,3=I/f ramp,4=qualify,5=blend,6=closed,7=failed.
Failure0=none,1=STOP,2=model,3=start timeout,4=handover,5=unlock,
6=voltage timing,7=input,8=numeric,9=direction,10=minimum speed,11=protection.
run_id increments on an accepted explicit start only, not on query.

## Transaction response8D, exactly32bytes

@0 boot:u32,@4 txn:u32,@8 base_revision:u32,@12 current_revision:u32,
@16 candidate_crc:u32,@20 received_bitmap:u64,@28 state:u8,@29 reason:u8,
@30 motor:u8,@31 block_schema:u8.

State0=idle,1=staging,2=applied,3=unchanged,4=aborted,5=expired,6=rejected.
Reason0=none,1=busy,2=value,3=session,4=revision,5=transaction mismatch,
6=CRC,7=complete configuration invalid,8=STOP,9=expired,10=motor,
11=schema,12=unknown field,13=finish operation.
FINISH op0=abort(crc ignored),op1=commit; other operations rejected.
One staged transaction, nonzero ID, fixed boot/base revision/axis/schema.
BEGIN copies all current values; receipt bitmap is initially0. FIELD writes
set bit(field_id-1), even when unchanged. No requirement to write every field.
Source/observer values are raw u32, not float casts; floats use raw IEEE bits.
FIELD only enforces scalar validity; full cross-field validity is COMMIT-only.
Rejected COMMIT retains candidate and diagnostic receipt for QUERY/correction.
NAK is sent on a failed board call; QUERY exposes retained receipt.
No-op COMMIT reports unchanged without incrementing revision. Changed COMMIT
increments once and atomically applies. Terminal receipts persist until next
BEGIN/reboot. Staging expires5s after last valid request. QUERY txn0 reads latest
without renewing lease; exact nonzero txn renews only a matching staged lease.
STOP aborts staging and disables actuation; staging never writes Flash.

## Config page response8E

@0 boot:u32,@4 RAM revision:u32,@8 motor:u8,@9 block_schema:u8,
@10 page:u8,@11 pages:u8(2),@12 data_length:u8,@13 reserved:u8(0),
@14 data[data_length]. Page0 contains canonical offsets0..95 (96bytes,
response110bytes). Page1 contains96..127 (32bytes,response46bytes).
READ rejects stale boot/revision and invalid axis/page. Hosts validate all
identity fields and exact lengths before joining; mixed revisions never join.

## Canonical128byte block and FIELD IDs

Header: @0 block_schema:u8=1,@1 source:u8,@2 observer:u8,@3 zero,
@4 length:u16=128,@6 reserved:u16=0. Then30f32 at @8+4*i.
CRC32/ISO-HDLC covers all128bytes: reflected polynomial0xEDB88320,
init0xFFFFFFFF, final xor0xFFFFFFFF (Python zlib.crc32 equivalent).
No padding, native structure copies, byte swapping of CRC or hidden motor ID.
Independent golden: source2,observer1, float values1.0..30.0 in order gives
CRC0x07AEB28B. Source0,observer0,30positive-zero floats gives0x477B8B4F.
Field1=source,2=observer (raw u32); fields3..32 map to float index0..29:

| ID | Name | Unit |
|---:|---|---|
| 3 | Rs | ohm per phase |
| 4 | Ls | H per phase |
| 5 | permanent flux | Wb |
| 6 | SMO injection gain | V |
| 7 | SMO boundary current | A |
| 8 | EMF filter cutoff | Hz |
| 9 | flux correction gain | 1/s |
| 10 | PLL bandwidth | rad/s |
| 11 | PLL damping | ratio |
| 12 | alignment current | A |
| 13 | alignment time | s |
| 14 | alignment voltage limit | V |
| 15 | I/f current | A magnitude |
| 16 | startup electrical acceleration | rad/s² |
| 17 | takeover electrical speed | rad/s magnitude |
| 18 | minimum running electrical speed | rad/s magnitude |
| 19 | continuous qualification | s |
| 20 | handover time | s |
| 21 | startup total timeout | s |
| 22 | unlock debounce | s |
| 23 | minimum EMF | V |
| 24 | maximum PLL phase error | rad |
| 25 | relative frequency error | ratio |
| 26 | maximum current residual | A |
| 27 | maximum I/f electrical angle difference | rad |
| 28 | relative flux magnitude error | ratio |
| 29 | maximum saturation proportion | ratio |
| 30 | q current slew | A/s |
| 31 | angle correction slew | rad/s |
| 32 | maximum relative bus change | ratio |

New capability bits5=feedback config,6=SMO,7=flux,8=sensorless start.
Existing CAPS20 reserved bytes stay zero; per-axis masks are in8C.
Telemetry bits18..25 contain the first eight status floats in that order;
ALL mask0x03FFFFFF, all26channels yield115payloadbytes. The original18
channels and offsets stay fixed. Unavailable new telemetry channels are quiet
NaN in that sample; hosts treat them as gaps, exclude them from statistics.
Status query flags cannot be applied to an earlier/later waveform sample.

## Addendum 2026-11-26 (firmware 1.10.0, backward compatible)

Optional telemetry bits26/27 extend the feedback channel block, mirroring
board-internal status slots13/14: the sensorless drive-frame control angle
(rad) and the shortest signed estimate-minus-control angle (rad). Both are
finite only while a sensorless run is active on that axis; every other
sample is quiet NaN and excluded from statistics. ALL mask becomes
0x0FFFFFFF (28 channels, 123 payload bytes); legacy masks and legacy payload
lengths stay byte-identical, so older hosts are unaffected.

0x13/0x19 status responses stay exactly 84 bytes and 13 floats; slots13/14
are board-internal only and never serialized. Failure reason codes 9
(direction mismatch) and 10 (below minimum observable speed) become
reachable: a startup timeout abort is classified by the dominant failing
gate over the run. Firmware also validates alignment-current establishment
at the ALIGN→I/f transition (reason 7, input invalid) and CALIBRATE no
longer consumes the startup timeout budget; elapsed_ms therefore reports
time since ALIGN began.
