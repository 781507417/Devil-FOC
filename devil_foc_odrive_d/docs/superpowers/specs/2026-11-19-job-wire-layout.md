# Job protocol 1.4 wire contract (implementation reference)

All fields LE, no padding. Existing protocol envelope and legacy lengths unchanged.
Definitions/enums: `Board/Inc/motor_jobs.h`. Floats IEEE754 f32, signed direction i8.

Requests:

| Cmd | Bytes | Format |
| --- | --- | --- |
| 09 CAPS | 0 | empty |
| 0A START | 15 | boot:u32, motor:u8, request_id:u32, preset:u8=0, flags:u8(bit0 save), revision:u32 |
| 0B JOB | 8 | boot:u32, request_id:u32 (0 latest, no lease renewal) |
| 0C CANCEL | 8 | boot:u32, request_id:u32 |
| 0D RESULT | 9 | boot:u32, request_id:u32, page:u8 (0 summary; 1..13 candidate index+1) |
| 0E CONFIG | 0 | empty |
| 0F SAVE / 10 LOAD / 11 DEFAULTS | 12 | boot:u32, request_id:u32, revision:u32 |
| 12 ALGORITHMS | 12 | boot:u32, motor:u8, current:u8, speed:u8, position:u8, revision:u32 |

Responses:

- CAPS 88, 20 bytes: @0 boot:u32, @4 contract:u8=1, @5 feature_bits:u32, @9 tune_mask:u8, @10 config_mask:u8, @11 max_candidates:u8=13, @12 presets:u32=1, @16 schema:u16=1, @18 init_reason:u8 (0 ready, 20 session failure), @19 reserved:u8=0.
- JOB 89, 28 bytes: @0 boot:u32, @4 request_id:u32, @8 kind:u8, @9 motor:u8, @10 state:u8, @11 stage:u8, @12 reason:u8, @13 candidate_index:u8 (255 none), @14 candidate_total:u8, @15 progress:u8 (0..100), @16 elapsed_ms:u32, @20 ram_revision:u32, @24 result_flags:u32.
- CONFIG 8B, 24 bytes: @0 boot:u32, @4 schema:u16, @6 flags:u8 (bit0 dirty, bit1 saved_revision_valid, bit2 saved_record_exists), @7 boot_load_result:u8, @8 ram_revision:u32, @12 saved_revision:u32, @16 generation:u32, @20 last_save_result:u8, @21 busy:u8, @22 reserved:u16=0.
- RESULT 8A page 0, 48 bytes: @0 boot:u32, @4 request_id:u32, @8 page:u8=0, @9 candidate_count:u8, @10 old_pp:u8, @11 old_dir:i8, @12 old_valid:u8, @13 new_pp:u8, @14 new_dir:i8, @15 new_valid:u8, @16 old_offset:f32, @20 new_offset:f32, @24 estimated_pp:f32, @28 error_rms:f32, @32 speed_rms:f32, @36 current_rms:f32, @40 peak_current:f32, @44 samples:u32.
- RESULT page 1..13, 46 bytes: @0 boot:u32, @4 request_id:u32, @8 page:u8, @9 candidate_count:u8, @10 index:u8, @11 valid:u8, @12 reason:u8, @13 reserved:u8=0, @14 offset:f32, @18 error_rms:f32, @22 speed_rms:f32, @26 current_rms:f32, @30 peak_current:f32, @34 saturation_ratio:f32, @38 samples:u32, @42 elapsed_ms:u32.

START/CANCEL/SAVE/LOAD/DEFAULTS respond JOB; ALGORITHMS responds CONFIG. NAK keeps existing two-byte seq/code layout; new code 8 revision conflict, 9 boot/session conflict, 10 missing job/result, 11 past cancel boundary. Query/response correlation checks boot/request/page as well as seq. Never retry actuating commands automatically. Flash store outcome values are defined by `motor_config_store_result_t` and shared with host after its header is finalized.
