#pragma once
#include <stddef.h>
#include <stdint.h>

// Self-test chunk stored-sum repair (load-time provisioner).
//
// Firmware self-test checkers (3610 check2 0x3DA6E6, 5210/3310 analogues)
// walk a {stored u32, len u32, tag[4]} descriptor and sum the chunk words;
// a stale stored sum (donor PPM pack, factory-reset rewrite) warm-resets
// the phone even though the content is legitimate. The descriptor address
// is per-build (pinned in the profile FwAddrs, 0 = not RE'd for the model).
//
// Returns 2 (coherent, untouched), 1 (repaired), 0 (skipped/fail-closed:
// zero address, descriptor outside the image, insane length, or a
// non-printable tag — never write on a guess).
int selftest_chunk_reseal(uint8_t* image, size_t image_len,
                           uint32_t flash_base, uint32_t desc_addr);
