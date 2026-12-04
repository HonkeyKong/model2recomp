/*
 * Model 2C-CRX math coprocessor: Fujitsu MB86235 "TGPx4".
 *
 * The 2C board's replacement for the MB86233. Same job - the game uploads its
 * own microcode and talks to it through a pair of FIFOs - but a different
 * machine: 64-bit instruction words, separate ALU and multiplier register
 * files, two internal data buses, a 24-entry PR queue and delayed branches.
 *
 * Not called by games. copro.c owns the i960-facing ports and forwards to
 * this when the board is 2C, so bus.c does not need to know which DSP it is
 * talking to.
 *
 * Interpreter ported from MAME's cpu/mb86235/mb86235ops.cpp and mb86235.cpp
 * (BSD-3-Clause); the external memory map from model2c_state in
 * mame/sega/model2.cpp. See NOTICE.
 */

#ifndef MODEL2RECOMP_TGPX4_H
#define MODEL2RECOMP_TGPX4_H

#include <stdbool.h>
#include <stdint.h>

void     tgpx4_init(void);

/* Program upload: the i960 sends each 64-bit instruction as two 32-bit FIFO
 * writes, low half first. `index` counts those 32-bit writes from zero. */
void     tgpx4_upload(uint32_t index, uint32_t data);
void     tgpx4_boot(void);
void     tgpx4_halt(void);

/* i960 side of the FIFOs. */
void     tgpx4_fifo_push(uint32_t data);
uint32_t tgpx4_fifo_pop(void);
bool     tgpx4_output_empty(void);

/* Provided by copro.c: one dword of the copro_data region, masked to its
 * size; zero when the socket is empty. */
uint32_t copro_data_word(uint32_t index);

#endif /* MODEL2RECOMP_TGPX4_H */
