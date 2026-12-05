/*
 * Model 2 sound subsystem.
 *
 * Original Model 2: 68000 @ 10 MHz + YM3438 (OPN2C) + 2x MultiPCM (YMW-258-F)
 *                   - not emulated yet; those sets are silent.
 * Model 2A/B/C:     68000 @ 11.2896 MHz + SCSP (YMF292), emulated.
 *
 * Communication between i960 and sound CPU via UART (i8251), at the MIDI
 * rate of 31.25 kbaud. The 68000 is interpreted (Musashi).
 */

#ifndef MODEL2RECOMP_SOUND_H
#define MODEL2RECOMP_SOUND_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize sound subsystem */
void sound_init(void);
void sound_shutdown(void);

/* The board has the SCSP sound board (2A/2B/2C). It starts with the first
 * frame once its program is loaded; MODEL2_NOSOUND=1 keeps it off. */
void sound_use_scsp(bool on);

/* --- UART interface (i960 side) --- */
/* UART data/control at 0x01C80000-0x01C80003 */
void uart_write(uint32_t offset, uint8_t data);
uint8_t uart_read(uint32_t offset);

/* --- Sound board ROM loading --- */
void sound_load_program(const uint8_t *data, uint32_t size);
void sound_load_samples(const uint8_t *data, uint32_t size);

/* --- Sound generation --- */
/* Run the sound board for num_samples periods of 44.1 kHz and write its
 * stereo output, interleaved. */
void sound_generate_samples(int16_t *buffer, int num_samples);

/* Start the board if it is due to start; call once per frame. */
void sound_run_frame(void);

#ifdef __cplusplus
}
#endif

#endif /* MODEL2RECOMP_SOUND_H */
