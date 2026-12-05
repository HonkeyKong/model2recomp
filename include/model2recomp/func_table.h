/*
 * Function dispatch table.
 *
 * Maps i960 code addresses to native C function pointers.
 * Used for indirect calls (function pointers, jump tables, interrupts).
 */

#ifndef MODEL2RECOMP_FUNC_TABLE_H
#define MODEL2RECOMP_FUNC_TABLE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The last 32 dispatches, and those plus the guest call stack, to stderr. */
void func_table_dump_ring(void);
void func_table_dump_where(void);

/* Run the guest from i960_addr at the bottom of the host stack. Returns true
 * early if the guest sent a reinitialize IAC: the stack has been unwound, and
 * bus_iac_take_reinit() gives the IP and PRCB to start again from. Otherwise
 * returns whether i960_addr was found. */
bool func_table_run_root(uint32_t i960_addr);
/* Unwind to func_table_run_root(); no-op outside it. */
void func_table_unwind_root(void);

/* All recompiled functions take no args and return nothing.
 * They operate on the global g_i960 context and call bus_read/write. */
typedef void (*i960_func_t)(void);

/* Initialize the function table (clear all entries). */
void func_table_init(void);

/* Register a recompiled function at its original i960 address. */
void func_table_register(uint32_t i960_addr, i960_func_t func);

/* Look up and call a function by its original address.
 * Returns true if found and called, false if not registered. */
bool func_table_call(uint32_t i960_addr);

/* Jump to a function at the end of the one running: the dispatcher runs it
 * when the caller returns, without nesting. pop_on_miss gives the guest frame
 * back if nothing is registered there. Must be followed by "return". */
void func_table_tail(uint32_t i960_addr, bool pop_on_miss);

/* Look up without calling. Returns NULL if not found. */
i960_func_t func_table_lookup(uint32_t i960_addr);

#ifdef __cplusplus
}
#endif

#endif /* MODEL2RECOMP_FUNC_TABLE_H */
