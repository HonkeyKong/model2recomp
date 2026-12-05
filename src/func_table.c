/*
 * Function dispatch table.
 *
 * Hash table mapping i960 addresses to native function pointers.
 * Uses open addressing with linear probing.
 */

#include <setjmp.h>
#include "model2recomp/func_table.h"
#include "model2recomp/model2recomp.h"
#include "model2recomp/i960.h"
#include "model2recomp/bus.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>

/* Power of two, and it must be larger than the number of functions a game
 * registers - open addressing with linear probing, so a full table refuses.
 *
 * 8192 was chosen against Virtua Cop's 2,300, and fourteen of the thirty-five
 * sets in the corpus exceed it: Power Sled 21,131, Dynamite Cop 17,878,
 * Dynamite Baseball 17,678. Those games register the first 8,192 and every
 * dispatch to the rest misses, which looks like the game losing its way rather
 * than like a table that is too small. It is a real defect and the message
 * below names it.
 *
 * It is *not* fixed by raising this number, which was tried at 65536. Power
 * Sled starts drawing, and Virtua Cop 2 segfaults: with a complete table the
 * dispatches that used to miss now resolve, and some of them resolve to
 * functions the lifter produced from data rather than code. Truncation was
 * accidentally shielding them. Raising this is the second half of a fix whose
 * first half is the lifter not emitting those functions - see
 * docs/technical/porting-targets.md. */
#define TABLE_SIZE_DEFAULT 8192
/* MODEL2_FUNCSLOTS raises it per run, for a game known to need more (The
 * House of the Dead lifts to 8,259). A power of two up to TABLE_SIZE_MAX; the
 * default stays where it is for the reason above. */
#define TABLE_SIZE_MAX     65536
#define PROF_MASK          8191u

static int      s_table_size = TABLE_SIZE_DEFAULT;
static uint32_t s_table_mask = TABLE_SIZE_DEFAULT - 1;

/* The recursion guard, and it is a guard rather than a model of anything: the
 * i960's own call depth is bounded by its stack, not by a counter here.
 *
 * 500 was too low, and not because games nest that deep. The lifter sometimes
 * splits a routine into one-instruction fragments that tail-call each other,
 * and a loop in that shape is recursion - so a fill loop of a few thousand
 * iterations exhausts the counter and is abandoned part-way. Twenty of the
 * thirty-five sets in the corpus were hitting this; Manx TT hit it 3,570 times
 * in one run, and Virtua Cop 2's colour-ramp fill stopped after 228 of 24,576
 * entries because of it.
 *
 * It is still host stack, so it is not free: 200,000 overflows a default 1 MB
 * thread stack and kills the process before the first field. The corpus
 * launcher links with a 256 MB stack reserve (CMakeLists) to give this room,
 * and MODEL2_CALLDEPTH overrides the cap for anything that needs more. */
#define MAX_CALL_DEPTH_DEFAULT 20000
/* How many *distinct* addresses the dispatch-miss log reports.
 *
 * It used to be twenty occurrences rather than twenty addresses, and a game
 * that misses one address inside a loop fills the log with twenty copies of it
 * and never mentions the rest. tools/corpus.py discover harvests its entry
 * hints from this log, so it was being handed one address per round when there
 * were dozens. MODEL2_MISSLOG overrides the cap. */
#define MAX_MISS_LOG   256

unsigned long g_dispatches;
static uint32_t s_ring[32];
static int s_ring_pos;

/* MODEL2_PROFILE counts dispatches per function and prints the busiest at
 * exit: when the game stops making progress, the loop it is stuck in is at
 * the top, and diffing that against a run that does progress names the
 * function that is waiting. */
static uint32_t s_prof_addr[8192];
static uint32_t s_prof_hits[8192];

static void prof_dump(void)
{
    for (int i = 0; i < 8192; i++)
        for (int j = i + 1; j < 8192; j++)
            if (s_prof_hits[j] > s_prof_hits[i]) {
                uint32_t t = s_prof_hits[i]; s_prof_hits[i] = s_prof_hits[j]; s_prof_hits[j] = t;
                t = s_prof_addr[i]; s_prof_addr[i] = s_prof_addr[j]; s_prof_addr[j] = t;
            }
    int top = 25;
    { const char *e = getenv("MODEL2_PROFILE");
      if (e && atoi(e) > 1) top = atoi(e); }
    for (int i = 0; i < top && i < 8192 && s_prof_hits[i]; i++)
        fprintf(stderr, "[prof] %08X %u\n", s_prof_addr[i], s_prof_hits[i]);
}

/* A crashing game never reaches atexit, which is exactly when you most want
 * the ring. Catch the fault, print it, and let the default handler finish the
 * job - lifted code can and does dereference a bad address, and "segmentation
 * fault" on its own says nothing about which of eleven thousand functions did
 * it. */
void func_table_dump_ring(void);

static int s_call_depth = 0;
static uint32_t *s_stack;   /* guest address at each nesting level; see call_one */

static void ring_on_fault(int sig)
{
    fprintf(stderr, "\n[func_table] signal %d - last dispatches:\n", sig);
    func_table_dump_ring();
    fflush(stderr);
    signal(sig, SIG_DFL);
    raise(sig);
}

/* SIGQUIT (Ctrl+\\, or kill -QUIT) prints where the guest is and carries on.
 * A game that hangs without crashing - spinning at full CPU in a loop that
 * never ends a field - otherwise says nothing, and ptrace is not always
 * allowed. The ring names the loop; the stack names how it got there. */
void func_table_dump_where(void)
{
    func_table_dump_ring();
    fprintf(stderr, "[func_table] call stack, innermost first (depth %d):", s_call_depth);
    for (int i = s_call_depth - 1; s_stack && i >= 0 && i >= s_call_depth - 32; i--)
        fprintf(stderr, " %08X", s_stack[i]);
    fprintf(stderr, "\n");
    fflush(stderr);
}

static void where_on_quit(int sig)
{
    (void)sig;
    fprintf(stderr, "\n[func_table] SIGQUIT - last dispatches:\n");
    func_table_dump_where();
}

/* MODEL2_RING dumps the last 32 dispatches at exit: when the game stops
 * making progress, this names the loop it is stuck in. */
void func_table_dump_ring(void)
{
    fprintf(stderr, "[ring]");
    for (int i = 0; i < 32; i++)
        fprintf(stderr, " %08X", s_ring[(s_ring_pos + i) & 31]);
    fprintf(stderr, "\n");
}

typedef struct {
    uint32_t    addr;
    i960_func_t func;
    bool        occupied;
} table_entry_t;

static void guest_jmp_config(void);
static table_entry_t s_table[TABLE_SIZE_MAX];

static int func_table_max_depth(void)
{
    static int cap = -1;
    if (cap < 0) {
        const char *e = getenv("MODEL2_CALLDEPTH");
        cap = (e && atoi(e) > 0) ? atoi(e) : MAX_CALL_DEPTH_DEFAULT;
    }
    return cap;
}
uint32_t g_cur_func = 0;   /* debug: MODEL2_WATCH */
static int s_miss_count = 0;
static uint32_t s_miss_seen[MAX_MISS_LOG];

/* True the first time this address misses, false afterwards. */
static bool miss_is_new(uint32_t addr)
{
    for (int i = 0; i < s_miss_count; i++)
        if (s_miss_seen[i] == addr) return false;
    static int cap = -1;
    if (cap < 0) {
        const char *e = getenv("MODEL2_MISSLOG");
        cap = (e && atoi(e) > 0) ? atoi(e) : MAX_MISS_LOG;
        if (cap > MAX_MISS_LOG) cap = MAX_MISS_LOG;
    }
    if (s_miss_count >= cap) return false;
    s_miss_seen[s_miss_count++] = addr;
    return true;
}

static inline uint32_t hash_addr(uint32_t addr)
{
    /* MurmurHash-like mixing */
    addr ^= addr >> 16;
    addr *= 0x45d9f3b;
    addr ^= addr >> 16;
    return addr;
}

void func_table_init(void)
{
    memset(s_table, 0, sizeof(s_table));
    {
        const char *e = getenv("MODEL2_FUNCSLOTS");
        long n = e ? strtol(e, NULL, 0) : 0;
        if (n > 0 && n <= TABLE_SIZE_MAX && (n & (n - 1)) == 0) {
            s_table_size = (int)n;
        } else {
            if (e)
                fprintf(stderr, "[func_table] MODEL2_FUNCSLOTS=%s ignored: "
                        "want a power of two up to %d\n", e, TABLE_SIZE_MAX);
            s_table_size = TABLE_SIZE_DEFAULT;
        }
        s_table_mask = (uint32_t)s_table_size - 1;
    }
    s_call_depth = 0;
    s_miss_count = 0;
    guest_jmp_config();
    if (getenv("MODEL2_RING")) atexit(func_table_dump_ring);
    /* Always, not only under MODEL2_RING: a crash is the case where this
     * costs nothing and is the only record of what happened. */
    signal(SIGSEGV, ring_on_fault);
    signal(SIGABRT, ring_on_fault);
#ifdef SIGQUIT
    signal(SIGQUIT, where_on_quit);
#endif
    if (getenv("MODEL2_PROFILE")) atexit(prof_dump);
    printf("[func_table] Initialized (%d slots)\n", s_table_size);
}

void func_table_register(uint32_t i960_addr, i960_func_t func)
{
    uint32_t idx = hash_addr(i960_addr) & s_table_mask;

    for (int i = 0; i < s_table_size; i++) {
        uint32_t probe = (idx + i) & s_table_mask;
        if (!s_table[probe].occupied || s_table[probe].addr == i960_addr) {
            s_table[probe].addr = i960_addr;
            s_table[probe].func = func;
            s_table[probe].occupied = true;
            return;
        }
    }

    /* Once, not once per function: a game that overflows does so thousands of
     * times, and the first line - the one that says what happened - scrolls
     * away behind the rest. */
    static bool told;
    if (!told) {
        told = true;
        fprintf(stderr, "[func_table] ERROR: table full at %d slots, starting "
                "with 0x%08X - set MODEL2_FUNCSLOTS higher\n", s_table_size, i960_addr);
    }
}

i960_func_t func_table_lookup(uint32_t i960_addr)
{
    uint32_t idx = hash_addr(i960_addr) & s_table_mask;

    for (int i = 0; i < s_table_size; i++) {
        uint32_t probe = (idx + i) & s_table_mask;
        if (!s_table[probe].occupied)
            return NULL;
        if (s_table[probe].addr == i960_addr)
            return s_table[probe].func;
    }

    return NULL;
}

/* ---- Guest setjmp/longjmp ----
 *
 * Some games run their own task scheduler on the i960 with setjmp/longjmp:
 * setjmp records the caller's frame (PFP, SP, RIP and FP) after a flushreg,
 * and longjmp writes that record over a frame on the stack and returns into
 * it. The lifted C cannot follow that - its "ret" goes back to whichever C
 * function called it - so the runtime does it natively when told which three
 * functions are involved:
 *
 *   MODEL2_GUEST_JMP=<setjmp>,<longjmp>,<caller>
 *
 * <caller> is the function that calls setjmp and stays live while the jumps
 * happen (a scheduler loop). Dispatching it takes a native setjmp. A guest
 * longjmp whose record names that frame unwinds the C stack back there,
 * restores the frame and continues at the record's return address, which
 * must therefore be a lifted entry point (give it to the lifter as a hint).
 * A longjmp to any other frame runs the lifted code as before.
 *
 * Nothing here knows a game; the addresses come from the caller's
 * environment. */

typedef struct jcatch {
    jmp_buf        jb;
    uint32_t       fp;              /* guest frame of <caller> */
    uint32_t       locals[16];      /* its locals, as setjmp saw them */
    bool           have_locals;
    uint32_t       buf;             /* the guest jmp_buf being resumed */
    uint32_t       value;
    int            depth;
    struct jcatch *up;
} jcatch_t;

static uint32_t  s_jmp_set, s_jmp_long, s_jmp_caller;
static jcatch_t *s_jcatch;

static void guest_jmp_config(void)
{
    const char *e = getenv("MODEL2_GUEST_JMP");
    s_jmp_set = s_jmp_long = s_jmp_caller = 0;
    s_jcatch = NULL;
    if (!e) return;
    char *end;
    uint32_t a = (uint32_t)strtoul(e, &end, 0);
    if (*end != ',') goto bad;
    uint32_t b = (uint32_t)strtoul(end + 1, &end, 0);
    if (*end != ',') goto bad;
    uint32_t c = (uint32_t)strtoul(end + 1, &end, 0);
    if (*end) goto bad;
    s_jmp_set = a; s_jmp_long = b; s_jmp_caller = c;
    printf("[func_table] guest setjmp 0x%08X, longjmp 0x%08X, caller 0x%08X\n",
           a, b, c);
    return;
bad:
    fprintf(stderr, "[func_table] MODEL2_GUEST_JMP=%s ignored: want "
            "<setjmp>,<longjmp>,<caller>\n", e);
}

/* What the i960's flushreg does: write every cached frame out to its place
 * on the stack. The lifter treats flushreg as a no-op because ordinary code
 * never looks, but setjmp reads its caller's frame back from memory. */
static void flush_rcache(void)
{
    /* The i960 keeps a frame's return IP in that frame's own r2: the address
     * its outgoing call returns to. i960_do_call puts it in the callee's r2
     * instead, so each cached frame's r2 is still its own return address.
     * Write the hardware layout: the next frame up's r2, or the current one
     * for the newest. */
    for (int i = 0; i < g_i960.rcache_pos; i++) {
        uint32_t rip = (i + 1 < g_i960.rcache_pos) ? g_i960.rcache[i + 1][2]
                                                    : g_i960.r[2];
        for (int j = 0; j < 16; j++)
            bus_write32(g_i960.rcache_frame_addr[i] + j * 4,
                        j == 2 ? rip : g_i960.rcache[i][j]);
    }
}

/* Called on entry to <setjmp>, after its frame is made: the newest cached
 * frame is its caller's. Keep those locals for the catch that owns it. */
static void guest_setjmp_enter(void)
{
    flush_rcache();
    int top = g_i960.rcache_pos - 1;
    if (top < 0) return;
    for (jcatch_t *k = s_jcatch; k; k = k->up) {
        if (k->fp == g_i960.rcache_frame_addr[top]) {
            memcpy(k->locals, g_i960.rcache[top], sizeof(k->locals));
            k->locals[2] = g_i960.r[2];     /* hardware layout, as above */
            k->have_locals = true;
            return;
        }
    }
}

/* Called on entry to <longjmp>. Does not return if a catch owns the frame. */
static void guest_longjmp_enter(void)
{
    uint32_t buf = I960_G(0);
    uint32_t fp  = bus_read32(buf + 0xC) & ~0x3Fu;
    for (jcatch_t *k = s_jcatch; k; k = k->up) {
        if (k->fp == fp) {
            k->buf = buf;
            k->value = I960_G(1);
            longjmp(k->jb, 1);
        }
    }
    flush_rcache();     /* no catch: let the lifted code read real frames */
}

/* Put the guest back into <caller>'s frame as longjmp left it. */
static uint32_t guest_resume(jcatch_t *k)
{
    uint32_t buf = k->buf;

    /* Frames below the target are the callers <caller> will return into;
     * they go to memory, where a ret with an empty cache looks. Frames
     * above it are dead. */
    for (int i = 0; i < g_i960.rcache_pos; i++)
        if (g_i960.rcache_frame_addr[i] < k->fp)
            for (int j = 0; j < 16; j++)
                bus_write32(g_i960.rcache_frame_addr[i] + j * 4,
                            g_i960.rcache[i][j]);
    g_i960.rcache_pos = 0;

    if (k->have_locals)
        memcpy(g_i960.r, k->locals, sizeof(k->locals));
    else
        for (int j = 0; j < 16; j++)
            g_i960.r[j] = bus_read32(k->fp + j * 4);
    g_i960.r[0] = bus_read32(buf + 0x0);     /* PFP */
    g_i960.r[1] = bus_read32(buf + 0x4);     /* SP  */
    g_i960.r[2] = bus_read32(buf + 0x8);     /* RIP */
    I960_FP     = k->fp;
    I960_G(0)   = k->value;
    return g_i960.r[2];
}

/* MODEL2_TRACE=N prints the first N dispatches, indented by call depth.
 * The last line before a hang names the function that is spinning. */
static long s_trace_left = -1;

/* A tail transfer the function that made it has asked the dispatcher to run
 * once it returns: 0 for none, 1 to pop the frame if the target is missing
 * (fall-throughs and branches), 2 to leave it (an indirect bx). */
static uint32_t s_tail_addr;
static int s_tail_state;

/* ---- Processor reinitialisation ----
 *
 * A reinitialize IAC restarts the i960 at a new IP with nothing of the old
 * context left. On the board that is instant; here the old context is a C
 * stack of lifted functions, and returning out of the one that sent the IAC
 * only lands in its caller, which carries on as if nothing happened. HOTD
 * leaves its test menu that way - 0x13A70 sends the IAC and returns into the
 * main loop, which never returns - so the game sat on a black screen instead
 * of restarting attract. func_table_run_root() marks the bottom of the stack;
 * the IAC unwinds straight to it, and the caller starts again at the new IP. */
static jmp_buf s_root_jb;
static bool    s_root_active;

bool func_table_run_root(uint32_t i960_addr)
{
    if (setjmp(s_root_jb)) {
        s_root_active = false;
        return true;
    }
    s_root_active = true;
    bool ok = func_table_call(i960_addr);
    s_root_active = false;
    return ok;
}

void func_table_unwind_root(void)
{
    if (!s_root_active)
        return;
    /* Everything the abandoned C frames were tracking goes with them. */
    s_call_depth = 0;
    s_jcatch = NULL;
    s_tail_state = 0;
    g_i960.rcache_pos = 0;
    model2recomp_field_abandon();
    longjmp(s_root_jb, 1);
}

static bool call_one(uint32_t i960_addr)
{
    if (s_trace_left < 0) {
        const char *e = getenv("MODEL2_TRACE");
        s_trace_left = e ? strtol(e, NULL, 10) : 0;
    }
    if (s_trace_left > 0) {
        s_trace_left--;
        printf("%*s0x%08X\n", s_call_depth, "", i960_addr);
        fflush(stdout);
    }

    i960_func_t func = func_table_lookup(i960_addr);
    if (!func) {
        if (getenv("MODEL2_MISSFROM")) {
            static int b = 60;
            if (b > 0) {
                b--;
                fprintf(stderr, "[miss] 0x%08X from 0x%08X\n",
                        i960_addr, g_cur_func);
            }
        } else if (miss_is_new(i960_addr)) {
            printf("[func_table] MISS: no function at 0x%08X\n", i960_addr);
        }
        return false;
    }

    /* The guest address at each level of host nesting, so an overflow can say
     * what filled the stack rather than only what happened to be called last:
     * the address at the top is usually an innocent leaf, and the culprit is
     * whatever repeats underneath it - a loop split across functions recurses
     * once per iteration, a leaked frame once per field. */
    if (!s_stack)
        s_stack = calloc((size_t)func_table_max_depth() + 1, sizeof(*s_stack));

    if (s_call_depth >= func_table_max_depth()) {
        fprintf(stderr, "[func_table] ERROR: Max call depth (%d) exceeded at 0x%08X\n",
                func_table_max_depth(), i960_addr);
        static bool explained;
        if (!explained && s_stack) {
            explained = true;
            /* Count the stack's addresses and name the ten most common. */
            enum { SLOTS = 4096 };
            static uint32_t addr[SLOTS], hits[SLOTS];
            for (int i = 0; i < s_call_depth; i++) {
                uint32_t h = hash_addr(s_stack[i]) & (SLOTS - 1);
                while (hits[h] && addr[h] != s_stack[i]) h = (h + 1) & (SLOTS - 1);
                addr[h] = s_stack[i]; hits[h]++;
            }
            fprintf(stderr, "[func_table] the stack is mostly:");
            for (int n = 0; n < 10; n++) {
                int best = -1;
                for (int h = 0; h < SLOTS; h++)
                    if (hits[h] && (best < 0 || hits[h] > hits[best])) best = h;
                if (best < 0) break;
                fprintf(stderr, " %08X x%u", addr[best], hits[best]);
                hits[best] = 0;
            }
            fprintf(stderr, "\n[func_table] innermost:");
            for (int i = s_call_depth - 1; i >= 0 && i >= s_call_depth - 16; i--)
                fprintf(stderr, " %08X", s_stack[i]);
            fprintf(stderr, "\n");
        }
        return false;
    }

    if (s_stack) s_stack[s_call_depth] = i960_addr;
    s_call_depth++;
    g_dispatches++;
    {
        /* MODEL2_CALLERS=0xADDR counts who dispatches to one function. */
        static uint32_t s_watch_fn = 1;
        if (s_watch_fn == 1) {
            const char *e = getenv("MODEL2_CALLERS");
            s_watch_fn = e ? (uint32_t)strtoul(e, NULL, 0) : 0;
        }
        uint32_t key = (s_watch_fn && i960_addr == s_watch_fn)
                     ? g_cur_func : i960_addr;
        if (s_watch_fn && i960_addr != s_watch_fn)
            key = 0;
        uint32_t h = hash_addr(key) & PROF_MASK;
        while (s_prof_addr[h] && s_prof_addr[h] != key)
            h = (h + 1) & PROF_MASK;
        s_prof_addr[h] = key;
        s_prof_hits[h]++;
    }
    s_ring[s_ring_pos] = i960_addr; s_ring_pos = (s_ring_pos + 1) & 31;
    uint32_t prev = g_cur_func; g_cur_func = i960_addr;
    uint32_t sp_in = g_i960.r[1];

    if (i960_addr == s_jmp_set && s_jmp_set)
        guest_setjmp_enter();
    else if (i960_addr == s_jmp_long && s_jmp_long)
        guest_longjmp_enter();

    if (i960_addr == s_jmp_caller && s_jmp_caller) {
        /* Everything the resumed path reads lives in k, which setjmp's
         * caveat about locals does not touch: it is not modified between
         * setjmp and longjmp in this frame. */
        jcatch_t k;
        memset(&k, 0, sizeof(k));
        k.fp = I960_FP;
        k.depth = s_call_depth;
        k.up = s_jcatch;
        s_jcatch = &k;
        if (setjmp(k.jb)) {
            s_call_depth = k.depth;
            g_cur_func = i960_addr;
            s_jcatch = &k;
            uint32_t ip = guest_resume(&k);
            i960_func_t cont = func_table_lookup(ip);
            if (cont) {
                cont();
            } else {
                static int told;
                if (told++ < 4)
                    fprintf(stderr, "[func_table] longjmp resumes at 0x%08X, "
                            "which is not a lifted entry - add it as a hint\n", ip);
                i960_do_ret();
            }
        } else {
            func();
        }
        s_jcatch = k.up;
    } else {
        func();
    }

    /*
     * MODEL2_LEAK names functions that return with the guest stack higher than
     * they found it. Only the innermost is reported, since a leak shows up in
     * every caller above it too; that innermost one is the function whose
     * generated C has a path that never reaches its "ret".
     *
     * Function discovery is what produces them: a data table following a "ret"
     * looks like an entry point, splits the real function in two, and a path
     * through the far half falls off the end. One leaked frame per field is
     * enough for the stack to climb into the PRCB within a minute.
     */
    static int s_child_leaked;
    int child_leaked = s_child_leaked;
    s_child_leaked = 0;
    /* A function that tail-transfers has not returned yet in guest terms:
     * its frame is still live, and the target's "ret" is what pops it. */
    if (g_i960.r[1] > sp_in && !s_tail_state) {
        s_child_leaked = 1;
        static int budget = 40;
        if (!child_leaked && budget > 0 && getenv("MODEL2_LEAK")) {
            budget--;
            fprintf(stderr, "[leak] %08X left sp %08X -> %08X\n",
                    i960_addr, sp_in, g_i960.r[1]);
            if (getenv("MODEL2_LEAKPATH")) {
                fprintf(stderr, "  path:");
                for (int i = 0; i < 24; i++)
                    fprintf(stderr, " %08X",
                            s_ring[(s_ring_pos + i) & 31]);
                fprintf(stderr, "\n");
            }
        }
    }

    g_cur_func = prev;
    s_call_depth--;
    return true;
}

/*
 * A fall-through or a branch into another lifted function is a jump, not a
 * call, but dispatching it from inside the C function that made it nests one
 * host frame per transfer. Two functions that jump to each other then recurse
 * once per pass, which is what a loop the lifter split in two becomes - HOTD's
 * main loop is entered in the middle from its start-up code, so its back edge
 * crosses a function boundary and the game hit the call-depth cap after ten
 * thousand frames. The lifted code records the transfer here and returns, and
 * func_table_call runs it at the same depth.
 *
 * The one place that has to keep nesting is the function a guest setjmp is
 * caught in: a longjmp unwinds the host stack to it, and the rest of that
 * guest frame must still be running inside it when that happens.
 */
bool func_table_call(uint32_t i960_addr);

void func_table_tail(uint32_t i960_addr, bool pop_on_miss)
{
    if (s_jcatch && s_jcatch->depth == s_call_depth) {
        if (!func_table_call(i960_addr) && pop_on_miss)
            i960_do_ret();
        return;
    }
    s_tail_addr = i960_addr;
    s_tail_state = pop_on_miss ? 1 : 2;
}

bool func_table_call(uint32_t i960_addr)
{
    if (!call_one(i960_addr))
        return false;
    while (s_tail_state) {
        uint32_t t = s_tail_addr;
        bool pop = s_tail_state == 1;
        s_tail_state = 0;
        if (!call_one(t) && pop)
            i960_do_ret();
    }
    return true;
}
