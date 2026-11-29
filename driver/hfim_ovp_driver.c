/* SPDX-FileCopyrightText: 2026 HI-REST and the HFIM contributors */
/* SPDX-License-Identifier: MIT */

/*
 * hfim-ovp-driver - HFIM's native OVP runtime driver (protocol v5).
 *
 * One process runs one HFIM attempt: a golden or a single register fault,
 * on one RV64 hart of the HFIM bare-metal virt map. It is driven by the
 * HFIM host over stdin/stdout; see ../PROTOCOL.md for the records.
 *
 * The driver does NO fault arithmetic. It stops the hart where the host
 * asked, reports the original register value, writes the value the host
 * sends back (derived in fim/core/fault_models.py), reads it back, and
 * resumes only when the host says so.
 *
 * Built against the licensed OVP/Imperas OP host interface (op/op.h).
 */

#include <errno.h>
#include <float.h>
#include <stdarg.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "op/op.h"

#define PROTOCOL_VERSION 5
#define MAX_HARTS        4   /* harts of one processor */
#define WATCH_GUARD      8   /* watchpoint stops in a row with no instruction retired */
#define MODULE_NAME      "hfim"
#define MAX_OBSERVE      32
#define LINE_MAX_LEN     4096

/* The HFIM bare-metal virt map (the map HFIM's riscv64 startup links for). */
#define TEST_DEV_BASE    0x00100000ULL
#define TEST_DEV_SIZE    0x1000ULL
#define CONSOLE_BASE     0x10000000ULL
#define CONSOLE_SIZE     0x100ULL
#define VECTOR_BASE      0x0ULL
#define VECTOR_SIZE      0x1000ULL

#define TEST_PASS        0x5555u
#define TEST_FAIL        0x3333u

typedef struct {
    char   name[256];
    Uns64  addr;
    Uns32  size;
} observeT;

static struct {
    const char *program;
    const char *variant;
    const char *console;
    Uns64       ramBase;
    Uns64       ramSize;
    Uns64       initAddr;
    Uns64       exitAddr;
    Uns64       budget;        /* absolute instruction budget, 0 = none */
    observeT    observe[MAX_OBSERVE];
    int         nObserve;
    int         listRegisters;
    const char *windowHits;    /* golden: per-PC window histogram file */
    Uns64       stackLo;       /* golden: sp range (lo, hi] for sp_min */
    Uns64       stackHi;
    Uns32       harts;         /* numHarts of the processor (1: one hart, no SMP container) */
    Flt64       timeSlice;     /* seconds; 0 = the simulator's own (set with harts > 1) */
} opt = {
    .variant = "RV64GC",
    .harts   = 1,
    .ramBase = 0x80000000ULL,
    .ramSize = 0x08000000ULL,
};

static FILE *consoleFile;
static optProcessorP cpu;              /* the processor (an SMP container when harts > 1) */
static optProcessorP harts[MAX_HARTS];  /* its harts; harts[0] == cpu with one hart */
static optProcessorP wcpu;             /* the hart a fault's register is read and written on */
static Uns64 sliceQ;                   /* harts > 1: one hart's instructions per slice; 0: none */
static char  sliceWhy[160];            /* why sliceQ is 0 */

/* Test-device write seen (the guest's own exit path). */
static Bool  testWritten;
static Uns32 testValue;

/* --- protocol output ---------------------------------------------------- */

static void emit(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void emit(const char *fmt, ...) {
    va_list ap;
    fputs("@hfim ", stdout);
    va_start(ap, fmt);
    vfprintf(stdout, fmt, ap);
    va_end(ap);
    fputc('\n', stdout);
    fflush(stdout);
}

static void fail(const char *what, const char *detail) {
    emit("ERROR what=%s detail=%s", what, detail ? detail : "-");
    exit(3);
}

/* Read one host record; returns 0 on EOF. */
static int readRecord(char *buf, size_t len) {
    if (!fgets(buf, (int)len, stdin)) {
        return 0;
    }
    buf[strcspn(buf, "\r\n")] = 0;
    return 1;
}

/* Value of key=... in a record, or NULL. */
static const char *field(const char *rec, const char *key, char *out, size_t len) {
    size_t klen = strlen(key);
    const char *p = rec;
    while ((p = strstr(p, key))) {
        if ((p == rec || p[-1] == ' ') && p[klen] == '=') {
            const char *v = p + klen + 1;
            size_t n = strcspn(v, " ");
            if (n >= len) n = len - 1;
            memcpy(out, v, n);
            out[n] = 0;
            return out;
        }
        p += klen;
    }
    return NULL;
}

static Uns64 parseU64(const char *s, const char *what) {
    char *end;
    errno = 0;
    unsigned long long v = strtoull(s, &end, 0);
    if (errno || *end) {
        fail("bad_number", what);
    }
    return (Uns64)v;
}

/* --- devices ------------------------------------------------------------ */

static OP_BUS_SLAVE_READ_FN(consoleRead) {
    Uns8 *d = (Uns8 *)data;
    memset(d, 0, bytes);
    /* LSR (offset 5): transmitter empty and idle, so polling writers proceed. */
    if ((addr - CONSOLE_BASE) == 5 && bytes >= 1) {
        d[0] = 0x60;
    }
}

static OP_BUS_SLAVE_WRITE_FN(consoleWrite) {
    if ((addr - CONSOLE_BASE) == 0 && consoleFile) {
        fputc(((const Uns8 *)data)[0], consoleFile);
        fflush(consoleFile);
    }
}

static OP_BUS_SLAVE_READ_FN(testRead) {
    memset(data, 0, bytes);
}

static OP_BUS_SLAVE_WRITE_FN(testWrite) {
    Uns32 v = 0;
    memcpy(&v, data, bytes < 4 ? bytes : 4);
    testWritten = True;
    testValue   = v;
    opProcessorFinish(cpu, 0);
}

/* --- platform ----------------------------------------------------------- */


static OP_CONSTRUCT_FN(construct) {
    const char *model = opVLNVString(0, "riscv.ovpworld.org", "processor", "riscv",
                                     "1.0", OP_PROCESSOR, OP_VLNV_FATAL);
    optBusP bus = opBusNew(mi, "bus", 32, 0, 0);

    if (opt.harts == 1) {
        cpu = opProcessorNew(
            mi, model, "hart0",
            OP_CONNECTIONS(OP_BUS_CONNECTIONS(
                OP_BUS_CONNECT(bus, "INSTRUCTION"),
                OP_BUS_CONNECT(bus, "DATA"))),
            OP_PARAMS(OP_PARAM_STRING_SET("variant", opt.variant)));
    } else {
        /* One processor with numHarts leaf harts on
           the same bus. */
        cpu = opProcessorNew(
            mi, model, "cpu",
            OP_CONNECTIONS(OP_BUS_CONNECTIONS(
                OP_BUS_CONNECT(bus, "INSTRUCTION"),
                OP_BUS_CONNECT(bus, "DATA"))),
            OP_PARAMS(OP_PARAM_STRING_SET("variant", opt.variant),
                      OP_PARAM_UNS32_SET("numHarts", opt.harts)));
    }

    opMemoryNew(mi, "ram", OP_PRIV_RWX, opt.ramSize - 1,
                OP_CONNECTIONS(OP_BUS_CONNECTIONS(
                    OP_BUS_CONNECT(bus, "sp", .slave = 1,
                                   .addrLo = opt.ramBase,
                                   .addrHi = opt.ramBase + opt.ramSize - 1))), 0);

    /* A page at the reset trap vector, so a taken trap fetches and stops at
       the vector breakpoint instead of faulting the fetch. */
    opMemoryNew(mi, "vector", OP_PRIV_RWX, VECTOR_SIZE - 1,
                OP_CONNECTIONS(OP_BUS_CONNECTIONS(
                    OP_BUS_CONNECT(bus, "vp", .slave = 1,
                                   .addrLo = VECTOR_BASE,
                                   .addrHi = VECTOR_BASE + VECTOR_SIZE - 1))), 0);

    opBusSlaveNew(bus, "console", 0, OP_PRIV_RW, CONSOLE_BASE,
                  CONSOLE_BASE + CONSOLE_SIZE - 1, consoleRead, consoleWrite, 0, 0);
    opBusSlaveNew(bus, "testdev", 0, OP_PRIV_RW, TEST_DEV_BASE,
                  TEST_DEV_BASE + TEST_DEV_SIZE - 1, testRead, testWrite, 0, 0);
}

static optModuleAttr modelAttrs = {
    .versionString = OP_VERSION,
    .type          = OP_PLATFORM,
    .name          = MODULE_NAME,
    .releaseStatus = OP_UNSET,
    .purpose       = OP_PP_BAREMETAL,
    .visibility    = OP_VISIBLE,
    .constructCB   = construct,
};

/* --- register access ---------------------------------------------------- */

/* "pc" is not a named register of the model; it goes through
 * opProcessorPC/opProcessorPCSet. */
static Uns64 regReadOn(optProcessorP p, const char *name) {
    if (!strcmp(name, "pc")) {
        return (Uns64)opProcessorPC(p);
    }
    Uns8 buf[16] = {0};
    if (!opProcessorRegReadByName(p, name, buf)) {
        fail("reg_read", name);
    }
    Uns64 v;
    memcpy(&v, buf, sizeof v);
    return v;
}

static Uns64 regRead(const char *name) { return regReadOn(wcpu, name); }

static void regWrite(const char *name, Uns64 v) {
    if (!strcmp(name, "pc")) {
        opProcessorPCSet(wcpu, (Addr)v);
        return;
    }
    Uns8 buf[16] = {0};
    memcpy(buf, &v, sizeof v);
    if (!opProcessorRegWriteByName(wcpu, name, buf)) {
        fail("reg_write", name);
    }
}

/* --- memory access (bytes as the guest holds them; no arithmetic) ------ */

static Bool memRead(Uns64 addr, Uns8 *buf, Uns32 size) {
    return opProcessorRead(harts[0], addr, buf, 1, size, True, OP_HOSTENDIAN_TARGET);
}

static Bool memWrite(Uns64 addr, const Uns8 *buf, Uns32 size) {
    return opProcessorWrite(harts[0], addr, buf, 1, size, True, OP_HOSTENDIAN_TARGET);
}

static void toHex(const Uns8 *buf, Uns32 size, char *out) {
    for (Uns32 i = 0; i < size; i++) sprintf(out + 2 * i, "%02x", buf[i]);
    out[2 * size] = 0;
}

static Bool fromHex(const char *hex, Uns8 *buf, Uns32 size) {
    if (strlen(hex) != 2 * size) return False;
    for (Uns32 i = 0; i < size; i++) {
        unsigned v;
        if (sscanf(hex + 2 * i, "%2x", &v) != 1) return False;
        buf[i] = (Uns8)v;
    }
    return True;
}

static void listRegisters(void) {
    optRegP r = 0;
    char line[LINE_MAX_LEN];
    size_t used = 0;
    line[0] = 0;
    while ((r = opProcessorRegNext(harts[0], r))) {
        const char *n = opRegName(r);
        size_t len = strlen(n);
        if (used + len + 2 >= sizeof line) {
            emit("REGS names=%s", line);
            used = 0; line[0] = 0;
        }
        if (used) line[used++] = ',';
        memcpy(line + used, n, len + 1);
        used += len;
    }
    if (used) emit("REGS names=%s", line);
}

/* --- observables -------------------------------------------------------- */

static void emitObservables(void) {
    for (int i = 0; i < opt.nObserve; i++) {
        observeT *o = &opt.observe[i];
        Uns8 *buf = calloc(o->size ? o->size : 1, 1);
        Bool ok = opProcessorRead(harts[0], o->addr, buf, 1, o->size, True,
                                  OP_HOSTENDIAN_TARGET);
        char *hex = calloc(2 * o->size + 1, 1);
        for (Uns32 j = 0; j < o->size; j++) {
            sprintf(hex + 2 * j, "%02x", buf[j]);
        }
        emit("OBS name=%s addr=0x%" PRIx64 " size=%u ok=%d bytes=%s",
             o->name, (uint64_t)o->addr, o->size, ok ? 1 : 0,
             o->size ? hex : "-");
        free(hex);
        free(buf);
    }
}

/* --- command line ------------------------------------------------------- */

/* --- golden window histogram ------------------------------------------- */

#define MAX_VISITS 16   /* the first visiting harts kept per pc (multihart-bpdraw) */
typedef struct {
    Uns64 pc, n;
    Uns8  seen;               /* harts that visited, one bit each */
    Uns8  nv;                 /* visits recorded in v[] */
    Uns8  v[MAX_VISITS];      /* the first visits' harts, in order */
} hitT;
static hitT  *hits;
static Uns64  hitsCap, hitsLen;

static void hitAddHart(Uns64 pc, int hart) {
    if (!hits || 2 * (hitsLen + 1) > hitsCap) {
        Uns64 cap = hitsCap ? 2 * hitsCap : 1024;
        hitT *t = calloc(cap, sizeof *t);
        if (!t) fail("histogram", "out of memory");
        for (Uns64 i = 0; i < hitsCap; i++) {
            if (!hits[i].n) continue;
            Uns64 j = (hits[i].pc >> 1) & (cap - 1);
            while (t[j].n) j = (j + 1) & (cap - 1);
            t[j] = hits[i];
        }
        free(hits);
        hits = t;
        hitsCap = cap;
    }
    Uns64 j = (pc >> 1) & (hitsCap - 1);
    while (hits[j].n && hits[j].pc != pc) j = (j + 1) & (hitsCap - 1);
    if (!hits[j].n) { hits[j].pc = pc; hitsLen++; }
    hits[j].n++;
    if (hart >= 0) {
        hits[j].seen |= (Uns8)(1u << hart);
        if (hits[j].nv < MAX_VISITS) hits[j].v[hits[j].nv++] = (Uns8)hart;
    }
}

static void hitAdd(Uns64 pc) { hitAddHart(pc, -1); }

static void hitsWrite(const char *path) {
    FILE *f = fopen(path, "w");
    if (!f) fail("window_hits", path);
    for (Uns64 i = 0; i < hitsCap; i++) {
        if (!hits[i].n) continue;
        fprintf(f, "0x%" PRIx64 " %" PRIu64, hits[i].pc, hits[i].n);
        /* a pc several harts visited: the order of its first visits */
        if (hits[i].seen & (hits[i].seen - 1)) {
            fprintf(f, " v=");
            for (Uns8 k = 0; k < hits[i].nv; k++) fprintf(f, "%s%u", k ? "," : "", hits[i].v[k]);
        }
        fprintf(f, "\n");
    }
    fclose(f);
}

static void usage(void) {
    fprintf(stderr,
        "usage: hfim-ovp-driver --program ELF --init-addr A --exit-addr A\n"
        "           [--variant V] [--ram-base A] [--ram-size N] [--budget N]\n"
        "           [--observe name:addr:size]... [--console FILE]\n"
        "           [--window-hits FILE] [--stack-range LO:HI]\n"
        "           [--harts N] [--time-slice SECONDS] [--list-registers]\n");
    exit(2);
}

static void parseArgs(int argc, const char *argv[]) {
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = (i + 1 < argc) ? argv[i + 1] : NULL;
        if (!strcmp(a, "--list-registers")) { opt.listRegisters = 1; continue; }
        if (!v) usage();
        if      (!strcmp(a, "--program"))   opt.program  = v;
        else if (!strcmp(a, "--variant"))   opt.variant  = v;
        else if (!strcmp(a, "--console"))   opt.console  = v;
        else if (!strcmp(a, "--ram-base"))  opt.ramBase  = parseU64(v, a);
        else if (!strcmp(a, "--ram-size"))  opt.ramSize  = parseU64(v, a);
        else if (!strcmp(a, "--init-addr")) opt.initAddr = parseU64(v, a);
        else if (!strcmp(a, "--exit-addr")) opt.exitAddr = parseU64(v, a);
        else if (!strcmp(a, "--budget"))    opt.budget   = parseU64(v, a);
        else if (!strcmp(a, "--window-hits")) opt.windowHits = v;
        else if (!strcmp(a, "--harts")) {
            opt.harts = (Uns32)parseU64(v, a);
            if (opt.harts < 1 || opt.harts > MAX_HARTS) fail("bad_harts", v);
        }
        else if (!strcmp(a, "--time-slice")) {
            char *end = NULL;
            opt.timeSlice = strtod(v, &end);
            if (!end || *end || !(opt.timeSlice > 0)) fail("bad_time_slice", v);
        }
        else if (!strcmp(a, "--stack-range")) {
            char tmp[128];
            snprintf(tmp, sizeof tmp, "%s", v);
            char *c = strchr(tmp, ':');
            if (!c) fail("bad_stack_range", v);
            *c = 0;
            opt.stackLo = parseU64(tmp, "stack lo");
            opt.stackHi = parseU64(c + 1, "stack hi");
        }
        else if (!strcmp(a, "--observe")) {
            if (opt.nObserve >= MAX_OBSERVE) fail("too_many_observables", v);
            observeT *o = &opt.observe[opt.nObserve++];
            char tmp[256];
            snprintf(tmp, sizeof tmp, "%s", v);
            char *c1 = strchr(tmp, ':');
            char *c2 = c1 ? strchr(c1 + 1, ':') : NULL;
            if (!c1 || !c2) fail("bad_observe", v);
            *c1 = 0; *c2 = 0;
            snprintf(o->name, sizeof o->name, "%s", tmp);
            o->addr = parseU64(c1 + 1, "observe addr");
            o->size = (Uns32)parseU64(c2 + 1, "observe size");
        } else usage();
        i++;
    }
    if (!opt.program) usage();
    if (!opt.listRegisters && (!opt.initAddr || !opt.exitAddr)) usage();
    if (opt.harts > 1 && opt.stackHi) {
        /* The SP envelope is one hart's (.stack-live is refused with
           several harts). */
        fail("bad_option", "--stack-range with --harts > 1");
    }
}

/* --- harts ------------------------------------------------------------- */

static int hartIndex(optProcessorP p) {
    for (Uns32 h = 0; h < opt.harts; h++) if (harts[h] == p) return (int)h;
    return -1;
}

/* Every hart's retired instructions, summed: QEMU's global count. */
static Uns64 totalCount(void) {
    Uns64 n = 0;
    for (Uns32 h = 0; h < opt.harts; h++) n += opProcessorICount(harts[h]);
    return n;
}

/* " counts=c0,c1,..": each hart's own retired count (empty with one hart). */
static void hartCounts(char *out, size_t len) {
    out[0] = 0;
    if (opt.harts == 1) return;
    size_t used = (size_t)snprintf(out, len, " counts=");
    for (Uns32 h = 0; h < opt.harts && used < len; h++) {
        used += (size_t)snprintf(out + used, len - used, "%s%" PRIu64, h ? "," : "",
                                 (uint64_t)opProcessorICount(harts[h]));
    }
}

/* --- boundary trace (diagnostic) --------------------------------------- */

/* With several harts, the stops around each change of the reporting hart
   (a quantum boundary) and the run's events, as non-record lines in the
   driver's log: every hart's count and pc at those stops. Bounded; it
   changes no stop, schedule or record. */
#define TRACE_LINES 400
static long  trSeq;
static int   trLast = -1, trAfter, trLines, trPrevShown;
static char  trPrev[512];

static void traceStop(int h, optStopReason sr, Bool initSeen, Bool pending, Bool event) {
    if (opt.harts == 1 || trLines >= TRACE_LINES) return;
    char buf[512];
    const char *why = sr == OP_SR_BP_ICOUNT ? "icount" : sr == OP_SR_BP_ADDRESS ? "addr" : "other";
    size_t u = (size_t)snprintf(buf, sizeof buf, "hfim-trace seq=%ld hart=%d reason=%s init=%d "
                                "step_pending=%d counts=", trSeq, h, why, initSeen ? 1 : 0,
                                pending ? 1 : 0);
    for (Uns32 g = 0; g < opt.harts && u < sizeof buf; g++) {
        u += (size_t)snprintf(buf + u, sizeof buf - u, "%s%" PRIu64, g ? "," : "",
                              (uint64_t)opProcessorICount(harts[g]));
    }
    u += (size_t)snprintf(buf + u, sizeof buf - u, " pcs=");
    for (Uns32 g = 0; g < opt.harts && u < sizeof buf; g++) {
        u += (size_t)snprintf(buf + u, sizeof buf - u, "%s0x%" PRIx64, g ? "," : "",
                              (uint64_t)opProcessorPC(harts[g]));
    }
    Bool sw = trLast >= 0 && h != trLast;
    if (sw && !trPrevShown && trPrev[0]) { fprintf(stderr, "%s\n", trPrev); trLines++; }
    Bool show = sw || event || trAfter > 0;
    if (show) { fprintf(stderr, "%s\n", buf); fflush(stderr); trLines++; }
    if (sw) trAfter = 2;
    else if (trAfter > 0) trAfter--;
    memcpy(trPrev, buf, sizeof trPrev);
    trPrevShown = show;
    trLast = h;
    trSeq++;
}

/* --- slice edges with several harts ------------------------------------- */

/* An address breakpoint at the pc a hart ends its slice on is reported at
   the end of that slice, before the other harts run, though the hart only
   executes that pc when it resumes; an instruction-count stop reached by
   a slice's last instruction is reported when the hart resumes. So no address breakpoint is armed on a hart across the end of
   its slice: at its count Q-1 (Q = sliceQ) the hart steps its last
   instruction with them cleared; that step's stop arrives on the resume,
   where they are armed again and one at the pc reached reports then, at
   the instant it is executed. */
enum { BP_INIT, BP_EXIT, BP_VEC, BP_PC, BP_N };
static Bool  bpArmed[MAX_HARTS][BP_N];
static Bool  edgePending[MAX_HARTS];
static Uns64 edgeOthers[MAX_HARTS];   /* the other harts' counts summed at the edge stop */
static Uns64 coordStop;               /* the coordinate mode: the staged hart's count to stop at (0: none) */
static Uns32 coordHart;

static void bpSet(Uns32 h, int k, Addr a, Bool want) {
    if (want == bpArmed[h][k]) return;
    if (want) opProcessorBreakpointAddrSet(harts[h], a);
    else      opProcessorBreakpointAddrClear(harts[h], a);
    bpArmed[h][k] = want;
}

static Uns64 othersCount(Uns32 h) {
    Uns64 n = 0;
    for (Uns32 g = 0; g < opt.harts; g++) if (g != h) n += opProcessorICount(harts[g]);
    return n;
}

/* Breakpoint mode with several harts: hart h runs on after a stop. At its
   count Q-1 its last instruction of the slice is stepped with no address
   breakpoint armed (edgePending); otherwise the breakpoints it should have
   are armed (the target's only when `wantPc`, cleared for a step over it)
   and its count breakpoint set to its next edge, its budget, or one
   instruction for a step. False: its budget is spent. */
static Bool edgeContinue(Uns32 h, Bool wantInit, Bool wantPc, Bool step,
                         Addr initA, Addr exitA, Addr vecA, Addr pcA) {
    Uns64 now = opProcessorICount(harts[h]);
    if (opt.budget && opt.budget <= now) return False;
    if (now % sliceQ == sliceQ - 1) {
        for (int k = 0; k < BP_N; k++) {
            Addr a = k == BP_INIT ? initA : k == BP_EXIT ? exitA : k == BP_VEC ? vecA : pcA;
            bpSet(h, k, a, False);
        }
        edgePending[h] = True;
        edgeOthers[h]  = othersCount(h);
        opProcessorBreakpointICountSet(harts[h], 1);
        return True;
    }
    bpSet(h, BP_INIT, initA, wantInit);
    bpSet(h, BP_EXIT, exitA, True);
    bpSet(h, BP_VEC, vecA, True);
    bpSet(h, BP_PC, pcA, wantPc && !step);
    Uns64 d = step ? 1 : (sliceQ - 1) - now % sliceQ;
    if (opt.budget && opt.budget - now < d) d = opt.budget - now;
    if (coordStop && h == coordHart && coordStop > now && coordStop - now < d) d = coordStop - now;
    opProcessorBreakpointICountSet(harts[h], d);
    return True;
}

/* --- run ---------------------------------------------------------------- */

enum { PHASE_ARMED, PHASE_RUNNING };

int main(int argc, const char *argv[]) {
    parseArgs(argc, argv);

    if (opt.console) {
        consoleFile = fopen(opt.console, "wb");
        if (!consoleFile) fail("console_open", opt.console);
    }

    opSessionInit(OP_VERSION);
    optModuleP mi = opRootModuleNew(&modelAttrs, MODULE_NAME,
                                    OP_PARAMS(OP_PARAM_BOOL_SET(OP_FP_STOPONCONTROLC, 1)));
    if (!cpu) fail("processor", "model not instantiated");

    if (!opProcessorApplicationLoad(cpu, opt.program,
                                    OP_LDR_SET_START | OP_LDR_FAIL_IS_ERROR, 0)) {
        fail("load", opt.program);
    }

    /* Leave the construction phase: register access needs pre-simulation. */
    opRootModulePreSimulate(mi);

    char hartInfo[1024] = "";
    if (opt.harts == 1) {
        harts[0] = cpu;
    } else {
        /* The leaves of the SMP processor, in the model's order, each
           with its name, start pc and mhartid as the model reports them. */
        Uns32 n = 0;
        for (optProcessorP c = opProcessorChild(cpu); c; c = opProcessorSiblingNext(c)) {
            if (n < MAX_HARTS) harts[n] = c;
            n++;
        }
        if (n != opt.harts) {
            char d[96];
            snprintf(d, sizeof d, "numHarts=%u gave %u child processors", opt.harts, n);
            fail("harts", d);
        }
        char names[512] = "", pcs[256] = "", ids[128] = "";
        size_t un = 0, up = 0, ui = 0;
        for (Uns32 h = 0; h < n; h++) {
            if (!opProcessorIsLeaf(harts[h])) fail("harts", "a child processor is not a leaf");
            un += (size_t)snprintf(names + un, sizeof names - un, "%s%s", h ? "," : "",
                                   opObjectName((optObjectP)harts[h]));
            up += (size_t)snprintf(pcs + up, sizeof pcs - up, "%s0x%" PRIx64, h ? "," : "",
                                   (uint64_t)opProcessorPC(harts[h]));
            ui += (size_t)snprintf(ids + ui, sizeof ids - ui, "%s%" PRIu64, h ? "," : "",
                                   (uint64_t)regReadOn(harts[h], "mhartid"));
        }
        /* The scheduling quantum is the package's, set here and
           reported as the simulator then holds it. */
        if (opt.timeSlice > 0 && !opRootModuleSetSimulationTimeSlice(mi, opt.timeSlice)) {
            fail("time_slice", "not accepted");
        }
        /* The instructions of one hart in one slice, from the slice
           the simulator holds and each hart's MIPS rate (OP_FP_MIPS, the
           model's own unless configured). Only computed and reported here:
           the paths that depend on it (breakpoint mode and the stepping
           golden with several harts) refuse a run without it, and check it
           against each change of the running hart; the others do not use
           it. */
        Flt64 slice = opRootModuleGetSimulationTimeSlice(mi), mips = 0;
        Bool  mipsSet = False, mipsSame = True;
        for (Uns32 h = 0; h < n; h++) {
            Bool set = False;
            Flt64 m = opObjectParamDoubleValue((optObjectP)harts[h], OP_FP_MIPS, &set);
            if (h && m != mips) mipsSame = False;
            mips = m;
            mipsSet = mipsSet || set;
        }
        sliceQ = 0;
        snprintf(sliceWhy, sizeof sliceWhy, "the harts' MIPS rates differ");
        if (mipsSame) {
            Flt64 q = slice * mips * 1e6;
            /* finite, positive and below 2^53 before the cast; whole to
               within the rounding of the product (a few ulps of q) */
            if (!(q >= 2.0 && q < 9007199254740992.0)) {
                snprintf(sliceWhy, sizeof sliceWhy, "time_slice %.9g x mips %.9g is not a "
                         "count of instructions", (double)slice, (double)mips);
            } else {
                Uns64 r = (Uns64)(q + 0.5);
                Flt64 off = q - (Flt64)r;
                if (off < 0) off = -off;
                if (off <= 8.0 * DBL_EPSILON * q) {
                    sliceQ = r;
                } else {
                    snprintf(sliceWhy, sizeof sliceWhy, "time_slice %.9g x mips %.9g = %.17g "
                             "instructions, not a whole number", (double)slice, (double)mips,
                             (double)q);
                }
            }
        }
        snprintf(hartInfo, sizeof hartInfo,
                 " hart_names=%s start_pcs=%s mhartids=%s time_slice=%.9g mips=%.9g mips_set=%d"
                 " slice_instructions=%" PRIu64,
                 names, pcs, ids, (double)slice, (double)mips, mipsSet ? 1 : 0,
                 (uint64_t)sliceQ);
    }
    wcpu = harts[0];

    emit("READY protocol=%d op=%s variant=%s model=riscv.ovpworld.org/processor/riscv/1.0 "
         "variant_reported=%s harts=%u%s",
         PROTOCOL_VERSION, OP_VERSION, opt.variant, opProcessorVariant(harts[0]),
         opt.harts, hartInfo);

    if (opt.listRegisters) {
        listRegisters();
        emit("DONE");
        opSessionTerminate();
        return 0;
    }

    /* Host command: GOLDEN, or
       FAULT id=<n> target=reg reg=<name> (coord=<N> | pc=<a> hit=<K>), or
       FAULT id=<n> target=mem addr=<a>|deferred size=<1|2|4|8> (coord=<N> | pc=<a> hit=<K>) */
    char rec[LINE_MAX_LEN], val[256];
    if (!readRecord(rec, sizeof rec)) fail("no_command", "eof");

    Bool  fault = False, memFault = False, bpMode = False, memDeferred = False;
    Bool  persist = False;           /* re-apply after program writes */
    Bool  watchRange = False;        /* watch only these bytes */
    Uns64 watchLo = 0, watchHi = 0;
    char  faultId[64] = "-", faultReg[64] = "", target[16] = "";
    Uns64 coord = 0, memAddr = 0, bpPc = 0, bpHit = 0;
    Uns32 memSize = 0;
    Uns32 faultHart = 0;             /* the hart written */
    if (!strncmp(rec, "FAULT ", 6)) {
        fault = True;
        if (!field(rec, "id", faultId, sizeof faultId))   fail("bad_fault", "id");
        if (field(rec, "hart", val, sizeof val)) {
            faultHart = (Uns32)parseU64(val, "hart");
            if (faultHart >= opt.harts) fail("bad_fault", "hart out of range");
            wcpu = harts[faultHart];
        }
        if (field(rec, "persist", val, sizeof val)) persist = !strcmp(val, "1");
        /* The bytes a permanent memory fault
           watches, as offsets lo:hi (inclusive) into the word, added to its
           effective address when the watchpoint is armed, after a deferred
           address is resolved (default: the whole word). */
        if (field(rec, "watch", val, sizeof val)) {
            char *c = strchr(val, ':');
            if (!c) fail("bad_fault", "watch is lo:hi");
            *c = 0;
            watchLo = parseU64(val, "watch lo");
            watchHi = parseU64(c + 1, "watch hi");
            if (watchHi < watchLo) fail("bad_fault", "watch hi < lo");
            watchRange = True;
        }
        if (!field(rec, "target", target, sizeof target)) fail("bad_fault", "target");
        if (field(rec, "pc", val, sizeof val)) {
            /* Breakpoint mode: the (hit+1)-th execution of pc counted
               from fim_init's entry. */
            bpMode = True;
            bpPc = parseU64(val, "pc");
            if (!field(rec, "hit", val, sizeof val)) fail("bad_fault", "hit");
            bpHit = parseU64(val, "hit");
        } else {
            if (!field(rec, "coord", val, sizeof val)) fail("bad_fault", "coord");
            coord = parseU64(val, "coord");
            if (coord < 1) fail("bad_fault", "coord must be >= 1");
        }
        if (!strcmp(target, "reg")) {
            if (!field(rec, "reg", faultReg, sizeof faultReg)) fail("bad_fault", "reg");
            (void)regRead(faultReg);   /* refuse an unknown register before running */
        } else if (!strcmp(target, "mem")) {
            memFault = True;
            if (!field(rec, "addr", val, sizeof val)) fail("bad_fault", "addr");
            /* deferred: the host names the address at the stop */
            memDeferred = !strcmp(val, "deferred");
            if (!memDeferred) memAddr = parseU64(val, "addr");
            char sz[32];
            if (!field(rec, "size", sz, sizeof sz)) fail("bad_fault", "size");
            memSize = (Uns32)parseU64(sz, "size");
            if (memSize != 1 && memSize != 2 && memSize != 4 && memSize != 8) {
                fail("bad_fault", "size must be 1, 2, 4 or 8");
            }
            Uns8 probe[8];
            if (!memDeferred && !memRead(memAddr, probe, memSize)) fail("mem_read", val);
        } else {
            fail("bad_fault", "target must be reg or mem");
        }
    } else if (strcmp(rec, "GOLDEN") != 0) {
        fail("bad_command", rec);
    }
    if (fault && opt.harts > 1) {
        /* What a fault may ask for with several harts. */
        if (persist)     fail("bad_fault", "persist with harts > 1 (M5)");
        /* From 0.6.8 a deferred memory address is
           named by the host from the stopping hart's sp, as QEMU's GDB does. */
        if (bpPc == opt.exitAddr) {
            /* outside the window [fim_init, fim_exit) */
            fail("bad_fault", "pc at fim_exit with harts > 1");
        }
    }

    Uns64 vector = regRead("mtvec") & ~(Uns64)3;
    Bool  stepping = !fault && opt.windowHits;

    int   phase      = fault ? PHASE_ARMED : PHASE_RUNNING;
    Bool  initSeen   = False;
    Uns64 initCount  = 0;
    Bool  landed     = False;
    Bool  injected   = False;
    Uns64 bpHits     = 0;            /* window executions of bpPc so far */
    optWatchpointP watch = NULL;     /* persistence watchpoint, armed after the fault */
    Uns64 watchStops = 0, reapplied = 0, kept = 0, sameCount = 0;
    Uns64 lastWatchCount = ~(Uns64)0;
    Uns64 bpLastCount = ~(Uns64)0;   /* count at the last bpPc stop */

    const char *endReason = "unknown";
    char endDetail[256] = "";
    Uns32 endHart = 0;               /* the hart the END pc is read on */

    if (stepping && opt.harts > 1) {
        /* The golden histogram over every
           hart. Each hart is stopped after every instruction it executes;
           the instruction it just executed (the pc it showed at its
           previous stop) is counted from the first fim_init entry by any
           hart until a hart is about to enter fim_exit, as QEMU's plugin
           counts every vCPU.
           From 0.6.5: the stop of a hart's last instruction in a slice is
           delivered only when that hart resumes, after the other
           harts' slices. That instruction is counted when the next hart
           first reports (the hart's slice ended then, at a multiple of
           the slice), with the window as it was; its late stop counts
           nothing again, and a fim_exit it leads to is entered on the
           resume, where the run then ends. */
        Addr  prev[MAX_HARTS];
        Uns64 rep[MAX_HARTS];        /* each hart's count at its last reported stop */
        Bool  done[MAX_HARTS] = {0}; /* its pending instruction counted at the change */
        int   last = -1;             /* the hart that reported last */
        Bool window = False;
        if (!sliceQ) fail("slice", sliceWhy);
        for (Uns32 h = 0; h < opt.harts; h++) {
            prev[h] = opProcessorPC(harts[h]);
            rep[h]  = opProcessorICount(harts[h]);
            opProcessorBreakpointICountSet(harts[h], 1);
        }
        for (;;) {
            optProcessorP st = opRootModuleSimulate(mi);
            optStopReason sr = st ? opProcessorStopReason(st) : OP_SR_FINISH;
            int h = hartIndex(st);
            if (h < 0 && st) {
                for (Uns32 g = 0; g < opt.harts; g++) {
                    if (opProcessorStopReason(harts[g]) == sr) { h = (int)g; break; }
                }
                if (h >= 0) st = harts[h];
            }
            if (h >= 0) endHart = (Uns32)h;
            if (h >= 0) {
                traceStop(h, sr, initSeen, False, prev[h] == opt.initAddr ||
                          opProcessorPC(harts[h]) == opt.exitAddr);
            }
            if (sr == OP_SR_BP_ICOUNT && h >= 0) {
                /* this stop is h's late one when its pending instruction
                   was counted at the change of hart; otherwise h has just
                   executed one instruction (prev[h]) */
                Bool late = done[h] && opProcessorICount(harts[h]) == rep[h] + 1;
                Uns64 fresh[MAX_HARTS];
                for (Uns32 g = 0; g < opt.harts; g++) {
                    fresh[g] = (int)g == h && !late ? 1 : 0;
                }
                int   who[2];
                Addr  ran[2];
                int   n = 0;
                if (last >= 0 && last != h) {
                    /* the change of hart: `last` ended its slice after its
                       last reported stop, with one instruction it has not
                       reported yet (or none) */
                    Uns64 c = opProcessorICount(harts[last]);
                    if (c == rep[last] + 1) {
                        if (c % sliceQ) {
                            char d[160];
                            snprintf(d, sizeof d, "hart %d left its slice at count %" PRIu64
                                     ", not a multiple of %" PRIu64, last, (uint64_t)c,
                                     (uint64_t)sliceQ);
                            fail("slice", d);
                        }
                        who[n] = last; ran[n] = prev[last]; n++;
                        done[last] = True;
                        prev[last] = opProcessorPC(harts[last]);
                    } else if (c != rep[last]) {
                        fail("slice", "a hart ran more than one instruction past its stop");
                    }
                }
                if (!late) { who[n] = h; ran[n] = prev[h]; n++; }
                for (int k = 0; k < n; k++) {
                    if (ran[k] == opt.initAddr && !initSeen) {
                        /* the window opens with this execution: the counts
                           before it (one less for the hart that made it and
                           for an instruction executed after it) */
                        initSeen  = True;
                        window    = True;
                        char ic[256] = " counts=";
                        size_t u = strlen(ic);
                        Uns64 sum = 0;
                        for (Uns32 g = 0; g < opt.harts; g++) {
                            Uns64 c = opProcessorICount(harts[g]) - ((int)g == who[k] ? 1 : 0)
                                      - (k == 0 && n == 2 ? fresh[g] : 0);
                            sum += c;
                            u += (size_t)snprintf(ic + u, sizeof ic - u, "%s%" PRIu64,
                                                  g ? "," : "", (uint64_t)c);
                        }
                        initCount = sum;
                        emit("EVENT kind=init count=%" PRIu64 " pc=0x%" PRIx64 " hart=%d%s",
                             (uint64_t)initCount, (uint64_t)ran[k], who[k], ic);
                    }
                    if (window) hitAddHart(ran[k], who[k]);
                }
                done[h] = False;
                rep[h]  = opProcessorICount(harts[h]);
                last    = h;
                Addr next = opProcessorPC(harts[h]);
                prev[h] = next;
                if (next == opt.exitAddr) {
                    endReason = "exit";
                    snprintf(endDetail, sizeof endDetail, " exit_code=%" PRId64 " exit_hart=%d",
                             (int64_t)(int32_t)regReadOn(st, "a0"), h);
                    break;
                }
                if (next == vector) {
                    endReason = "trap";
                    snprintf(endDetail, sizeof endDetail,
                             " mcause=0x%" PRIx64 " mepc=0x%" PRIx64 " mtval=0x%" PRIx64
                             " trap_hart=%d",
                             (uint64_t)regReadOn(st, "mcause"), (uint64_t)regReadOn(st, "mepc"),
                             (uint64_t)regReadOn(st, "mtval"), h);
                    break;
                }
                if (opt.budget && opProcessorICount(harts[h]) >= opt.budget) {
                    endReason = "budget";
                    snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                    break;
                }
                opProcessorBreakpointICountSet(harts[h], 1);
                continue;
            }
            if ((sr == OP_SR_FINISH || sr == OP_SR_EXIT) && testWritten) {
                endReason = "test_device";
                Uns32 code = (testValue & 0xffffu) == TEST_PASS ? 0 : (testValue >> 16);
                snprintf(endDetail, sizeof endDetail, " exit_code=%u raw=0x%x", code, testValue);
                break;
            }
            endReason = "stop";
            snprintf(endDetail, sizeof endDetail, " stop_reason=%s sr=0x%x stop_hart=%d",
                     opStopReasonString(sr), (unsigned)sr, h);
            break;
        }
        hitsWrite(opt.windowHits);
        size_t used = strlen(endDetail);
        snprintf(endDetail + used, sizeof endDetail - used, " stepped=1 sp_min=none");
        goto finish;
    }

    if (stepping) {
        /* Golden with a window histogram and the SP envelope: one
           instruction per step, no address breakpoints; every boundary is
           checked here. Counted: the pc at each stop from fim_init's entry
           up to, not including, fim_exit's entry. */
        Uns64 spMin = ~(Uns64)0, last = ~(Uns64)0;
        Bool  window = False;
        for (;;) {
            Uns64 count = opProcessorICount(cpu);
            Addr  pc    = opProcessorPC(cpu);
            if (count != last) {
                last = count;
                if (pc == opt.initAddr && !initSeen) {
                    initSeen = True;
                    initCount = count;
                    window = True;
                    emit("EVENT kind=init count=%" PRIu64 " pc=0x%" PRIx64,
                         (uint64_t)count, (uint64_t)pc);
                }
                if (pc == opt.exitAddr) {
                    endReason = "exit";
                    snprintf(endDetail, sizeof endDetail, " exit_code=%" PRId64,
                             (int64_t)(int32_t)regRead("a0"));
                    break;
                }
                if (pc == vector) {
                    endReason = "trap";
                    snprintf(endDetail, sizeof endDetail,
                             " mcause=0x%" PRIx64 " mepc=0x%" PRIx64 " mtval=0x%" PRIx64,
                             (uint64_t)regRead("mcause"), (uint64_t)regRead("mepc"),
                             (uint64_t)regRead("mtval"));
                    break;
                }
                if (window) {
                    /* The histogram and the SP envelope, both over the window
                       only: a transient sp before it (the two halves of
                       `la sp, __stack_top`) is no stack frame. */
                    hitAdd(pc);
                    Uns64 sp = regRead("sp");
                    if (opt.stackHi && sp > opt.stackLo && sp <= opt.stackHi && sp < spMin) {
                        spMin = sp;
                    }
                }
                if (opt.budget && count >= opt.budget) { endReason = "budget"; break; }
            }
            opProcessorBreakpointICountSet(cpu, 1);
            optProcessorP stopped = opRootModuleSimulate(mi);
            optStopReason sr = stopped ? opProcessorStopReason(stopped) : OP_SR_FINISH;
            if (sr == OP_SR_BP_ICOUNT) continue;
            if ((sr == OP_SR_FINISH || sr == OP_SR_EXIT) && testWritten) {
                endReason = "test_device";
                Uns32 code = (testValue & 0xffffu) == TEST_PASS ? 0 : (testValue >> 16);
                snprintf(endDetail, sizeof endDetail, " exit_code=%u raw=0x%x",
                         code, testValue);
                break;
            }
            endReason = "stop";
            snprintf(endDetail, sizeof endDetail, " stop_reason=%s sr=0x%x",
                     opStopReasonString(sr), (unsigned)sr);
            break;
        }
        hitsWrite(opt.windowHits);
        size_t used = strlen(endDetail);
        if (spMin != ~(Uns64)0) {
            snprintf(endDetail + used, sizeof endDetail - used,
                     " stepped=1 sp_min=0x%" PRIx64, (uint64_t)spMin);
        } else {
            snprintf(endDetail + used, sizeof endDetail - used, " stepped=1 sp_min=none");
        }
        goto finish;
    }

    if (opt.harts > 1) {
        /* Every hart stops at fim_init, fim_exit,
           the vector and the target pc. K counts the executions of pc by
           every hart from the first fim_init entry by any hart; the fault
           stops on that execution, whichever hart made it (stop_hart), and
           is written on the staged hart (hart), which need not be the same.
           A coordinate N is the staged hart's own count (stop before
           its N-th instruction, N-1 retired by it), so there the stopping
           hart is the staged one. The budget is per hart. A hart that is
           not the hit steps over its execution; its address breakpoint is
           re-armed after it. */
        Bool stepPending[MAX_HARTS] = {0};
        /* No address breakpoint across a slice's end (edgeContinue):
           breakpoint mode from 0.6.5, the coordinate mode and the plain
           golden from 0.6.7, so fim_init and
           fim_exit at the pc a hart resumes on are entered when it runs.
           One breakpoint per address: a target at fim_init shares the init
           breakpoint. */
        Bool  edges = True;
        Bool  ownPc = bpMode && bpPc != vector && bpPc != opt.initAddr;
        Bool  dupSet[MAX_HARTS] = {0};
        Uns64 dupCnt[MAX_HARTS] = {0};
        Addr  dupPc[MAX_HARTS]  = {0};
        if (edges && !sliceQ) fail("slice", sliceWhy);
        coordStop = 0;
        if (fault && !bpMode && coord - 1 > 0) {
            /* the coordinate: the staged hart stops at its count coord-1,
               within its count breakpoint with the edges and the budget */
            coordStop = coord - 1;
            coordHart = faultHart;
        }
        for (Uns32 h = 0; h < opt.harts; h++) {
            bpSet(h, BP_INIT, opt.initAddr, True);
            bpSet(h, BP_EXIT, opt.exitAddr, True);
            bpSet(h, BP_VEC, vector, True);
            if (ownPc) bpSet(h, BP_PC, bpPc, True);
            if (edges) {
                if (!edgeContinue(h, True, ownPc, False, opt.initAddr, opt.exitAddr, vector, bpPc)) {
                    fail("bad_budget", "budget spent before the run");
                }
            } else if (opt.budget) {
                opProcessorBreakpointICountSet(harts[h], opt.budget);
            }
        }
        Bool atStart = fault && !bpMode && coord == 1;
        for (;;) {
            optProcessorP st;
            optStopReason sr;
            int h;
            if (atStart) {
                /* coordinate 1: before the staged hart's first instruction */
                atStart = False;
                st = harts[faultHart];
                sr = OP_SR_BP_ICOUNT;
                h  = (int)faultHart;
            } else {
                st = opRootModuleSimulate(mi);
                sr = st ? opProcessorStopReason(st) : OP_SR_FINISH;
                h  = hartIndex(st);
                if (h < 0 && st) {
                    /* A stop reported on the SMP processor, not a leaf: the
                       leaf with that stop reason. None: a stop with stop_hart=-1. */
                    for (Uns32 g = 0; g < opt.harts; g++) {
                        if (opProcessorStopReason(harts[g]) == sr) { h = (int)g; break; }
                    }
                    if (h >= 0) st = harts[h];
                }
            }
            Uns64 count = totalCount();
            Addr  pc    = (h >= 0) ? opProcessorPC(st) : 0;
            if (h >= 0) endHart = (Uns32)h;
            if (h >= 0) {
                traceStop(h, sr, initSeen, stepPending[h],
                          pc == opt.initAddr || pc == opt.exitAddr);
            }
            Bool faultStop = fault && !bpMode && phase == PHASE_ARMED && h == (int)faultHart &&
                (sr == OP_SR_BP_ICOUNT || sr == OP_SR_BP_ADDRESS) &&
                opProcessorICount(harts[faultHart]) == coord - 1;
            /* The stops of the slice edges (breakpoint mode) */
            Bool wInit = !initSeen || (bpPc == opt.initAddr && bpMode && phase == PHASE_ARMED);
            Bool wPc   = ownPc && phase == PHASE_ARMED;
            if (!faultStop && edges && h >= 0 && sr == OP_SR_BP_ADDRESS && dupSet[h] &&
                    pc == dupPc[h] && opProcessorICount(harts[h]) == dupCnt[h]) {
                /* the address breakpoint of an instant already handled at
                   its edge stop */
                dupSet[h] = False;
                continue;
            }
            if (!faultStop && edges && h >= 0 && sr == OP_SR_BP_ICOUNT) {
                Uns64 now = opProcessorICount(harts[h]);
                if (edgePending[h]) {
                    /* the slice's last instruction is done; this stop is
                       reported on the resume when another hart ran between */
                    edgePending[h] = False;
                    if (othersCount((Uns32)h) == edgeOthers[h]) {
                        char d[160];
                        snprintf(d, sizeof d, "hart %d ran past count %" PRIu64 " with no other "
                                 "hart running: the slice is not %" PRIu64 " instructions", h,
                                 (uint64_t)now, (uint64_t)sliceQ);
                        fail("slice", d);
                    }
                    stepPending[h] = False;
                    if (!edgeContinue((Uns32)h, wInit, wPc, False, opt.initAddr, opt.exitAddr,
                                      vector, bpPc)) {
                        endReason = "budget";
                        snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                        break;
                    }
                    continue;
                }
                /* A step over the target ends here; if it ends on the edge
                   (count Q-1) the pc reached is judged first, below: it may
                   be the target again (a loop on itself), whose address
                   breakpoint the edge step would otherwise run unseen
                   (as 0.6.5 did). */
                Bool stepDone = stepPending[h];
                stepPending[h] = False;
                if (now % sliceQ == sliceQ - 1 && !(opt.budget && now >= opt.budget)) {
                    /* the edge stop: at a pc with an address breakpoint it is
                       that breakpoint's instant, handled as its stop, once */
                    Bool atBp = pc == opt.exitAddr || pc == vector ||
                                (wInit && pc == opt.initAddr) || (wPc && pc == bpPc);
                    Bool seen = dupSet[h] && dupPc[h] == pc && dupCnt[h] == now;
                    if (atBp && !seen) {
                        sr = OP_SR_BP_ADDRESS;
                        dupSet[h] = True; dupPc[h] = pc; dupCnt[h] = now;
                    } else {
                        edgeContinue((Uns32)h, wInit, wPc, False, opt.initAddr, opt.exitAddr,
                                     vector, bpPc);
                        continue;
                    }
                } else if (stepDone) {
                    if (!edgeContinue((Uns32)h, wInit, wPc, False, opt.initAddr, opt.exitAddr,
                                      vector, bpPc)) {
                        endReason = "budget";
                        snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                        break;
                    }
                    continue;
                }
            }
            if (!faultStop) {
                if (sr == OP_SR_BP_ICOUNT && h >= 0 && stepPending[h]) {
                    stepPending[h] = False;
                    if (phase == PHASE_ARMED) bpSet((Uns32)h, BP_PC, bpPc, True);
                    if (opt.budget) {
                        Uns64 now = opProcessorICount(harts[h]);
                        if (opt.budget <= now) {
                            endReason = "budget";
                            snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                            break;
                        }
                        opProcessorBreakpointICountSet(harts[h], opt.budget - now);
                    }
                    continue;
                }
                if (sr == OP_SR_BP_ICOUNT && h >= 0) {
                    endReason = "budget";
                    snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                    break;
                }
                Bool bpAtInit = bpMode && bpPc == opt.initAddr && phase == PHASE_ARMED;
                if (sr == OP_SR_BP_ADDRESS && h >= 0 && pc == opt.initAddr && !initSeen) {
                    initSeen  = True;
                    initCount = count;
                    char ic[256];
                    hartCounts(ic, sizeof ic);
                    emit("EVENT kind=init count=%" PRIu64 " pc=0x%" PRIx64 " hart=%d%s",
                         (uint64_t)count, (uint64_t)pc, h, ic);
                    if (!bpAtInit) {
                        for (Uns32 g = 0; g < opt.harts; g++) {
                            bpSet(g, BP_INIT, opt.initAddr, False);
                        }
                        if (edges && !edgeContinue((Uns32)h, False, wPc, False, opt.initAddr,
                                                   opt.exitAddr, vector, bpPc)) {
                            endReason = "budget";
                            snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                            break;
                        }
                        continue;
                    }
                    /* A target at fim_init; this entry is its first
                       counted execution, handled below as any target pc */
                } else if (sr == OP_SR_BP_ADDRESS && h >= 0 && pc == opt.initAddr && !bpAtInit) {
                    continue;
                }
                if (sr == OP_SR_BP_ADDRESS && h >= 0 && pc == opt.exitAddr) {
                    endReason = "exit";
                    snprintf(endDetail, sizeof endDetail, " exit_code=%" PRId64 " exit_hart=%d",
                             (int64_t)(int32_t)regReadOn(st, "a0"), h);
                    break;
                }
                if (sr == OP_SR_BP_ADDRESS && h >= 0 && pc == vector) {
                    endReason = "trap";
                    snprintf(endDetail, sizeof endDetail,
                             " mcause=0x%" PRIx64 " mepc=0x%" PRIx64 " mtval=0x%" PRIx64
                             " trap_hart=%d",
                             (uint64_t)regReadOn(st, "mcause"), (uint64_t)regReadOn(st, "mepc"),
                             (uint64_t)regReadOn(st, "mtval"), h);
                    break;
                }
                if (sr == OP_SR_BP_ADDRESS && h >= 0 && bpMode && pc == bpPc &&
                        phase == PHASE_ARMED) {
                    Bool hit = False;
                    if (initSeen) {
                        if (bpHits == bpHit) hit = True;
                        else bpHits++;
                    }
                    if (!hit) {
                        stepPending[h] = True;
                        /* step over it with its own breakpoint cleared (at
                           fim_init, the init one); at the slice's last
                           instruction with none */
                        if (!edgeContinue((Uns32)h, wInit && bpPc != opt.initAddr, wPc, True,
                                          opt.initAddr, opt.exitAddr, vector, bpPc)) {
                            endReason = "budget";
                            snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                            break;
                        }
                        continue;
                    }
                    faultStop = True;
                }
            }
            if (!faultStop) {
                if ((sr == OP_SR_FINISH || sr == OP_SR_EXIT) && testWritten) {
                    endReason = "test_device";
                    Uns32 code = (testValue & 0xffffu) == TEST_PASS ? 0 : (testValue >> 16);
                    snprintf(endDetail, sizeof endDetail, " exit_code=%u raw=0x%x",
                             code, testValue);
                    break;
                }
                endReason = "stop";
                snprintf(endDetail, sizeof endDetail, " stop_reason=%s sr=0x%x stop_hart=%d",
                         opStopReasonString(sr), (unsigned)sr, h);
                break;
            }

            /* The fault: on the staged hart, at this stop. */
            landed = True;
            char counts[256];
            hartCounts(counts, sizeof counts);
            char where[160];
            if (bpMode) {
                snprintf(where, sizeof where, "hart=%u stop_hart=%d pc_target=0x%" PRIx64
                         " hit=%" PRIu64, faultHart, h, (uint64_t)bpPc, (uint64_t)bpHit);
            } else {
                snprintf(where, sizeof where, "hart=%u stop_hart=%d coord=%" PRIu64,
                         faultHart, h, (uint64_t)coord);
            }
            Uns64 spNow = regRead("sp");
            if (memFault && memDeferred) {
                /* The stopping hart's sp, not the staged (access) hart's; the
                   host folds it into the live window and names the address. */
                if (h < 0) fail("no_stop_hart", "deferred address at a stop with no hart");
                spNow = regReadOn(harts[h], "sp");
                emit("STOPPED id=%s target=mem addr=deferred size=%u %s count=%" PRIu64
                     "%s pc=0x%" PRIx64 " sp=0x%" PRIx64 " sp_hart=%d init_seen=%d",
                     faultId, memSize, where, (uint64_t)count, counts, (uint64_t)pc,
                     (uint64_t)spNow, h, initSeen ? 1 : 0);
                if (!readRecord(rec, sizeof rec)) fail("no_addr", "eof");
                if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
                if (strncmp(rec, "ADDR ", 5) != 0 || !field(rec, "addr", val, sizeof val)) {
                    fail("bad_addr", rec);
                }
                memAddr = parseU64(val, "addr");
                Uns8 at[8];
                char atHex[17];
                if (!memRead(memAddr, at, memSize)) fail("mem_read", val);
                toHex(at, memSize, atHex);
                /* 0.6.9: the staged (access) hart, as on every record of a staged
                   multi-hart fault (the host's target check; 0.6.8 omitted it). */
                emit("BYTES id=%s target=mem addr=0x%" PRIx64 " size=%u hart=%u bytes=%s",
                     faultId, (uint64_t)memAddr, memSize, faultHart, atHex);
            }
            if (memFault) {
                Uns8 buf[8], rb[8];
                char hex[17], wrHex[17], rbHex[17];
                if (!memRead(memAddr, buf, memSize)) fail("mem_read", "at stop");
                toHex(buf, memSize, hex);
                if (!memDeferred) {
                    emit("STOPPED id=%s target=mem addr=0x%" PRIx64 " size=%u %s count=%" PRIu64
                         "%s pc=0x%" PRIx64 " sp=0x%" PRIx64 " bytes=%s init_seen=%d",
                         faultId, (uint64_t)memAddr, memSize, where, (uint64_t)count, counts,
                         (uint64_t)pc, (uint64_t)spNow, hex, initSeen ? 1 : 0);
                }
                if (!readRecord(rec, sizeof rec)) fail("no_write", "eof");
                if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
                if (strncmp(rec, "WRITE ", 6) != 0 || !field(rec, "bytes", wrHex, sizeof wrHex)
                        || !fromHex(wrHex, buf, memSize)) {
                    fail("bad_write", rec);
                }
                if (!memWrite(memAddr, buf, memSize)) fail("mem_write", wrHex);
                for (Uns32 g = 0; g < opt.harts; g++) {
                    opProcessorFlush(harts[g], memAddr, memAddr + memSize - 1);
                }
                if (!memRead(memAddr, rb, memSize)) fail("mem_read", "readback");
                toHex(rb, memSize, rbHex);
                emit("WRITTEN id=%s target=mem addr=0x%" PRIx64 " size=%u hart=%u bytes=%s"
                     " readback=%s", faultId, (uint64_t)memAddr, memSize, faultHart,
                     wrHex, rbHex);
            } else {
                Uns64 original = regRead(faultReg);
                emit("STOPPED id=%s target=reg reg=%s %s count=%" PRIu64 "%s pc=0x%" PRIx64
                     " sp=0x%" PRIx64 " original=0x%016" PRIx64 " init_seen=%d",
                     faultId, faultReg, where, (uint64_t)count, counts, (uint64_t)pc,
                     (uint64_t)spNow, (uint64_t)original, initSeen ? 1 : 0);
                if (!readRecord(rec, sizeof rec)) fail("no_write", "eof");
                if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
                if (strncmp(rec, "WRITE ", 6) != 0 || !field(rec, "value", val, sizeof val)) {
                    fail("bad_write", rec);
                }
                Uns64 written = parseU64(val, "value");
                regWrite(faultReg, written);
                Uns64 readback = regRead(faultReg);
                emit("WRITTEN id=%s target=reg reg=%s hart=%u value=0x%016" PRIx64
                     " readback=0x%016" PRIx64,
                     faultId, faultReg, faultHart, (uint64_t)written, (uint64_t)readback);
            }
            if (!readRecord(rec, sizeof rec)) fail("no_resume", "eof");
            if (strcmp(rec, "RESUME") != 0) { endReason = "aborted"; break; }
            injected = True;
            phase = PHASE_RUNNING;
            if (bpMode) {
                /* No further execution is counted: the target breakpoint
                   goes from every hart (a pending step re-arms nothing). A
                   pc fault on the stopped hart that sent it to fim_exit or
                   the vector stops there on those breakpoints. */
                for (Uns32 g = 0; g < opt.harts; g++) {
                    if (ownPc) bpSet(g, BP_PC, bpPc, False);
                    else if (bpPc == opt.initAddr) bpSet(g, BP_INIT, opt.initAddr, False);
                }
                /* The stopped hart runs on to its next slice edge */
                if (h >= 0 && !edgeContinue((Uns32)h, False, False, False, opt.initAddr,
                                            opt.exitAddr, vector, bpPc)) {
                    endReason = "budget";
                    snprintf(endDetail, sizeof endDetail, " budget_hart=%d", h);
                    break;
                }
                continue;
            }
            /* Coordinate: the staged hart's count breakpoint goes back to its
               edges and budget (0.6.7; a stop at a slice's end came on the
               resume); the same instant may be the entry of fim_init,
               fim_exit or the vector on that hart, handled now at the
               pc it will fetch next (a pc fault redirects it). */
            coordStop = 0;
            edgePending[faultHart] = False;
            pc = opProcessorPC(harts[faultHart]);
            if (pc == opt.initAddr && !initSeen) {
                initSeen  = True;
                initCount = count;
                char ic[256];
                hartCounts(ic, sizeof ic);
                emit("EVENT kind=init count=%" PRIu64 " pc=0x%" PRIx64 " hart=%u%s",
                     (uint64_t)count, (uint64_t)pc, faultHart, ic);
                for (Uns32 g = 0; g < opt.harts; g++) {
                    bpSet(g, BP_INIT, opt.initAddr, False);
                }
            } else if (pc == opt.exitAddr) {
                endReason = "exit";
                snprintf(endDetail, sizeof endDetail, " exit_code=%" PRId64 " exit_hart=%u",
                         (int64_t)(int32_t)regRead("a0"), faultHart);
                break;
            } else if (pc == vector) {
                endReason = "trap";
                snprintf(endDetail, sizeof endDetail,
                         " mcause=0x%" PRIx64 " mepc=0x%" PRIx64 " mtval=0x%" PRIx64
                         " trap_hart=%u",
                         (uint64_t)regRead("mcause"), (uint64_t)regRead("mepc"),
                         (uint64_t)regRead("mtval"), faultHart);
                break;
            }
            if (!edgeContinue(faultHart, !initSeen, False, False, opt.initAddr, opt.exitAddr,
                              vector, bpPc)) {
                endReason = "budget";
                snprintf(endDetail, sizeof endDetail, " budget_hart=%u", faultHart);
                break;
            }
            continue;
        }
        goto finish;
    }

    opProcessorBreakpointAddrSet(cpu, opt.initAddr);
    opProcessorBreakpointAddrSet(cpu, opt.exitAddr);
    opProcessorBreakpointAddrSet(cpu, vector);
    /* One breakpoint per address: a target that is fim_init, fim_exit or
       the vector shares that breakpoint, which is cleared once after the
       fault; a second one there would stay pending and stop the run again
       at the same instant. */
    if (bpMode && bpPc != opt.initAddr && bpPc != opt.exitAddr && bpPc != vector) {
        opProcessorBreakpointAddrSet(cpu, bpPc);
    }

    /* Stop BEFORE instruction N executes: N-1 instructions from reset.
       Breakpoint mode stops on the address; the count is the budget only. */
    if (fault && !bpMode && coord - 1 > 0) {
        opProcessorBreakpointICountSet(cpu, coord - 1);
    } else if ((!fault || bpMode) && opt.budget) {
        opProcessorBreakpointICountSet(cpu, opt.budget);
    }

    for (;;) {
        Bool atStart = fault && !bpMode && phase == PHASE_ARMED && coord == 1 && !landed;
        optStopReason sr = OP_SR_BP_ICOUNT;
        if (!atStart) {
            optProcessorP stopped = opRootModuleSimulate(mi);
            sr = stopped ? opProcessorStopReason(stopped) : OP_SR_FINISH;
        }
        Uns64 count = opProcessorICount(cpu);
        Addr  pc    = opProcessorPC(cpu);
        /* The fault stop is the instant N-1 instructions have retired,
           whichever breakpoint the model reports there: at the entry of
           fim_init or fim_exit the address breakpoint coincides with the
           instruction-count one. */
        Bool faultStop = !bpMode && phase == PHASE_ARMED && !landed &&
            (sr == OP_SR_BP_ICOUNT ||
             (sr == OP_SR_BP_ADDRESS && count == coord - 1));
        if (bpMode && phase == PHASE_ARMED && !landed && sr == OP_SR_BP_ADDRESS && pc == bpPc) {
            /* The count opens at fim_init's entry; when bpPc is fim_init
               the event comes first and this stop is hit 0. A stop reported
               again at the same count is the same execution. */
            if (pc == opt.initAddr && !initSeen) {
                initSeen  = True;
                initCount = count;
                emit("EVENT kind=init count=%" PRIu64 " pc=0x%" PRIx64,
                     (uint64_t)count, (uint64_t)pc);
            }
            /* The window is [fim_init entry, fim_exit entry): at fim_exit's
               entry it is closed, so no execution there is counted or
               injected; the exit below ends the run with nothing landed. */
            if (initSeen && pc != opt.exitAddr && count != bpLastCount) {
                bpLastCount = count;
                if (bpHits == bpHit) faultStop = True;
                else bpHits++;
            }
            if (!faultStop && pc != opt.exitAddr && pc != vector) {
                /* Not the hit: step over this execution and run on. */
                opProcessorBreakpointAddrClear(cpu, bpPc);
                opProcessorBreakpointICountSet(cpu, 1);
                optProcessorP st = opRootModuleSimulate(mi);
                optStopReason sr2 = st ? opProcessorStopReason(st) : OP_SR_FINISH;
                opProcessorBreakpointAddrSet(cpu, bpPc);
                if (opt.budget) {
                    Uns64 now = opProcessorICount(cpu);
                    if (opt.budget <= now) { endReason = "budget"; break; }
                    opProcessorBreakpointICountSet(cpu, opt.budget - now);
                }
                if (sr2 != OP_SR_BP_ICOUNT && sr2 != OP_SR_BP_ADDRESS) {
                    if ((sr2 == OP_SR_FINISH || sr2 == OP_SR_EXIT) && testWritten) {
                        endReason = "test_device";
                        Uns32 code = (testValue & 0xffffu) == TEST_PASS ? 0 : (testValue >> 16);
                        snprintf(endDetail, sizeof endDetail, " exit_code=%u raw=0x%x",
                                 code, testValue);
                    } else {
                        endReason = "stop";
                        snprintf(endDetail, sizeof endDetail, " stop_reason=%s sr=0x%x",
                                 opStopReasonString(sr2), (unsigned)sr2);
                    }
                    break;
                }
                continue;
            }
        }
        char where[96];
        if (bpMode) {
            snprintf(where, sizeof where, "pc_target=0x%" PRIx64 " hit=%" PRIu64,
                     (uint64_t)bpPc, (uint64_t)bpHit);
        } else {
            snprintf(where, sizeof where, "coord=%" PRIu64, (uint64_t)coord);
        }
        Uns64 spNow = regRead("sp");

        if (faultStop && memFault) {
            /* Memory: report the word's bytes as the guest holds them; write
               back the bytes the host sends; flush the translation of the
               range so a .text fault is fetched as written; read back. */
            landed = True;
            Uns8 buf[8];
            char hex[17], wrHex[17], rbHex[17];
            if (memDeferred) {
                /* Report sp; the host names the address, then the word
                   there is read and reported. */
                emit("STOPPED id=%s target=mem addr=deferred size=%u %s count=%" PRIu64
                     " pc=0x%" PRIx64 " sp=0x%" PRIx64 " init_seen=%d",
                     faultId, memSize, where, (uint64_t)count, (uint64_t)pc,
                     (uint64_t)spNow, initSeen ? 1 : 0);
                if (!readRecord(rec, sizeof rec)) fail("no_addr", "eof");
                if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
                if (strncmp(rec, "ADDR ", 5) != 0 || !field(rec, "addr", val, sizeof val)) {
                    fail("bad_addr", rec);
                }
                memAddr = parseU64(val, "addr");
                if (!memRead(memAddr, buf, memSize)) fail("mem_read", val);
                toHex(buf, memSize, hex);
                emit("BYTES id=%s target=mem addr=0x%" PRIx64 " size=%u bytes=%s",
                     faultId, (uint64_t)memAddr, memSize, hex);
            } else {
                if (!memRead(memAddr, buf, memSize)) fail("mem_read", "at stop");
                toHex(buf, memSize, hex);
                emit("STOPPED id=%s target=mem addr=0x%" PRIx64 " size=%u %s"
                     " count=%" PRIu64 " pc=0x%" PRIx64 " sp=0x%" PRIx64 " bytes=%s init_seen=%d",
                     faultId, (uint64_t)memAddr, memSize, where, (uint64_t)count,
                     (uint64_t)pc, (uint64_t)spNow, hex, initSeen ? 1 : 0);
            }

            if (!readRecord(rec, sizeof rec)) fail("no_write", "eof");
            if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
            if (strncmp(rec, "WRITE ", 6) != 0 || !field(rec, "bytes", wrHex, sizeof wrHex)
                    || !fromHex(wrHex, buf, memSize)) {
                fail("bad_write", rec);
            }
            if (!memWrite(memAddr, buf, memSize)) fail("mem_write", wrHex);
            opProcessorFlush(cpu, memAddr, memAddr + memSize - 1);
            Uns8 rb[8];
            if (!memRead(memAddr, rb, memSize)) fail("mem_read", "readback");
            toHex(rb, memSize, rbHex);
            emit("WRITTEN id=%s target=mem addr=0x%" PRIx64 " size=%u bytes=%s readback=%s",
                 faultId, (uint64_t)memAddr, memSize, wrHex, rbHex);
        } else if (faultStop) {
            landed = True;
            Uns64 original = regRead(faultReg);
            emit("STOPPED id=%s target=reg reg=%s %s count=%" PRIu64
                 " pc=0x%" PRIx64 " sp=0x%" PRIx64 " original=0x%016" PRIx64 " init_seen=%d",
                 faultId, faultReg, where, (uint64_t)count,
                 (uint64_t)pc, (uint64_t)spNow, (uint64_t)original, initSeen ? 1 : 0);

            if (!readRecord(rec, sizeof rec)) fail("no_write", "eof");
            if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
            if (strncmp(rec, "WRITE ", 6) != 0 || !field(rec, "value", val, sizeof val)) {
                fail("bad_write", rec);
            }
            Uns64 written = parseU64(val, "value");
            regWrite(faultReg, written);
            Uns64 readback = regRead(faultReg);
            emit("WRITTEN id=%s target=reg reg=%s value=0x%016" PRIx64 " readback=0x%016" PRIx64,
                 faultId, faultReg, (uint64_t)written, (uint64_t)readback);
        }
        if (faultStop) {

            if (!readRecord(rec, sizeof rec)) fail("no_resume", "eof");
            if (strcmp(rec, "RESUME") != 0) { endReason = "aborted"; break; }
            injected = True;
            phase = PHASE_RUNNING;
            if (persist) {
                /* Every later program write to the target stops the run
                   after its instruction (registers: written, same value or
                   not; memory: any processor write in the word). */
                if (memFault) {
                    if (watchRange && watchHi >= memSize) {
                        fail("bad_fault", "watch outside the word");
                    }
                    Uns64 wLo = memAddr + (watchRange ? watchLo : 0);
                    Uns64 wHi = memAddr + (watchRange ? watchHi : memSize - 1);
                    watch = opProcessorWriteWatchpointNew(cpu, True, wLo, wHi, 0, 0);
                } else {
                    optRegP r = opProcessorRegByName(cpu, faultReg);
                    if (!r) fail("watch_reg", faultReg);
                    watch = opProcessorRegWatchpointNew(cpu, r, OP_RWP_WRITTEN, 0, 0);
                }
                if (!watch) fail("watch", "not armed");
            }
            if (bpMode && bpPc != opt.exitAddr && bpPc != vector) {
                opProcessorBreakpointAddrClear(cpu, bpPc);
            }
            if (opt.budget) {
                if (opt.budget <= count) {
                    endReason = "budget";
                    break;
                }
                opProcessorBreakpointICountSet(cpu, opt.budget - count);
            }
            /* The same instant may be the entry of fim_init or fim_exit:
               handle that event now, after the fault, whichever stop the
               model reported (it may not report the other one). The pc is
               read again: a pc fault has redirected the hart, and the
               event is the one at the address it will fetch next, never
               the one at the address it stopped at. */
            pc = opProcessorPC(cpu);
            if (pc == opt.initAddr && !initSeen) {
                initSeen  = True;
                initCount = count;
                emit("EVENT kind=init count=%" PRIu64 " pc=0x%" PRIx64,
                     (uint64_t)count, (uint64_t)pc);
                opProcessorBreakpointAddrClear(cpu, opt.initAddr);
            } else if (pc == opt.exitAddr) {
                endReason = "exit";
                snprintf(endDetail, sizeof endDetail, " exit_code=%" PRId64,
                         (int64_t)(int32_t)regRead("a0"));
                break;
            }
            continue;
        }
        if (sr == OP_SR_WATCHPOINT && watch) {
            /* Report what the target holds after
               the write; the host derives the fault again (or KEEP). No
               arithmetic here. The guard ends a run whose watchpoint stops
               repeat with no instruction retired. */
            optWatchpointP w;
            while ((w = opRootModuleWatchpointNext(mi))) opWatchpointReset(w);
            watchStops++;
            sameCount = (count == lastWatchCount) ? sameCount + 1 : 0;
            lastWatchCount = count;
            if (sameCount >= WATCH_GUARD) {
                endReason = "watch_loop";
                snprintf(endDetail, sizeof endDetail, " watch_count=%" PRIu64, (uint64_t)count);
                break;
            }
            char cur[32], wr[32], rb[32];
            if (memFault) {
                Uns8 buf[8], rbb[8];
                if (!memRead(memAddr, buf, memSize)) fail("mem_read", "rewrite");
                toHex(buf, memSize, cur);
                emit("REWRITE id=%s target=mem addr=0x%" PRIx64 " size=%u n=%" PRIu64
                     " count=%" PRIu64 " pc=0x%" PRIx64 " bytes=%s",
                     faultId, (uint64_t)memAddr, memSize, (uint64_t)watchStops,
                     (uint64_t)count, (uint64_t)pc, cur);
                if (!readRecord(rec, sizeof rec)) fail("no_rewrite", "eof");
                if (!strcmp(rec, "KEEP")) { kept++; continue; }
                if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
                if (strncmp(rec, "WRITE ", 6) != 0 || !field(rec, "bytes", wr, sizeof wr)
                        || !fromHex(wr, buf, memSize)) fail("bad_write", rec);
                if (!memWrite(memAddr, buf, memSize)) fail("mem_write", wr);
                opProcessorFlush(cpu, memAddr, memAddr + memSize - 1);
                if (!memRead(memAddr, rbb, memSize)) fail("mem_read", "rewrite readback");
                toHex(rbb, memSize, rb);
                emit("REWRITTEN id=%s target=mem addr=0x%" PRIx64 " size=%u n=%" PRIu64
                     " bytes=%s readback=%s",
                     faultId, (uint64_t)memAddr, memSize, (uint64_t)watchStops, wr, rb);
            } else {
                Uns64 v = regRead(faultReg);
                emit("REWRITE id=%s target=reg reg=%s n=%" PRIu64 " count=%" PRIu64
                     " pc=0x%" PRIx64 " value=0x%016" PRIx64,
                     faultId, faultReg, (uint64_t)watchStops, (uint64_t)count,
                     (uint64_t)pc, (uint64_t)v);
                if (!readRecord(rec, sizeof rec)) fail("no_rewrite", "eof");
                if (!strcmp(rec, "KEEP")) { kept++; continue; }
                if (strncmp(rec, "ABORT", 5) == 0) { endReason = "aborted"; break; }
                if (strncmp(rec, "WRITE ", 6) != 0 || !field(rec, "value", wr, sizeof wr)) {
                    fail("bad_write", rec);
                }
                Uns64 nv = parseU64(wr, "value");
                regWrite(faultReg, nv);
                Uns64 back = regRead(faultReg);
                emit("REWRITTEN id=%s target=reg reg=%s n=%" PRIu64
                     " value=0x%016" PRIx64 " readback=0x%016" PRIx64,
                     faultId, faultReg, (uint64_t)watchStops, (uint64_t)nv, (uint64_t)back);
            }
            (void)cur;
            if (!readRecord(rec, sizeof rec)) fail("no_resume", "eof");
            if (strcmp(rec, "RESUME") != 0) { endReason = "aborted"; break; }
            reapplied++;
            continue;
        }
        if (sr == OP_SR_BP_ICOUNT) {          /* the instruction budget */
            endReason = "budget";
            break;
        }
        if (sr == OP_SR_BP_ADDRESS && pc == opt.initAddr && !initSeen) {
            initSeen  = True;
            initCount = count;
            emit("EVENT kind=init count=%" PRIu64 " pc=0x%" PRIx64,
                 (uint64_t)count, (uint64_t)pc);
            opProcessorBreakpointAddrClear(cpu, opt.initAddr);
            continue;
        }
        if (sr == OP_SR_BP_ADDRESS && pc == opt.exitAddr) {
            endReason = "exit";
            snprintf(endDetail, sizeof endDetail, " exit_code=%" PRId64,
                     (int64_t)(int32_t)regRead("a0"));
            break;
        }
        if (sr == OP_SR_BP_ADDRESS && pc == vector) {
            endReason = "trap";
            snprintf(endDetail, sizeof endDetail,
                     " mcause=0x%" PRIx64 " mepc=0x%" PRIx64 " mtval=0x%" PRIx64,
                     (uint64_t)regRead("mcause"), (uint64_t)regRead("mepc"),
                     (uint64_t)regRead("mtval"));
            break;
        }
        if ((sr == OP_SR_FINISH || sr == OP_SR_EXIT) && testWritten) {
            endReason = "test_device";
            Uns32 code = (testValue & 0xffffu) == TEST_PASS ? 0 : (testValue >> 16);
            snprintf(endDetail, sizeof endDetail, " exit_code=%u raw=0x%x",
                     code, testValue);
            break;
        }
        endReason = "stop";
        snprintf(endDetail, sizeof endDetail, " stop_reason=%s sr=0x%x",
                 opStopReasonString(sr), (unsigned)sr);
        break;
    }

finish:;
    if (persist) {
        size_t used = strlen(endDetail);
        snprintf(endDetail + used, sizeof endDetail - used,
                 " watch_stops=%" PRIu64 " reapplied=%" PRIu64 " kept=%" PRIu64,
                 (uint64_t)watchStops, (uint64_t)reapplied, (uint64_t)kept);
    }
    Uns64 count = totalCount();
    char counts[256];
    hartCounts(counts, sizeof counts);
    emit("END reason=%s count=%" PRIu64 " pc=0x%" PRIx64 " init_seen=%d init_count=%" PRIu64
         " fault=%d landed=%d injected=%d%s%s",
         endReason, (uint64_t)count, (uint64_t)opProcessorPC(harts[endHart]), initSeen ? 1 : 0,
         (uint64_t)initCount, fault ? 1 : 0, landed ? 1 : 0, injected ? 1 : 0, endDetail,
         counts);
    emitObservables();
    emit("DONE");

    if (consoleFile) fclose(consoleFile);
    opSessionTerminate();
    return 0;
}
