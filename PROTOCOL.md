# hfim-ovp-driver protocol, version 2

One driver process runs one HFIM attempt: a golden, or one fault (a
register or a memory word). The host is `fim/core/ovp_protocol.py`. Records
the driver writes are lines on stdout that start with `@hfim `, then a KIND,
then `key=value` fields separated by single spaces. Every other stdout line
is the simulator's log. The host writes records, one per line, on the
driver's stdin.

Version history: protocol 1 (hfim-sim-ovp 0.1.0) carried register faults
only and had no `target` field. Protocol 2 (0.2.0) adds memory faults and
the `target` field. The host speaks both; memory needs protocol 2.

## Command line

```
hfim-ovp-driver --program ELF --init-addr A --exit-addr A
                [--variant RV64GC] [--ram-base A] [--ram-size N]
                [--budget N] [--observe name:addr:size]... [--console FILE]
hfim-ovp-driver --program ELF --list-registers
```

`--budget N` is the absolute instruction count from reset at which a run is
a hang. `--observe` names bytes the driver reads when the run ends; the host
resolves them from the ELF. `--console` receives the guest's console bytes.

## Exchange

| # | From | Record | Fields |
|---|---|---|---|
| 1 | driver | `READY` | `protocol=2 op=<OP API version> variant=<requested> variant_reported=<model's> model=<VLNV>` |
| 2 | host | `GOLDEN` or `FAULT` | `FAULT id=<HFIM injection id> target=reg reg=<model register name> coord=<N>` or `FAULT id target=mem addr=0x.. size=<1\|2\|4\|8> coord=<N>` |
| 3 | driver | `STOPPED` | register: `id target=reg reg coord count pc original init_seen`; memory: `id target=mem addr size coord count pc bytes=<hex, target byte order> init_seen`. The hart is stopped before instruction N, so `count` is N-1 |
| 4 | host | `WRITE` or `ABORT` | register: `WRITE value=<0x... 64-bit>`; memory: `WRITE bytes=<hex>`, the little-endian encoding of the word HFIM faulted (fim/core/fault_models.py). The host sends `ABORT` when the stop is not the one it staged |
| 5 | driver | `WRITTEN` | register: `id target=reg reg value readback`; memory: `id target=mem addr size bytes readback`. After a memory write the driver flushes the model's translation of the range (`opProcessorFlush`) |
| 6 | host | `RESUME` or `ABORT` | `RESUME` only when id, target, written value/bytes and readback all equal what the host sent |
| 7 | driver | `EVENT`* | `kind=init count pc` when the program reaches fim_init |
| 8 | driver | `END` | `reason count pc init_seen init_count fault landed injected` plus `exit_code` (exit), `mcause mepc mtval` (trap) or `stop_reason sr` (stop) |
| 9 | driver | `OBS`* | `name addr size ok bytes=<hex>` |
| 10 | driver | `DONE` | |

`reg` is a name the model lists (`--list-registers`): integer and FP
registers by their ABI names (FP values are the raw 64-bit register, no
float conversion), and, from package 0.3.0, `pc`, which the driver reads
with `opProcessorPC` and writes with `opProcessorPCSet`.

From package 0.3.1 (manifest `window_edges`), the stop with N-1 retired is
the fault stop even when the model reports it as the fim_init or fim_exit
address breakpoint (at their entries the two coincide); after RESUME the
driver reads the pc again and records the init EVENT or ends with `exit`
only if the hart's next fetch is from fim_init / fim_exit.

Protocol 3 (package 0.4.0):

- Golden with `--window-hits FILE [--stack-range LO:HI]`: the driver steps
  every instruction; FILE gets one `0x<pc> <n>` line per pc executed in
  [fim_init entry, fim_exit entry); END adds `stepped=1` and `sp_min=0x..`
  (the lowest sp with LO < sp <= HI at the stop before each instruction) or
  `sp_min=none`.
- Breakpoint fault: `FAULT ... pc=0x.. hit=<K>` instead of `coord`: the stop
  is the (K+1)-th execution of pc counted from fim_init's entry, before it
  executes; fim_exit's entry is outside the window and never counted.
  STOPPED carries `pc_target`, `hit` (and every STOPPED carries `sp`).
- Deferred memory address: `FAULT ... target=mem addr=deferred size=S ...`;
  STOPPED reports `addr=deferred` and `sp`; the host answers `ADDR addr=0x..`
  (or `ABORT`); the driver reads the word there and sends `BYTES id
  target=mem addr size bytes`; then WRITE / WRITTEN as for any memory fault.

Protocol 4 (package 0.5.0), a permanent fault: `FAULT ... persist=1`. After
the fault's RESUME the driver arms a watchpoint on the target (register:
every write; memory: every processor write to the word). After each such
write it sends `REWRITE id target reg|addr,size n count pc value|bytes` (what
the target holds now); the host answers `KEEP` (the fault changes nothing)
or `WRITE value=..|bytes=..`, which the driver writes (and flushes, for
memory), reads back and reports as `REWRITTEN id target ... n value|bytes
readback`; the host sends `RESUME` only when both equal what it sent. Eight
watchpoint stops in a row with no instruction retired end the run as
`watch_loop`. END adds `watch_stops reapplied kept`.

A golden skips 3-6. `ERROR what=<code> detail=<text>` can come at any time
and ends the attempt (exit status 3). An `END` without `DONE`, or a non-zero
exit, is not a result.

## End reasons

| reason | Meaning | HFIM evidence |
|---|---|---|
| `exit` | the hart reached fim_exit; `exit_code` is its argument | completed run |
| `test_device` | the guest wrote the virt test device (fim_exit's own path) | completed run |
| `trap` | the hart reached the reset trap vector (no handler installed) | guest crash |
| `budget` | `--budget` instructions from reset without an exit | hang (timeout) |
| `aborted` | the host sent ABORT | infrastructure diagnostic |
| `stop` | the simulator stopped for another reason | infrastructure diagnostic until there is guest evidence |

The driver performs no fault arithmetic: it reads, writes what the host
sends (values or bytes), flushes after memory writes, and reads back.

## Several harts: a deferred memory address (hfim-sim-ovp 0.6.9, manifest `stack_live_sp: 2`)

With `--harts > 1` a memory FAULT may carry `addr=deferred` (a generated
`.stack-live` row). At the stop the driver reads
`sp` on the stopping hart (the hart that made the K-th execution of the pc),
not on the staged (access) hart, and reports it:

    STOPPED id=.. target=mem addr=deferred size=.. hart=<access> stop_hart=<h>
            pc_target=.. hit=.. count=.. counts=.. pc=.. sp=<stopping hart's sp> sp_hart=<h>
    host    ADDR addr=0x..            (the fold of sp into the live window), or ABORT
    driver  BYTES id=.. target=mem addr=0x.. size=.. hart=<access> bytes=..
    host    WRITE bytes=..            then WRITTEN as for any memory fault

A stop with no stopping hart (stop_hart=-1) ends the run (`no_stop_hart`).
Before 0.6.8 a deferred address with several harts was refused (`bad_fault`).
0.6.8 emitted BYTES without `hart=`: the host's target check (the staged hart on
every record) aborts such a fault before the write.

## Several harts: the boundary trace (hfim-sim-ovp 0.6.4, diagnostic)

With `--harts N > 1` the driver writes, besides the records, lines starting
`hfim-trace ` to its log: the stops around each change of the reporting hart
(a quantum boundary) and at fim_init and fim_exit, each with every hart's
count and pc, the stop reason, whether the window is open and whether a
step-over is pending (at most 400 lines). They are not records; the host
keeps them in `driver.log` and parses nothing from them. Stops, schedule and
records are 0.6.3's.

Known limit of 0.6.3 and 0.6.4: at a quantum boundary the
stepping golden's histogram counts a hart's last instruction on the side of
the window its stop is delivered on, and in breakpoint mode the first visit
of the pc a hart resumes on is lost.

## Several harts: slice edges (hfim-sim-ovp 0.6.5, manifest `slice_edges`)

On the licensed model, an address breakpoint at the pc a hart ends
its slice on is reported at the end of that slice, before the other harts
run; an instruction-count stop reached by a slice's last instruction is
reported when the hart resumes. READY adds `mips`, `mips_set` and
`slice_instructions` (time_slice x the harts' MIPS rate, OP_FP_MIPS; 0 when
the harts differ or the product is not a whole count of instructions).

- Stepping golden: a hart's last instruction of a slice is counted when the
  next hart first reports, with the window as it was then; its late stop
  counts nothing again; a fim_exit it leads to is entered on the resume.
- Breakpoint mode: at a hart's count `slice_instructions - 1` its last
  instruction of the slice is stepped with no address breakpoint armed;
  that step's stop, on the resume, arms them again, so one at the pc
  reached reports at the instant that pc runs.
- 0.6.6 (`slice_edges: 2`; 0.6.5 was 1): when a step over the target ends
  at the hart's count `slice_instructions - 1`, the pc reached is judged as
  an address breakpoint's stop first (once: a loop on itself reaches the
  target again) and only then is the slice's last instruction stepped;
  0.6.5 stepped it unseen (the last visit of a `j .` was lost).
- Both refuse a run without `slice_instructions` (ERROR what=slice), and
  check it: a hart leaving its slice at a count that is not a multiple, or
  passing its edge with no other hart running, is an ERROR what=slice.
- 0.6.7 (`slice_edges: 3`): the plain golden and the coordinate mode keep the
  slice edges too: fim_init and fim_exit at the pc a hart resumes on are
  entered when they run; the coordinate's count
  stop joins the edge and the budget in the staged hart's count breakpoint
  and, at a slice's end, is reported on the resume. These modes then refuse
  a run without `slice_instructions` as well. Before 0.6.7 their fim_init and
  fim_exit breakpoints reported at a slice's end when that pc was a hart's
  resume pc: the init counts, the end counts and the per-hart windows a
  whole slice of the other harts early, and a coordinate at that instant
  written at the slice's end.

## Several harts: the window histogram (hfim-sim-ovp 0.6.3)

With `--harts N > 1` the golden takes `--window-hits FILE` (not
`--stack-range`): every hart is stopped after each instruction it
executes; that instruction is counted from the first fim_init entry by any
hart until a hart is about to enter fim_exit (QEMU's plugin counts every
vCPU). The init EVENT carries each hart's count before the window opened.
A FAULT's `pc` may be fim_init (its executions counted as any pc); not
fim_exit.

## Watch range (hfim-sim-ovp 0.6.2)

A permanent memory FAULT may carry `watch=<lo>:<hi>`, byte offsets into the
word (inclusive, below its size): the write watchpoint covers those bytes of
the word's effective address only (added when the watchpoint is armed, after
a deferred address is resolved), so a store that does not touch them raises
no REWRITE. Without the field the whole word is
watched (stuck-at, as before). The op API reports a write watchpoint's own
region (`opWatchpointAddressLo/Hi`), not the access's address or size.

## Protocol 5 (hfim-sim-ovp 0.6.0)

`--harts N` (1..4) builds the processor with `numHarts=N`. With N = 1
everything above is unchanged except READY's `harts=1`. With N > 1:

- READY adds `harts=N hart_names=<a,b,..> start_pcs=<pc0,pc1,..>
  mhartids=<id0,id1,..>`, as the model reports each leaf hart, and
  `time_slice=<s>`, the simulation time slice in effect after the driver set
  the package's (`--time-slice`, manifest `quantum`).
- FAULT carries `hart=<i>`, the hart written; not `persist`, not a
  deferred address, not a pc at fim_init or fim_exit (refused with
  `ERROR what=bad_fault`). `coord=N` (0.6.1, manifest `hart_coordinate:
  own`) is hart i's own count: the stop is before i's N-th instruction
  (N-1 retired by i), so `stop_hart` = i; a coordinate at fim_init,
  fim_exit or the vector on i lands and the event is handled after the
  write. 0.6.0 refuses `coord` with several harts.
- K counts the executions of pc by every hart from the first fim_init entry
  by any hart; a hart whose execution is not the K-th steps over it.
- STOPPED adds `hart=<i> stop_hart=<j>` (j: the hart that made the K-th
  execution; it need not be i), `count` = every hart's retired
  instructions summed, `counts=c0,c1,..` each hart's own; `pc` is j's and
  `original`/`sp` are i's.
- WRITTEN adds `hart=<i>`.
- END: `count` summed, `counts=`, and `exit_hart=`, `trap_hart=`,
  `budget_hart=` or `stop_hart=` for the hart that ended the run. The
  budget applies to each hart.
- The golden takes no `--window-hits` (no histogram with several harts).
