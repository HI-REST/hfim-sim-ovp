# Notices

hfim-sim-ovp is HFIM's own code: the driver source, its build recipe, the
manifest and the protocol. It contains no OVP or Imperas files.

The driver is built against, and at run time loads, the OVP/Imperas SDK
installed on the execution host (`IMPERAS_HOME`): the OP host interface
(`op/op.h`), its runtime loader and the RISC-V processor model. That
software is Imperas Software Ltd.'s, used under the licence agreement of
the host that installed it, and needs that host's licence to run. Its
terms are the files the SDK installs (`LICENSE.txt`,
`IMPERAS_LICENSE.txt` and the `OVP_*_LICENSE` files in `IMPERAS_HOME`).
They are not reproduced here, and this package does not redistribute any
part of the SDK.

HFIM records the SDK version and the hashes of the runtime files it
used, never the licence itself.
