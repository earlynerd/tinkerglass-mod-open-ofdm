# Decision Log

Forward-facing, append-only record of architectural and behavioral decisions for this project. Search this file when structural history can affect the task; newer applicable decisions supersede conflicting older statements.

When a decision is reversed or superseded, append a new entry rather than rewriting the old one.

## 2026-12-19 — Relax absolute TX prohibition for internal loopback and self-calibration

- **Decision:** Normal operation remains receive-only (no over-the-air RF transmission) and volatile RAM-only, and TX paths remain unused today; however, internal TX hardware (e.g., RFIC/TXDFE loopback for boot-time RX IQMC self-calibration) is no longer categorically forbidden.
- **Why:** Stock Sparrow2 RX IQMC calibration uses an internal TX→RX loopback. Keeping TX off-limits for over-the-air use while allowing gated internal loopback/self-calibration preserves safety without blocking hardware calibration paths if needed later.
- **Supersedes:** (initial) prior "strictly receive-only / TX forbidden" scope boundary
- **Affects:** `PLAN.md`, `README.md`, `hook/s2/s2_hw.h` (`s2_addr_is_tx_forbidden`, kept active while TX is unused), `hook/s2/s2_l1c_amt.h`, `hook/l1c/`
