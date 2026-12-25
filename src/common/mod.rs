//! # common — leaf utility modules
//!
//! Pure-logic helpers consumed by the rest of the FOC engine. Each
//! submodule is self-contained and unit-tested on the host — no
//! hardware, no timing. See `PORTING_STATUS.md` Core Library table for
//! the per-submodule status.

pub mod adrc;
pub mod defaults;
pub mod diagnostics;
pub mod filter;
pub mod hot_state;
pub mod line_buffer;
pub mod pid;
pub mod sensor_recovery;
pub mod time;
