#![no_std]
//! Hardware-independent PowerView protocol core, shared between the
//! nRF52840 firmware (`firmware/`) and host-side tests (`tests/`).
//!
//! The firmware includes these modules from this crate via a path
//! dependency, so the tested code and the shipped code are the same
//! files — no drifting copies.
//!
//! * `crc16` — PowerView CRC-16 (poly 0x755B, init 0xFFFF).
//! * `packet` — frame decode/build (groups + unicast + position).
//! * `store` — rolling-counter flash-log logic (layout, scan, restore,
//!   rotation) parameterized over a raw flash accessor.

pub mod crc16;
pub mod packet;
