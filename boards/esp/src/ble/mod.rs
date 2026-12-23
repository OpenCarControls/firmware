pub(crate) mod bond_ops;
mod boot_pairing;
#[cfg(feature = "hardware")]
mod firmware_slots;
mod lifecycle;
mod power_cycle;
mod store;
mod transport;

#[cfg(feature = "hardware")]
pub use firmware_slots::start_boot_watchdog;
#[cfg(feature = "hardware")]
pub use lifecycle::ble_lifecycle_task;
#[cfg(feature = "hardware")]
pub use power_cycle::PowerCycleReset;
#[cfg(feature = "hardware")]
pub use transport::ble_transport_task;
