//! The two firmware slots of a device that can be updated over BLE (docs/ota.md): writes
//! an update to the slot that isn't running, selects it, and confirms it once it has run
//! for a while.
//!
//! `core-interface` decides what may be written (`core_interface::firmware_update`); this
//! only does the [`FirmwareOp`]s it hands out. It lives with the BLE transport, whose task
//! owns the flash.
//!
//! The bootloader does the rollback (`boards/esp/bootloader`): it starts a newly selected
//! slot once, and goes back to the other one if the next boot finds it unconfirmed. So all
//! a broken update has to do is reset, which [`start_boot_watchdog`] sees to when it hangs.

use alloc::vec;
use core::cell::RefCell;
use core::ops::Range;

use core_interface::{FirmwareOp, FirmwareOpError, ImageHasher};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Duration, Instant};
use embedded_storage::nor_flash as blocking;
use embedded_storage_async::nor_flash::{ErrorType, MultiwriteNorFlash, NorFlash, ReadNorFlash};
use esp_bootloader_esp_idf::ota::{Ota, OtaImageState};
use esp_bootloader_esp_idf::partitions::{
    AppPartitionSubType, DataPartitionSubType, Error, PARTITION_TABLE_MAX_LEN, PartitionEntry,
    PartitionTable, PartitionType, read_partition_table,
};
use esp_hal::peripherals::LPWR;
use esp_hal::rtc_cntl::{Rtc, RwdtStage};
use esp_storage::{FlashStorage, FlashStorageError};

/// How long a new firmware has to run before it is confirmed. Long enough for the radio,
/// the CAN bus and the tasks to have started, short enough that a phone waiting for the
/// result doesn't give up.
const TRIAL_S: u64 = 20;

/// The boot watchdog's timeout: well over what a boot takes, and over [`TRIAL_S`].
const BOOT_WATCHDOG_S: u64 = 60;

/// How long after a confirmation that couldn't be written it is tried again.
const CONFIRM_RETRY_S: u64 = 5;

const SECTOR: u32 = FlashStorage::SECTOR_SIZE;

// ── Flash ─────────────────────────────────────────────────────────────────────

/// The chip's flash, for the async settings store and for the blocking OTA helpers.
pub(super) struct BoardFlash(pub FlashStorage<'static>);

impl ErrorType for BoardFlash {
    type Error = FlashStorageError;
}

impl ReadNorFlash for BoardFlash {
    const READ_SIZE: usize = <FlashStorage as blocking::ReadNorFlash>::READ_SIZE;

    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        blocking::ReadNorFlash::read(&mut self.0, offset, bytes)
    }

    fn capacity(&self) -> usize {
        blocking::ReadNorFlash::capacity(&self.0)
    }
}

impl NorFlash for BoardFlash {
    const WRITE_SIZE: usize = <FlashStorage as blocking::NorFlash>::WRITE_SIZE;
    const ERASE_SIZE: usize = <FlashStorage as blocking::NorFlash>::ERASE_SIZE;

    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        blocking::NorFlash::erase(&mut self.0, from, to)
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        blocking::NorFlash::write(&mut self.0, offset, bytes)
    }
}

impl MultiwriteNorFlash for BoardFlash {}

// ── Boot watchdog ─────────────────────────────────────────────────────────────

static BOOT_WATCHDOG: Mutex<CriticalSectionRawMutex, RefCell<Option<Rtc<'static>>>> =
    Mutex::new(RefCell::new(None));

/// Resets the chip unless the boot gets as far as [`FirmwareSlots::read`], or, for a
/// firmware on trial, as its confirmation. A panic or a hang in a new firmware then ends in
/// a rollback instead of a device that needs a cable. Called first thing by the generated
/// `main.rs`.
///
/// Not in a debug build, which can't be updated: a debugger may halt it for longer.
pub fn start_boot_watchdog(lpwr: LPWR<'static>) {
    if cfg!(debug_assertions) {
        return;
    }
    let mut rtc = Rtc::new(lpwr);
    rtc.rwdt.set_timeout(
        RwdtStage::Stage0,
        esp_hal::time::Duration::from_secs(BOOT_WATCHDOG_S),
    );
    rtc.rwdt.enable();
    BOOT_WATCHDOG.lock(|w| *w.borrow_mut() = Some(rtc));
}

fn stop_boot_watchdog() {
    BOOT_WATCHDOG.lock(|w| {
        if let Some(mut rtc) = w.borrow_mut().take() {
            rtc.rwdt.disable();
        }
    });
}

// ── Slots ─────────────────────────────────────────────────────────────────────

/// The slot that isn't running.
struct Slot {
    subtype: AppPartitionSubType,
    range: Range<u32>,
}

pub(super) struct FirmwareSlots {
    /// `None` when the flash isn't laid out for updates.
    spare: Option<Slot>,
    /// The op being done. Kept here, not by the caller, so that one cut short by the end of
    /// a connection is done again: each can be repeated.
    pending: Option<FirmwareOp>,
    /// While the running firmware is on trial: when it is confirmed.
    confirm_at: Option<Instant>,
}

/// Reads the partition table into `buffer`.
fn table<'a>(
    flash: &mut FlashStorage<'static>,
    buffer: &'a mut [u8],
) -> Result<PartitionTable<'a>, Error> {
    read_partition_table(flash, buffer)
}

fn is_ota_slot(entry: &PartitionEntry<'_>) -> bool {
    matches!(
        entry.partition_type(),
        PartitionType::App(AppPartitionSubType::Ota0 | AppPartitionSubType::Ota1)
    )
}

/// Runs `f` on the record of which slot to start (the `otadata` partition).
fn with_ota<R>(
    flash: &mut FlashStorage<'static>,
    f: impl FnOnce(&mut Ota<'_, FlashStorage<'static>>) -> Result<R, Error>,
) -> Result<R, Error> {
    let mut buffer = vec![0u8; PARTITION_TABLE_MAX_LEN];
    let table = table(flash, &mut buffer)?;
    let record = table
        .find_partition(PartitionType::Data(DataPartitionSubType::Ota))?
        .ok_or(Error::Invalid)?;
    f(&mut Ota::new(record.as_embedded_storage(flash), 2)?)
}

/// The spare slot, if the flash has two slots, the firmware runs from one of them, and
/// there is a record to select the other with.
fn find_spare(flash: &mut FlashStorage<'static>) -> Result<Slot, Error> {
    let mut buffer = vec![0u8; PARTITION_TABLE_MAX_LEN];
    let table = table(flash, &mut buffer)?;
    let running = table
        .booted_partition()?
        .filter(is_ota_slot)
        .ok_or(Error::Invalid)?;
    let PartitionType::App(running_subtype) = running.partition_type() else {
        return Err(Error::Invalid);
    };
    let spare = table
        .iter()
        .find(|p| is_ota_slot(p) && p.offset() != running.offset())
        .ok_or(Error::Invalid)?;
    let PartitionType::App(subtype) = spare.partition_type() else {
        return Err(Error::Invalid);
    };
    let range = spare.offset()..spare.offset() + spare.len();
    log::info!(
        "Firmware: running from {}, updates go to {}",
        running.label_as_str(),
        spare.label_as_str()
    );
    with_ota(flash, |ota| {
        // Blank after a USB flash with a bootloader that doesn't fill it in. The helper
        // can't count from there, so the running slot is recorded first.
        if ota.current_app_partition()? == AppPartitionSubType::Factory {
            ota.set_current_app_partition(running_subtype)?;
            ota.set_current_ota_state(OtaImageState::Valid)?;
        }
        Ok(())
    })?;
    Ok(Slot { subtype, range })
}

impl FirmwareSlots {
    /// Reads how the flash is laid out and how the last update went, and tells
    /// `core-interface`.
    pub fn read(flash: &mut BoardFlash) -> Self {
        let flash = &mut flash.0;
        let spare = match find_spare(flash) {
            Ok(slot) => Some(slot),
            Err(e) => {
                log::info!("Firmware: no update slot ({:?}), updates need a cable", e);
                None
            }
        };
        let mut on_trial = false;
        if let Some(slot) = &spare {
            let selected = with_ota(flash, |ota| {
                Ok((ota.current_app_partition()?, ota.current_ota_state()?))
            });
            // The bootloader leaves the slot it gave up on selected, whether it crashed
            // or couldn't be started at all.
            let rolled_back = selected.is_ok_and(|(subtype, _)| subtype == slot.subtype);
            on_trial = !rolled_back
                && selected.is_ok_and(|(_, state)| state == OtaImageState::PendingVerify);
            if on_trial {
                log::warn!("Firmware: on trial, confirmed after {} s", TRIAL_S);
            }
            if rolled_back {
                log::warn!("Firmware: the last update didn't work, back on the previous one");
            }
            core_interface::declare_firmware_slot(
                slot.range.end - slot.range.start,
                on_trial,
                rolled_back,
            );
        }
        if !on_trial {
            stop_boot_watchdog();
        }
        Self {
            spare,
            pending: None,
            confirm_at: on_trial.then(|| Instant::from_secs(TRIAL_S)),
        }
    }

    pub fn is_on_trial(&self) -> bool {
        self.confirm_at.is_some()
    }

    /// When [`Self::confirm`] is due, if the firmware is on trial.
    pub fn confirm_at(&self) -> Option<Instant> {
        self.confirm_at
    }

    pub fn is_confirm_due(&self) -> bool {
        self.confirm_at.is_some_and(|at| Instant::now() >= at)
    }

    /// The running firmware works: the bootloader keeps it. Returns whether that is
    /// recorded. If it can't be written, the firmware stays on trial and this is due again
    /// shortly, until the boot watchdog goes back to the previous one.
    pub fn confirm(&mut self, flash: &mut BoardFlash) -> bool {
        match with_ota(&mut flash.0, |ota| {
            ota.set_current_ota_state(OtaImageState::Valid)
        }) {
            Ok(()) => {
                self.confirm_at = None;
                stop_boot_watchdog();
                core_interface::firmware_confirmed();
                log::info!("Firmware: confirmed");
                true
            }
            Err(e) => {
                self.confirm_at = Some(Instant::now() + Duration::from_secs(CONFIRM_RETRY_S));
                log::error!("Firmware: couldn't be confirmed: {:?}", e);
                false
            }
        }
    }

    /// Takes an op to do with [`Self::run_pending`].
    pub fn accept(&mut self, op: FirmwareOp) {
        self.pending = Some(op);
    }

    /// Does the op under way, if any, and answers the phone.
    pub async fn run_pending(&mut self, flash: &mut BoardFlash) {
        let Some(op) = &self.pending else {
            return;
        };
        let result = match &self.spare {
            Some(slot) => slot.apply(&mut flash.0, op).await,
            None => Err(FirmwareOpError::Storage),
        };
        if let Err(e) = result {
            log::warn!("Firmware: update failed: {:?}", e);
        }
        core_interface::firmware_op_done(op, result).await;
        self.pending = None;
    }
}

impl Slot {
    async fn apply(
        &self,
        flash: &mut FlashStorage<'static>,
        op: &FirmwareOp,
    ) -> Result<(), FirmwareOpError> {
        match op {
            FirmwareOp::Write { offset, data, .. } => {
                self.write(flash, *offset, data).map_err(|e| {
                    log::error!("Firmware: write at {:#x} failed: {:?}", offset, e);
                    FirmwareOpError::Storage
                })
            }
            FirmwareOp::Activate {
                image_size,
                image_sha256,
                ..
            } => {
                if self.hash(flash, *image_size).await? != *image_sha256 {
                    return Err(FirmwareOpError::ImageMismatch);
                }
                if !core_interface::may_activate_firmware() {
                    return Err(FirmwareOpError::CarNotParked);
                }
                self.activate(flash).map_err(|e| {
                    log::error!("Firmware: the update couldn't be selected: {:?}", e);
                    FirmwareOpError::Storage
                })?;
                log::warn!("Firmware: update of {} bytes selected", image_size);
                Ok(())
            }
        }
    }

    /// Erases each sector as the image reaches it: the radio can't run during an erase, so
    /// they are spread over the transfer.
    fn write(
        &self,
        flash: &mut FlashStorage<'static>,
        offset: u32,
        data: &[u8],
    ) -> Result<(), FlashStorageError> {
        const WORD: usize = FlashStorage::WORD_SIZE as usize;
        let start = self.range.start + offset;
        let end = start + data.len() as u32;
        if end > self.range.end {
            return Err(FlashStorageError::OutOfBounds);
        }
        blocking::NorFlash::erase(
            flash,
            start.next_multiple_of(SECTOR),
            end.next_multiple_of(SECTOR),
        )?;
        let whole = data.len() - data.len() % WORD;
        blocking::NorFlash::write(flash, start, &data[..whole])?;
        if whole < data.len() {
            // Only at the end of an image: every other piece is a multiple of the word.
            let mut last = [0xff; WORD];
            last[..data.len() - whole].copy_from_slice(&data[whole..]);
            blocking::NorFlash::write(flash, start + whole as u32, &last)?;
        }
        Ok(())
    }

    async fn hash(
        &self,
        flash: &mut FlashStorage<'static>,
        image_size: u32,
    ) -> Result<[u8; 32], FirmwareOpError> {
        let mut hasher = ImageHasher::new();
        let mut buffer = vec![0u8; SECTOR as usize];
        let end = self.range.start + image_size;
        for at in (self.range.start..end).step_by(SECTOR as usize) {
            blocking::ReadNorFlash::read(flash, at, &mut buffer).map_err(|e| {
                log::error!("Firmware: read at {:#x} failed: {:?}", at, e);
                FirmwareOpError::Storage
            })?;
            hasher.update(&buffer[..SECTOR.min(end - at) as usize]);
            // Takes seconds for a whole image: the other tasks go on meanwhile.
            embassy_futures::yield_now().await;
        }
        Ok(hasher.finish())
    }

    /// Has the bootloader start this slot at the next boot, on trial.
    fn activate(&self, flash: &mut FlashStorage<'static>) -> Result<(), Error> {
        with_ota(flash, |ota| {
            ota.set_current_app_partition(self.subtype)?;
            ota.set_current_ota_state(OtaImageState::New)
        })
    }
}
