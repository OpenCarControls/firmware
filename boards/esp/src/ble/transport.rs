//! BLE GATT transport task.
//!
//! Implements the full advertise → connect → service loop on top of `trouble-host`.
//!
//! **Advertising modes**
//! - Mode A (pairing window open): general-discoverable, full name and service UUID
//!   in scan response. New phones can find and pair with the device.
//! - Mode B (pairing window closed): non-discoverable flags only. Bonded phones that
//!   already know the device address can still reconnect; strangers cannot see it.
//!
//! **Security model**
//! - RX writes require link encryption (enforced by `trouble-host` via `permissions(encrypted)`).
//! - TX notifications are withheld until `ble_tx_notify_task` confirms encryption via
//!   `conn.raw().security_level()` and sets per-connection `tx_auth`.
//! - When the app enables notifications on the TX characteristic, the latest state
//!   update is sent again: `notify` drops anything sent before the subscription.
//! - `source_device_id` in every accepted message is overwritten with the firmware-verified
//!   BLE address so the vehicle layer always has a trustworthy caller identity.

// ─── Device name helper ───────────────────────────────────────────────────────

#[cfg_attr(not(feature = "hardware"), allow(dead_code))]
fn build_ble_device_name(base: &str, mac: [u8; 6]) -> heapless::String<33> {
    use core::fmt::Write as _;
    let mut out = heapless::String::<33>::new();
    let _ = write!(&mut out, "{}-{:02X}{:02X}", base, mac[4], mac[5]);
    if out.is_empty() {
        let _ = write!(&mut out, "OpenCar-{:02X}{:02X}", mac[4], mac[5]);
    }
    out
}

// ─── Address kind helper ──────────────────────────────────────────────────────

#[cfg_attr(not(feature = "hardware"), allow(dead_code))]
fn infer_addr_kind(bd_addr: &trouble_host::prelude::BdAddr) -> bt_hci::param::AddrKind {
    // BdAddr raw bytes: index 5 is the most-significant byte.
    // Random static addresses have bits 7:6 of MSB set to 0b11.
    if (bd_addr.raw()[5] & 0xC0) == 0xC0 {
        bt_hci::param::AddrKind::RANDOM
    } else {
        bt_hci::param::AddrKind::PUBLIC
    }
}

#[cfg(feature = "hardware")]
mod hardware {
    use alloc::vec::Vec;
    use core::sync::atomic::{AtomicBool, Ordering};

    use core_interface::{BLE_RX_CHANNEL, BLE_STATE_TX, BLE_TX_CHANNEL, Transport, proto};
    use embassy_futures::{
        join::join,
        select::{Either, Either3, Either4, Either5, select, select3, select4, select5},
    };
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::signal::Signal;
    use embedded_storage_async::nor_flash::{MultiwriteNorFlash, NorFlash, ReadNorFlash as _};
    use esp_hal::peripherals;
    use esp_radio::ble;
    use esp_storage::FlashStorage;
    use prost::Message as _;
    use trouble_host::prelude::*;

    use super::{build_ble_device_name, infer_addr_kind};

    use bt_hci::cmd::le::{
        LeAddDeviceToFilterAcceptList, LeAddDeviceToResolvingList, LeClearFilterAcceptList,
        LeClearResolvingList, LeRemoveDeviceFromFilterAcceptList, LeRemoveDeviceFromResolvingList,
        LeSetAddrResolutionEnable,
    };
    use bt_hci::controller::ControllerCmdSync;

    use crate::ble::bond_ops::{
        BOND_OPS, BondOp, NO_SUCH_PHONE, REMOVAL_RESPONSE_GRACE_MS, has_room_for_bond,
        is_broken_bond_disconnect, phone_device_id,
    };
    use crate::ble::firmware_slots::{BoardFlash, FirmwareSlots};
    use crate::ble::power_cycle::{PowerCycleReset, count_boot};
    use crate::ble::store::BondStore;
    use core_interface::ble::{
        BLE_ATT_MTU, BLE_MAX_CHUNK_BYTES, BLE_MAX_MESSAGE_BYTES, BLE_MIN_ATT_MTU, GATT_RX_UUID,
        GATT_SERVICE_UUID, GATT_TX_UUID, Reassembler, chunks, mac_to_ble_address,
    };

    // The stack answers an MTU exchange with at most its packet size minus the
    // 4-byte L2CAP header, so the contract's ATT MTU (which the app requests)
    // must fit in it.
    const _: () = assert!(BLE_ATT_MTU as usize <= <DefaultPacketPool as PacketPool>::MTU - 4);

    /// How long the TX task waits for the MTU exchange before dropping a
    /// message. The exchange normally finishes within a second of encryption.
    const MTU_EXCHANGE_TIMEOUT_MS: u64 = 3000;
    /// How long after the app subscribes to TX the latest state is sent again. The
    /// resend sent at once was lost on Android (firmware#76 hardware test).
    const SUBSCRIBE_RESEND_DELAY_MS: u64 = 500;

    const BLE_CONNECTIONS_MAX: usize = 1;
    const BLE_L2CAP_CHANNELS_MAX: usize = 3;

    #[gatt_server]
    struct OpenCarGattServer {
        link: OpenCarGattService,
    }

    #[gatt_service(uuid = GATT_SERVICE_UUID)]
    struct OpenCarGattService {
        #[characteristic(uuid = GATT_RX_UUID, write, write_without_response, permissions(encrypted))]
        rx: heapless::Vec<u8, BLE_MAX_CHUNK_BYTES>,
        #[characteristic(uuid = GATT_TX_UUID, notify, permissions(encrypted))]
        tx: heapless::Vec<u8, BLE_MAX_CHUNK_BYTES>,
    }

    // ─── RNG wrapper ──────────────────────────────────────────────────────────────

    struct MyRng(esp_hal::rng::Rng);

    impl rand_core::RngCore for MyRng {
        fn next_u32(&mut self) -> u32 {
            self.0.random()
        }
        fn next_u64(&mut self) -> u64 {
            ((self.0.random() as u64) << 32) | self.0.random() as u64
        }
        fn fill_bytes(&mut self, dest: &mut [u8]) {
            for chunk in dest.chunks_mut(4) {
                let r = self.0.random().to_le_bytes();
                chunk.copy_from_slice(&r[..chunk.len()]);
            }
        }
        fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), rand_core::Error> {
            self.fill_bytes(dest);
            Ok(())
        }
    }

    impl rand_core::CryptoRng for MyRng {}

    // ─── Bond reset by power-cycling ─────────────────────────────────────────────

    /// This boot's part in the bond reset by power-cycling (see `power_cycle.rs`).
    /// While `clear_at` is set, this boot still counts as short in flash.
    struct ShortBoot {
        clear_at: Option<embassy_time::Instant>,
    }

    impl ShortBoot {
        /// Counts this boot in flash and, after enough short boots in a row, clears
        /// every bond. Runs before the bonds are loaded, and as early as possible so
        /// that a boot cut short right away still counts.
        async fn count<S: NorFlash + MultiwriteNorFlash>(
            bond_store: &mut BondStore<'_, S>,
            config: Option<PowerCycleReset>,
        ) -> Self {
            let Some(config) = config else {
                return Self { clear_at: None };
            };
            // 0x01 is also a chip brown-out (a real loss of power) or a super watchdog
            // reset, which esp-hal disables at init. The brown-out detector's resets
            // and every watchdog and panic reset have their own reasons.
            let reason = esp_hal::system::reset_reason();
            let power_on = reason == Some(esp_hal::rtc_cntl::SocResetReason::ChipPowerOn);
            let stored = bond_store.load_short_boots().await;
            let boot = count_boot(stored, power_on, config);
            if boot.store != stored {
                bond_store.store_short_boots(boot.store).await;
            }
            log::info!(
                "Short-boot count: {} -> {} (reset reason {:?})",
                stored,
                boot.store,
                reason
            );
            if boot.reset_bonds {
                log::warn!(
                    "BLE: power-on after {} short boots in a row, clearing every bond",
                    stored
                );
                let _ = bond_store.clear_bonds().await;
                // The broker settings and the WiFi network belong to the owner too
                // (docs/mqtt-relay.md, docs/wifi.md).
                let _ = bond_store.clear_mqtt_broker().await;
                let _ = bond_store.store_wifi_network(&[]).await;
            }
            Self {
                clear_at: (boot.store != 0)
                    .then(|| embassy_time::Instant::from_secs(config.uptime_s as u64)),
            }
        }

        fn is_due(&self) -> bool {
            self.clear_at
                .is_some_and(|t| embassy_time::Instant::now() >= t)
        }

        /// Records that this boot passed the uptime threshold: the run of short boots
        /// is over.
        async fn clear<S: NorFlash + MultiwriteNorFlash>(
            &mut self,
            bond_store: &mut BondStore<'_, S>,
        ) {
            if self.clear_at.take().is_some() {
                bond_store.store_short_boots(0).await;
                log::info!("Short-boot count: cleared after the uptime threshold");
            }
        }
    }

    /// Resolves at `at`, or never.
    async fn wait_until(at: Option<embassy_time::Instant>) {
        match at {
            Some(at) => embassy_time::Timer::at(at).await,
            None => core::future::pending().await,
        }
    }

    /// The firmware on trial works: it stays, and the settings are now for its car.
    async fn confirm_firmware(
        slots: &mut FirmwareSlots,
        bond_store: &mut BondStore<'_, BoardFlash>,
    ) {
        if !slots.confirm(bond_store.flash()) {
            // It may still go back, to a firmware that needs the old car's settings.
            return;
        }
        if bond_store.load_platform_id().await != Some(core_interface::platform_id()) {
            let _ = bond_store.claim_for_platform().await;
        }
    }

    // ─── Main BLE task ────────────────────────────────────────────────────────────

    #[embassy_executor::task]
    pub async fn ble_transport_task(
        bt_peri: peripherals::BT<'static>,
        flash_peri: peripherals::FLASH<'static>,
        name_base: &'static str,
        power_cycle_reset: Option<PowerCycleReset>,
    ) {
        use static_cell::StaticCell;

        static BLE_DEVICE_NAME: StaticCell<heapless::String<33>> = StaticCell::new();

        // ── Flash / bond store ──────────────────────────────────────────────────
        let flash_raw = FlashStorage::new(flash_peri);
        #[cfg(target_arch = "xtensa")]
        let flash_raw = flash_raw.multicore_auto_park();
        let mut flash = BoardFlash(flash_raw);
        let capacity = flash.capacity();
        let sector = FlashStorage::SECTOR_SIZE as usize;
        let bond_store_range = (capacity - 2 * sector) as u32..capacity as u32;
        let approval_range = (capacity - 4 * sector) as u32..(capacity - 2 * sector) as u32;
        let short_boots_range = (capacity - 6 * sector) as u32..(capacity - 4 * sector) as u32;
        let broker_range = (capacity - 10 * sector) as u32..(capacity - 6 * sector) as u32;
        let mut bond_store = BondStore::new(
            &mut flash,
            bond_store_range,
            approval_range,
            short_boots_range,
            broker_range,
        );

        let mut short_boot = ShortBoot::count(&mut bond_store, power_cycle_reset).await;
        let mut slots = FirmwareSlots::read(bond_store.flash());

        // Before the BLE stack starts, so no command can race the restore.
        let platform = bond_store.load_platform_id().await;
        let other_car = platform.filter(|&id| id != core_interface::platform_id());
        if let Some(id) = other_car {
            // Left in flash until this firmware is confirmed (`claim_for_platform`): the
            // previous one still needs them if it comes back.
            bond_store.keep_other_car(id);
            log::warn!("Settings: made for another car, its approval and validations are dropped");
        }
        let approval = match other_car.is_some() {
            true => None,
            false => bond_store.load_can_rw_approval().await,
        };
        log::info!(
            "CAN approval store: read-write mode {}",
            if approval.is_some() {
                "approved for a car"
            } else {
                "not approved"
            }
        );
        core_interface::restore_can_read_write_approval(approval);
        let validations = match other_car.is_some() {
            true => heapless::Vec::new(),
            false => bond_store.load_phone_validations().await,
        };
        if core_interface::restore_phone_validations(&validations) {
            log::info!("Phone validations: restored from flash");
        }
        let client_keys = bond_store.load_client_keys().await;
        if core_interface::restore_client_keys(&client_keys) {
            log::info!("Client keys: restored from flash");
        }
        // Also lets the MQTT driver start, with or without settings.
        let broker = bond_store.load_mqtt_broker().await;
        if core_interface::restore_mqtt_broker(&broker) {
            log::info!("MQTT broker settings: restored from flash");
        }
        // Also lets the WiFi task start, with or without a network.
        let wifi = bond_store.load_wifi_network().await;
        if core_interface::restore_wifi_network(&wifi) {
            log::info!("WiFi network: restored from flash");
        }

        let loaded_bonds = bond_store.load_bonds().await;
        crate::ble::boot_pairing::BONDS_LOADED.signal(loaded_bonds.len());

        // ── BLE host setup ──────────────────────────────────────────────────────
        let connector = match ble::controller::BleConnector::new(bt_peri, ble::Config::default()) {
            Ok(c) => c,
            Err(_) => {
                log::error!("BLE transport: failed to initialize BLE connector");
                return;
            }
        };

        // The hardware RNG is a true random source once the radio runs, so a new identity
        // is only made from here on.
        let stored_identity = bond_store.load_device_identity().await;
        if let Some(created) = core_interface::restore_device_identity(&stored_identity) {
            log::info!("Device identity: created");
            let _ = bond_store.store_device_identity(&created).await;
        }
        match core_interface::device_identity() {
            Some(identity) => log::info!("Device identity: key ID {}", identity.key_id),
            None => log::error!("Device identity: none, the secure channel is off"),
        }

        if platform != Some(core_interface::platform_id()) && !slots.is_on_trial() {
            let _ = bond_store.claim_for_platform().await;
        }

        let controller: ExternalController<_, 20> = ExternalController::new(connector);
        static HOST_RESOURCES: StaticCell<
            HostResources<DefaultPacketPool, BLE_CONNECTIONS_MAX, BLE_L2CAP_CHANNELS_MAX>,
        > = StaticCell::new();
        let resources = HOST_RESOURCES.init(HostResources::new());

        let mac_efuse = esp_hal::efuse::base_mac_address();
        let mut mac = [0u8; 6];
        mac.copy_from_slice(mac_efuse.as_bytes());
        let name = BLE_DEVICE_NAME.init(build_ble_device_name(name_base, mac));
        let name = name.as_str();
        let address: Address = Address::random(mac_to_ble_address(mac));

        let mut my_rng = MyRng(esp_hal::rng::Rng::new());
        let stack = trouble_host::new(controller, resources)
            .set_random_address(address)
            .set_random_generator_seed(&mut my_rng);
        stack.set_io_capabilities(IoCapabilities::NoInputNoOutput);

        for bond in &loaded_bonds {
            if let Err(e) = stack.add_bond_information(bond.clone()) {
                log::warn!("BLE: failed to restore bond: {:?}", e);
            } else {
                core_interface::add_paired_phone(&phone_device_id(&bond.identity.bd_addr.0)).await;
            }
        }
        // A validation, or a client key, never outlives its phone's bond (a bond reset
        // cleared them all).
        core_interface::prune_phone_validations().await;

        let Host {
            mut peripheral,
            mut runner,
            ..
        } = stack.build();

        let server = OpenCarGattServer::new_with_config(GapConfig::Peripheral(PeripheralConfig {
            name,
            appearance: &appearance::motorized_vehicle::CAR,
        }))
        .unwrap();

        // The first advertise cycle reads the window state, so the boot-time
        // window must be decided first.
        crate::ble::boot_pairing::BOOT_WINDOW_SETTLED.wait().await;
        log::info!("BLE transport: GATT host initialised, starting advertise loop");

        let _ = join(
            async {
                loop {
                    if let Err(e) = runner.run().await {
                        log::warn!("BLE runner stopped: {:?}", e);
                    }
                }
            },
            async {
                loop {
                    while let Ok(op) = BOND_OPS.try_receive() {
                        // The phone that asked has left: nobody to answer.
                        let _ = apply_bond_op(op, &stack, &mut bond_store).await;
                    }
                    if short_boot.is_due() {
                        short_boot.clear(&mut bond_store).await;
                    }
                    if slots.is_confirm_due() {
                        confirm_firmware(&mut slots, &mut bond_store).await;
                    }
                    // What the phone sent before it left. It can go on from there.
                    slots.run_pending(bond_store.flash()).await;
                    while let Some(op) = core_interface::try_next_firmware_op() {
                        slots.accept(op);
                        slots.run_pending(bond_store.flash()).await;
                    }
                    if let Some(approval) =
                        core_interface::try_take_can_read_write_approval_to_store()
                    {
                        let _ = bond_store.store_can_rw_approval(approval).await;
                    }
                    if let Some(validations) = core_interface::try_take_phone_validations_to_store()
                    {
                        let _ = bond_store.store_phone_validations(&validations).await;
                    }
                    if let Some(keys) = core_interface::try_take_client_keys_to_store() {
                        let _ = bond_store.store_client_keys(&keys).await;
                    }
                    if let Some(broker) = core_interface::try_take_mqtt_broker_to_store() {
                        let _ = bond_store.store_mqtt_broker(&broker).await;
                    }
                    if let Some(wifi) = core_interface::try_take_wifi_network_to_store() {
                        let _ = bond_store.store_wifi_network(&wifi).await;
                    }

                    let pairing_open = core_interface::is_pairing_window_open();

                    // Sync FAL + RL with in-memory bonds before every advertise cycle.
                    // Must happen while advertising is inactive (BLE spec requirement).
                    let bonds = stack.get_bond_information();
                    let (bond_count, has_irk) =
                        update_controller_filter_lists(&stack, bonds.as_slice()).await;
                    let can_hardware_filter = bond_count > 0 && has_irk;

                    match advertise_and_accept(
                        name,
                        pairing_open,
                        can_hardware_filter,
                        &mut peripheral,
                        &server,
                    )
                    .await
                    {
                        Ok(Some(conn)) => {
                            let pairing_open_at_connect = pairing_open;
                            log::info!(
                                "BLE transport: central connected peer={:02X?} (pairing_window={})",
                                conn.raw().peer_identity().bd_addr.raw(),
                                pairing_open_at_connect
                            );
                            let tx_auth = AtomicBool::new(false);
                            let tx_subscribed = Signal::new();
                            crate::status_leds::set_flag(crate::status_leds::FLAG_BLE, true);
                            core_interface::set_link_up(Transport::Ble, true);
                            let _ = select(
                                gatt_event_task(
                                    &server,
                                    &conn,
                                    &stack,
                                    &mut bond_store,
                                    &mut short_boot,
                                    &mut slots,
                                    pairing_open_at_connect,
                                    &tx_subscribed,
                                ),
                                ble_tx_notify_task(&server, &conn, &tx_auth, &tx_subscribed),
                            )
                            .await;
                            // Drops what was queued for this phone, so the next one
                            // never gets it.
                            core_interface::set_link_up(Transport::Ble, false);
                            crate::status_leds::set_flag(crate::status_leds::FLAG_BLE, false);
                            log::info!("BLE transport: connection closed, returning to advertise");
                        }
                        Ok(None) => {
                            // Advertise timeout — re-check pairing window on next iteration.
                        }
                        Err(e) => {
                            log::warn!("BLE advertise/accept failed: {:?}", e);
                            embassy_time::Timer::after(embassy_time::Duration::from_secs(1)).await;
                        }
                    }
                }
            },
        )
        .await;
    }

    // ─── Advertising ─────────────────────────────────────────────────────────────

    async fn advertise_and_accept<'values, 'server, C: Controller>(
        name: &'values str,
        pairing_window_open: bool,
        can_hardware_filter: bool,
        peripheral: &mut Peripheral<'values, C, DefaultPacketPool>,
        server: &'server OpenCarGattServer<'values>,
    ) -> Result<Option<GattConnection<'values, 'server, DefaultPacketPool>>, BleHostError<C::Error>>
    {
        let mut adv_data = [0u8; 31];
        let mut scan_data = [0u8; 31];

        let (adv_len, scan_len) = if pairing_window_open {
            // Mode A: discoverable — new phones can find and pair with the device.
            let svc_uuid_bytes: [u8; 16] = GATT_SERVICE_UUID.to_le_bytes();
            let adv_len = AdStructure::encode_slice(
                &[
                    AdStructure::Flags(AD_FLAG_LE_LIMITED_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
                    AdStructure::CompleteLocalName(name.as_bytes()),
                ],
                &mut adv_data,
            )?;
            let scan_len = AdStructure::encode_slice(
                &[AdStructure::ServiceUuids128(&[svc_uuid_bytes])],
                &mut scan_data,
            )?;
            (adv_len, scan_len)
        } else {
            // Mode B: non-discoverable — bonded phones can still reconnect.
            let adv_len = AdStructure::encode_slice(
                &[AdStructure::Flags(BR_EDR_NOT_SUPPORTED)],
                &mut adv_data,
            )?;
            (adv_len, 0)
        };

        // Mode B + RL active: use FilterConn so the hardware rejects connections from
        // unknown devices. Safe only when can_hardware_filter=true (RL has IRK entries
        // to resolve RPAs before the FAL check). In Mode A always use Unfiltered.
        let filter_policy = if pairing_window_open || !can_hardware_filter {
            AdvFilterPolicy::Unfiltered
        } else {
            AdvFilterPolicy::FilterConn
        };
        log::debug!(
            "BLE advertise: mode={} filter={:?} (pairing_open={} can_hw_filter={})",
            if pairing_window_open { "A" } else { "B" },
            filter_policy,
            pairing_window_open,
            can_hardware_filter,
        );

        let adv_params = AdvertisementParameters {
            filter_policy,
            ..Default::default()
        };
        let advertiser = peripheral
            .advertise(
                &adv_params,
                Advertisement::ConnectableScannableUndirected {
                    adv_data: &adv_data[..adv_len],
                    scan_data: &scan_data[..scan_len],
                },
            )
            .await?;

        // Timeout so the outer loop can re-check the pairing window state within ~10 s.
        match select(
            advertiser.accept(),
            embassy_time::Timer::after(embassy_time::Duration::from_secs(10)),
        )
        .await
        {
            Either::First(result) => Ok(Some(result?.with_attribute_server(server)?)),
            Either::Second(_) => Ok(None),
        }
    }

    // ─── Controller list management ───────────────────────────────────────────────

    /// Add one bond entry to the controller's Filter Accept List and (if IRK present)
    /// Resolving List. Call this only while advertising is inactive.
    async fn add_bond_to_controller<C, P>(stack: &Stack<'_, C, P>, bond: &BondInformation)
    where
        C: Controller
            + ControllerCmdSync<LeAddDeviceToFilterAcceptList>
            + ControllerCmdSync<LeAddDeviceToResolvingList>,
        P: PacketPool,
    {
        let addr_bytes = bond.identity.bd_addr.0;
        let addr_kind = infer_addr_kind(&bond.identity.bd_addr);
        let hci_addr = bt_hci::param::BdAddr::new(addr_bytes);

        let _ = stack
            .command(LeAddDeviceToFilterAcceptList::new(addr_kind, hci_addr))
            .await;

        if let Some(irk) = &bond.identity.irk {
            let _ = stack
                .command(LeAddDeviceToResolvingList::new(
                    addr_kind,
                    hci_addr,
                    irk.0.to_le_bytes(),
                    [0u8; 16], // local IRK (all zeros — we use a static random address)
                ))
                .await;
        }
    }

    /// Remove one bond entry from the controller's Resolving List and Filter Accept
    /// List. Disables RL briefly around the RL modification as required by the spec.
    async fn remove_bond_from_controller<C, P>(stack: &Stack<'_, C, P>, bond: &BondInformation)
    where
        C: Controller
            + ControllerCmdSync<LeRemoveDeviceFromFilterAcceptList>
            + ControllerCmdSync<LeRemoveDeviceFromResolvingList>
            + ControllerCmdSync<LeSetAddrResolutionEnable>,
        P: PacketPool,
    {
        let addr_bytes = bond.identity.bd_addr.0;
        let addr_kind = infer_addr_kind(&bond.identity.bd_addr);
        let hci_addr = bt_hci::param::BdAddr::new(addr_bytes);

        let _ = stack.command(LeSetAddrResolutionEnable::new(false)).await;
        if bond.identity.irk.is_some() {
            let _ = stack
                .command(LeRemoveDeviceFromResolvingList::new(addr_kind, hci_addr))
                .await;
        }
        let _ = stack
            .command(LeRemoveDeviceFromFilterAcceptList::new(addr_kind, hci_addr))
            .await;
        let _ = stack.command(LeSetAddrResolutionEnable::new(true)).await;
    }

    /// Rebuild the controller's Filter Accept List and Resolving List from the
    /// current in-memory bond store. Must be called while advertising is inactive.
    ///
    /// Returns `(bond_count, has_irk_any)`. `can_hardware_filter` in the outer loop
    /// is set to `bond_count > 0 && has_irk_any` — FilterConn is only safe when at
    /// least one bond has an IRK so the controller can resolve RPAs before checking
    /// the FAL.
    async fn update_controller_filter_lists<C, P>(
        stack: &Stack<'_, C, P>,
        bonds: &[BondInformation],
    ) -> (usize, bool)
    where
        C: Controller
            + ControllerCmdSync<LeClearFilterAcceptList>
            + ControllerCmdSync<LeClearResolvingList>
            + ControllerCmdSync<LeSetAddrResolutionEnable>
            + ControllerCmdSync<LeAddDeviceToFilterAcceptList>
            + ControllerCmdSync<LeAddDeviceToResolvingList>,
        P: PacketPool,
    {
        // Disable address resolution while modifying RL (spec requirement).
        let _ = stack.command(LeSetAddrResolutionEnable::new(false)).await;
        let _ = stack.command(LeClearFilterAcceptList::new()).await;
        let _ = stack.command(LeClearResolvingList::new()).await;

        let mut has_irk = false;
        for bond in bonds {
            let addr_bytes = bond.identity.bd_addr.0;
            let addr_kind = infer_addr_kind(&bond.identity.bd_addr);
            let hci_addr = bt_hci::param::BdAddr::new(addr_bytes);

            let _ = stack
                .command(LeAddDeviceToFilterAcceptList::new(addr_kind, hci_addr))
                .await;

            if let Some(irk) = &bond.identity.irk {
                let _ = stack
                    .command(LeAddDeviceToResolvingList::new(
                        addr_kind,
                        hci_addr,
                        irk.0.to_le_bytes(),
                        [0u8; 16],
                    ))
                    .await;
                has_irk = true;
            }
        }

        // Re-enable address resolution if any bond has an IRK.
        if has_irk {
            let _ = stack.command(LeSetAddrResolutionEnable::new(true)).await;
        }

        log::debug!(
            "BLE: controller lists updated — {} bond(s) in FAL, RL {}",
            bonds.len(),
            if has_irk {
                "enabled"
            } else {
                "disabled (no IRKs)"
            },
        );
        (bonds.len(), has_irk)
    }

    // ─── Bond removal ─────────────────────────────────────────────────────────────

    /// Remove one bond everywhere it lives: the stack, flash, the paired-phone registry
    /// and the controller lists.
    async fn revoke_bond<C, P, S>(
        stack: &Stack<'_, C, P>,
        bond_store: &mut BondStore<'_, S>,
        bond: &BondInformation,
    ) -> Result<(), ()>
    where
        C: Controller
            + ControllerCmdSync<LeRemoveDeviceFromFilterAcceptList>
            + ControllerCmdSync<LeRemoveDeviceFromResolvingList>
            + ControllerCmdSync<LeSetAddrResolutionEnable>,
        P: PacketPool,
        S: NorFlash + MultiwriteNorFlash,
    {
        let result = forget_bond(stack, bond_store, bond).await;
        remove_bond_from_controller(stack, bond).await;
        result
    }

    /// The part of [`revoke_bond`] that must not be left half done. It never yields (the
    /// flash writes are synchronous), so the phone hanging up, which drops the connection's
    /// tasks, can't interrupt it. The controller lists can wait: they are rebuilt from the
    /// stack's bonds before every advertise cycle.
    async fn forget_bond<C, P, S>(
        stack: &Stack<'_, C, P>,
        bond_store: &mut BondStore<'_, S>,
        bond: &BondInformation,
    ) -> Result<(), ()>
    where
        C: Controller,
        P: PacketPool,
        S: NorFlash + MultiwriteNorFlash,
    {
        let _ = stack.remove_bond_information(bond.identity);
        let result = bond_store.remove_bond(&bond.identity.bd_addr).await;
        core_interface::remove_paired_phone(&phone_device_id(&bond.identity.bd_addr.0)).await;
        result
    }

    /// Writes what `core-interface` still has to store, then resets the chip. Called from
    /// the BLE task, which owns the flash, so no write is in progress, and every bond op
    /// queued before the restart has already been applied.
    async fn flush_and_restart<S: NorFlash + MultiwriteNorFlash>(
        bond_store: &mut BondStore<'_, S>,
    ) -> ! {
        if let Some(approval) = core_interface::try_take_can_read_write_approval_to_store() {
            let _ = bond_store.store_can_rw_approval(approval).await;
        }
        if let Some(validations) = core_interface::try_take_phone_validations_to_store() {
            let _ = bond_store.store_phone_validations(&validations).await;
        }
        if let Some(keys) = core_interface::try_take_client_keys_to_store() {
            let _ = bond_store.store_client_keys(&keys).await;
        }
        if let Some(broker) = core_interface::try_take_mqtt_broker_to_store() {
            let _ = bond_store.store_mqtt_broker(&broker).await;
        }
        if let Some(wifi) = core_interface::try_take_wifi_network_to_store() {
            let _ = bond_store.store_wifi_network(&wifi).await;
        }
        log::warn!("SYSTEM: restarting");
        // Lets the BLE runner send a pending disconnect and the log drain.
        embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await;
        esp_hal::system::software_reset()
    }

    /// Apply a queued `RemovePairedPhone` / `ClearPairedPhones`, or restart: from the
    /// advertise loop, or from `gatt_event_task` during a connection, which also answers
    /// the phone. Returns why a removal failed.
    async fn apply_bond_op<C, P, S>(
        op: BondOp,
        stack: &Stack<'_, C, P>,
        bond_store: &mut BondStore<'_, S>,
    ) -> Result<(), &'static str>
    where
        C: Controller
            + ControllerCmdSync<LeRemoveDeviceFromFilterAcceptList>
            + ControllerCmdSync<LeRemoveDeviceFromResolvingList>
            + ControllerCmdSync<LeSetAddrResolutionEnable>,
        P: PacketPool,
        S: NorFlash + MultiwriteNorFlash,
    {
        const NOT_ERASED: &str = "command failed: the bond couldn't be erased from flash";
        let bonds = stack.get_bond_information();
        match op {
            BondOp::Remove { addr, .. } => {
                let Some(bond) = bonds.iter().find(|b| b.identity.bd_addr.0 == addr) else {
                    log::warn!("BLE: no bond to revoke for {:02X?}", addr);
                    return Err(NO_SUCH_PHONE);
                };
                let result = revoke_bond(stack, bond_store, bond).await;
                log::info!("BLE: revoked bond for {:02X?}", addr);
                result.map_err(|()| NOT_ERASED)
            }
            BondOp::Clear { .. } => {
                let mut result = Ok(());
                for bond in bonds.iter() {
                    if forget_bond(stack, bond_store, bond).await.is_err() {
                        result = Err(NOT_ERASED);
                    }
                }
                for bond in bonds.iter() {
                    remove_bond_from_controller(stack, bond).await;
                }
                log::info!("BLE: revoked all {} bond(s)", bonds.len());
                result
            }
            BondOp::Restart => flush_and_restart(bond_store).await,
        }
    }

    // ─── GATT event loop ──────────────────────────────────────────────────────────

    async fn gatt_event_task<C, P>(
        server: &OpenCarGattServer<'_>,
        conn: &GattConnection<'_, '_, P>,
        stack: &Stack<'_, C, P>,
        bond_store: &mut BondStore<'_, BoardFlash>,
        short_boot: &mut ShortBoot,
        slots: &mut FirmwareSlots,
        pairing_open_at_connect: bool,
        tx_subscribed: &Signal<CriticalSectionRawMutex, ()>,
    ) where
        C: Controller
            + ControllerCmdSync<LeAddDeviceToFilterAcceptList>
            + ControllerCmdSync<LeAddDeviceToResolvingList>
            + ControllerCmdSync<LeRemoveDeviceFromFilterAcceptList>
            + ControllerCmdSync<LeRemoveDeviceFromResolvingList>
            + ControllerCmdSync<LeSetAddrResolutionEnable>,
        P: PacketPool,
    {
        let rx_handle = server.link.rx.handle;
        let tx_cccd_handle = server.link.tx.cccd_handle;
        let peer_bd_addr = conn.raw().peer_identity().bd_addr;

        // Determine if this phone has a stored bond (RL active → bd_addr is identity).
        let bonds = stack.get_bond_information();
        let known_identity = bonds
            .iter()
            .find(|b| b.identity.bd_addr == peer_bd_addr || b.identity.match_address(&peer_bd_addr))
            .map(|b| b.identity.bd_addr);
        let is_known = known_identity.is_some();
        let max_bonded_phones = core_interface::ble_max_bonded_phones();
        // The address stamped as `source_device_id`: the bond's identity address, which
        // the paired-phone registry holds, not the (possibly private, resolvable) address
        // the phone connected with. Updated once a new bond is stored on this connection,
        // so a phone that has just paired is recognised as bonded straight away.
        let mut source_addr = known_identity.unwrap_or(peer_bd_addr);
        // What the device publishes over BLE is for this phone (one connection at a
        // time); `set_link_up(.., false)` clears it.
        core_interface::set_ble_peer(Some(&phone_device_id(&source_addr.0)));

        log::info!(
            "BLE gatt: peer {:02X?} connected — is_known={} pairing_open={}",
            peer_bd_addr.raw(),
            is_known,
            pairing_open_at_connect,
        );

        // Software fallback: reject unknown phones when the pairing window is closed.
        // (Hardware FilterConn should prevent this from happening in Mode B, but we
        // apply the check here as a defence-in-depth measure.)
        if !pairing_open_at_connect && !is_known {
            log::info!("BLE: disconnecting unknown peer — pairing window closed");
            return;
        }

        // A new phone can only bond while there is room; a known phone may re-pair.
        if pairing_open_at_connect
            && !is_known
            && !has_room_for_bond(bonds.len(), max_bonded_phones)
        {
            log::warn!(
                "BLE: refusing new phone — {} bond(s) stored, max_bonded_phones={}",
                bonds.len(),
                max_bonded_phones
            );
            return;
        }

        if let Err(e) = conn.raw().set_bondable(pairing_open_at_connect) {
            log::warn!(
                "BLE set_bondable({}) failed: {:?}",
                pairing_open_at_connect,
                e
            );
        }

        // Whether the link has been encrypted at any point, which tells a stale bond
        // from a normal hang-up at disconnect. trouble-host emits no event when a
        // bonded phone re-encrypts and resets the level on disconnect, so poll it
        // until it latches.
        let mut link_encrypted = false;

        // Partial inbound messages never outlive the connection.
        let mut reassembler = Reassembler::new();

        loop {
            if !link_encrypted {
                link_encrypted = conn
                    .raw()
                    .security_level()
                    .map(|l| l.encrypted())
                    .unwrap_or(false);
            }
            let encryption_poll = async {
                if link_encrypted {
                    core::future::pending::<()>().await
                } else {
                    embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await
                }
            };
            let event = match select4(
                conn.next(),
                BOND_OPS.receive(),
                select4(
                    encryption_poll,
                    wait_until(short_boot.clear_at),
                    wait_until(slots.confirm_at()),
                    core_interface::next_firmware_op(),
                ),
                select5(
                    core_interface::can_read_write_approval_to_store(),
                    core_interface::phone_validations_to_store(),
                    core_interface::client_keys_to_store(),
                    core_interface::mqtt_broker_to_store(),
                    core_interface::wifi_network_to_store(),
                ),
            )
            .await
            {
                Either4::First(event) => event,
                Either4::Third(Either4::First(())) => continue,
                // A phone often connects before the boot passes the threshold.
                Either4::Third(Either4::Second(())) => {
                    short_boot.clear(bond_store).await;
                    continue;
                }
                Either4::Third(Either4::Third(())) => {
                    confirm_firmware(slots, bond_store).await;
                    continue;
                }
                Either4::Third(Either4::Fourth(op)) => {
                    slots.accept(op);
                    slots.run_pending(bond_store.flash()).await;
                    continue;
                }
                // Approvals, validations, client keys, broker settings and the WiFi
                // network arrive over this connection, so persist them while it lasts.
                Either4::Fourth(Either5::First(approval)) => {
                    let _ = bond_store.store_can_rw_approval(approval).await;
                    continue;
                }
                Either4::Fourth(Either5::Second(validations)) => {
                    let _ = bond_store.store_phone_validations(&validations).await;
                    continue;
                }
                Either4::Fourth(Either5::Third(keys)) => {
                    let _ = bond_store.store_client_keys(&keys).await;
                    continue;
                }
                Either4::Fourth(Either5::Fourth(broker)) => {
                    let _ = bond_store.store_mqtt_broker(&broker).await;
                    continue;
                }
                Either4::Fourth(Either5::Fifth(wifi)) => {
                    let _ = bond_store.store_wifi_network(&wifi).await;
                    continue;
                }
                Either4::Second(op) => {
                    if op == BondOp::Restart {
                        // The phone sees the link end at once instead of waiting for the
                        // supervision timeout. Applying the op never returns.
                        conn.raw().disconnect();
                    }
                    let result = apply_bond_op(op, stack, bond_store).await;
                    if let Some(message_id) = op.message_id() {
                        core_interface::answer_system_request(message_id, result).await;
                    }
                    if op.disconnects(&[peer_bd_addr.0, source_addr.0]) {
                        // `ble_tx_notify_task` sends the answer meanwhile. Nothing more the
                        // phone writes is read.
                        embassy_time::Timer::after(embassy_time::Duration::from_millis(
                            REMOVAL_RESPONSE_GRACE_MS,
                        ))
                        .await;
                        log::info!("BLE: disconnecting peer whose bond was revoked");
                        conn.raw().disconnect();
                        break;
                    }
                    continue;
                }
            };
            match event {
                GattConnectionEvent::Disconnected { reason } => {
                    log::info!("BLE GATT disconnected: {:?}", reason);
                    // Broken-bond auto-heal: if the stored keys no longer work (the phone
                    // lost its side of the bond) and the pairing window is open, wipe the
                    // stored bond so it can re-pair fresh on the next connection. A normal
                    // hang-up after an encrypted session must not count.
                    if is_broken_bond_disconnect(reason, link_encrypted)
                        && core_interface::is_pairing_window_open()
                    {
                        let bonds = stack.get_bond_information();
                        if let Some(known_bond) =
                            bonds.iter().find(|b| b.identity.bd_addr == peer_bd_addr)
                        {
                            let _ = revoke_bond(stack, bond_store, known_bond).await;
                            log::info!(
                                "BLE: wiped broken bond for {:02X?} (auto-heal)",
                                peer_bd_addr.raw()
                            );
                        }
                    }
                    break;
                }
                GattConnectionEvent::PairingComplete {
                    security_level,
                    bond,
                } => {
                    if let Some(bond_info) = bond {
                        // New bond: persist inline (async, non-blocking; BlockingAsync
                        // wraps synchronous writes so BLE events continue processing).
                        let _ = bond_store.remove_bond(&bond_info.identity.bd_addr).await;
                        let _ = bond_store.store_bond(&bond_info).await;
                        add_bond_to_controller(stack, &bond_info).await;
                        core_interface::add_paired_phone(&phone_device_id(
                            &bond_info.identity.bd_addr.0,
                        ))
                        .await;
                        source_addr = bond_info.identity.bd_addr;
                        // New keys may be another phone claiming this address (Just Works
                        // has no MITM protection): it validates again.
                        let device_id = phone_device_id(&source_addr.0);
                        core_interface::forget_phone_validation(&device_id);
                        core_interface::set_ble_peer(Some(&device_id));
                        log::info!(
                            "BLE: new bond stored inline for {:02X?}",
                            bond_info.identity.bd_addr.raw()
                        );
                        // Backstop for the check at connect time.
                        if stack.get_bond_information().len() > max_bonded_phones as usize {
                            log::warn!("BLE: max_bonded_phones exceeded — revoking new bond");
                            let _ = revoke_bond(stack, bond_store, &bond_info).await;
                            conn.raw().disconnect();
                            break;
                        }
                        if crate::ble::boot_pairing::close_window_after_bond() {
                            core_interface::close_pairing_window();
                            log::info!(
                                "BLE: first phone bonded — first-setup pairing window closed"
                            );
                        }
                    }
                    if !security_level.encrypted() {
                        log::warn!("BLE: PairingComplete with encrypted=false");
                    }
                }
                GattConnectionEvent::PairingFailed(e) => {
                    log::warn!("BLE pairing failed: {:?}", e);
                }
                GattConnectionEvent::Gatt { event } => match event {
                    GattEvent::Write(write_evt) if write_evt.handle() == rx_handle => {
                        // With `permissions(encrypted)` on the rx characteristic, trouble-host
                        // automatically rejects writes on unencrypted links before this event
                        // fires. The payload here is always from an encrypted connection.
                        let payload = write_evt.data().to_vec();
                        if let Ok(reply) = write_evt.accept() {
                            let _ = reply.send().await;
                        }

                        // An empty write is the standard BLE pattern for triggering OS-level
                        // pairing/encryption — the app writes zero bytes to provoke the
                        // encrypted-characteristic handshake. Nothing to decode; skip silently.
                        if payload.is_empty() {
                            continue;
                        }

                        // Every write is one chunk; decode once the last one arrives.
                        let now_ms = embassy_time::Instant::now().as_millis();
                        let message = match reassembler.push(payload.as_slice(), now_ms) {
                            Ok(Some(message)) => message,
                            Ok(None) => continue,
                            Err(e) => {
                                log::warn!("BLE GATT RX chunk dropped: {:?}", e);
                                continue;
                            }
                        };

                        match proto::AppToDevice::decode(message.as_slice()) {
                            Ok(mut msg) => {
                                // Overwrite source_device_id with the firmware-verified peer
                                // address so the app cannot spoof its identity.
                                let mut device_id = Vec::with_capacity(10);
                                device_id.extend_from_slice(b"ble:");
                                device_id.extend_from_slice(source_addr.raw());
                                msg.source_device_id = device_id;
                                BLE_RX_CHANNEL.send(msg).await;
                            }
                            Err(e) => {
                                log::warn!("BLE GATT RX decode failed: {:?}", e);
                            }
                        }
                    }
                    GattEvent::Write(write_evt) if Some(write_evt.handle()) == tx_cccd_handle => {
                        // CCCD bit 0 enables notifications. Accepting stores the value,
                        // so the TX task's `notify` reaches this peer from now on.
                        let notifications_on = write_evt.data().first().is_some_and(|b| b & 1 != 0);
                        if let Ok(reply) = write_evt.accept() {
                            let _ = reply.send().await;
                        }
                        if notifications_on {
                            log::info!("BLE: app subscribed to TX — resending latest state");
                            tx_subscribed.signal(());
                        }
                    }
                    other => {
                        if let Ok(reply) = other.accept() {
                            let _ = reply.send().await;
                        }
                    }
                },
                _ => {}
            }
        }
    }

    // ─── TX notify loop ───────────────────────────────────────────────────────────

    async fn ble_tx_notify_task<P: PacketPool>(
        server: &OpenCarGattServer<'_>,
        conn: &GattConnection<'_, '_, P>,
        tx_auth: &AtomicBool,
        tx_subscribed: &Signal<CriticalSectionRawMutex, ()>,
    ) {
        let mut pending_msg: Option<proto::DeviceToApp> = None;
        let mut tx_held_logged = false;
        let mut logged_mtu = 0u16;
        // Message sequence number: the same on every chunk of a message.
        let mut seq = 0u8;

        'tx: loop {
            let msg = if let Some(msg) = pending_msg.take() {
                msg
            } else {
                // Biased to the first: responses go out before a waiting state update.
                match select3(
                    BLE_TX_CHANNEL.receive(),
                    BLE_STATE_TX.wait(),
                    tx_subscribed.wait(),
                )
                .await
                {
                    Either3::First(msg) | Either3::Second(msg) => msg,
                    // The app just subscribed: whatever was sent before went nowhere,
                    // so give it the current state now instead of at the next update.
                    // Not at once: a notification sent right as the CCCD write is
                    // accepted is lost before the app's notification stream is
                    // listening (seen on Android). The CAN access state, command
                    // availability and bus health follow through BLE_TX_CHANNEL, and are
                    // repeated every few seconds anyway.
                    Either3::Third(()) => {
                        embassy_time::Timer::after(embassy_time::Duration::from_millis(
                            SUBSCRIBE_RESEND_DELAY_MS,
                        ))
                        .await;
                        core_interface::resend_can_access_state();
                        core_interface::resend_command_availability();
                        core_interface::resend_can_bus_health();
                        match core_interface::latest_ble_state() {
                            Some(msg) => msg,
                            None => continue,
                        }
                    }
                }
            };

            // Hold notifications until the link is confirmed encrypted.
            // tx_auth is a per-connection cache: once set it avoids calling security_level() on
            // every message. Checking security_level() here covers both the first-pair path
            // (encryption established during PairingComplete) and the reconnect path (re-encryption
            // via stored LTK, which never fires PairingComplete on iOS).
            if !tx_auth.load(Ordering::Relaxed) {
                let encrypted = conn
                    .raw()
                    .security_level()
                    .map(|l| l.encrypted())
                    .unwrap_or(false);
                if encrypted {
                    tx_auth.store(true, Ordering::Relaxed);
                    log::info!("BLE TX: link encrypted — tx_auth granted");
                } else {
                    if !tx_held_logged {
                        log::debug!("BLE TX: holding message — link not yet encrypted");
                        tx_held_logged = true;
                    }
                    pending_msg = Some(msg);
                    embassy_time::Timer::after(embassy_time::Duration::from_millis(50)).await;
                    continue;
                }
            }
            tx_held_logged = false;

            let mut encoded = Vec::<u8>::new();
            if msg.encode(&mut encoded).is_err() {
                log::warn!("BLE GATT TX encode failed");
                continue;
            }

            if encoded.len() > BLE_MAX_MESSAGE_BYTES {
                log::warn!("BLE GATT TX message too large: {} bytes", encoded.len());
                continue;
            }

            // The MTU exchange runs after the link is up, so it's read per message:
            // it's the 23-byte default until the exchange completes.
            let Some(mtu) = wait_for_att_mtu(conn).await else {
                log::warn!(
                    "BLE GATT TX dropped: ATT MTU {} is below the {} the contract needs",
                    conn.raw().att_mtu(),
                    BLE_MIN_ATT_MTU
                );
                continue;
            };
            if mtu != logged_mtu {
                log::info!("BLE TX: ATT MTU {}", mtu);
                logged_mtu = mtu;
            }

            let chunks = match chunks(&encoded, mtu, seq) {
                Ok(chunks) => chunks,
                Err(e) => {
                    log::warn!("BLE GATT TX not sent: {:?} ({} bytes)", e, encoded.len());
                    continue;
                }
            };
            seq = seq.wrapping_add(1);
            // All chunks of a message go out back to back; this is the only
            // task that notifies on the characteristic.
            for chunk in chunks {
                // `chunks` sizes each chunk to the MTU, which is capped at BLE_ATT_MTU.
                let Ok(chunk) = heapless::Vec::<u8, BLE_MAX_CHUNK_BYTES>::from_slice(&chunk) else {
                    log::warn!("BLE GATT TX chunk too large: {} bytes", chunk.len());
                    break;
                };
                if server.link.tx.notify(conn, &chunk).await.is_err() {
                    break 'tx;
                }
            }
        }
    }

    /// Waits for the MTU exchange to leave the 23-byte default, up to
    /// `MTU_EXCHANGE_TIMEOUT_MS`. Returns the ATT MTU, or `None` if it's still
    /// below what the contract needs (the peer negotiated too little).
    async fn wait_for_att_mtu<P: PacketPool>(conn: &GattConnection<'_, '_, P>) -> Option<u16> {
        let deadline = embassy_time::Instant::now()
            + embassy_time::Duration::from_millis(MTU_EXCHANGE_TIMEOUT_MS);
        loop {
            let mtu = conn.raw().att_mtu();
            if mtu >= BLE_MIN_ATT_MTU {
                return Some(mtu);
            }
            if embassy_time::Instant::now() >= deadline {
                return None;
            }
            embassy_time::Timer::after(embassy_time::Duration::from_millis(20)).await;
        }
    }
}

#[cfg(feature = "hardware")]
pub use hardware::*;

// ─── Tests ────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ble_device_name_appends_mac_suffix() {
        let mac = [0x10, 0x20, 0x30, 0x40, 0xAB, 0xCD];
        let name = build_ble_device_name("OpenCar", mac);
        assert_eq!(name.as_str(), "OpenCar-ABCD");
    }

    #[test]
    fn ble_device_name_falls_back_when_base_is_too_long() {
        let mac = [0x10, 0x20, 0x30, 0x40, 0xAB, 0xCD];
        let name = build_ble_device_name("A name far too long to fit in the advertisement", mac);
        assert_eq!(name.as_str(), "OpenCar-ABCD");
    }

    #[test]
    fn random_static_addresses_are_detected() {
        use trouble_host::prelude::BdAddr;
        // Index 5 is the most significant byte; random static sets its top two bits.
        let random = BdAddr::new([0x01, 0x02, 0x03, 0x04, 0x05, 0xC6]);
        let public = BdAddr::new([0x01, 0x02, 0x03, 0x04, 0x05, 0x46]);
        assert_eq!(infer_addr_kind(&random), bt_hci::param::AddrKind::RANDOM);
        assert_eq!(infer_addr_kind(&public), bt_hci::param::AddrKind::PUBLIC);
    }
}
