# Bootloader with rollback

`esp32c3.bin` is ESP-IDF's second-stage bootloader with app rollback enabled, which espflash's own bootloaders don't have. `cargo xtask flash` and `cargo xtask package` use it for the chips that have a file here (see [Firmware updates](../../../docs/ota.md)). It is committed because building it needs ESP-IDF, which nothing else in this repo does.

It can't be updated over Bluetooth: a device keeps the one it was flashed with.

## Rebuilding
Only `sdkconfig.defaults` differs from a stock ESP-IDF project; the app in `main/` is never flashed. With ESP-IDF v6.1.1 installed and its environment loaded, from this directory:

```
idf.py -B /tmp/bootloader -D SDKCONFIG=/tmp/bootloader/sdkconfig -D IDF_TARGET=esp32c3 bootloader
cp /tmp/bootloader/bootloader/bootloader.bin esp32c3.bin
```

For another chip, change the target and the file's name (the chip's name as in the hardware profile's `mcu`), and check that `boards/esp/partitions.csv` fits its flash. Then test an update, a firmware that panics and one that hangs on that chip before releasing it.
