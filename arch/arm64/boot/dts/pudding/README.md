# Xiaomi 17 (`pudding`)

| | |
| --- | --- |
| Device | Xiaomi 17 (`pudding`, `25113PN0EC`, 16 GB RAM) |
| SoC | Qualcomm Snapdragon 8 Elite Gen 5 (`SM8850` / `kaanapali` / `canoe`); `soc.dtsi` |
| GPU | Adreno 840v2 (`0x44050a31`, Gen8) + Mesa 26.2.5 Metal hardware acceleration |
| State | Boots to Darwin 27.2 (`iOS 27.2`, `24B119`) Home Screen with 8 cores (2× 4.61 GHz Oryon-L Prime + 6× 3.63 GHz Oryon-M), max RPMh DDR bandwidth, 120 Hz hardware scanline VSync, Adreno 840v2 Metal, Synaptics S3910P touch, physical buttons, and stable CPU-0 watchdog — verified live on real hardware (2026-11-28). |

Nothing in this procedure writes to the phone's internal storage. Everything boots strictly from RAM via `fastboot boot` + `xnuloader`; a reboot restores Android. An unlocked bootloader is required.

## Hardware-Verified State (2026-11-28, Darwin 27.2 / 24B119)

| Subsystem | Feature / Boot Argument | Status |
| --- | --- | --- |
| Boot to Home Screen | `cpus=8 small_cores_after=0` | Working — all 8 cores online (`0x000..0x500` + `0x10000`, `0x10100`) |
| Standalone Stability | `hv_wdt_pet=1` (CPU-0 pinned 5 s thread) | Verified 24+ min standalone run with 0 unexpected reboots |
| CPU Frequency (SCMI 4.0) | `cpufreq-scmi` / `scmi_perf=2` | Working — domain 0 (6× Oryon-M) level 11 → 27 (`3.63 GHz`); domain 1 (2× Oryon-L Prime) unlocked via ARM SCMI Fast Channel (`0x1a980118`, db `0x1a98011c`) level 8 → 28 (`4.61 GHz`); clean quiesce on exit |
| Memory Bandwidth (RPMh) | `ddr-rpmh` / `ddr=2` | Working — `MC0 (0x50000)` + `SH0 (0x50004)` voted to `16383`, restored to `1024` on exit |
| GPU & Metal Acceleration | `gpu-gen8` / `gpu=1 metal=1 metal_procs=backboardd` | Working — Adreno 840v2 + Mesa 26.2.5 (`libhakios-air.dylib`), clean Home Screen icons (`0/119` dirty frames) & clean Control Center sliders (A8XX CCU/cache barrier, `FLUSH_PER_OVERLAP_AND_OVERWRITE`, and fragment quad-helper `pixlodenable` metadata fix) |
| Display & 120 Hz VSync | `display-scan` / `fb_hz=120 fb_scan=1` | Working — `1220×2656` DSC video panel calibrated at `8289 us` period / `8023 us` readout (`~120 Hz`), WindowServer VSync locked to `intf1 (0x0998f000)`, branchless 64-bit paired `MiniIOMobileFramebuffer` scaler pinned to Oryon-M cores |
| Touchscreen | `touch-synaptics-tcm` / `touchscreen=1` | Working — Synaptics S3910P over QUPv3 wrapper 4 SE0 SPI (GPI DMA) |
| Physical Buttons | `buttons-pmic` / `buttons=1` | Working — PMK8850 PON Gen3 (Power + Vol-) & TLMM GPIO 101 (Vol+) |
| Brightness | `backlight { type = "soft"; }` / `backlight=0` | Software dimming placeholder (DSI DCS parameters documented in `board.dts`) |
| Sound, Camera, Wi-Fi, Haptics, Sensors, Battery | `sound=0 cam=0 wifi=0 haptic=0 sensors=0 battery=0` | Not enabled yet |

## Key Build Notes

1. **8-Core UEFI Loader (`loader.efi`)**:
   Xiaomi 17's Mu-Silicium `BootShim` loads the XNUP payload at `0xD0000000` (inside the reserved `0xC7800000–0xD7800000` region). Always pass `LOADER_CFLAGS` when building `loader.efi`:
   ```bash
   LOADER_CFLAGS="-DPAYLOAD_BASE=0xD0000000ULL" IDENTITY=/path/to/DeviceTree.bin arch/arm64/boot/build.sh
   ```
2. **Pack USB Boot Image (`pudding-usb.img`)**:
   ```bash
   python3 arch/arm64/boot/mkpayload.py --usb -o pudding-usb.payload loader.efi=arch/arm64/boot/loader.efi
   python3 arch/arm64/boot/mkboot.py --board pudding -p pudding-usb.payload -o pudding-usb.img
   ```
3. **Pack Kernel + Root Payload**:
   ```bash
   python3 arch/arm64/boot/mkpayload.py \
     --cmdline "launchd_unsecure_cache=1 small_cores_after=0 cpus=8 fb_hz=120 scmi_perf=2 ddr=2 gpu=1 metal=1 metal_profile=1 metal_procs=backboardd vm_compression_limit=65536 wifi=0 cpufreq=0 adsp=0 sound=0 cam=0 haptic=0 sensors=0 backlight=0 battery=0 buttons=1 touchscreen=1" \
     -o pudding-darwin27.payload \
     kernel=mach.development.bcm2837 \
     ramdisk=root26-darwin.apfs
   ```
4. **RAM-Only Boot Sequence**:
   ```bash
   fastboot boot pudding-usb.img
   # Wait for xnuloader fastboot device, upload 4 GB system image via oem ramdisk / oem ramdisk append, then:
   fastboot -s xnuloader stage pudding-darwin27.payload
   fastboot -s xnuloader oem run
   ```

## What Is Not Included in This Repository

No proprietary binaries are committed here. Reproducing a boot requires files extracted from your own Xiaomi 17 and Apple IPSW:
- `firmware/pudding/uefi/{BootShim.bin,SILICIUM_UEFI.fd,device-tree.dtb}` (Mu-Silicium UEFI build for `pudding`)
- Adreno 840v2 firmware (`gen80400_sqe.fw`, `gen80400_gmu.bin`, `gen80400_zap.*`) from `/vendor/firmware`
- Apple Darwin 27.2 (`iPhone12,1_27.2_24B119`) system image & `DeviceTree.bin`
