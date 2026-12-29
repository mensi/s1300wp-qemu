# QEMU Fork for Realtek RTL930x (`S1300WP-8GT-2S+` / `ZX-SW82TS-L2P`)

This repository (`https://github.com/mensi/s1300wp-qemu`) is a fork of upstream
[QEMU](https://github.com/qemu/qemu) adding the **`rtl930x`** big-endian MIPS
machine model (`hw/mips/rtl930x.c`), built to develop and test mainline U-Boot
and XIP/SRAM SPL for the **Hasivo S1300WP-8GT-2S+ / Horaco ZX-SW82TS-L2P
(`Realtek RTL9302D`)** before flashing physical hardware.

Custom commits live directly on `master` so you can clone, build, and use this
fork right away while upstreaming work progresses.

Companion U-Boot fork:
[`mensi/s1300wp-uboot`](https://github.com/mensi/s1300wp-uboot).

For upstream QEMU documentation, see [`README.rst`](README.rst).

---

## Emulated Hardware Blocks (`-M rtl930x`)

| Block | Address / Details |
| :--- | :--- |
| **CPU** | MIPS 34Kc big-endian (`mips-softmmu`, 800 MHz CP0 Count) |
| **DRAM** | 256 MiB lowmem (`0x00000000`) + 256 MiB highmem (`0x20000000`) |
| **On-chip SRAM** | 64 KiB at `0x1f000000`, gated by `SRAMSAR0` (`0x18004000`) / `UMSAR0` (`0x18001300`) |
| **SPI-NOR Flash & XIP** | 32 MiB Macronix `MX25L25645G` (`0x14000000` MMIO, `0x1fc00000` 4 MiB XIP alias) + Realtek Otto SPI-F controller (`0x18001200`, 3B/4B PIO & MMIO) |
| **UART0** | `0x18002000` (supports both stock 32-bit `<< 24` and mainline 8-bit `reg-offset` accesses) |
| **Timers, WDT, PLL/DDR3** | Otto timers & `rtl9300_wdt` (`0x18003200`), PLL lock & DDR3 calibration status registers (`0x18001000`, `0x1b00e200`) |
| **GPIO & Hasivo MCU WDT** | Otto GPIO (`0x18003300`) + bit-banged I2C Hasivo STC8 management MCU (`0x6f`) with active 15-second hardware watchdog timer |
| **Switch Core & Networking** | `0x1b000000`: `MODEL_NAME_INFO` (`RTL9302D`), indirect SerDes registers (`0x03b0`), `PORT_ISO_CTRL` table (`0xb340`), SMI Clause-45 MDIO + dual quad-port `RTL8224` PHYs (bus 2 addrs `1..4` & `5..8`), and CPU-port 28 DMA NIC (`rtl930x-eth`) bridged to QEMU `-nic user,tftp=...` |

---

## Building

Host prerequisites (Debian/Ubuntu): `build-essential`, `meson`, `ninja-build`,
`pkg-config`, `python3-venv`, `libglib2.0-dev`, `libslirp-dev`.

```bash
mkdir -p build && cd build
../configure --target-list=mips-softmmu --without-default-features --enable-slirp --enable-tcg
ninja qemu-system-mips
```

---

## Usage

### 1. Cold-Boot a Stock 32 MiB SPI Flash Dump

```bash
./build/qemu-system-mips -M rtl930x -nographic -bios stock_32m_backup.bin
```

Boots unmodified stock `U-Boot 2011.12` from `0xbfc00000` through stock SPL,
DDR3/SPI init, and `BDINFO` environment load.

### 2. Cold-Boot Mainline U-Boot + XIP SPL with SLIRP TFTP

Embed `u-boot-with-spl.bin` from [`mensi/s1300wp-uboot`](https://github.com/mensi/s1300wp-uboot)
into a copy of your 32 MiB SPI flash dump (leaving `BDINFO` at `0x0e0000`,
`SYSINFO` at `0x0f0000`, and `firmware` at `0x300000` intact):

```bash
cp stock_32m_backup.bin test_flash.bin
dd if=/path/to/u-boot-with-spl.bin of=test_flash.bin conv=notrunc

./build/qemu-system-mips -M rtl930x -nographic \
  -bios test_flash.bin \
  -nic user,model=rtl930x-eth,tftp=/srv/tftp,net=192.168.1.0/24,host=192.168.1.111
```

At the `horaco=> ` prompt you can test:
- `mdio list` (enumerates all 8 `RTL8224` PHYs on `mdio-bus@2`)
- `tftpboot 0x84000000 <filename>` (downloads from `/srv/tftp` over emulated CPU-port 28 DMA)
- `sf probe; sf erase 0x0 0x10000; sf erase 0xf0000 0x10000` (verifies `LOADER` and `SYSINFO` write guards)
- Leaving the prompt idle for >15 s (verifies both `rtl9300_wdt` and the emulated Hasivo STC8 15 s I2C watchdog stay serviced)
- Letting the 3 s autoboot countdown expire (`bootcmd=boota` -> `bootm 0xb4300000`)

Press `Ctrl-A` then `X` to exit QEMU.
