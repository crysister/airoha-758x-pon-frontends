<!-- SPDX-License-Identifier: GPL-2.0-only -->
# airoha-pon-frontends

Clean-room, **zero-binary-asset** Linux kernel optical frontend drivers for
Airoha PON SoCs (`AN7581`, `AN7583`, `AN7552` on Linux 6.18+).

## Modules

- **`kmod-airoha-pon-frontend`** (`airoha-pon-frontend-core.ko`): Common
  provider registry, DT `optical-front-end` phandle lookup, burst-enable TX
  gate, cached hard-IRQ TX readiness, and SFF-8472 linear telemetry ABI.
- **`kmod-airoha-en7572`** (`airoha-en7572.ko`): Pure host C11 direct-CSR
  driver for the Airoha EN7572 companion BOSA LDD+LA (`I2C 0x50/0x51`).
  - **Zero Binary Firmware**: Keeps the internal MD32 MCU permanently disabled
    (`EN7572_MD32_ENABLE 0x3018 = 0`); no vendor MD32 PM/DM firmware images exist
    or are loaded.
  - **Direct Silicon Control**: Programs eye-shaping (`0x0100`, `0x0104`),
    Hardware Dual-Closed-Loop (`DCL: APC + ERC` at `0x0208..0x0304`) with
    Open-Loop fallback and `IAV`/`IMOD` safety limits, TIA/PGA RX gain
    (`0x0130`, `0x013c`), and hardware RX LOS/SD comparators (`0x0424`,
    `0x043c`) from the 512-byte board NVMEM `"calibration"` (`BOB` `A0`/`A2`,
    with automatic `A0 -> A2` fallback for 1270/1577 nm 10G-EPON).
  - **1 Hz Host Closed-Loop Manager**: Samples sigma-delta ADC accumulators
    (`0x039c..0x03c8`), tracks temperature-compensated `Vapd(T)` across the
    4-point factory `VOLT_0x00..0xC0` curve (`0x015c`), applies optional
    32-point `-40..+115 C` APC/ERC LUT deltas, and exposes read-only sysfs
    `csr_dump` for live board verification.
- **`kmod-airoha-paged-bosa`** (`airoha-paged-bosa.ko`): Paged I2C BOSA driver
  for Semtech `GN28L95` and Macom/UX `UX3363`.