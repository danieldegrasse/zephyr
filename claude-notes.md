<!--
SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
SPDX-License-Identifier: Apache-2.0
-->

# SDHC standard core: notes on the core and the driver conversions

Working notes for the `sdhc-standard-core` branch. They record what was built, what each
driver conversion found, and what is still open. This file is not meant for upstream: drop
its commit before submitting.

## Status

- Branch `sdhc-standard-core`, on top of `main` at b8fd8b90e22.
- Everything was built only. Nothing was run on hardware and the documentation was not built.
- The commits carry `Assisted-by` and no `Signed-off-by`. Add yours with
  `git rebase --signoff main`. The hashes below change when you do.
- All added names use the `sdhc_standard_` prefix. No `sdhci_standard` name remains in the
  history.

| Commit | Subject |
|---|---|
| f166e37a880 | drivers: sdhc: standard core: implement the SDHC driver API |
| 31a4e1f098c | drivers: sdhc: standard core: only use the direct map if available |
| fd663560182 | drivers: sdhc: bcm2712: use the standard core sequences |
| aa359dde031 | drivers: sdhc: imx_usdhc: use the standard core for standard registers |
| c4c2803bbc9 | drivers: sdhc: mchp_g1: use the standard host core |
| 4dab8f7bbc1 | drivers: sdhc: intel_emmc_host: use the standard host core |
| 86d92550136 | drivers: sdhc: sam_sdmmc: use the standard host core |
| 8d9ec5793be | drivers: sdhc: max32: use the standard host core |
| cbface738f3 | drivers: sdhc: cdns: use the standard host core |
| 492da7af60c | drivers: sdhc: bflb: use the standard host core |
| 2fa5f6dd466 | drivers: sdhc: ambiq: use the standard host core instead of the HAL |
| 7628c714bb2 | drivers: sdhc: infineon: use the standard host core |
| 3ac8d900c89 | drivers: sdhc: ti_am654: use the standard core |
| f4a64fc60b4 | drivers: sdhc: xlnx: use the standard host core |
| 32a7d008fe7 | doc: migration-guide: 4.6: note the SDHC standard core conversions |

Each driver commit message lists every behaviour change of that driver. The sections below
only repeat the ones that matter most.

## The standard core

`drivers/sdhc/sdhc_standard_core.c` and `.h` implement the whole SDHC driver API against the
SD Host Controller Standard Specification Version 7.00, with the controller in Version 3.00
compatible mode (Host Version 4 Enable clear). There is no compatible: a host driver points
its API structure at the `sdhc_standard_*` functions or wraps them.

### How a driver uses it

1. Put `struct sdhc_standard_host_common_config` first in the config structure and
   `struct sdhc_standard_host_common_data` first in the data structure.
2. Initialize the config with `SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT(n, ops)`. Use
   `SDHC_STANDARD_COMMON_CONFIG_DT_INST_INIT_REG(n, ops, addr, size)` when the standard
   register set is not the first `reg` block of the node (cdns at `reg_base + 0x200`,
   infineon at `+0x1000`, ti_am654 with its named `host` region).
3. Before init, set the driver-owned data fields that apply:
   - `base_clock_hz`: when the Capabilities register has no usable base clock.
   - `timeout_clock_hz`: when the capability timeout clock is wrong.
   - `programmable_clock`: prefer the Programmable Clock Mode if the controller has a clock
     multiplier.
   - `adma2_table`, `adma2_table_size`: memory for the ADMA2 descriptor table. Without it
     all data goes through the Buffer Data Port.
   - `polling`: no interrupt is connected; the wait loop calls the ISR.
4. Call `sdhc_standard_host_init()` (maps the registers, reads devicetree properties and
   capabilities), then `sdhc_standard_init()` (Software Reset For All, capabilities, DMA
   mode, interrupt enables). Override host properties after `sdhc_standard_init()`.
5. Connect the interrupt to `sdhc_standard_isr()`.
6. Select `SDHC_STANDARD_CORE`, and `SDHC_STANDARD_CORE_IO_ACCESSORS` if the driver needs
   its own register accessors. An accessor left `NULL` falls back to the default.

### Functions

- Register access: `sdhc_standard_read8/16/32/64`, `sdhc_standard_write8/16/32/64`.
- Sequences, usable on their own: `sdhc_standard_sw_reset`, `_wait_inhibit`,
  `_base_clock_get`, `_clock_params_get`, `_internal_clock_setup`, `_sd_clock_supply`,
  `_sd_clock_stop`, `_clock_set`, `_power_on`, `_power_off`, `_bus_width_set`,
  `_data_timeout_set`, `_signal_voltage_set`, `_timing_set`, `_driver_type_set`,
  `_is_abort`, `_command_flags`, `_response_read`, `_buffer_read`, `_buffer_write`,
  `_transfer`, `_error_recovery`.
- Driver API: `sdhc_standard_init`, `_isr`, `_reset`, `_request`, `_set_io`,
  `_get_card_present`, `_execute_tuning`, `_card_busy`, `_get_host_props`,
  `_enable_interrupt`, `_disable_interrupt`.

### Design decisions worth remembering

- **Register width.** The default 8-bit and 16-bit accessors do a 32-bit read-modify-write
  of the word that holds the register. The interrupt status, status enable and signal
  enable registers are therefore accessed as 32-bit words at 0x30, 0x34 and 0x38: a 16-bit
  write through the default accessor would clear the write-1-to-clear bits of the other
  half.
- **Block Size/Block Count and Transfer Mode/Command** are each written as one 32-bit word.
  Two drivers rely on this to hook the command issue through a `write32` accessor (ambiq
  DAXI flush, ti_am654 Auto CMD23).
- **Data path.** ADMA2 with 8-byte or 12-byte descriptor lines of up to 64 KiB, when a
  table is provided, the buffer is 4-byte aligned, and reads cover whole cache lines.
  Otherwise the Buffer Data Port, from thread context. There is no SDMA.
- **Stop command.** CMD18 and CMD25 always use Auto CMD12. There is no Auto CMD23.
- **Block count** is 16 bits: at most 65535 blocks per request.
- **Clock.** Divided Clock Mode by default, 10-bit divisor on Version 3.00 controllers and
  power-of-two 8-bit divisor on older ones. The version register is read on demand in
  `sdhc_standard_clock_params_get()`, not cached.
- **Card interrupt.** The ISR masks the card interrupt in the status enable register when
  it reports it. `sdhc_standard_enable_interrupt()` rearms it.
- **`set_io`** applies only the members that changed, and ignores members that are zero.
- **`reset`** resets the CMD and DAT circuits and keeps the I/O settings. Software Reset
  For All only runs in `sdhc_standard_init()`.

### Deviations from the specification

- Error recovery sends the abort command only after a failed data transaction and accepts
  a missing response to it. The specification checks the card state with CMD13, which
  needs the RCA that the SDHC API does not provide.
- Error recovery checks only DAT[0] in 1-bit mode, and skips DAT[1] in wider modes, where
  an SDIO card drives it low to signal its interrupt.
- HS200 selects SDR104 and DDR52 selects DDR50 in UHS Mode Select. HS400, enhanced strobe
  and the open-drain bus mode are rejected.
- `get_host_props` reports 1.8 V support of a controller that also supports 3.3 V or 3.0 V
  only with a bus speed mode that signals at 1.8 V. The SD stack reads `vol_180_support`
  as support for the signal voltage switch, while the capability describes the VDD1
  supply. A 1.8 V-only controller keeps the flag, which the MMC stack needs for the OCR.

### Core fixes that the conversions found

| Problem | Fix |
|---|---|
| `SDHC_STANDARD_MMIO_ROM_INIT(addr, size)` did not compile: the parameter names replaced the `.addr` and `.size` designators | Parameters renamed to `_addr`, `_size` |
| The SD stack requested a 1.8 V switch on controllers that report 1.8 V VDD1 but no UHS mode (mchp_g1) | The `get_host_props` rule above |
| With 32-bit ADMA2 the descriptor table address was not checked against 4 GiB (cdns, arm64) | The transfer falls back to the Buffer Data Port |
| Error recovery reported a non-recoverable error when DAT[1] was low because of a pending SDIO interrupt (infineon) | DAT[1] is skipped |
| `sdhc_standard_host_init()` requested `K_MEM_DIRECT_MAP` unconditionally, which asserts on MMU targets without `KERNEL_DIRECT_MAP` (sam, intel, zynq, cdns, ti) | Separate commit: the flag is only requested when the kernel provides the direct map |

## Driver notes

"Direct" means the API member is the core function itself. Register-width risk means the
old driver or HAL used native 8-bit and 16-bit accesses, and whether the IP tolerates the
32-bit read-modify-write of the core is untested. If it does not, the fix is to select
`SDHC_STANDARD_CORE_IO_ACCESSORS` and provide native-width accessors.

### bcm2712 (`brcm,bcm2712-sdhci`)

- Direct: `reset`, `disable_interrupt`, `card_busy`, `get_host_props`.
- Wrappers:
  - `set_io`: vmmc and vqmmc regulators around the core. The I/O supply changes with the SD
    clock stopped. A timing change goes through the core with clock 0, then the driver
    writes the BCM2712 values: High Speed Enable for SDR25/50/104, UHS = SDR25 for 3.3 V
    high speed.
  - `request`: re-tuning check, then a bounce-buffer copy around `sdhc_standard_request()`.
  - `execute_tuning`: core tuning plus the Re-Tuning Mode 1 timer.
  - `enable_interrupt`: rejects insertion and removal (card detect is a GPIO).
- Private: `get_card_present` (GPIO or non-removable), the vendor CFG block, capability
  trimming.
- Kept because the specification requires it and the core lacks it: re-tuning (Mode 1
  timer, Re-Tuning Request bit) and the 4 MiB data limit in Re-Tuning Modes 1 and 2.
- Dropped as driver policy: the `failed` latch that required `sdhc_hw_reset()`, the
  CMD13/selected-RCA recovery, Auto CMD23 in SDR104, tuning before the first data transfer,
  retune on CRC error, the `map` callback, `CONFIG_SDHC_BCM2712_DMA_64BIT`.
- ADMA2 is limited to the bounce buffer: the driver gives the core a table size of 0 except
  around bounced requests. This relies on the core reading `adma2_table_size` per transfer.
- Not verified: whether the timeout clock capability is right and whether VDD1 Power On
  reads back set on real hardware. The UHS path is compiled but no board enables it
  (`rpi_5` has `no-1-8-v`).
- The driver is new in this release cycle, so the migration guide does not mention it.

### imx_usdhc (`nxp,imx-usdhc`)

Only partly converted. The uSDHC is not a standard register set, and the driver now holds a
comment block with the full register comparison plus `BUILD_ASSERT`s on what it relies on.

- Direct: `card_busy`, `get_host_props`.
- Core sequences inside the driver's own functions: `sdhc_standard_bus_width_set()` in
  `set_io`, `sdhc_standard_sw_reset()` in `reset` and in the error recovery,
  `sdhc_standard_get_card_present()` for the USDHC_CD and DAT3 detection. Interrupt enables,
  Present State, ADMA Error Status and the tuning status bits use the core accessors.
- New accessors (`read8`, `write8`, `read32`, `write32`) translate the fields that are not
  at their standard place: DAT and CMD line levels in PRES_STATE, the data transfer width in
  PROT_CTRL, the DMA error bit (28) against ADMA Error (25).
- Still on the MCUX HAL: `request`, the ISR, `execute_tuning`, and clock, power, voltage and
  timing in `set_io`. Reasons:
  - The Transfer Mode bits are in MIX_CTRL, with DDR enable where Auto CMD23 Enable should
    be.
  - Buffer Read/Write Ready follow the WTMK_LVL watermarks, not the block size.
  - There is no Clock Control, Power Control or Host Control 2 register.
  - An ADMA2 line is limited to 65532 bytes; the core uses the 64 KiB zero-length encoding.
  - Scatter-gather transfers exist only in the HAL. `NXP_WIFI_TX_RX_ZERO_COPY` selects them
    and `samples/net/wifi/shell/nxp/iw610.conf` enables them.
  - The HAL interrupt handler owns the transfer state and acknowledges every interrupt, so
    it cannot coexist with `sdhc_standard_isr()`.
- Behaviour changes: busy is DAT0 low (was DAT[3:0] all low); the card interrupt status is
  masked while the bus width changes; a software reset is polled for up to 100 ms.
- Not verified: no arm64 build (`imx93_evk` a55 has no `sdhc0` alias).

### mchp_g1 (`microchip,sdhc-g1`)

- Direct: every API member the driver has (`reset`, `request`, `set_io`,
  `get_card_present`, `card_busy`, `get_host_props`, `enable_interrupt`,
  `disable_interrupt`). The driver is about 170 lines.
- Kept: the bus, generic and slow generic clocks and pinctrl; a 60 MHz base clock when the
  Capabilities register has none (half of an assumed 120 MHz generic clock);
  `programmable_clock`; an 8-line ADMA2 table.
- IP limitation kept: SDCLK Frequency Select must not be zero while High Speed Enable is
  set. The driver limits `f_max` to half of the divider input clock.
- Old driver problems that the conversion removes:
  - Error interrupts were recorded but the request returned 0.
  - The clock divisor was rounded down: a 25 MHz request gave 30 MHz from a 120 MHz source.
  - Software reset and the internal clock were waited for 1 ms, with only a warning.
- 4-bit bus width is advertised only with `bus-width = <4>` in devicetree, and `set_io` now
  rejects it otherwise.
- Register-width risk.

### intel_emmc_host (`intel,emmc-host`)

- Direct: `reset`, `request`, `get_card_present`, `card_busy`, `get_host_props`,
  `enable_interrupt`, `disable_interrupt`.
- Wrappers:
  - `set_io` for HS400. The controller selects it with UHS Mode Select 101b, which the
    specification reserves. The wrapper has the core apply the other settings with the SD
    clock stopped, writes the mode, and has the core supply the clock. It tracks HS400
    itself because the core does not.
  - `execute_tuning` calls the core when `INTEL_EMMC_HOST_TUNING` is enabled and ignores the
    request otherwise, as before.
- PCI(e): a PCI(e) node has no `reg`, so BAR0 is mapped into the `sdhc_base` slot of the
  core at init. Other nodes use `sdhc_standard_host_init()`.
- `INTEL_EMMC_HOST_INTR=n` selects polling. `INTEL_EMMC_HOST_DMA` provides an ADMA2 table of
  `INTEL_EMMC_HOST_ADMA_DESC_SIZE` lines.
- Removed: `INTEL_EMMC_HOST_ADMA`, `INTEL_EMMC_HOST_AUTO_STOP`, `INTEL_EMMC_HOST_BLOCK_GAP`,
  the header `intel_emmc_host.h`. No in-tree users.
- Old driver problems that the conversion removes:
  - Neither bus width bit of Host Control 1 was ever set.
  - HS200 selected the HS400 UHS value.
  - The data timeout in milliseconds was written to the Data Timeout Counter as is.
  - ADMA2 used one descriptor line per block and marked all but the last as a link.
  - Tuning never sent a tuning command.
  - `reset` failed with -ENODEV without a card, and so did init.
- Kept as before: 4-bit and 8-bit bus widths are reported regardless of `bus-width` and the
  Capabilities register.
- Open decision: `INTEL_EMMC_HOST_TUNING` still defaults to off, so HS200 runs untuned
  unless it is enabled.

### sam_sdmmc (`microchip,sama7g5-sdmmc`)

- Direct: `reset`, `request`, `execute_tuning`, `card_busy`, `get_host_props`,
  `enable_interrupt`, `disable_interrupt`. Tuning and the interrupt callbacks are new.
- Wrappers:
  - `set_io` drives the vendor MC1R register (0x204): RSTN around bus power
    (`rstn-power-en`) and the open-drain mode of the CMD line.
  - `get_card_present` returns 1 for `non-removable`, otherwise waits up to 100 ms for Card
    State Stable (the CD signal is debounced) and calls the core.
- A `write8` accessor gates SDCLK around every software reset, which the controller
  requires. Other 8-bit writes go out at native width.
- Init sets the base clock to GCLK / 2, `programmable_clock`, a 64-line ADMA2 table, and
  Force Card Detect for a non-removable card.
- Old driver problems that the conversion removes: CMD53 writes were issued as reads, R5b
  did not expect a busy response, and without the `auto-cmd12`/`auto-cmd23` properties no
  stop command was sent.
- HS400 is no longer advertised, since the core rejects it and the MMC stack would fail
  init. `mmc-hs400-1_8v` still enables HS200.
- There is no fallback to the Divided Clock Mode when the programmable divisor overflows.
  That only matters below 195 kHz with the 200 MHz GCLK.
- `auto-cmd12` and `auto-cmd23` are now ignored. The binding descriptions say so, but
  `sama7g54_ek.dts` still sets them. Deprecating them properly is a follow-up.
- Not verified: 32-bit read-modify-write of 16-bit registers and the combined 32-bit writes
  at 0x04 and 0x0C; the capability timeout clock; standard tuning on this controller.

### max32 (`adi,max32-sdhc`)

- Direct: all nine API members. The MSDK HAL (`MXC_SDHC_*`) and `wrap_max32_sdhc.h` are no
  longer used.
- HAL trace: the register block is the standard layout at offset 0, checked against
  `sdhc_regs.h`, the SVD and the MAX32665/MAX32666 user guide. With
  `MSDK_NO_GPIO_CLK_INIT=1`, which hal_adi sets for Zephyr, `MXC_SDHC_Init()` touches neither
  the GCR nor the pins.
- The devicetree interrupt (66), unused before, is connected to `sdhc_standard_isr()`.
- Kept in init: pinctrl, clock control, `base_clock_hz = IPO / 2` (the capability base clock
  is 0), `f_min`/`f_max` derived from it, a 16-line ADMA2 table, and the 5 ms post-init
  delay with its "found empirically" comment.
- 3.0 V and 1.8 V stay unadvertised although the register reports them: the card supply is
  fixed at 3.3 V and the pin voltage comes from pinctrl. The core's 1.8 V rule does not
  cover this, because the controller also reports SDR50/SDR104/DDR50.
- Old driver problems that the conversion removes: only the opcodes of a table were
  accepted; R2 responses needed a CMD9 fixup and the CID was wrong; the HAL did not service
  the SDMA boundary interrupt; requests polled forever.
- Not verified:
  - Register-width risk.
  - ADMA2 and PIO were never used by the HAL on this controller.
  - Card detect with the internal clock stopped: the HAL always had it running.
  - Why the 5 ms delay is needed. The agent's guess is card-detect debounce.
  - `GCR_PCLK_DIV.sdhcfrq` (divide by 4) is still not handled; the todo is kept.
- Only max32666 has this node and no board sets `bus-width`, so operation stays 1-bit.

### cdns (`cdns,sdhc`)

- Direct: `request`, `set_io`, `get_host_props`, `get_card_present`, `reset`, `card_busy`,
  `enable_interrupt`, `disable_interrupt`. No wrappers. `execute_tuning` stays `NULL`
  because no mode that needs tuning is advertised.
- The SRS registers are the standard set at `reg_base + 0x200`. The HRS registers in front
  of it are mapped separately with `device_map()`.
- `polling = true`: the node and the binding have no interrupt. Base clock and timeout
  clock are both sdmclk. The ADMA2 table has `CONFIG_CDNS_DESC_COUNT` 12-byte lines.
- Vendor code kept in `sdhc_cdns_ll.c`: clock and reset controller handling, combo PHY
  programming through HRS04/05, the HRS07/09/10/16 setup. It now takes addresses as
  arguments and has no file-static state.
- Old driver problems found:
  - The vendor reset never worked. It passed `BIT(0)` as a bit index to `sys_set_bit()` and
    `sys_clear_bit()`, so HRS00.SWR was never set and HRS09.PHY_SW_RESET never cleared. Both
    writes were dropped rather than made effective. ATF does issue HRS00.SWR, so this is a
    decision to revisit.
  - The divider `(clk_rate / 2000) / clk` evaluated to 0: the SD clock was the undivided
    200 MHz base clock.
  - The HRS09 writes of the clock change only rewrote the init values.
  - The `combo_phy` region was mapped but never accessed; only its low 16 bits are used as
    the PHY port address.
  - `return -ret` in the PHY gate/loopback error path, fixed to `return ret`.
  - `k_panic()` when Command Inhibit did not clear.
- Host properties: `f_min` 400 kHz, `f_max` 25 MHz and forced 3.3 V as before. HS, SDR50,
  SDR104 and DDR50 are hidden because the PHY values are for default speed only. 4-bit
  support comes from `bus-width`, which the Agilex5 dtsi lacks, so the bus stays 1-bit.
- Not verified: the clock-controller path (no `clock-frequency` in devicetree) was not
  built. Assumed: the version register at SRS 0xFE is valid, the PHY and HRS settings
  survive Software Reset For All, Card State Stable is implemented.

### bflb (`bflb,sdhc`)

- Direct: `reset`, `execute_tuning`, `card_busy`, `get_host_props`, `enable_interrupt`,
  `disable_interrupt`.
- Wrappers:
  - `request`: 80 vendor pad clocks before CMD0, then the core.
  - `set_io`: programs the GLB divider that feeds the controller and sets `base_clock_hz`
    to its output. When the divider changes, a first core call with clock 0 stops the SD
    clock.
- Private: `get_card_present` returns 1 (no card detect pin; Card Inserted stays 0).
- Accessors: all eight, built on 16-bit bus accesses, because `sdh_reg.h` models the block
  as 16-bit registers. An 8-bit write modifies its 16-bit register. A 32-bit access is
  split low half first, so Transfer Mode is written before Command.
- Behaviour changes to check on hardware:
  - Below 12 MHz the SDHCI divider is used with GLB divisor 8, so identification runs at
    400 kHz. It ran at 12 MHz before.
  - Software Reset For All now runs at init, and PLL Enable, a reserved bit here, is
    written.
  - Timeout Control is computed instead of the reserved value 0xF.
  - PIO waits for the Buffer Ready interrupts instead of polling Present State.
  - `SDHC_BUFFER_ALIGNMENT` defaults to the cache line size under `SDHC_BFLB_DMA`.
- Not verified:
  - The HAL only has register headers, so SDK behaviour is known from the old driver's
    comments only.
  - `sdh_reg.h` shows TX_RDY and BUFFER_WR_EN reset to 1, so PIO writes are the least
    certain path. They occur only without DMA or above 1 MiB.
  - The SCR read at card init now goes through PIO.
  - The capability timeout clock of 0 comes from header reset values.
  - From the agent's memory only: the vendor registers at 0x100 resemble the Marvell PXAv3
    SDHCI, for which Linux applies a multiple-of-4 ADMA length quirk. It would matter only
    for odd-length SDIO writes.
  - The unbounded wait in the pad-clock routine is kept as it was.

### ambiq (`ambiq,sdio`)

- The Ambiq HAL SDHC, card host and card layers are no longer used and
  `AMBIQ_HAL_USE_SDIO` is not selected.
- HAL trace: `SDIO_Type` is the standard Version 3.00 layout at offset 0. Every
  `am_hal_sdhc_*` and `am_hal_card_*` call was a standard sequence, except power and clock
  gating, the tap delays and the Apollo4 DAXI workaround.
- Direct: `get_host_props`. The other members are thin wrappers that hold a device runtime
  PM reference around the core function.
- Private: `execute_tuning` writes the fixed devicetree tap delays to MCUCTRL, as before.
- Vendor code kept:
  - The power domain, the HFRC request (Apollo5) and the MCUCTRL clock gates.
  - Suspend and resume save and restore the same five register words the HAL saved,
    restored with core sequences.
  - On Apollo4, a `write32` accessor flushes the DAXI before each command and the driver
    invalidates it after data.
  - The capabilities the old driver hard-coded.
- Removed: `CONFIG_AMBIQ_SDIO_ASYNC`, `CONFIG_SDHC_AMBIQ_HANDLE_CACHE`. No in-tree users.
- Old driver problem that the conversion removes: `request()` returned the result of
  `pm_device_runtime_put_async()` instead of the command error.
- Highest hardware risk: signal voltage and timing.
  - The HAL wrote the signal voltage to SD Bus Voltage Select. The core sets 1.8V Signaling
    Enable instead.
  - The old driver selected SDR50 for every timing but DDR52 and never set High Speed
    Enable. The core follows the timing.
  - The board tap delays may depend on the old settings. There is no HAL evidence either
    way.
- Other changes: the SD clock keeps running between commands (the HAL gated it per
  command); 10-bit divider, so 400 kHz instead of 375 kHz; bus power follows `power_mode`.
- Not verified: the actual Capabilities register contents (base clock assumed 96 MHz as the
  HAL derives it, the ADMA2 bit, the voltages), whether 1.8V Signaling Enable sticks, and
  suspend/resume.

### infineon (`infineon,sdhc-sdio`)

- The PDL SD host driver (`Cy_SD_Host_*`) is no longer used and `USE_INFINEON_SDIO` is not
  selected. Only SysClk and clock-tree calls remain.
- The MXSDHC block is a Synopsys controller behind a wrapper register. The standard set
  starts at +0x1000.
- Direct: `reset`, `card_busy`, `get_host_props`.
- Wrappers:
  - `request`: core request, then unmasks the card interrupt after data transfers, because
    WHD enables it only once and the core masks it when it reports it.
  - `set_io`: refreshes base and timeout clock from the clock tree, calls the core, then
    programs the `GP_OUT` card clock delays with the SD clock stopped.
  - `enable_interrupt`, `disable_interrupt`: SDIO only, as before.
- Private: `get_card_present` (cd-gpio with the old inverted sense, otherwise 1);
  `execute_tuning` is a stub because the PDL lists tuning as unsupported.
- Vendor init steps: `WRAP_CTL` enable, `GP_OUT` output enables, stopping the clocks before
  Software Reset For All, starting the internal clock after it, the Edge peripheral clock.
- On the CM55 the controller reaches the DTCM at a remapped address. The driver forces PIO
  for such buffers by setting `adma2_table_size` to 0 under its own mutex.
- The timeout clock is the source clock / 100, taken from the Infineon HAL. That this
  scaling also holds on Edge parts is an assumption.
- Behaviour changes to check on hardware:
  - Version 3.00 mode; the PDL set Host Version 4 Enable.
  - The 50x CMD53 retry is gone. The documented KSO timeout is a CMD52 write, which was
    never retried.
  - High speed no longer sets UHS = SDR25.
  - The 200 ms delay after CMD11 and the 35 ms init delay are gone.
  - Block size is limited to 512 bytes (capability reset value 0x276C6481 in the SVD).
  - SDR104, DDR50 and 8-bit are hidden although the register reports them.
- Not verified:
  - Wi-Fi applications (WHD over SDIO) could not be built: the firmware blobs are missing.
    By grep, WHD uses no `cyhal_sdio` or `Cy_SD_Host` symbols under `WHD_ZEPHYR`.
  - M33 and TF-M variants were not built.
  - Register-width risk.
  - That CMD and DAT line resets need the internal clock is inferred from the PDL.

### ti_am654 (`ti,am654-sdhci`)

- Direct: `request`, `reset`, `get_card_present`, `card_busy`, `get_host_props`,
  `enable_interrupt`, `disable_interrupt`.
- Wrapper `set_io`:
  - vmmc and vqmmc regulators.
  - DLL disable before the clock change; tap delay, delay chain and DLL setup after it.
  - High Speed Enable is the opposite of what the core selects on this controller: clear
    in high speed, set in UHS, DDR52, HS200 and HS400.
  - HS400: the core is asked for HS200, then the driver writes UHS mode 5.
  - Power-on is retried for up to 1.5 s while VDD1 Power On does not read back. The
    controller ignores the bit until its card detect debounce timer expires; Linux has the
    same workaround. The old driver did not check the bit. `set_io(POWER_ON)` therefore
    returns -EIO after 1.5 s without a card.
- Private `execute_tuning`: the ITAP software sweep stays. It sends the block with
  `sdhc_standard_transfer()` and calls `sdhc_standard_reset()` on a failed tap, because the
  recovery in `sdhc_standard_request()` would send CMD12 to a card in the transfer state.
- A `write32` accessor swaps Auto CMD12 for Auto CMD23 in SDR104, as the old driver did and
  as section 1.11 of the specification requires. It becomes a no-op if the core gains Auto
  CMD23.
- The `subsys` region (PHY, DLL, tap delays) is mapped with `device_map()`. The agent had
  used `#undef DEV_CFG`/`DEV_DATA` to keep it a named MMIO region; that was removed during
  integration.
- Removed: `SDHC_TI_AM654_ENABLE_AUTO_STOP`, the cache line bounce buffers.
- Behaviour changes to check on hardware:
  - Version 3.00 mode instead of Version 4. Linux does not enable Version 4 here either.
  - PLL Enable is now also set on the embedded variant.
  - The embedded variant now sets 1.8V Signaling Enable with a read-back check.
  - The Programmable Clock Mode multiplies by the Clock Multiplier plus one, as specified.
    The old driver multiplied by the Clock Multiplier.
  - `CONFIG_SDHC_BUFFER_ALIGNMENT` stays 1, so many reads will use PIO.
- Not verified: the capability values on silicon (clock multiplier, 64-bit addressing,
  timeout clock), and whether the old "controller is reset on power cycle" note (commit
  7059dd2de7a) covers more than SD Clock Enable.
- Left alone: `IRQ_CONNECT` uses `DT_INST_IRQ(0, flags)` for every instance, a pre-existing
  bug.

### xlnx (`xlnx,versal-8.9a`, `arasan,sdhci-8.9a`)

- Direct: `request`, `reset`, `execute_tuning`, `card_busy`, `get_host_props`,
  `enable_interrupt`, `disable_interrupt` (the last two are new). A node without an
  interrupt polls.
- Wrappers:
  - `get_card_present` returns 1 for `broken-cd`.
  - `set_io` calls the core twice when timing, clock or power-off changes: first with
    clock 0, then with the clock. In between, with the SD clock stopped, it programs the
    tap delays, the vendor HS400 UHS mode 5 (the core is given HS200) and the DLL. It
    enables the DLL after the second call. On power-off it sets the eMMC hardware reset
    bit.
- Zynq-7000: the controller reports Version 2.00, whose divider only takes power-of-two
  divisors up to 256. That cannot reach 400 kHz from the 200 MHz devicetree clock. The old
  driver wrote any 8-bit divisor. A `read16` accessor, for the `arasan,sdhci-8.9a`
  compatible only, reports Version 3.00 so the core calculates the same divisors. The
  Version 2.00 claim is from the agent's recollection of UG585 and xsdps and was not
  checked; if it is wrong the accessor has no effect.
- Removed: `struct reg_base`, the standard register definitions in `xlnx_sdhc.h`, the read
  bounce buffer.
- Old driver problems that the conversion removes: 4-bit support was derived from the 8-bit
  capability bit; R6 used the busy response type; CMD8 and CMD55 were rejected on embedded
  slots.
- The log level symbol is now `SDHC_LOG_LEVEL`, so the driver builds without the SD stack.
  The Zynq comment in `tests/drivers/sdhc/tests.yaml` about needing `CONFIG_SDMMC_STACK` is
  stale.
- Left alone: the maximum currents are still the raw register bytes. The unit is 4 mA, so
  they are under-reported as before.
- Register-width risk: the old driver and Linux use native widths on the Arasan IP.

## Core gaps and follow-up candidates

Reported by the conversions and not addressed. Each lists who works around it today.

| Gap | Workaround today |
|---|---|
| No Auto CMD23, which the specification requires in SDR104 | ti_am654 `write32` hook; bcm2712, sam, ambiq, cdns moved to Auto CMD12 |
| No HS400 or enhanced strobe | intel, xlnx, ti_am654 wrap `set_io`; sam stops advertising HS400 |
| No hook in `set_io` between stopping and supplying the SD clock | Two-pass `set_io` in bflb, xlnx, bcm2712, intel |
| No re-tuning (timer, Re-Tuning Request) | bcm2712 keeps its own |
| No per-request way to force PIO, no DMA address translation hook | bcm2712 and infineon set `adma2_table_size` to 0 |
| No scatter-gather | Blocks imx_usdhc `request` |
| No ADMA2 line length quirk | imx_usdhc (65532 bytes); possibly bflb |
| No override of the divider mode | xlnx Version 3.00 `read16` hack; sam has no Divided Clock fallback |
| No public host lock for wrappers that compose sequences | bcm2712 and infineon add their own mutex |
| Card interrupt is one-shot | infineon rearms after data transfers |
| No runtime PM or register save/restore | ambiq wrappers and driver-side retention |
| No hook around `sdhc_standard_sw_reset()` | sam `write8` accessor |
| `sdhc_standard_power_on()` cannot tolerate a delayed power-on | ti_am654 retry loop |
| The cached I/O settings are internal and only set by `sdhc_standard_set_io()` | A driver with its own `set_io` cannot use core tuning (imx_usdhc); the cache is not invalidated on a power cycle (ti_am654) |
| Maximum Current Capabilities register is not parsed | bflb, ti_am654, xlnx read it locally |
| ADMA2 selection in `sdhc_standard_init()` uses the raw capability bit | A driver cannot override `adma_2_support` first (ambiq) |
| `ops` in the common config is a non-const pointer | Ops tables cannot be `const` |
| The header defines generic `DEV_CFG`/`DEV_DATA` macros | Collided with ti_am654's own macros |
| Missing definitions: Re-Tuning Request and CMD line level of Present State, Card Detect Test Level | Local defines in bcm2712, imx_usdhc, ti_am654 |
| No devicetree restriction for 8-bit comparable to `bus_4_bit_support` | infineon clears the capability |
| `sdhc.yaml` defaults `min-bus-freq` and `max-bus-freq` to 400 kHz | Drivers override `f_min`/`f_max` |
| Reads that are not whole cache lines always use PIO (the 8-byte SCR, for example) | bflb raises `SDHC_BUFFER_ALIGNMENT` |

## Drivers not converted

These are not SD Host Controller Standard register sets, or are not host controller
drivers: `mcux_sdif`, `rcar_mmc`, `sam_hsmci`, `sdhc_ameba`, `sdhc_bcm2835_sdhost`,
`sdhc_esp32`, `sdhc_litex_litesdcard`, `sdhc_numaker`, `sdhc_renesas_ra`, `sdhc_spi`,
`sdhc_stm32`, the emulator.

## Verification

Build command, from the `zephyr` directory with the venv active:

```
west build -p -b <board> -d <dir> tests/drivers/sdhc
```

Built at the branch tip, with no compiler warnings:

| Driver | Boards |
|---|---|
| bcm2712 | `rpi_5`; also polling and PIO (see below) |
| imx_usdhc | `mimxrt1064_evk` (also `tests/subsys/sd/sdmmc`), `mimxrt700_evk/mimxrt798s/cm33_cpu0`, `frdm_mcxn947/mcxn947/cpu0` |
| mchp_g1 | `sam_e54_xpro`, `pic32cx_sg61_cult` |
| intel_emmc_host | `intel_adl_crb` |
| sam_sdmmc | `sama7g54_ek` |
| max32 | `max32666fthr/max32666/cpu0` (also `tests/subsys/sd/sdmmc`) |
| cdns | `intel_socfpga_agilex5_socdk` with the alias overlay |
| bflb | `bl618g0` (also `tests/subsys/sd/sdmmc`) |
| ambiq | `apollo510_evb`; `apollo4p_evb` with the alias overlay |
| infineon | `kit_pse84_eval/pse846gps2dbzc4a/m55`, `cy8cproto_062_4343w` |
| ti_am654 | `am62l_evm/am62l3/a53`, `am243x_evm/am2434/r5f0_0`, `sk_am62/am6254/a53` (`tests/subsys/sd/sdmmc`) |
| xlnx | `versalnet_rpu` with the alias overlay, `zybo/xc7z010` (also with `CONFIG_XLNX_SDHC_ADMA2=y`) |

Variants and overlays:

- Alias overlay, passed with `-- -DDTC_OVERLAY_FILE=<file>`. It only adds the `sdhc0`
  alias that the test needs: `sdhc0 = &sdmmc;` for Agilex5, `sdhc0 = &sdio0;` for
  `apollo4p_evb`, `sdhc0 = &sdhci0;` for `versalnet_rpu`.

  ```
  / {
  	aliases {
  		sdhc0 = &sdmmc;
  	};
  };
  ```

- bcm2712 polling and PIO: `-- -DEXTRA_DTC_OVERLAY_FILE=<file> -DCONFIG_SDHC_BCM2712_DMA=n`
  with an overlay that removes the interrupt:

  ```
  &sdio1 {
  	/delete-property/ interrupts;
  };
  ```

The two core commits were also built on their own (`rpi_5`, `mimxrt1064_evk`, and
`sam_e54_xpro` for the second), so the series bisects: every later commit only touches its
own driver.

Built by the conversion agents before the final integration edits, and not rebuilt since:
imx_usdhc on `mimxrt1170_evk`, `mimxrt595_evk`, `mimxrt1180_evk`, and with scatter-gather
and without DMA on `mimxrt1064_evk`; intel_emmc_host polling and DMA variants; `m1s_dock`
(BL808) for bflb.

Compliance: checkpatch, KconfigBasic, DevicetreeBindings and SphinxLint pass. Gitlint fails
only on the missing `Signed-off-by`.

## Before submitting

- Drop the commit that adds this file.
- Sign off: `git rebase --signoff main`.
- Decide whether this is one PR. It touches twelve drivers with different maintainers; the
  two core commits could go first.
- Hardware testing is needed for every converted driver. The register-width risk and the
  per-driver "not verified" items above are the places to start.
- Decisions left open: the cdns vendor reset (dropped, not fixed); `INTEL_EMMC_HOST_TUNING`
  default; deprecating `auto-cmd12`/`auto-cmd23` in the sama7g5 binding and board file; the
  stale Zynq comment in `tests/drivers/sdhc/tests.yaml`.
