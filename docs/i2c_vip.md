# I2C VIP (`VIP/i2c`)

UVM VIP for the I2C bus, written against NXP UM10204 Rev 7.0. Roles:

- **master** (`VIP_MASTER`): START, repeated START, 7- and 10-bit addresses, writes, reads with ACK / NACK, STOP; bus-busy
  handling, clock synchronisation, arbitration, clock stretching, bus clear, high-speed mode, error injection.
- **slave** (`VIP_SLAVE`): pointer + memory model, address and data NACK control, clock stretching, general call, Device ID,
  configurable SDA hold time.
- **monitor** (`VIP_MONITOR`): decodes every message and checks the format and the timing.

The speed modes are standard (100 kHz), fast (400 kHz), fast-mode plus (1 MHz) and high-speed (3.4 MHz with 100 pF, 1.7 MHz
with 400 pF).

SMBus and PMBus are a separate package on top of this one: [smbus_vip.md](smbus_vip.md).

## Files

`src/vip_i2c_if.sv`, `src/i2c_pkg.sv`, and `i2c_cfg / item / sequencer / master_driver / slave_driver / monitor / coverage /
scoreboard / target_checker / agent / env / seq_lib .svh`. Self-tests: `tb/i2c_tb_top.sv` (VIP masters, VIP slaves and a
pin-level driver), `tb/i2c_dut_tb_top.sv` (I2C IP + APB VIP + I2C VIP) and `tb/i2c_test_pkg.sv`. No defines. Compile with a
time precision of 1 ps. The package function `i2c_spec(speed)` returns the limits of UM10204 tables 11 and 13.

## Which parts for which DUT

| DUT | Use |
|---|---|
| master (controller) | `VIP_SLAVE` agents; expectations with `sb.expect_msg()`; the monitor checks timing and format |
| master on a multi-master bus | the same plus a `VIP_MASTER` in `xmst_cfg`; `item.sync_start` makes it compete with the DUT |
| slave (target) | a `VIP_MASTER`; `dut_slv_cfg` adds a reference model; `i2c_target_compliance_seq` checks the conformance |

## Interface `vip_i2c_if(clk, rst_n)`

`scl` and `sda` are wired-AND `tri1` nets, so they are pulled up when nobody drives them low. Every active VIP agent has its
own pull-down slot (`drv_scl_oe[]`, `drv_sda_oe[]`, `alloc_drv()`, 16 slots). A DUT adds its own open-drain driver:

```systemverilog
assign i2c.scl = dut_scl_oe ? 1'b0 : 1'bz;     // never drive '1'
assign i2c.sda = dut_sda_oe ? 1'b0 : 1'bz;
assign dut_scl_i = i2c.scl;  assign dut_sda_i = i2c.sda;
```

All VIP components look at `scl_f` / `sda_f`, the lines behind an input filter that removes pulses shorter than tSP
(`cfg.filter_ns`, 50 ns; `cfg.filter_hs_ns`, 10 ns). `finish_item()` returns when the filtered STOP has been seen.

| Check | Rule (section of UM10204) |
|---|---|
| `I2C_A_NO_X` | SCL / SDA never unknown |
| `I2C_A_OPEN_DRAIN` | nobody drives SCL / SDA actively high; once per line; `vif.check_open_drain = 0` disables it |
| `I2C_FRAME` | START or STOP in the middle of a byte; repeated START without an address byte before it |
| `I2C_VOID` | START immediately followed by STOP (3.1.10) |
| `I2C_NACK_CONT` | the master sends another byte after a NACK (3.1.6) |
| `I2C_RD_NO_NACK` | a read ends with an acknowledged byte (3.1.10) |
| `I2C_RSVD_ACK` | START byte, CBUS address or high-speed master code acknowledged (table 4, 5.3.2) |
| `I2C_A10_SEQ` | 10-bit read header acknowledged without the 10-bit address before it (3.1.11) |
| `I2C_T_LOW`, `I2C_T_HIGH` | SCL low / high time ≥ minimum |
| `I2C_T_FSCL` | SCL period ≥ period of the maximum frequency |
| `I2C_T_HD_STA`, `I2C_T_SU_STA` | hold / setup of (repeated) START |
| `I2C_T_SU_DAT` | data setup before SCL rises (a change together with the SCL edge counts as 0 ns) |
| `I2C_T_SU_STO`, `I2C_T_BUF` | STOP setup; bus free time between STOP and START |
| `I2C_T_VD_DAT`, `I2C_T_VD_ACK` | SDA valid after the SCL fall ≤ maximum (high-speed mode: maximum tHD;DAT). Skipped when the low period is more than 25 % longer than the shortest one of the message, i.e. stretched (table 11, note 3) |
| `I2C_SPIKE` | (warning) a pulse shorter than tSP that no VIP master injected |
| `I2C_STRETCH`, `I2C_SDA_STUCK` | (master) SCL held low longer than `stretch_timeout_ns`; SDA still low after nine clocks |
| `I2C_BUS_CLEAR`, `I2C_BUS_IDLE` | (master, warnings) bus clear started; bus taken as free although no STOP was seen |

The `I2C_A_*` checks are in the interface, the others in the monitor and the master driver. Several agents on one bus: one
monitor reports, all of them count (`mon.viol_by_id`, `n_timing_err`, `n_frame_err`, `n_proto_err`). `cfg.set_check(id, 0)`
switches a single monitor check off; `cfg.user_limits` + `use_user_limits` replace the F/S-mode limits (data sheet values).

## Configuration `i2c_agent_cfg`

| Field | Default | Meaning |
|---|---|---|
| `vif`, `role`, `coverage_en`, `checks_en` | – , `VIP_SLAVE`, 1, 1 | |
| `speed` | `I2C_FM` | `I2C_SM` / `I2C_FM` / `I2C_FMP`: master timing and monitor limits |
| `hs_speed` | `I2C_HS` | `I2C_HS` / `I2C_HS17`: timing and limits after a master code |
| `filter_ns`, `filter_hs_ns` | 50, 10 | input filter of the VIP on this bus |
| **master** | | |
| `t_low_ns`, `t_high_ns` | 0 | SCL low / high time; 0 = spec minimum + 20 %, low period extended to 98 % of the maximum frequency |
| `t_hd_sta_ns` | 0 | SCL high after a START; 0 = spec minimum + 20 % |
| `t_hd_dat_ns` | 100 | SDA change after SCL falls |
| `hs_low_ns`, `hs_high_ns`, `hs_hd_dat_ns`, `hs_code` | 0, 0, 20, 1 | the same for high-speed transfers; master code `0000 1xxx` |
| `stretch_timeout_ns` | 1 000 000 | time-out for clock stretching and for a bus without activity |
| `bus_clear_en` | 1 | SDA stuck low: up to nine clocks and a STOP |
| `spike_ns`, `hold_low_ns` | 20, 0 | width of injected spikes; SCL low time of `I2C_INJ_HOLD_SCL` |
| `abort_low_ns` | 0 | SCL low longer than this: STOP after the current byte, `item.timeout`; 0 = off |
| `bus_idle_ns` | 0 | both lines high for this long: the bus is free without a STOP; 0 = off |
| `bus_clear_hold_ns` | 0 | SDA still low after nine clocks: hold SCL low for this long; 0 = off |
| **slave** | | |
| `address`, `addr10` | `10'h50`, 0 | slave address; 10-bit addressing |
| `mem`, `mem_init` | new, `MEM_INIT_ADDR_HASH` | memory; a memory given by the user keeps its own `init_mode` |
| `ptr_bytes`, `mem_size`, `page_size` | 1, 0, 0 | pointer bytes (0..2, MSB first); pointer wrap (0 = 256 / 65536); page wrap of writes |
| `nack_after` | -1 | NACK this byte of a write (0-based, pointer bytes included; -1 = never) |
| `nack_address` | 0 | refuse the own address the next n times (-1 = always) |
| `write_busy_ns` | 0 | refuse the address for this long after a write (EEPROM write cycle) |
| `stretch_ns`, `stretch_ack_ns`, `stretch_bit_ns` | 0 | hold SCL low after an acknowledge / before an acknowledge / in every other bit |
| `stretch_random` | 0 | random stretch lengths up to the values above |
| `slave_hd_dat_ns`, `slave_hs_hd_dat_ns` | 300, 40 | SDA change after SCL falls |
| `gen_call_en` | 0 | acknowledge the general call; `06h` resets the pointer (software reset) |
| `device_id_en`, `device_id` | 0, 0 | answer the Device ID sequence (7-bit address) |
| **monitor** | | |
| `check_timing` | 1 | timing checks |
| `always_report` | 0 | report even if another monitor of the bus already does |

## Transaction `i2c_item` (one message: START / Sr … STOP or the next Sr)

- Request fields:
  - `addr`, `addr10`, `read`;
  - `data[]`: write bytes (none = address only), or the bytes received by a read;
  - `nread` (0 = address only), `nack_last`;
  - `stop`: 0 = the next message starts with a repeated START; `stop_on_nack` (1): a refused address ends with STOP anyway;
    `stop_on_data_nack` (0): the same for a refused data byte;
  - `read_block` (0): the first byte read gives the number of further bytes, plus `block_extra`;
  - `a10_short`: 10-bit read after a write to the same address: Sr and `11110xx1` only;
  - `hs`: high-speed transfer (master code first, high-speed until the STOP);
  - `sync_start`: wait for a START of another master and join it;
  - `inject`, `inject_byte`, `inject_bit`: `I2C_INJ_STOP_MID`, `I2C_INJ_START_MID`, `I2C_INJ_VOID`, `I2C_INJ_SPIKE_SDA`,
    `I2C_INJ_SPIKE_SCL`, `I2C_INJ_SPIKE_SCL_LOW`, `I2C_INJ_HOLD_SCL`. The monitor does not report what a VIP master injects.
- Observation fields: `addr_ack`, `acks[]`, `arb_lost`, `aborted` (bus stuck, reset), `timeout`, `incomplete`, `repeated_start`,
  `start_time`, `end_time`, `min_low_ns`, `max_low_ns`, `min_high_ns`; `ok()`.

The default constraints give 1 to 16 bytes; they are soft, a message can have up to 65536 bytes.

## Components

- `i2c_master_driver`: open-drain. A START waits for the STOP of any master and tBUF. Clock synchronisation and arbitration
  follow 3.1.7 and 3.1.8; after a loss both lines are released and the item returns with `arb_lost`. `ap` publishes copies.
- `i2c_slave_driver`: acknowledges its address only and publishes every message at its STOP / Sr on `ap_rx`
  (`agent.ap_slave`). Override `tx_byte()` / `rx_byte()` for another register model.
- `i2c_monitor`: `ap`, the format and timing checks.
- `i2c_scoreboard`: expectations from the masters' finished items (`agent.ap_master`) or from
  `expect_msg(addr, read, data, addr_ack, addr10, stop, nack_at, hs)`, against the monitor.
  - Compared: address and its length, direction, speed mode, data, acknowledges, repeated START, STOP.
  - `expect_msg()`: without `stop` (-1) the end of the message is **not** compared. Without `nack_at` a write must be fully
    acknowledged, and a read must be NACKed in its last byte only.
  - Lost, aborted and cut messages are not compared. With several masters `in_order` is 0.
- `i2c_target_checker`: reference model of a DUT slave with pointer and memory. Bytes read from written locations must match
  (`I2C_TGT_DATA`), the address must be acknowledged (`I2C_TGT_NACK`, `allow_busy`). `ignore(first, last)` excludes registers.
- `i2c_coverage`: `cg_msg` (direction, 10-bit, address ACK, length, NACK, repeated START, STOP, speed, crosses) and `cg_proto`
  (address class, NACK position, stretching, cut messages, direction change at Sr). `i2c_master_coverage`: arbitration,
  injection, abort.
- `i2c_env`: `i2c_env_cfg {mst_cfg, xmst_cfg[$], slv_cfg[$], dut_slv_cfg[$], mon_cfg, has_scoreboard}`.

## Sequences

| Sequence | Purpose |
|---|---|
| `i2c_base_seq` | `write(addr, bytes, ok, stop)`, `read(addr, n, bytes, ok)`, `write_read(addr, reg, n, bytes, ok)`, `write_read_q()` (any number of pointer bytes), `probe()`, `ack_poll()`, `start_byte()`, `general_call()`, `software_reset()`, `read_device_id()`, `send(item, ok)`; fields `addr10`, `a10_short`, `hs`, `arb_retry` |
| `i2c_api_seq` | stays alive; the helpers from any thread |
| `i2c_rand_seq` | n random messages to one address |
| `i2c_target_compliance_seq` | conformance of a DUT slave: address scan, START byte, transfers, misplaced START / STOP in every byte, void message, spikes. Needs 1 or 2 pointer bytes and a writable window (`win_ptr`, `win_size`) |

## Integration example: the DUT is an I2C controller

```systemverilog
vip_i2c_if i2c (.clk(pclk), .rst_n(presetn));
my_i2c dut (.pclk, .presetn, /* APB */ .scl_i(i2c.scl), .sda_i(i2c.sda), .scl_oe(scl_oe), .sda_oe(sda_oe));
assign i2c.scl = scl_oe ? 1'b0 : 1'bz;
assign i2c.sda = sda_oe ? 1'b0 : 1'bz;

// test: an EEPROM-like slave at 0x50 that stretches the clock, fast mode
s = i2c_agent_cfg::type_id::create("s");
s.vif = vif; s.role = VIP_SLAVE; s.address = 'h50; s.stretch_ns = 2000; s.speed = I2C_FM;
ecfg.slv_cfg.push_back(s);
...
env.sb.expect_msg('h50, 0, '{8'h10, 8'hAA, 8'hBB}, 1, 0, 1);    // pointer 0x10, AA BB, then STOP
```

## Integration example: the DUT is an I2C target

```systemverilog
m.role = VIP_MASTER;  ecfg.mst_cfg = m;                            // m, d: i2c_agent_cfg with vif set
d.address = 'h3C; d.ptr_bytes = 1;  ecfg.dut_slv_cfg.push_back(d); // describes the DUT; no agent is built for it
...
c = i2c_target_compliance_seq::type_id::create("c");
c.dut_addr = 'h3C; c.win_ptr = 'h40; c.win_size = 16;              // a read / write window of the DUT
c.start(env.mst.sqr);
```

## Verification status

- Back-to-back: smoke, speeds, fscl (SCL frequency of every mode), long (300 bytes, 16-bit pointer), addr10, a10_select, nack,
  stretch, stretch_modes, multi (slaves), hs, features (general call, START byte, Device ID, ACK polling, pages),
  multimaster, clock_sync, reset (60 reset points), bus_clear, timing.
- Checkers: `i2c_checker_test` drives the pins with one scenario per check; the target ID must fire and no other, and the legal
  baselines must fire nothing. `i2c_scoreboard_test` proves that every compared field matters. `i2c_tgt_checker_test` finds two
  faulty slaves.
- The conformance sequence passes on the VIP slave (7-bit and 10-bit).
- Against the I2C IP of this repository: dut_wr_rd, dut_nack, dut_stretch, dut_timing, dut_arb, dut_spike, dut_long.

Functional coverage of `cg_msg`, `cg_proto` and `cg_master` is 100 % over the merged regression (type coverage, union of all
instances).

The VIP has only been run with QuestaSim 10.7c, and never against a third-party DUT slave or another I2C VIP.

## Limitations

- Digital edges: rise / fall times, levels and bus capacitance (tables 10 and 12) are not modelled. For a DUT that counts
  tr / tf as part of its SCL period, `I2C_T_FSCL` can fire; use `user_limits` or `set_check()`.
- In a multi-master bus the "undefined" combinations of 3.1.8 (repeated START or STOP against a data bit) are not generated.
- A VIP master does not switch to a slave function after losing the arbitration; use a separate slave agent.
- Mixed-speed bridges (5.3.5 to 5.3.8), CBUS timing (4.1) and Ultra Fast-mode (3.2) are not supported.
- SMBus / PMBus rules (time-outs, PEC, alert) are not checked by `i2c_pkg`; use `smbus_pkg`.

## Changes that affect existing testbenches

- `m_scl_oe`, `m_sda_oe`, `s_scl_oe`, `s_sda_oe` of the interface are gone (`drv_scl_oe[]`, `drv_sda_oe[]`).
- The default clock of the VIP master is slower: 392 kHz / 980 kHz instead of 437 kHz / 1085 kHz.
- The monitor has new checks; `expect_msg()` now also compares the data acknowledges and the address length.
- `ap_slave` publishes at the STOP / Sr, no longer at the NACK. Violations are reported once per bus, not once per agent.
