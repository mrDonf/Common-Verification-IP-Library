# SMBus / PMBus layer of the I2C VIP (`VIP/i2c`, package `smbus_pkg`)

SMBus 3.3.1 and PMBus 1.3.1 (Part I and Part II) on top of the [I2C VIP](i2c_vip.md). `smbus_pkg` imports `i2c_pkg` and
extends its classes. A testbench that uses only `i2c_pkg` does not need it.

- **controller**: every SMBus protocol with and without PEC, Alert Response, Host Notify, ARP, the PMBus protocols
  (group command, extended commands, PAGE_PLUS, zones), clock low time-out handling, wrong PEC on demand.
- **target**: plays an `smbus_device` or a `pmbus_device`: command table, PEC, ARP, SMBALERT#, status and fault model.
- **monitor**: decodes complete transactions (START … STOP), checks protocol, PEC, ARP, alert and the SMBus time-outs.
- **scoreboard, coverage, conformance sequences** for SMBus and PMBus targets.

## Files

`src/smbus_pkg.sv` includes `smbus_device / pmbus_defs / pmbus_device / smbus_cfg / smbus_target_driver / smbus_transfer /
smbus_monitor / smbus_coverage / smbus_scoreboard / smbus_env / smbus_seq_lib / pmbus_seq_lib / smbus_compl_seq .svh`.
Compile it after `i2c_pkg.sv`. Self-tests: `tb/smbus_test_pkg.sv`, run by `regress i2c`.

## Which parts for which DUT

| DUT | Use |
|---|---|
| controller (host) | `slv_cfg[]` with `smbus_agent_cfg` + device model; `ssb.expect_xfer()`; the monitor checks protocol and timing |
| target | a `VIP_MASTER`; the DUT is described by an `smbus_device` / `pmbus_device` in `dut_dev[]`; conformance sequence |
| bus with both, or multi-controller | the same plus `xmst_cfg[]`; plain `i2c_agent_cfg` slaves may share the bus |

The interface is `vip_i2c_if`. SMBALERT# is the wired-AND net `smbalert_n`:

```systemverilog
assign i2c.smbalert_n = dut_alert_oe ? 1'b0 : 1'bz;
```

## Device models

`smbus_device` is a target description. The target driver plays it, the monitor decodes with it, and the scoreboard uses it as
reference model.

| Field / function | Meaning |
|---|---|
| `address` | 7-bit address (ARP changes it) |
| `set_cmd(code, wr, rd)` | supported command: protocol for writing and reading (`smbus_proto_e`, `SMB_NONE` = not supported) |
| `pec`, `pec_required` | PEC supported / messages without PEC are ignored |
| `recv_byte_en`, `recv_val` | Receive Byte. A Quick Command with R/W# = 1 needs `recv_val[7] = 1`, otherwise the target holds SDA low and no STOP is possible |
| `is_host` | host at address 08h: collects Host Notify messages in `notify_q` |
| `ara_en`, `raise_alert()`, `alert` | SMBALERT# and Alert Response Address |
| `arp_type`, `udid`, `default_addr`, `av`, `ar` | ARP category (`ARP_NONE`, `ARP_PTA`, `ARP_NON_PTA`, `ARP_RANDOM`, `ARP_DTA`, `ARP_FIXED_DISC`, `ARP_FIXED`) and flags |
| `regs[key]`, `n_exec`, `last_cmd`, `faults(f)` | state: last value of every command, executed writes, faults seen (`smbus_fault_e`) |
| `corrupt_pec`, `busy`, `nack_bad_pec`, `present` | misbehaviour: wrong PEC in the next n reads, refuse commands, check the PEC too late to refuse it, not on the bus |
| `do_write()`, `do_read()`, `process_call()`, `data_ok()`, `cmd_ok()`, `fault()` | virtual hooks for a derived device |

A write is executed at the STOP. It is not executed after a wrong PEC, a refused byte, a message cut in a byte, or a time-out.

`pmbus_device` adds:

- the 164 standard commands of Part II table 31; `support(code, 0)` removes one; `set_cmd('hFE05, …)` adds an extended command;
- `n_pages`, PAGE (FFh = all pages), PAGE_PLUS_WRITE / READ; `preset(cmd, bytes, page)` sets telemetry values;
- STATUS_BYTE / STATUS_WORD derived from the STATUS_* registers, write 1 to clear, CLEAR_FAULTS, SMBALERT_MASK;
- `raise_fault(status_cmd, bits, page)`: a device fault, asserts SMBALERT# when unmasked;
- communication faults of sections 10.8 and 10.9 set STATUS_CML or BUSY and assert SMBALERT#;
- CAPABILITY, QUERY, COEFFICIENTS (`coeff[]`), WRITE_PROTECT, STORE / RESTORE, ZONE_CONFIG, ZONE_ACTIVE, ZONE_READ / WRITE.

Values given before the simulation are the stored user values: a reset restores them.

Conversion functions: `pmb_lin11_to_real` / `pmb_real_to_lin11`, `pmb_ulin16_*`, `pmb_slin16_*`, `pmb_direct_*`, `pmb_half_*`.

## Configuration

`smbus_agent_cfg` extends `i2c_agent_cfg`; speed, timing and stretch fields keep their meaning.

| Field | Default | Meaning |
|---|---|---|
| `dev` | plain `smbus_device` at `address` | (`VIP_SLAVE`) the target to play |
| `lim` | `smbus_spec_limits()` | tTIMEOUT 25 / 35 ms, tLOW:TEXT 25 ms, tLOW:CEXT 10 ms, tHIGH,MAX 50 µs, fSMB,MIN 10 kHz |
| `timeout_en` | 1 | 0: a target that never releases the bus, or a controller that does not abort |

The tVD checks of I2C are off, because SMBus does not have these parameters. `smbus_env_cfg` extends `i2c_env_cfg` with
`dut_dev[$]`, `lim`, `smb_checks_en`, `smb_coverage_en`. `set_limits(l)` gives the monitor and all agents the same limits.
`scale_timeouts(0.01)` shortens tTIMEOUT, tLOW:TEXT and tLOW:CEXT, so that time-out tests take microseconds; a DUT with fixed
25 ms timers needs the real values.

## Checks of `smbus_monitor`

| ID | Rule |
|---|---|
| `SMB_PROTO` | the byte count or shape does not fit the protocol of the command; an unsupported command is acknowledged; repeated START to another device outside of PMBus; Host Notify format |
| `SMB_BLOCK` | block count and number of bytes differ; more than `max_block` (255) bytes; M + N > 255 |
| `SMB_PEC` | wrong PEC; PEC missing for a device with `pec_required` |
| `SMB_ADDR`, `SMB_ADDR_NACK` | 10-bit address or write to the Alert Response Address; a device refuses its own address |
| `SMB_ALERT` | Alert Response Address answered without an alert, or not answered while SMBALERT# is low |
| `SMB_ARP` | reserved ARP command, wrong length, missing PEC, wrong Get UDID response |
| `PMB_READ_START` | a PMBus device is read without a command |
| `PMB_GROUP` | group command with a read, or with two commands for one device |
| `PMB_ZONE` | prohibited command or wrong format in ZONE_READ / ZONE_WRITE; ZONE_ACTIVE sent to a device address |
| `SMB_T_TIMEOUT` | one SCL low period longer than tTIMEOUT,MIN |
| `SMB_T_LOW_TEXT`, `SMB_T_LOW_CEXT` | cumulative clock extension by targets (START … STOP) / by the controller (one byte) |
| `SMB_T_HIGH`, `SMB_F_MIN` | SCL high longer than tHIGH,MAX; every clock period longer than 1 / fSMB,MIN |

`smon.set_check(id, 0)` switches one check off; `smon.viol_by_id` counts. Transactions that a VIP agent corrupts on purpose are
not reported (`n_injected`). The I2C format and timing checks stay active. Bytes of a device without a description are not
decoded further: a PEC cannot be told from data.

The VIP knows only its own drivers. With a DUT controller, everything after the last release of SCL by a VIP target counts as
controller time. With two DUTs on the bus the attribution is not possible: switch the two `EXT` checks off.

## Scoreboard `smbus_scoreboard` (`env.ssb`)

- `expect_xfer(proto, addr, cmd, wdata, rdata, pec, addr_nack, nack_at)`: what the DUT controller must do, in order
  (`SMB_SB_MISMATCH`, `SMB_SB_MISSING`; `strict = 1`: also `SMB_SB_EXTRA`).
- `dut_dev[]`: accepted writes run on the model, and reads of known values must match (`SMB_SB_DATA`). `ignore(addr, cmd)`
  excludes volatile or read-only values.

## Sequences

| Sequence | Purpose |
|---|---|
| `smbus_base_seq` | `quick`, `send_byte`, `receive_byte`, `write_byte/word/32/64`, `read_byte/word/32/64`, `block_write/read`, `process_call`, `block_process_call`, `host_notify`, `alert_response`, `force_timeout`, `arp_prepare / reset_all / reset_device / get_udid / get_udid_of / assign`, `arp_enumerate`; fields `pec`, `bad_pec` (next PEC wrong), results `pec_err`, `nacked`, `timeout` |
| `pmbus_base_seq` | adds `pm_write/pm_read` (protocol from the command table), `group`, `ext_write/read`, `set_page`, `page_plus_write/read`, `query`, `coefficients`, `clear_faults`, `set/get_alert_mask`, `write/read_lin11`, `write/read_vout`, `zone_config`, `zone_active`, `zone_write`, `zone_read` |
| `smbus_api_seq`, `pmbus_api_seq` | stay alive; the helpers from any thread |
| `smbus_target_compliance_seq` | conformance of a target: read-back with and without PEC, wrong PEC, message cut in a byte, unsupported commands, clock low time-out in a write and in a read, ARP |
| `pmbus_target_compliance_seq` | adds discovery (CAPABILITY, QUERY), STATUS_CML of every communication fault, SMBALERT# with mask, group command |

The conformance sequences **write** to the DUT: set `rw[$]` to commands that may take any value. The PMBus version uses
USER_DATA_00..15 by default. No other device may assert SMBALERT# while it runs. Failures are `SMB_COMPL` errors.

## Example: the DUT is a PMBus target

```systemverilog
smbus_env_cfg   ecfg = smbus_env_cfg::type_id::create("ecfg");
smbus_agent_cfg m    = smbus_agent_cfg::type_id::create("m");
pmbus_device    d    = pmbus_device::type_id::create("d");
m.vif = vif; m.role = VIP_MASTER; ecfg.mst_cfg = m;
d.address = 7'h40; d.n_pages = 2; ecfg.dut_dev.push_back(d);                                    // describes the DUT
d.zones_en = 0; d.support(PMB_ZONE_CONFIG, 0); d.support(PMB_ZONE_ACTIVE, 0);                   // e.g. a DUT without zones
uvm_config_db #(i2c_env_cfg)::set(this, "env", "cfg", ecfg);                                    // key type: i2c_env_cfg
env = smbus_env::type_id::create("env", this);
...
s = pmbus_target_compliance_seq::type_id::create("s");
s.dut = d; s.rw = '{PMB_USER_DATA_00, PMB_VOUT_MAX};
s.start(env.mst.sqr);
```

## Example: the DUT is a controller

```systemverilog
smbus_device d = smbus_device::type_id::create("d");
d.address = 7'h20; d.set_cmd(8'h11, SMB_WRITE_WORD, SMB_READ_WORD);
c.vif = vif; c.role = VIP_SLAVE; c.dev = d; ecfg.slv_cfg.push_back(c);      // c: smbus_agent_cfg
ecfg.has_scoreboard = 0;                                                    // the I2C scoreboard is not needed
...
env.ssb.expect_xfer(SMB_WRITE_WORD, 7'h20, 8'h11, '{8'h34, 8'h12}, '{}, 1); // low byte first, with PEC
```

## Verification status

- Protocols and data: smb_protocols (every protocol, blocks of 0 to 255 bytes, with an I2C EEPROM on the same bus), smb_random
  (random traffic, speeds and stretching against the reference models), smb_pec, smb_alert, smb_arp (five device categories),
  smb_host_notify (two controllers).
- Clock: smb_timeout (time-outs scaled to 1 %), smb_timeout_real (25 / 35 ms), smb_stretch, smb_recovery (SDA stuck, missing
  STOP, reset).
- PMBus: pmb_commands (all 164 commands), pmb_faults, pmb_paging, pmb_group, pmb_zone, pmb_formats.
- Checkers: `smb_checker_test` drives the pins with one scenario per rule. The target ID must fire and no other, except the
  time-out scenario, where `SMB_T_LOW_CEXT` may fire too. The legal baselines must fire nothing. `smb_scoreboard_test` proves
  that wrong, extra and missing transactions are found.
- Conformance sequences: pass on the VIP targets, also when the monitor only has a separate description (`smb_descr_test`).
  `smb_compl_neg_test` runs them on nine faulty targets; each one is found.
- `smb_dut_test`, `smb_dut_sm_test`: the I2C IP of this repository as controller, 400 kHz and 100 kHz.

Functional coverage of `cg_smbus`, `cg_arp` and `cg_pmbus` is 100 % (type coverage of the merged regression).

The layer has only been run with QuestaSim 10.7c. It has never been run against a third-party SMBus or PMBus target, a silicon
model or another VIP. Controller, target and monitor come from the same reading of the specifications.

## Limitations

- Written against the public revisions SMBus 3.3.1 and PMBus 1.3.1. Later PMBus revisions (1.4, 1.5) are not covered.
- AVSBus (PMBus Part III), SMBSUS#, the CONTROL and WP pins and the electrical levels are not modelled.
- The power stage is not modelled: OPERATION, limits and sequencing are registers. The test raises faults with `raise_fault()`.
- Writes blocked by WRITE_PROTECT are acknowledged, ignored and counted (`n_wp_ignored`); no fault is raised.
- A target accepts one command per group command; when a controller sends two, the last one counts (`PMB_GROUP` reports it).
- ZONE_READ: the PEC of a response is calculated from the address byte of its repeated START; the write part has no PEC. A
  device with several matching pages sends them in page order. The figures of the specification leave room for other readings.
- The first SCL low period of a transaction is the reference for clock extension until a shorter one is seen.
