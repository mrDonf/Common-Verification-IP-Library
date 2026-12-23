// -----------------------------------------------------------------------------
// i2c_pkg - UVM VIP for I2C (NXP UM10204 Rev 7.0): master (controller), slave (target, memory / register model), monitor
//
//   master : START, repeated START, 7- and 10-bit addresses, writes, reads with ACK/NACK, STOP; bus-busy / tBUF handling,
//            clock synchronisation, arbitration (also on purpose), clock stretching, bus clear, high-speed mode entry,
//            injection of misplaced START / STOP, void messages and spikes
//   slave  : 7- or 10-bit address, pointer (0..2 bytes) + memory, data and address NACK, busy after a write, clock stretching
//            on byte, acknowledge and bit level, general call / software reset, Device ID, SDA hold time
//   monitor: decodes every message (START ... Sr / STOP), checks format and timing of standard, fast, fast-mode plus and
//            high-speed mode
//   See VIP/docs/i2c_vip.md.
// -----------------------------------------------------------------------------
`ifndef I2C_PKG_SV
`define I2C_PKG_SV

`include "uvm_macros.svh"
`include "vip_macros.svh"

package i2c_pkg;
  import uvm_pkg::*;
  import vip_common_pkg::*;

  typedef virtual vip_i2c_if i2c_vif_t;

  // standard / fast / fast-mode plus / high-speed mode with Cb <= 100 pF (3.4 MHz) and Cb = 400 pF (1.7 MHz)
  typedef enum { I2C_SM, I2C_FM, I2C_FMP, I2C_HS, I2C_HS17 } i2c_speed_e;

  // illegal conditions a master can inject into a message (i2c_item.inject)
  typedef enum { I2C_INJ_NONE,
                 I2C_INJ_STOP_MID,       // STOP before bit inject_bit of byte inject_byte (byte 0 = first byte after START)
                 I2C_INJ_START_MID,      // repeated START there, then the complete message
                 I2C_INJ_VOID,           // START immediately followed by STOP
                 I2C_INJ_SPIKE_SDA,      // spike of cfg.spike_ns on SDA while SCL is high, in that bit
                 I2C_INJ_SPIKE_SCL,      // low spike on SCL while it is high
                 I2C_INJ_SPIKE_SCL_LOW,  // high spike on SCL while it is low
                 I2C_INJ_HOLD_SCL        // SCL held low for cfg.hold_low_ns in that bit
               } i2c_inject_e;

  // Limits in ns (f_max in kHz), UM10204 Rev 7.0 table 11 (Sm, Fm, Fm+) and table 13 (Hs).
  // t_vd_dat / t_vd_ack are maxima (Hs: the maximum tHD;DAT); after an Hs transfer the bus free time is that of Fm.
  typedef struct { real t_low, t_high, t_su_sta, t_hd_sta, t_su_dat, t_su_sto, t_buf, t_vd_dat, t_vd_ack, f_max_khz; } i2c_timing_t;

  function automatic i2c_timing_t i2c_spec(i2c_speed_e s);
    i2c_timing_t t;
    case (s)
      I2C_SM:   t = '{4700.0, 4000.0, 4700.0, 4000.0, 250.0, 4000.0, 4700.0, 3450.0, 3450.0,  100.0};
      I2C_FM:   t = '{1300.0,  600.0,  600.0,  600.0, 100.0,  600.0, 1300.0,  900.0,  900.0,  400.0};
      I2C_FMP:  t = '{ 500.0,  260.0,  260.0,  260.0,  50.0,  260.0,  500.0,  450.0,  450.0, 1000.0};
      I2C_HS:   t = '{ 160.0,   60.0,  160.0,  160.0,  10.0,  160.0, 1300.0,   70.0,   70.0, 3400.0};
      default:  t = '{ 320.0,  120.0,  160.0,  160.0,  10.0,  160.0, 1300.0,  150.0,  150.0, 1700.0};
    endcase
    return t;
  endfunction

  `include "i2c_cfg.svh"
  `include "i2c_item.svh"
  `include "i2c_sequencer.svh"
  `include "i2c_master_driver.svh"
  `include "i2c_slave_driver.svh"
  `include "i2c_monitor.svh"
  `include "i2c_coverage.svh"
  `include "i2c_scoreboard.svh"
  `include "i2c_target_checker.svh"
  `include "i2c_agent.svh"
  `include "i2c_env.svh"
  `include "i2c_seq_lib.svh"
endpackage : i2c_pkg

`endif
