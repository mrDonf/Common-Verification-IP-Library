// -----------------------------------------------------------------------------
// smbus_pkg - SMBus 3.3.1 and PMBus 1.3.1 on top of the I2C VIP (i2c_pkg)
//
//   smbus_device        what a target is and does: address, command table, PEC, ARP / UDID, SMBALERT#, register model
//   pmbus_device        the same with the PMBus command set: pages, status registers, faults, zones
//   smbus_target_driver VIP target that plays an smbus_device on the bus; smbus_agent selects it
//   smbus_monitor       decodes complete bus transactions (START ... STOP), checks protocols, PEC, ARP, time-outs
//   smbus_scoreboard    expectations of a DUT controller; reference models of DUT targets
//   smbus_base_seq, pmbus_base_seq, smbus_target_compliance_seq, pmbus_target_compliance_seq
//   See VIP/docs/smbus_vip.md.
// -----------------------------------------------------------------------------
`ifndef SMBUS_PKG_SV
`define SMBUS_PKG_SV

`include "uvm_macros.svh"
`include "vip_macros.svh"

package smbus_pkg;
  import uvm_pkg::*;
  import vip_common_pkg::*;
  import i2c_pkg::*;

  typedef bit [7:0] smb_bytes_t[$];

  // ------------------------------------------------------------- addresses (SMBus 3.3.1 table 17)
  localparam bit [6:0] SMB_HOST_ADDR     = 7'h08;
  localparam bit [6:0] SMB_ALERT_ADDR    = 7'h0C;    // Alert Response Address, read only
  localparam bit [6:0] SMB_DEFAULT_ADDR  = 7'h61;    // Device Default Address of ARP
  localparam bit [6:0] PMB_ZONE_RD_ADDR  = 7'h28;
  localparam bit [6:0] PMB_ZONE_WR_ADDR  = 7'h37;

  // ------------------------------------------------------------- bus protocols (6.5)
  typedef enum {
    SMB_NONE,                                        // command table: this direction is not supported
    SMB_QUICK, SMB_SEND_BYTE, SMB_RECV_BYTE,
    SMB_WRITE_BYTE, SMB_WRITE_WORD, SMB_WRITE_32, SMB_WRITE_64, SMB_BLOCK_WRITE,
    SMB_READ_BYTE, SMB_READ_WORD, SMB_READ_32, SMB_READ_64, SMB_BLOCK_READ,
    SMB_PROC_CALL, SMB_BLOCK_PROC_CALL,
    SMB_HOST_NOTIFY, SMB_ALERT_RESP, SMB_ARP, PMB_ZONE_READ, SMB_UNKNOWN
  } smbus_proto_e;

  typedef struct { smbus_proto_e wr, rd; } smbus_cmd_t;

  // data bytes of a protocol in its write / read phase; -1 = block (count byte first)
  function automatic int smb_wr_len(smbus_proto_e p);
    case (p)
      SMB_WRITE_BYTE:                   return 1;
      SMB_WRITE_WORD, SMB_PROC_CALL:    return 2;
      SMB_WRITE_32:                     return 4;
      SMB_WRITE_64:                     return 8;
      SMB_BLOCK_WRITE, SMB_BLOCK_PROC_CALL: return -1;
      default:                          return 0;
    endcase
  endfunction
  function automatic int smb_rd_len(smbus_proto_e p);
    case (p)
      SMB_READ_BYTE, SMB_RECV_BYTE:     return 1;
      SMB_READ_WORD, SMB_PROC_CALL:     return 2;
      SMB_READ_32:                      return 4;
      SMB_READ_64:                      return 8;
      SMB_BLOCK_READ, SMB_BLOCK_PROC_CALL: return -1;
      default:                          return 0;
    endcase
  endfunction

  // ------------------------------------------------------------- PEC: CRC-8, x^8 + x^2 + x + 1 (6.4.1.3)
  function automatic bit [7:0] smb_crc8(bit [7:0] crc, bit [7:0] d);
    crc ^= d;
    repeat (8) crc = crc[7] ? ((crc << 1) ^ 8'h07) : (crc << 1);
    return crc;
  endfunction
  function automatic bit [7:0] smb_crc8_q(bit [7:0] crc, smb_bytes_t q);
    foreach (q[i]) crc = smb_crc8(crc, q[i]);
    return crc;
  endfunction

  // ------------------------------------------------------------- limits that I2C does not have (table 2), in ns / kHz
  typedef struct { real t_timeout_min, t_timeout_max, t_low_text, t_low_cext, t_high_max, f_min_khz; } smbus_limits_t;
  function automatic smbus_limits_t smbus_spec_limits();
    smbus_limits_t l = '{25.0e6, 35.0e6, 25.0e6, 10.0e6, 50.0e3, 10.0};
    return l;
  endfunction

  // ------------------------------------------------------------- ARP device categories (table 9, table 11)
  typedef enum {
    ARP_NONE,            // does not know ARP, fixed address
    ARP_PTA,             // persistent target address (kept without power)
    ARP_NON_PTA,         // volatile address
    ARP_RANDOM,          // volatile address, random number in the UDID
    ARP_DTA,             // starts with a default target address
    ARP_FIXED_DISC,      // fixed address, discoverable
    ARP_FIXED            // fixed address, only the directed Get UDID
  } smbus_arp_e;

  // communication faults a target can detect
  typedef enum {
    SMF_PEC, SMF_BAD_CMD, SMF_BAD_DATA, SMF_TOO_MANY, SMF_OVER_READ, SMF_FEW_BITS, SMF_SHORT, SMF_READ_START, SMF_TIMEOUT, SMF_BUSY
  } smbus_fault_e;

  `include "smbus_device.svh"
  `include "pmbus_defs.svh"
  `include "pmbus_device.svh"
  `include "smbus_cfg.svh"
  `include "smbus_target_driver.svh"
  `include "smbus_transfer.svh"
  `include "smbus_monitor.svh"
  `include "smbus_coverage.svh"
  `include "smbus_scoreboard.svh"
  `include "smbus_env.svh"
  `include "smbus_seq_lib.svh"
  `include "pmbus_seq_lib.svh"
  `include "smbus_compl_seq.svh"
endpackage : smbus_pkg

`endif
