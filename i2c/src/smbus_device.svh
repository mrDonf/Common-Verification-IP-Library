// -----------------------------------------------------------------------------
// smbus_device - one SMBus target: address, command table, PEC, ARP / UDID, SMBALERT#, register model
//   used three ways: played by smbus_target_driver (VIP target), as description of a DUT target for smbus_monitor and as
//   reference model of a DUT target in smbus_scoreboard.
//   key of a command = its code; extended PMBus commands: {extension code, command code}
//   Behaviour is changed by configuring the fields, by set_cmd(), or by overriding do_write() / do_read() / process_call() /
//   data_ok() in a derived class.
// -----------------------------------------------------------------------------
class smbus_device extends uvm_object;
  `uvm_object_utils(smbus_device)

  bit [6:0]    address      = 7'h20;
  bit          pec          = 1'b1;       // PEC supported
  bit          pec_required = 1'b0;       // messages without PEC are ignored (they are legal for every other device)
  bit          recv_byte_en = 1'b1;       // Receive Byte (read without a command)
  bit          is_host      = 1'b0;       // SMBus host: accepts Host Notify at address 0001 000
  bit          ara_en       = 1'b1;       // SMBALERT# and Alert Response Address
  bit          present      = 1'b1;       // 0: not on the bus (hot plug); the address is not acknowledged
  smbus_cmd_t  cmds[int unsigned];        // supported commands
  bit [7:0]    recv_val     = 8'h80;      // answer to Receive Byte (Quick Command with R/W# = 1 needs bit 7 = 1: the STOP must be possible)

  // ---- ARP
  smbus_arp_e  arp_type     = ARP_NONE;
  bit [127:0]  udid;
  bit [6:0]    default_addr = 7'h20;      // ARP_DTA
  bit          ar, av;                    // address resolved / address valid

  // ---- state and observation
  smb_bytes_t  regs[int unsigned];        // last value written with every command (blocks without the count)
  bit          alert;                     // pulls SMBALERT# low
  bit          quick_state;               // R/W# bit of the last Quick Command
  int unsigned last_cmd;                  // last command executed
  int unsigned n_exec, n_quick, n_alert_resp;
  int unsigned n_fault[smbus_fault_e];
  typedef struct { bit [6:0] addr; bit [15:0] data; } notify_t;
  notify_t     notify_q[$];               // Host Notify messages received (is_host)

  // ---- faults injected by a VIP target
  int unsigned corrupt_pec;               // send a wrong PEC in the next n reads
  bit          busy;                      // refuses commands and data (the address is still acknowledged)
  bit          nack_bad_pec = 1'b1;       // 0: cannot check the PEC in time: it is acknowledged, the message still ignored

  i2c_vif_t    vif;                       // set by the driver (level of SMBALERT#)
  bit          driven;                    // played by a VIP target
  bit          rx_bad;                    // the write in progress must not be executed
  protected bit m_quiet;                  // lookups by a checker: no side effects

  function new(string name = "smbus_device");
    super.new(name);
    udid = {2'b01, 5'b0, 1'b1, 2'b00, 3'b001, 3'b000, 16'h1234, 16'h5678, 16'h0009, 32'h0, 32'h0000_0001};
  endfunction

  function void set_cmd(int unsigned key, smbus_proto_e wr = SMB_NONE, smbus_proto_e rd = SMB_NONE);
    smbus_cmd_t c;
    c.wr = wr; c.rd = rd;
    if (wr == SMB_NONE && rd == SMB_NONE) cmds.delete(key); else cmds[key] = c;
  endfunction

  // ================================================================ parsing of the bytes after the address
  virtual function bit is_ext(bit [7:0] code); return 0; endfunction       // first byte of a two-byte command
  function int unsigned hdr_len(smb_bytes_t wb); return (wb.size() != 0 && is_ext(wb[0])) ? 2 : 1; endfunction
  function int unsigned key_of(smb_bytes_t wb);
    if (wb.size() == 0) return 0;
    return (is_ext(wb[0]) && wb.size() > 1) ? {wb[0], wb[1]} : wb[0];
  endfunction
  // number of bytes after the command in the write phase of protocol p; -1 = count byte not received yet
  static function int wr_total(smbus_proto_e p, smb_bytes_t wb, int unsigned h);
    int l = smb_wr_len(p);
    if (l >= 0) return l;
    return (wb.size() > h) ? 1 + wb[h] : -1;
  endfunction
  // the protocol that governs the write phase
  function smbus_proto_e wr_phase(int unsigned key);
    if (!cmds.exists(key)) return SMB_NONE;
    if (cmds[key].wr != SMB_NONE) return cmds[key].wr;
    return (cmds[key].rd inside {SMB_PROC_CALL, SMB_BLOCK_PROC_CALL}) ? cmds[key].rd : SMB_NONE;
  endfunction

  // ================================================================ hooks
  virtual function void fault(smbus_fault_e f);
    n_fault[f] = n_fault.exists(f) ? n_fault[f] + 1 : 1;
  endfunction
  function int unsigned faults(smbus_fault_e f); return n_fault.exists(f) ? n_fault[f] : 0; endfunction

  virtual function bit cmd_ok(int unsigned key, bit zone); return 1; endfunction         // e.g. not allowed right now
  // value check, called for every received data byte; d = data received so far (blocks: with the count byte)
  virtual function bit data_ok(int unsigned key, smb_bytes_t d); return 1; endfunction
  // executes a complete write; d = data bytes (blocks without the count)
  virtual function void do_write(int unsigned key, smb_bytes_t d);
    regs[key] = d;
  endfunction
  virtual function smb_bytes_t do_read(int unsigned key, smb_bytes_t args);
    if (cmds[key].rd inside {SMB_PROC_CALL, SMB_BLOCK_PROC_CALL}) return process_call(key, args);
    return regs.exists(key) ? regs[key] : '{};
  endfunction
  // default process call: every byte inverted
  virtual function smb_bytes_t process_call(int unsigned key, smb_bytes_t args);
    foreach (args[i]) args[i] = ~args[i];
    return args;
  endfunction
  // the reference model knows what a read must return
  virtual function bit predictable(int unsigned key);
    return cmds.exists(key) && !(cmds[key].rd inside {SMB_NONE, SMB_PROC_CALL, SMB_BLOCK_PROC_CALL}) && regs.exists(key);
  endfunction
  virtual function void quick(bit rw); quick_state = rw; n_quick++; endfunction

  // ================================================================ write phase
  // called with every byte received after the address (wb.size() >= 1); crc covers all bytes before the last one
  virtual function bit wr_accept(smb_bytes_t wb, bit [7:0] crc, bit zone = 0);
    int unsigned  n = wb.size(), h = hdr_len(wb), key;
    int           total, pay;
    smbus_proto_e p;
    if (busy) return reject(SMF_BUSY);
    if (n < h) return 1;
    key = key_of(wb);
    if (n == h) return (cmds.exists(key) && cmd_ok(key, zone)) ? 1 : reject(SMF_BAD_CMD);
    p = wr_phase(key);
    if (p == SMB_NONE) return reject(SMF_BAD_DATA);                                       // read-only command
    total = wr_total(p, wb, h);
    pay   = n - h;
    if (pay <= total) return data_ok(key, wb[h:n-1]) ? 1 : reject(SMF_BAD_DATA);
    if (pay == total + 1 && pec && cmds[key].wr != SMB_NONE) begin
      if (wb[n - 1] == crc) return 1;
      void'(reject(SMF_PEC));
      return !nack_bad_pec;
    end
    return reject(SMF_TOO_MANY);
  endfunction
  protected function bit reject(smbus_fault_e f);
    rx_bad = 1;
    fault(f);
    return 0;
  endfunction

  // the STOP of an accepted write: executes it. Returns 0 when the message was too short or without the required PEC
  virtual function bit exec_write(smb_bytes_t wb);
    int unsigned  h = hdr_len(wb), key = key_of(wb);
    int           total;
    smbus_proto_e p;
    if (wb.size() < h || !cmds.exists(key)) return 0;
    p = cmds[key].wr;
    total = (p == SMB_NONE) ? -1 : wr_total(p, wb, h);
    if (total < 0 || int'(wb.size() - h) < total) begin fault(SMF_SHORT); return 0; end
    if (pec_required && int'(wb.size() - h) == total) begin fault(SMF_PEC); return 0; end
    run_write(key, payload(p, wb, h, total));
    return 1;
  endfunction
  protected function smb_bytes_t payload(smbus_proto_e p, smb_bytes_t wb, int unsigned h, int total);
    smb_bytes_t d;
    for (int unsigned i = h + ((smb_wr_len(p) < 0) ? 1 : 0); i < h + total; i++) d.push_back(wb[i]);
    return d;
  endfunction
  virtual function void run_write(int unsigned key, smb_bytes_t d);
    n_exec++; last_cmd = key;
    do_write(key, d);
  endfunction

  // ================================================================ read phase: the bytes to send, without PEC
  //   wb = bytes of the write part; have_cmd = 0: read directly after the START
  virtual function smb_bytes_t respond(smb_bytes_t wb, bit have_cmd);
    smb_bytes_t   none, args;
    int unsigned  h = hdr_len(wb), key = key_of(wb);
    smbus_proto_e p;
    if (busy) begin fault(SMF_BUSY); return none; end
    if (!have_cmd) return direct_read();
    if (wb.size() < h || !cmds.exists(key) || cmds[key].rd == SMB_NONE) begin fault(SMF_BAD_CMD); return none; end
    p = cmds[key].rd;
    if (p inside {SMB_PROC_CALL, SMB_BLOCK_PROC_CALL}) begin
      int total = wr_total(p, wb, h);
      if (total < 0 || int'(wb.size() - h) != total) begin fault(SMF_BAD_DATA); return none; end
      args = payload(p, wb, h, total);
    end else if (wb.size() != h) begin fault(SMF_BAD_DATA); return none; end
    last_cmd = key;
    return format_read(p, do_read(key, args));
  endfunction
  protected virtual function smb_bytes_t direct_read();
    if (recv_byte_en) return '{recv_val};
    fault(SMF_READ_START);
    return '{};
  endfunction
  static function smb_bytes_t format_read(smbus_proto_e p, smb_bytes_t d);
    int l = smb_rd_len(p);
    if (l < 0) begin d.push_front(8'(d.size())); return d; end
    while (d.size() < l) d.push_back(8'h00);
    while (d.size() > l) void'(d.pop_back());
    return d;
  endfunction
  // what the DUT must return for a read; no side effects on the model
  function smb_bytes_t expected(int unsigned key);
    smb_bytes_t none, r;
    m_quiet = 1;
    r = do_read(key, none);
    m_quiet = 0;
    return format_read(cmds[key].rd, r);
  endfunction

  // ================================================================ power-on, alert
  virtual function void power_on();
    ar = 0; alert = 0; rx_bad = 0;
    case (arp_type)
      ARP_NON_PTA, ARP_RANDOM: av = 0;
      ARP_DTA: begin av = 1; address = default_addr; end
      ARP_PTA: ;                                                        // as before the power cycle
      default: av = 1;
    endcase
    if (arp_type == ARP_RANDOM) udid[31:0] = $urandom;
  endfunction
  virtual function void raise_alert(); if (ara_en) alert = 1; endfunction
  virtual function void ara_done(); alert = 0; n_alert_resp++; endfunction

  // ================================================================ ARP (6.6)
  function bit addr_valid(); return present && (arp_type == ARP_NONE || av); endfunction
  function bit arp_member(); return arp_type inside {ARP_PTA, ARP_NON_PTA, ARP_RANDOM, ARP_DTA, ARP_FIXED_DISC}; endfunction
  protected function bit directed(bit [7:0] cmd);                       // directed command to this device
    return cmd >= 8'h20 && cmd < 8'hFE && av && cmd[7:1] == address && arp_type != ARP_NONE && (cmd[0] || arp_type != ARP_FIXED);
  endfunction
  // acknowledge of every byte written to the Device Default Address
  function bit arp_accept(smb_bytes_t wb, bit [7:0] crc);
    int unsigned n = wb.size();
    bit [7:0]    c = wb[0], b = wb[n - 1];
    if (n == 1) case (c)
      8'h01, 8'h02, 8'h04: return arp_member();
      8'h03:               return arp_member() && !ar;
      default:             return directed(c);
    endcase
    if (c == 8'h04) begin
      if (n == 2)  return b == 8'd17;
      if (n <= 18) return b == udid[8 * (18 - n) +: 8];                 // UDID byte 15 first
      if (n == 19) return 1;
      return n == 20 && b == crc;
    end
    if (c == 8'h03 || (c >= 8'h20 && c[0])) return 0;                   // Get UDID: only the command is written
    return n == 2 && b == crc;
  endfunction
  function bit arp_can_read(smb_bytes_t wb); return wb.size() == 1 && ((wb[0] == 8'h03 && !ar) || (wb[0] >= 8'h20 && wb[0][0])); endfunction
  function smb_bytes_t arp_response();
    smb_bytes_t r = '{8'd17};
    for (int i = 15; i >= 0; i--) r.push_back(udid[8 * i +: 8]);
    r.push_back({av ? address : 7'h7F, 1'b1});
    return r;
  endfunction
  // STOP of a completely acknowledged ARP write
  function void arp_exec(smb_bytes_t wb);
    if (wb[0] == 8'h04) begin
      if (wb.size() != 20) return;
      if (arp_type != ARP_FIXED_DISC) address = wb[18][7:1];
      ar = 1; av = 1;
    end else if (wb.size() == 2) begin                                  // Prepare to ARP / Reset device, with a correct PEC
      ar = 0;
      if (wb[0] == 8'h01) return;
      if (arp_type inside {ARP_NON_PTA, ARP_RANDOM}) av = 0;
      if (arp_type == ARP_DTA) begin av = 1; address = default_addr; end
      if (arp_type == ARP_RANDOM) udid[31:0] = $urandom;
    end
  endfunction

  // ================================================================ PMBus zones (none for a plain SMBus device)
  virtual function bit zone_capable(); return 0; endfunction
  virtual function bit zone_rd_active(); return 0; endfunction                       // takes part in the next ZONE_READ
  virtual function bit zone_wr_accept(smb_bytes_t wb, bit [7:0] crc); return 0; endfunction
  virtual function void zone_wr_exec(smb_bytes_t wb); endfunction
  virtual function bit zone_ctl_accept(smb_bytes_t wb); return 0; endfunction
  virtual function void zone_prepare(smb_bytes_t wb); endfunction
  virtual function bit zone_pending(); return 0; endfunction
  virtual function smb_bytes_t zone_response(); return '{}; endfunction
  virtual function void zone_sent(); endfunction
  virtual function void zone_end(); endfunction
endclass : smbus_device
