// smbus_transfer - one decoded SMBus transaction (one command of a group command, one response of a ZONE_READ)
class smbus_transfer extends uvm_sequence_item;
  smbus_proto_e proto = SMB_UNKNOWN;
  bit [6:0]     addr;
  bit           has_cmd;
  int unsigned  cmd;                    // command key (extended commands: {extension, code})
  smb_bytes_t   wdata, rdata;           // data without command, count and PEC (proto SMB_UNKNOWN: all bytes)
  bit           quick_rw;               // Quick Command: R/W# bit
  bit           has_pec, pec_ok;
  bit [7:0]     pec;
  bit           addr_nack;              // the address was refused
  int           nack_at = -1;           // written byte that was refused (0 = first byte after the address), -1 = none
  bit           known;                  // the target is described in the monitor (smbus_device)
  bit           group;                  // part of a PMBus group command
  bit           incomplete;             // cut by a misplaced START / STOP or by a time-out: not decoded further
  bit           timeout;
  bit           injected;               // corrupted on purpose by a VIP agent
  smb_bytes_t   raw_w, raw_r;           // all bytes after the address
  time          start_time, end_time;
  `uvm_object_utils(smbus_transfer)

  function new(string name = "smbus_transfer"); super.new(name); endfunction

  // carried out completely: nothing refused, PEC correct
  function bit good(); return !addr_nack && nack_at < 0 && !incomplete && (!has_pec || pec_ok); endfunction

  virtual function void do_copy(uvm_object rhs);
    smbus_transfer r;
    super.do_copy(rhs);
    if (!$cast(r, rhs)) `vip_fatal("SMB_ITEM", "do_copy: type mismatch")
    proto = r.proto; addr = r.addr; has_cmd = r.has_cmd; cmd = r.cmd; wdata = r.wdata; rdata = r.rdata; quick_rw = r.quick_rw;
    has_pec = r.has_pec; pec_ok = r.pec_ok; pec = r.pec; addr_nack = r.addr_nack; nack_at = r.nack_at; known = r.known; group = r.group;
    incomplete = r.incomplete; timeout = r.timeout; injected = r.injected; raw_w = r.raw_w; raw_r = r.raw_r;
    start_time = r.start_time; end_time = r.end_time;
  endfunction

  virtual function string convert2string();
    string s = $sformatf("%s 0x%02h", proto.name(), addr);
    if (has_cmd) s = {s, $sformatf(" cmd 0x%0h", cmd)};
    if (wdata.size() != 0) s = {s, " W:", hex(wdata)};
    if (rdata.size() != 0) s = {s, " R:", hex(rdata)};
    if (has_pec) s = {s, pec_ok ? " PEC ok" : " PEC WRONG"};
    if (addr_nack) s = {s, " (address NACK)"};
    if (nack_at >= 0) s = {s, $sformatf(" (byte %0d NACK)", nack_at)};
    if (timeout) s = {s, " TIMEOUT"}; else if (incomplete) s = {s, " INCOMPLETE"};
    return s;
  endfunction
  static function string hex(smb_bytes_t q);
    string s;
    foreach (q[i]) if (i < 12) s = {s, $sformatf(" %02h", q[i])};
    if (q.size() > 12) s = {s, $sformatf(" ... (%0d bytes)", q.size())};
    return s;
  endfunction
endclass : smbus_transfer
