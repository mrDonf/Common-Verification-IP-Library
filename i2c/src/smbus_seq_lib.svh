// -----------------------------------------------------------------------------
// SMBus sequence library (controller side)
//   smbus_base_seq   every bus protocol of 6.5, Alert Response, Host Notify, ARP commands and arp_enumerate()
//   smbus_api_seq    stays alive; the helpers can be called from any thread
//   After every helper: ok = acknowledged and (reads) PEC correct; pec_err / nacked tell why not.
//   pec = 1: messages carry a PEC. bad_pec = 1: the next PEC sent is wrong (once; the monitor does not report it).
// -----------------------------------------------------------------------------
class smbus_base_seq extends i2c_base_seq;
  `uvm_object_utils(smbus_base_seq)
  bit pec = 1;
  bit bad_pec = 0;
  bit pec_err, nacked, timeout;            // result of the last helper

  function new(string name = "smbus_base_seq"); super.new(name); endfunction

  protected function i2c_vif_t bus();
    i2c_sequencer s;
    if (!$cast(s, get_sequencer())) `vip_fatal("SMB_SEQ", "runs on an i2c_sequencer only")
    return s.cfg.vif;
  endfunction
  protected function bit [7:0] out_pec(bit [7:0] c);
    if (!bad_pec) return c;
    bad_pec = 0;
    begin i2c_vif_t v = bus(); v.smb_inject = 1; end
    return ~c;
  endfunction
  protected function i2c_item smb_item(bit [6:0] a, bit rd);
    i2c_item it = i2c_item::type_id::create(rd ? "smb_rd" : "smb_wr");
    it.addr = a; it.read = rd; it.stop_on_data_nack = !rd;
    return it;
  endfunction
  protected function void result(i2c_item it);
    nacked  = !it.addr_ack || (!it.read && !it.ok());
    timeout = it.timeout;
  endfunction

  // ---------------------------------------------------------------- building blocks
  // one write message; use_pec appends the PEC over address and bytes
  task wr_msg(bit [6:0] a, smb_bytes_t b, output bit ok, input bit stop = 1, input bit use_pec = 0);
    i2c_item it = smb_item(a, 0);
    if (use_pec) b.push_back(out_pec(smb_crc8_q(smb_crc8(8'h00, {a, 1'b0}), b)));
    it.data = b; it.stop = stop;
    pec_err = 0;
    send(it, ok);
    result(it);
  endtask
  // optional write part, repeated START, read. n = number of data bytes, -1 = block (count byte removed from d)
  task rd_msg(bit [6:0] a, smb_bytes_t w, bit have_w, int n, output smb_bytes_t d, output bit ok, input bit use_pec = 0);
    i2c_item  it;
    bit [7:0] c = 0;
    d.delete();
    if (have_w) begin
      wr_msg(a, w, ok, 0, 0);
      if (!ok) return;                                                // the driver already sent the STOP
      c = smb_crc8_q(smb_crc8(8'h00, {a, 1'b0}), w);
    end
    it = smb_item(a, 1);
    if (n < 0) begin it.read_block = 1; it.nread = 1; it.block_extra = use_pec; end
    else it.nread = n + use_pec;
    send(it, ok);
    result(it);
    if (!ok) return;
    d = it.data;
    if (use_pec && d.size() != 0) begin
      bit [7:0] got = d.pop_back();
      pec_err = (got != smb_crc8_q(smb_crc8(c, {a, 1'b1}), d));
      if (pec_err) ok = 0;
    end
    if (n < 0 && d.size() != 0) void'(d.pop_front());
  endtask

  // ---------------------------------------------------------------- bus protocols (6.5)
  task quick(bit [6:0] a, bit rw, output bit ok);
    i2c_item it = smb_item(a, rw);
    it.nread = 0; it.data = new[0];
    send(it, ok); result(it);
  endtask
  task send_byte(bit [6:0] a, bit [7:0] b, output bit ok); wr_msg(a, '{b}, ok, 1, pec); endtask
  task receive_byte(bit [6:0] a, output bit [7:0] b, output bit ok);
    smb_bytes_t d;
    rd_msg(a, '{}, 0, 1, d, ok, pec);
    b = d.size() ? d[0] : 8'h00;
  endtask
  task write_cmd(bit [6:0] a, bit [7:0] c, smb_bytes_t d, output bit ok);      // command and any number of data bytes
    d.push_front(c);
    wr_msg(a, d, ok, 1, pec);
  endtask
  task read_cmd(bit [6:0] a, bit [7:0] c, int n, output smb_bytes_t d, output bit ok); rd_msg(a, '{c}, 1, n, d, ok, pec); endtask

  task write_byte(bit [6:0] a, bit [7:0] c, bit [7:0] v, output bit ok);  write_cmd(a, c, '{v}, ok); endtask
  task write_word(bit [6:0] a, bit [7:0] c, bit [15:0] v, output bit ok); write_cmd(a, c, '{v[7:0], v[15:8]}, ok); endtask
  task write_32(bit [6:0] a, bit [7:0] c, bit [31:0] v, output bit ok);   write_cmd(a, c, le(v, 4), ok); endtask
  task write_64(bit [6:0] a, bit [7:0] c, bit [63:0] v, output bit ok);   write_cmd(a, c, le(v, 8), ok); endtask
  task read_byte(bit [6:0] a, bit [7:0] c, output bit [7:0] v, output bit ok);  smb_bytes_t d; read_cmd(a, c, 1, d, ok); v = from_le(d); endtask
  task read_word(bit [6:0] a, bit [7:0] c, output bit [15:0] v, output bit ok); smb_bytes_t d; read_cmd(a, c, 2, d, ok); v = from_le(d); endtask
  task read_32(bit [6:0] a, bit [7:0] c, output bit [31:0] v, output bit ok);   smb_bytes_t d; read_cmd(a, c, 4, d, ok); v = from_le(d); endtask
  task read_64(bit [6:0] a, bit [7:0] c, output bit [63:0] v, output bit ok);   smb_bytes_t d; read_cmd(a, c, 8, d, ok); v = from_le(d); endtask
  task process_call(bit [6:0] a, bit [7:0] c, bit [15:0] v, output bit [15:0] r, output bit ok);
    smb_bytes_t d;
    rd_msg(a, '{c, v[7:0], v[15:8]}, 1, 2, d, ok, pec);
    r = from_le(d);
  endtask
  task block_write(bit [6:0] a, bit [7:0] c, smb_bytes_t d, output bit ok);
    d.push_front(8'(d.size()));
    write_cmd(a, c, d, ok);
  endtask
  task block_read(bit [6:0] a, bit [7:0] c, output smb_bytes_t d, output bit ok); read_cmd(a, c, -1, d, ok); endtask
  task block_process_call(bit [6:0] a, bit [7:0] c, smb_bytes_t w, output smb_bytes_t r, output bit ok);
    w.push_front(8'(w.size()));
    w.push_front(c);
    rd_msg(a, w, 1, -1, r, ok, pec);
  endtask
  static function smb_bytes_t le(bit [63:0] v, int n); smb_bytes_t d; for (int i = 0; i < n; i++) d.push_back(v[8 * i +: 8]); return d; endfunction
  static function bit [63:0] from_le(smb_bytes_t d); bit [63:0] v = 0; foreach (d[i]) if (i < 8) v[8 * i +: 8] = d[i]; return v; endfunction

  // device -> host (the caller is the device that became a controller)
  task host_notify(bit [6:0] own_addr, bit [15:0] v, output bit ok); wr_msg(SMB_HOST_ADDR, '{{own_addr, 1'b0}, v[7:0], v[15:8]}, ok); endtask
  // who pulls SMBALERT# low? ok = 0: nobody
  task alert_response(output bit [6:0] who, output bit ok);
    smb_bytes_t d;
    rd_msg(SMB_ALERT_ADDR, '{}, 0, 1, d, ok, pec);
    who = d.size() ? d[0][7:1] : 7'h00;
  endtask

  // SCL held low for cfg.hold_low_ns (default: longer than tTIMEOUT,MAX): every device resets its bus interface
  task force_timeout(bit [6:0] a = 7'h00);
    i2c_item it = smb_item(a, 0);
    bit ok;
    it.data = new[0]; it.inject = I2C_INJ_HOLD_SCL; it.inject_byte = 0; it.inject_bit = 3;
    send(it, ok); result(it);
  endtask

  // ---------------------------------------------------------------- ARP (6.6): always with PEC
  task arp_prepare(output bit ok);   wr_msg(SMB_DEFAULT_ADDR, '{8'h01}, ok, 1, 1); endtask
  task arp_reset_all(output bit ok); wr_msg(SMB_DEFAULT_ADDR, '{8'h02}, ok, 1, 1); endtask
  task arp_reset_device(bit [6:0] a, output bit ok); wr_msg(SMB_DEFAULT_ADDR, '{{a, 1'b0}}, ok, 1, 1); endtask
  // valid = the device has a valid address
  protected task get_udid(bit [7:0] cmd, output bit [127:0] udid, output bit [6:0] addr, output bit valid, output bit ok);
    smb_bytes_t d;
    udid = '0; addr = '1; valid = 0;
    rd_msg(SMB_DEFAULT_ADDR, '{cmd}, 1, -1, d, ok, 1);
    if (d.size() != 17) begin ok = 0; return; end
    for (int i = 0; i < 16; i++) udid[8 * (15 - i) +: 8] = d[i];
    addr = d[16][7:1]; valid = (d[16] != 8'hFF);
  endtask
  task arp_get_udid(output bit [127:0] udid, output bit [6:0] addr, output bit valid, output bit ok); get_udid(8'h03, udid, addr, valid, ok); endtask
  task arp_get_udid_of(bit [6:0] a, output bit [127:0] udid, output bit ok);
    bit [6:0] x; bit v;
    get_udid({a, 1'b1}, udid, x, v, ok);
  endtask
  task arp_assign(bit [127:0] udid, bit [6:0] a, output bit ok);
    smb_bytes_t b = '{8'h04, 8'd17};
    for (int i = 15; i >= 0; i--) b.push_back(udid[8 * i +: 8]);
    b.push_back({a, 1'b0});
    wr_msg(SMB_DEFAULT_ADDR, b, ok, 1, 1);
  endtask
  // the whole process of 6.6.3.11: found[address] = UDID; `used` = addresses that must not be given away
  task arp_enumerate(bit [6:0] used[$], bit [6:0] pool[$], output bit [127:0] found[bit [6:0]]);
    bit ok, valid;
    bit [127:0] u;
    bit [6:0]   a;
    found.delete();
    arp_prepare(ok);
    if (!ok) return;
    for (int guard = 0; guard < 128; guard++) begin
      arp_get_udid(u, a, valid, ok);
      if (!ok) begin if (pec_err) continue; return; end                 // collision of identical random numbers / nobody left
      if (!valid || (u[127:126] != 2'b00 && (a inside {used}))) begin
        while (pool.size() != 0 && (pool[0] inside {used})) void'(pool.pop_front());
        if (pool.size() == 0) begin `vip_error("SMB_ARP", "no free address left in the pool") return; end
        a = pool.pop_front();
      end
      arp_assign(u, a, ok);
      if (ok) begin used.push_back(a); found[a] = u; end
    end
  endtask
endclass : smbus_base_seq

class smbus_api_seq extends smbus_base_seq;
  `uvm_object_utils(smbus_api_seq)
  bit stop_seq;
  function new(string name = "smbus_api_seq"); super.new(name); endfunction
  task body(); wait (stop_seq); endtask
endclass : smbus_api_seq

