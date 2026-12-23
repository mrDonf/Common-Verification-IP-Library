// -----------------------------------------------------------------------------
// smbus_monitor - protocol layer above i2c_monitor: one per bus
//   collects the messages START ... STOP, decodes them with the command tables of `devices` and publishes smbus_transfers.
//   protocol checks:
//     SMB_PROTO      format does not fit the protocol of the command (byte count, missing Sr, command unknown to the device
//                    but acknowledged, Host Notify format, repeated START to another device outside of PMBus)
//     SMB_BLOCK      block count does not match the bytes / more than max_block bytes
//     SMB_PEC        wrong PEC; PEC missing for a device that requires it
//     SMB_ADDR       10-bit address, write to the Alert Response Address
//     SMB_ADDR_NACK  a present device refused its own address (5.2)
//     SMB_ALERT      Alert Response Address answered although SMBALERT# is high, or not answered although it is low
//     SMB_ARP        ARP command format, PEC missing, reserved command, wrong Get UDID response
//     PMB_READ_START read of a PMBus device without a command (part II 5.4.1)
//     PMB_GROUP      group command with a read, or two commands for one device (part I 5.6.1)
//     PMB_ZONE       ZONE_READ / ZONE_WRITE with a prohibited command or format (part I 5.6.3)
//   timing checks (limits `lim`, table 2):
//     SMB_T_TIMEOUT  one SCL low period longer than tTIMEOUT,MIN
//     SMB_T_LOW_TEXT cumulative clock extension by targets, START ... STOP
//     SMB_T_LOW_CEXT cumulative clock extension by the controller within one byte
//     SMB_T_HIGH     SCL high longer than tHIGH,MAX inside a transaction
//     SMB_F_MIN      every clock period of a transaction longer than 1 / fSMB,MIN
//   Who stretches: the VIP knows its own drivers. With a VIP controller everything after its release of SCL is target time;
//   with a DUT controller everything after the last release by a VIP target is controller time.
//   Transactions that a VIP agent corrupts on purpose are counted (n_injected) and not reported.
// -----------------------------------------------------------------------------
class smbus_monitor extends uvm_component;
  `uvm_component_utils(smbus_monitor)

  i2c_vif_t      vif;
  smbus_device   devices[$];
  smbus_limits_t lim = smbus_spec_limits();
  bit            checks_en = 1'b1;
  int unsigned   max_block = 255;           // 32 for SMBus 2.0 devices
  uvm_analysis_imp  #(i2c_item, smbus_monitor) imp;
  uvm_analysis_port #(smbus_transfer) ap;
  int unsigned   n_xfer, n_err, n_injected, n_timeout;
  vip_viol_map_t viol_by_id;
  real           text_ns, cext_ns;          // extension of the last transaction / largest one of a byte

  protected bit      m_off[string];
  protected i2c_item msgs[$];
  protected bit      tmo, inj;              // of the transaction in progress
  protected logic    alert_n;               // SMBALERT# at its START

  function new(string name, uvm_component parent);
    super.new(name, parent);
    imp = new("imp", this);
    ap  = new("ap", this);
  endfunction

  function void set_check(string id, bit on); if (on) m_off.delete(id); else m_off[id] = 1; endfunction

  protected function void fail(string id, string msg);
    if (m_off.exists(id)) return;
    if (inj) begin n_injected++; return; end
    viol_by_id[id] = viol_by_id.exists(id) ? viol_by_id[id] + 1 : 1;
    n_err++;
    if (checks_en) `uvm_error(get_name(), $sformatf("[%s] %s", id, msg))
  endfunction

  function smbus_device find(bit [6:0] a);
    foreach (devices[i]) if (devices[i].addr_valid() && devices[i].address == a) return devices[i];
    return null;
  endfunction

  // ================================================================ transactions
  function void write(i2c_item t);
    msgs.push_back(t);
    if (!t.stop) return;
    inj |= vif.smb_inject;
    decode();
    msgs.delete(); tmo = 0; inj = 0; vif.smb_inject = 0;
  endfunction

  protected function smbus_transfer make(i2c_item w, i2c_item r);
    smbus_transfer x = smbus_transfer::type_id::create("smb");
    i2c_item f = (w != null) ? w : r, l = (r != null) ? r : w;
    x.addr = f.addr[6:0]; x.start_time = f.start_time; x.end_time = l.end_time; x.injected = inj; x.timeout = tmo;
    if (w != null) begin
      x.raw_w = w.data; x.addr_nack = !w.addr_ack;
      foreach (w.acks[i]) if (!w.acks[i] && x.nack_at < 0) x.nack_at = i;
    end
    if (r != null) begin x.raw_r = r.data; if (!r.addr_ack) x.addr_nack = 1; end
    x.incomplete = f.incomplete || l.incomplete || tmo;
    return x;
  endfunction
  protected function void send(smbus_transfer x);
    n_xfer++;
    `vip_info("SMB_MON", x.convert2string(), UVM_HIGH)
    ap.write(x);
  endfunction

  protected function void decode();
    int unsigned   i = 0, n_sub = 0;
    smbus_transfer subs[$];
    while (i < msgs.size()) begin
      i2c_item       w = null, r = null, m = msgs[i];
      smbus_transfer x;
      smbus_device   d;
      i++;
      if (m.addr10) begin
        fail("SMB_ADDR", "10-bit address on SMBus (6.2.2.9)");
        x = make(m.read ? null : m, m.read ? m : null); x.addr = m.addr[6:0];
        send(x); subs.push_back(x);
        continue;
      end
      if (!m.read) begin
        w = m;
        if (m.addr == PMB_ZONE_RD_ADDR && zone_bus()) begin i = decode_zone_read(i - 1); n_sub++; continue; end
        if (i < msgs.size() && msgs[i].read && !msgs[i].addr10 && msgs[i].addr == m.addr) begin r = msgs[i]; i++; end
      end else r = m;
      x = make(w, r);
      n_sub++;
      if (!x.incomplete) case (x.addr)
        SMB_ALERT_ADDR:   decode_alert(x, w);
        SMB_HOST_ADDR:    decode_host(x, r);
        SMB_DEFAULT_ADDR: decode_arp(x, w, r);
        default: begin
          d = (x.addr == PMB_ZONE_WR_ADDR && zone_bus()) ? zone_dev(x.raw_w) : find(x.addr);
          decode_std(x, w, r, d);
        end
      endcase
      if (n_sub > 1 || i < msgs.size()) x.group = 1;
      send(x);
      subs.push_back(x);
    end
    if (subs.size() > 1) check_group(subs);
  endfunction

  protected function bit zone_bus(); return zone_dev() != null; endfunction
  // a zone capable device, if possible one that supports the command
  protected function smbus_device zone_dev(smb_bytes_t wb = '{});
    smbus_device r = null;
    foreach (devices[i]) if (devices[i].zone_capable()) begin
      if (r == null) r = devices[i];
      if (devices[i].cmds.exists(devices[i].key_of(wb))) return devices[i];
    end
    return r;
  endfunction

  protected function void check_group(ref smbus_transfer subs[$]);
    foreach (subs[i]) begin
      pmbus_device p;
      smbus_device d = find(subs[i].addr);
      if (d != null && !$cast(p, d)) begin
        fail("SMB_PROTO", $sformatf("device 0x%02h addressed together with others in one transaction (only PMBus has a group command)", subs[i].addr));
        continue;
      end
      if (subs[i].raw_r.size() != 0) fail("PMB_GROUP", $sformatf("group command reads from device 0x%02h", subs[i].addr));
      for (int k = 0; k < i; k++) if (subs[k].addr == subs[i].addr)
        fail("PMB_GROUP", $sformatf("two commands for device 0x%02h in one group command", subs[i].addr));
    end
  endfunction

  // n = data bytes before the PEC. Compares the byte that follows them
  protected function void take_pec(smbus_transfer x, smb_bytes_t covered, bit [7:0] got);
    bit [7:0] c = smb_crc8_q(8'h00, covered);
    x.has_pec = 1; x.pec = got; x.pec_ok = (c == got);
    if (!x.pec_ok) fail("SMB_PEC", $sformatf("address 0x%02h: PEC 0x%02h, expected 0x%02h", x.addr, got, c));
  endfunction
  protected function smb_bytes_t cover_w(smbus_transfer x, int unsigned n);
    smb_bytes_t q = '{{x.addr, 1'b0}};
    for (int unsigned i = 0; i < n; i++) q.push_back(x.raw_w[i]);
    return q;
  endfunction
  // all bytes up to read byte n; w = there was a write part
  protected function smb_bytes_t cover_r(smbus_transfer x, bit w, int unsigned n);
    smb_bytes_t q;
    if (w) q = cover_w(x, x.raw_w.size());
    q.push_back({x.addr, 1'b1});
    for (int unsigned i = 0; i < n; i++) q.push_back(x.raw_r[i]);
    return q;
  endfunction

  // ---------------------------------------------------------------- the protocols of 6.5
  protected function void decode_std(smbus_transfer x, i2c_item w, i2c_item r, smbus_device d);
    pmbus_device  pd;
    int unsigned  h, n;
    smbus_proto_e p;
    int           total, pay;
    bit           is_pm = (d != null) && $cast(pd, d);
    x.known = (d != null);
    if (x.addr_nack) begin
      if (d != null && x.addr != PMB_ZONE_WR_ADDR) fail("SMB_ADDR_NACK", $sformatf("device 0x%02h refused its address", x.addr));
      return;
    end
    if (d == null) begin decode_unknown(x, w, r); return; end
    // ---- read without a command
    if (w == null) begin
      if (is_pm) fail("PMB_READ_START", $sformatf("device 0x%02h is read without a command", x.addr));
      n = x.raw_r.size();
      if (n == 0) begin x.proto = SMB_QUICK; x.quick_rw = 1; return; end
      x.proto = SMB_RECV_BYTE; x.rdata = '{x.raw_r[0]};
      if (is_pm) return;
      if (n > 2 || (n == 2 && !d.pec)) fail("SMB_PROTO", $sformatf("Receive Byte with %0d bytes", n));
      else if (n == 2) take_pec(x, cover_r(x, 0, 1), x.raw_r[1]);
      else if (d.pec_required) no_pec(x);
      return;
    end
    n = x.raw_w.size();
    if (n == 0) begin
      x.proto = SMB_QUICK;
      if (r != null) fail("SMB_PROTO", "repeated START without a command before it");
      return;
    end
    // ---- command
    h = d.hdr_len(x.raw_w);
    x.has_cmd = 1; x.cmd = d.key_of(x.raw_w);
    if (n < h || (x.nack_at >= 0 && x.nack_at < h)) return;                       // refused (or incomplete extended) command
    if (!d.cmds.exists(x.cmd)) begin
      fail("SMB_PROTO", $sformatf("device 0x%02h acknowledges command 0x%0h, which it does not support", x.addr, x.cmd));
      return;
    end
    pay = n - h;
    if (r == null) begin
      // ---- write
      p = d.wr_phase(x.cmd);
      if (p == SMB_NONE || d.cmds[x.cmd].wr == SMB_NONE) begin
        x.proto = d.cmds[x.cmd].rd;
        if (pay != 0 && x.nack_at < 0) fail("SMB_PROTO", $sformatf("data written to the read-only command 0x%0h", x.cmd));
        return;                                                                   // pointer write without a read: given up by the controller
      end
      x.proto = p;
      if (x.addr == PMB_ZONE_WR_ADDR && (x.cmd inside {PMB_PAGE, PMB_ZONE_CONFIG})) fail("PMB_ZONE", $sformatf("command 0x%02h is not allowed in a ZONE_WRITE", x.cmd));
      if (x.addr != PMB_ZONE_WR_ADDR && is_pm && x.cmd == PMB_ZONE_ACTIVE) fail("PMB_ZONE", "ZONE_ACTIVE written to a device address");
      total = smbus_device::wr_total(p, x.raw_w, h);
      for (int i = h + ((smb_wr_len(p) < 0) ? 1 : 0); i < n && (total < 0 || i < h + total); i++) x.wdata.push_back(x.raw_w[i]);
      if (smb_wr_len(p) < 0 && total > max_block + 1) fail("SMB_BLOCK", $sformatf("block count %0d, maximum %0d", total - 1, max_block));
      if (total >= 0 && pay == total + 1 && d.pec) begin                          // the PEC may be refused: that is an answer to it
        take_pec(x, cover_w(x, n - 1), x.raw_w[n - 1]);
        return;
      end
      if (x.nack_at >= 0) return;                                                 // refused in the middle
      if (total < 0 || pay < total) begin
        if (!is_pm) fail((total < 0 || smb_wr_len(p) < 0) ? "SMB_BLOCK" : "SMB_PROTO", $sformatf("%s of command 0x%0h ends after %0d of %0d bytes", p.name(), x.cmd, pay, total));
      end else if (pay > total) fail((smb_wr_len(p) < 0) ? "SMB_BLOCK" : "SMB_PROTO",
        $sformatf("%s of command 0x%0h with %0d bytes instead of %0d%s", p.name(), x.cmd, pay, total, d.pec ? " (+ PEC)" : ""));
      else if (d.pec_required) no_pec(x);
      return;
    end
    // ---- read
    p = d.cmds[x.cmd].rd;
    x.proto = p;
    if (p == SMB_NONE) begin fail("SMB_PROTO", $sformatf("write-only command 0x%0h is read", x.cmd)); return; end
    total = (p inside {SMB_PROC_CALL, SMB_BLOCK_PROC_CALL}) ? smbus_device::wr_total(p, x.raw_w, h) : 0;
    for (int i = h + ((p == SMB_BLOCK_PROC_CALL) ? 1 : 0); i < n; i++) x.wdata.push_back(x.raw_w[i]);
    if (x.nack_at >= 0) return;
    if (pay != total) fail((p == SMB_BLOCK_PROC_CALL) ? "SMB_BLOCK" : "SMB_PROTO",
      $sformatf("%s of command 0x%0h: %0d data bytes before the repeated START, expected %0d", p.name(), x.cmd, pay, total));
    n = x.raw_r.size();
    if (n == 0) begin fail("SMB_PROTO", "read phase without data"); return; end
    total = smb_rd_len(p);
    if (total < 0) begin
      total = 1 + x.raw_r[0];
      if (total - 1 > max_block) fail("SMB_BLOCK", $sformatf("block count %0d, maximum %0d", total - 1, max_block));
      if (p == SMB_BLOCK_PROC_CALL && x.wdata.size() + total - 1 > 255) fail("SMB_BLOCK", "block process call with more than 255 bytes (M + N)");
      for (int i = 1; i < n && i < total; i++) x.rdata.push_back(x.raw_r[i]);
    end else for (int i = 0; i < n && i < total; i++) x.rdata.push_back(x.raw_r[i]);
    if (n == total + 1 && d.pec) take_pec(x, cover_r(x, 1, n - 1), x.raw_r[n - 1]);
    else if (n > total || (n < total && !is_pm))
      fail((smb_rd_len(p) < 0) ? "SMB_BLOCK" : "SMB_PROTO", $sformatf("%s of command 0x%0h: %0d bytes read, expected %0d%s", p.name(), x.cmd, n, total, d.pec ? " (+ PEC)" : ""));
    else if (d.pec_required) no_pec(x);
  endfunction
  protected function void no_pec(smbus_transfer x);
    fail("SMB_PEC", $sformatf("no PEC in a transaction with device 0x%02h, which requires it", x.addr));
  endfunction

  // no description of the device: only the shape is known, a PEC cannot be told from data
  protected function void decode_unknown(smbus_transfer x, i2c_item w, i2c_item r);
    x.wdata = x.raw_w; x.rdata = x.raw_r;
    if (w == null) begin
      if (x.raw_r.size() == 0) begin x.proto = SMB_QUICK; x.quick_rw = 1; end
      else if (x.raw_r.size() == 1) x.proto = SMB_RECV_BYTE;
    end else if (r == null && x.raw_w.size() == 0) x.proto = SMB_QUICK;
    else if (r == null && x.raw_w.size() == 1) x.proto = SMB_SEND_BYTE;
  endfunction

  protected function void decode_host(smbus_transfer x, i2c_item r);
    x.proto = SMB_HOST_NOTIFY; x.wdata = x.raw_w;
    if (x.addr_nack || x.nack_at >= 0) return;
    if (r != null || x.raw_w.size() != 3) fail("SMB_PROTO", $sformatf("Host Notify with %0d bytes instead of 3 (device address, two data bytes, no PEC)", x.raw_w.size()));
  endfunction

  protected function void decode_alert(smbus_transfer x, i2c_item w);
    x.proto = SMB_ALERT_RESP; x.rdata = x.raw_r;
    if (w != null) begin fail("SMB_ADDR", "write to the Alert Response Address"); return; end
    if (!x.addr_nack && alert_n === 1'b1) fail("SMB_ALERT", "Alert Response Address acknowledged although SMBALERT# is not asserted");
    if (x.addr_nack && alert_n === 1'b0 && vif.smbalert_n === 1'b0) fail("SMB_ALERT", "SMBALERT# is asserted but no device answers the Alert Response Address");
    if (x.addr_nack) return;
    if (x.raw_r.size() == 2) begin take_pec(x, cover_r(x, 0, 1), x.raw_r[1]); void'(x.rdata.pop_back()); end
    else if (x.raw_r.size() != 1) fail("SMB_PROTO", $sformatf("Alert Response with %0d bytes", x.raw_r.size()));
  endfunction

  protected function void decode_arp(smbus_transfer x, i2c_item w, i2c_item r);
    bit [7:0]    c;
    int unsigned n = x.raw_w.size();
    x.proto = SMB_ARP; x.rdata = x.raw_r;
    if (w == null) begin fail("SMB_ARP", "read of the Device Default Address without a command"); return; end
    if (n == 0) return;
    c = x.raw_w[0];
    x.has_cmd = 1; x.cmd = c;
    for (int i = 1; i < n; i++) x.wdata.push_back(x.raw_w[i]);
    if (c == 8'h00 || c inside {[8'h05:8'h1F], 8'hFE, 8'hFF}) fail("SMB_ARP", $sformatf("reserved ARP command 0x%02h", c));
    if (x.addr_nack || (x.nack_at >= 0 && !(x.nack_at == n - 1 && n > 1))) return;
    if (c == 8'h03 || (c >= 8'h20 && c[0])) begin                                 // Get UDID
      if (r == null) return;
      if (n != 1) fail("SMB_ARP", "Get UDID: data before the repeated START");
      if (x.raw_r.size() != 19 || x.raw_r[0] != 17) begin
        fail("SMB_ARP", $sformatf("Get UDID: %0d bytes with count %0d, expected 17 data bytes, count 17 and a PEC", x.raw_r.size(), x.raw_r.size() ? x.raw_r[0] : 0));
        return;
      end
      if (!x.raw_r[17][0]) fail("SMB_ARP", "Get UDID: bit 0 of the device target address must be 1");
      if (c != 8'h03 && x.raw_r[17][7:1] != c[7:1]) fail("SMB_ARP", $sformatf("directed Get UDID for 0x%02h answered with address 0x%02h", c[7:1], x.raw_r[17][7:1]));
      take_pec(x, cover_r(x, 1, 18), x.raw_r[18]);
      return;
    end
    if (c == 8'h04) begin                                                         // Assign address
      if (x.nack_at >= 0 && x.nack_at != 19) return;
      if (n != 20 || x.raw_w[1] != 17) begin fail("SMB_ARP", $sformatf("Assign address with %0d bytes, count %0d (expected 17 data bytes, count 17 and a PEC)", n, (n > 1) ? x.raw_w[1] : 0)); return; end
    end else if (n != 2) begin fail("SMB_ARP", $sformatf("ARP command 0x%02h without PEC or with extra bytes", c)); return; end
    take_pec(x, cover_w(x, n - 1), x.raw_w[n - 1]);
    if (x.pec_ok && x.nack_at < 0) foreach (devices[i]) if (!devices[i].driven) follow_arp(devices[i], x.raw_w);
  endfunction
  // keeps the description of a DUT target up to date
  protected function void follow_arp(smbus_device d, smb_bytes_t wb);
    bit match = 1;
    if (!(d.arp_type inside {ARP_NONE, ARP_FIXED})) begin
      if (wb[0] == 8'h04) for (int i = 0; i < 16; i++) match &= (wb[2 + i] == d.udid[8 * (15 - i) +: 8]);
      else if (wb[0] >= 8'h20) match = d.av && (wb[0][7:1] == d.address);
      if (match) d.arp_exec(wb);
    end
  endfunction

  // from the write part at msgs[k]: control code, mask / command, then one read per responding device; returns the next index
  protected function int unsigned decode_zone_read(int unsigned k);
    i2c_item       w = msgs[k];
    bit            st = (w.data.size() != 0) && w.data[0][6];
    smbus_transfer x;
    smbus_cmd_t    c;
    int            len = 1;
    if (w.addr_ack && !w.incomplete && !tmo) begin
      if (w.data.size() != 2) fail("PMB_ZONE", $sformatf("ZONE_READ with %0d bytes before the repeated START, expected 2", w.data.size()));
      else if (w.data[0][3:0] != 0) fail("PMB_ZONE", "reserved bits of the COMMAND CONTROL CODE are set");
      if (!st && w.data.size() == 2) begin
        c = pmbus_std_cmd(w.data[1]);
        if (c.rd inside {SMB_PROC_CALL, SMB_BLOCK_PROC_CALL} || (c.wr == SMB_SEND_BYTE)) fail("PMB_ZONE", $sformatf("command 0x%02h is not allowed in a ZONE_READ", w.data[1]));
        len = smb_rd_len(c.rd);
      end
    end
    k++;
    if (k >= msgs.size() || !msgs[k].read || msgs[k].addr != PMB_ZONE_RD_ADDR) begin
      x = make(w, null); x.proto = PMB_ZONE_READ; x.wdata = x.raw_w; x.known = 1; send(x);
      return k;
    end
    while (k < msgs.size() && msgs[k].read && msgs[k].addr == PMB_ZONE_RD_ADDR) begin
      int n, need;
      x = make(w, msgs[k]);
      x.proto = PMB_ZONE_READ; x.known = 1; x.wdata = x.raw_w; x.rdata = x.raw_r;
      n = x.raw_r.size();
      if (!x.addr_nack && !x.incomplete && len != 0 && n != 0) begin
        need = ((len < 0) ? 1 + x.raw_r[0] : len) + 2;                            // data, address + PAGE STATUS, page
        if (n == need + 1) begin take_pec(x, cover_r(x, 0, n - 1), x.raw_r[n - 1]); void'(x.rdata.pop_back()); end
        else if (n != need) fail("PMB_ZONE", $sformatf("ZONE_READ response of %0d bytes, expected %0d (+ PEC)", n, need));
        if (!x.raw_r[need - 2][0] && x.raw_r[need - 1] != 8'hFF) fail("PMB_ZONE", "ZONE_READ response with PAGE STATUS 0 and a page other than FFh");
      end
      send(x);
      k++;
    end
    return k;
  endfunction

  // ================================================================ clock time-outs
  task run_phase(uvm_phase phase);
    fork
      clock();
      forever begin @(vif.start_ev); if (!vif.start_is_rs) alert_n = vif.smbalert_n; end
      watch_timeout();
      forever begin                                                              // STOP right after a repeated START, bus given up without STOP
        @(negedge vif.bus_busy); #(1ps);
        if (msgs.size() != 0 && !vif.bus_busy) begin
          msgs[msgs.size() - 1].incomplete = 1;
          inj |= vif.smb_inject; decode();
          msgs.delete(); tmo = 0; inj = 0; vif.smb_inject = 0;
        end
      end
      forever begin @(negedge vif.rst_n); foreach (devices[i]) if (!devices[i].driven) devices[i].power_on(); end
    join
  endtask

  protected task watch_timeout();
    forever begin
      bit hit = 0;
      wait (vif.scl_f === 1'b0);
      fork begin
        fork
          wait (vif.scl_f === 1'b1);
          begin #(lim.t_timeout_min * 1ns + 1ns); hit = 1; end
        join_any
        disable fork;
      end join
      if (hit) begin
        n_timeout++;
        if (vif.bus_busy) tmo = 1;
        if (!vif.inject_active) fail("SMB_T_TIMEOUT", $sformatf("SCL held low longer than %0.3f ms", lim.t_timeout_min / 1.0e6));
        wait (vif.scl_f === 1'b1 || vif.rst_n === 1'b0);
      end
    end
  endtask

  protected task clock();
    realtime t_st = 0, t_fall = 0, t_rise = 0, t_mrel = 0, t_trel = 0, prev = -1.0;
    real     ref_low = 1.0e12, text = 0, cext = 0, cext_max = 0, per_min = 1.0e12;
    int      nclk = 0, n_per = 0;
    bit      vip_ctrl = 0, act = 0, m_low = 0, t_low = 0, low_inj = 0, bad_text = 0;
    logic    scl_p = 1'b1;
    bit      busy_p = 0;
    forever begin
      logic scl;
      @(vif.scl_f or vif.drv_scl_oe or vif.bus_busy or vif.start_ev or negedge vif.rst_n);
      if (vif.rst_n !== 1'b1) begin
        act = 0; msgs.delete(); tmo = 0; inj = 0; scl_p = 1'b1; busy_p = 0;
        continue;
      end
      begin                                                                      // VIP drivers (true times)
        bit m = |(vif.drv_scl_oe & vif.drv_is_mst), t = |(vif.drv_scl_oe & ~vif.drv_is_mst);
        if (m_low && !m) t_mrel = $realtime;
        if (t_low && !t) t_trel = $realtime;
        m_low = m; t_low = t;
        if (m && act) vip_ctrl = 1;
      end
      if (vif.bus_busy && !busy_p) begin                                         // START
        act = 1; ref_low = 1.0e12; text = 0; cext = 0; cext_max = 0; per_min = 1.0e12; nclk = 0; n_per = 0; prev = -1.0; bad_text = 0;
        vip_ctrl = m_low; t_rise = vif.t_start;
      end
      if (vif.t_start != t_st) begin t_st = vif.t_start; nclk = 0; end               // also a repeated START: a new byte
      scl = vif.scl_f;
      if (scl !== scl_p && act) begin
        realtime now = $realtime - vif.t_sp;
        if (scl === 1'b0) begin
          if ((now - t_rise) / 1ns > lim.t_high_max && !vif.inject_active)
            fail("SMB_T_HIGH", $sformatf("SCL high for %0.1f us, maximum %0.1f us", (now - t_rise) / 1us, lim.t_high_max / 1.0e3));
          t_fall = now; low_inj = 0;
        end else if (scl === 1'b1) begin
          real     low = (now - t_fall) / 1ns, c = 0, t = 0;
          realtime t0;
          low_inj = vif.inject_active;
          if (low < ref_low) ref_low = low;
          t0 = t_fall + ref_low * 1ns;
          if (vip_ctrl) begin
            realtime tr = (t_mrel > t_fall) ? t_mrel : t_fall;
            t = (now - tr) / 1ns;
            if (tr > t0) c = (tr - t0) / 1ns;
          end else begin
            realtime tr = (t_trel > t_fall) ? t_trel : t_fall;
            if (tr > t0) t = (tr - t0) / 1ns; else tr = t0;
            c = (now - tr) / 1ns;
          end
          if (vif.n_drv != 0 && !low_inj) begin text += (t > 0.01) ? t : 0.0; cext += (c > 0.01) ? c : 0.0; end
          if (prev >= 0 && (now - prev) / 1ns < per_min) per_min = (now - prev) / 1ns;
          if (prev >= 0) n_per++;
          prev = now; t_rise = now;
          nclk++;
          if (cext > cext_max) cext_max = cext;
          if (cext > lim.t_low_cext) begin
            fail("SMB_T_LOW_CEXT", $sformatf("the controller extends the clock by %0.3f ms within one byte, maximum %0.3f ms", cext / 1.0e6, lim.t_low_cext / 1.0e6));
            cext = 0;
          end
          if (nclk % 9 == 0) cext = 0;                                           // the acknowledge clock ends the interval
          if (text > lim.t_low_text && !bad_text) begin
            bad_text = 1;
            fail("SMB_T_LOW_TEXT", $sformatf("targets extended the clock by %0.3f ms since the START, maximum %0.3f ms", text / 1.0e6, lim.t_low_text / 1.0e6));
          end
        end
      end
      scl_p = scl;
      if (!vif.bus_busy && busy_p) begin                                         // STOP
        act = 0; text_ns = text; cext_ns = cext_max;
        if (n_per >= 8 && per_min > 1.0e6 / lim.f_min_khz + 0.01)
          fail("SMB_F_MIN", $sformatf("shortest clock period %0.1f us: below fSMB,MIN = %0.1f kHz", per_min / 1.0e3, lim.f_min_khz));
      end
      busy_p = vif.bus_busy;
    end
  endtask

  function void report_phase(uvm_phase phase);
    `vip_info("SMB_MON", $sformatf("transactions=%0d errors=%0d corrupted on purpose=%0d time-outs=%0d", n_xfer, n_err, n_injected, n_timeout), UVM_LOW)
    foreach (viol_by_id[id]) `vip_info("SMB_MON", $sformatf("  %s x%0d", id, viol_by_id[id]), UVM_LOW)
  endfunction
endclass : smbus_monitor
