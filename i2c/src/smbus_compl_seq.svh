// -----------------------------------------------------------------------------
// smbus_target_compliance_seq - run it on the sequencer of a VIP controller whose bus has the DUT target
//   dut   description of the DUT (the object given to smbus_env_cfg.dut_dev); its command table selects the checks
//   rw    commands that may be written with any value and read back (default: every command of the table with matching write
//         and read protocols; restrict it for a real device)
//   Every failure is an SMB_COMPL error.
// -----------------------------------------------------------------------------
class smbus_target_compliance_seq extends pmbus_base_seq;
  `uvm_object_utils(smbus_target_compliance_seq)
  smbus_device dut;
  int unsigned rw[$];
  bit          check_timeout = 1, check_arp = 1;
  bit [6:0]    arp_addr = 7'h5A;                 // address given to the device in the ARP check
  int unsigned n_checks, n_fail;

  function new(string name = "smbus_target_compliance_seq"); super.new(name); endfunction

  protected function void check(bit cond, string what);
    n_checks++;
    if (!cond) begin n_fail++; `vip_error("SMB_COMPL", what) end
  endfunction

  protected function smb_bytes_t cmd_bytes(int unsigned key); return (key > 255) ? '{key[15:8], key[7:0]} : '{key[7:0]}; endfunction
  protected function smb_bytes_t pattern(int unsigned key);
    int l = smb_wr_len(dut.cmds[key].wr);
    smb_bytes_t d;
    if (l < 0) l = $urandom_range(1, 8);
    repeat (l) d.push_back($urandom);
    return d;
  endfunction
  // the write part of a command: data, blocks with their count
  protected function smb_bytes_t wr_bytes(int unsigned key, smb_bytes_t d);
    if (smb_wr_len(dut.cmds[key].wr) < 0) d.push_front(8'(d.size()));
    return {cmd_bytes(key), d};
  endfunction
  protected task get(int unsigned key, bit p, output smb_bytes_t d, output bit ok);
    rd_msg(dut.address, cmd_bytes(key), 1, smb_rd_len(dut.cmds[key].rd), d, ok, p);
  endtask
  protected task verify(int unsigned key, smb_bytes_t e, string what);
    smb_bytes_t d; bit ok;
    get(key, dut.pec, d, ok);
    check(ok, $sformatf("%s: read of command 0x%0h failed%s", what, key, pec_err ? " (wrong PEC)" : ""));
    check(d == e, $sformatf("%s: command 0x%0h returns%s instead of%s", what, key, smbus_transfer::hex(d), smbus_transfer::hex(e)));
  endtask
  protected virtual task check_flag(smbus_fault_e f, string what); endtask         // PMBus: status bits
  protected virtual task prologue(); endtask

  protected task registers();
    foreach (rw[i]) begin
      smb_bytes_t d = pattern(rw[i]), e = pattern(rw[i]), q;
      i2c_vif_t   v0;
      bit ok;
      if (dut.pec_required) begin
        wr_msg(dut.address, wr_bytes(rw[i], e), ok, 1, 1);
        check(ok, $sformatf("write of command 0x%0h with PEC refused", rw[i]));
        v0 = bus(); v0.smb_inject = 1;
        wr_msg(dut.address, wr_bytes(rw[i], d), ok, 1, 0);
        verify(rw[i], e, "after a write without the required PEC");
        continue;
      end
      wr_msg(dut.address, wr_bytes(rw[i], d), ok, 1, 0);                           // a device must work without PEC ...
      check(ok, $sformatf("write of command 0x%0h without PEC refused", rw[i]));
      get(rw[i], 0, q, ok);
      check(ok && q == d, $sformatf("command 0x%0h without PEC: read%s, written%s", rw[i], smbus_transfer::hex(q), smbus_transfer::hex(d)));
      if (!dut.pec) continue;
      wr_msg(dut.address, wr_bytes(rw[i], e), ok, 1, 1);                           // ... and with it
      check(ok, $sformatf("write of command 0x%0h with PEC refused", rw[i]));
      verify(rw[i], e, "after a write with PEC");
    end
  endtask

  // disturbed writes must not change anything
  protected task disturbed();
    foreach (rw[i]) if (i < 6) begin
      smb_bytes_t keep = pattern(rw[i]), d, w;
      bit ok;
      i2c_item it;
      wr_msg(dut.address, wr_bytes(rw[i], keep), ok, 1, dut.pec);
      d = pattern(rw[i]);
      if (dut.pec) begin
        bad_pec = 1;
        wr_msg(dut.address, wr_bytes(rw[i], d), ok, 1, 1);
        check_flag(SMF_PEC, "write with a wrong PEC");
        verify(rw[i], keep, "after a write with a wrong PEC");
      end
      w = wr_bytes(rw[i], d);
      if (w.size() > cmd_bytes(rw[i]).size() + 1 || smb_wr_len(dut.cmds[rw[i]].wr) > 0) begin
        it = smb_item(dut.address, 0);                                             // STOP in the middle of the last data byte
        it.data = w; it.inject = I2C_INJ_STOP_MID; it.inject_byte = w.size(); it.inject_bit = 4;
        send(it, ok);
        check_flag(SMF_FEW_BITS, "STOP in the middle of a byte");
        verify(rw[i], keep, "after a write that was cut in a data byte");
      end
    end
  endtask

  protected task commands();
    int unsigned bad = 0, tried = 0;
    bit ok;
    for (int c = 0; c < 254 && tried < 8; c++) if (!dut.cmds.exists(c)) begin
      tried++;
      wr_msg(dut.address, '{8'(c)}, ok, 1, 0);
      if (ok) bad++;
      check_flag(SMF_BAD_CMD, $sformatf("unsupported command 0x%02h", c));
    end
    check(bad == 0, $sformatf("%0d of %0d unsupported commands acknowledged (5.2: invalid commands must be refused)", bad, tried));
    repeat (20) begin                                                              // never too busy to acknowledge the address
      quick_probe(ok);
      check(ok, "address not acknowledged");
    end
  endtask
  // any read, else a Quick Command
  protected task quick_probe(output bit ok);
    smb_bytes_t d;
    foreach (dut.cmds[k]) if (!(dut.cmds[k].rd inside {SMB_NONE, SMB_PROC_CALL, SMB_BLOCK_PROC_CALL})) begin get(k, dut.pec_required, d, ok); return; end
    quick(dut.address, 0, ok);
  endtask

  // SCL held low longer than tTIMEOUT,MAX in the middle of a read: the device must release the bus and accept a new START
  protected task time_outs();
    i2c_vif_t   v = bus();
    smb_bytes_t keep;
    int unsigned key;
    bit ok;
    if (rw.size() == 0) return;
    key = rw[0];
    keep = pattern(key);
    foreach (keep[i]) keep[i] = 8'h00;                                             // the device drives SDA low when SCL is held
    wr_msg(dut.address, wr_bytes(key, keep), ok, 1, dut.pec);
    for (int k = 0; k < 2; k++) begin
      i2c_item it = smb_item(dut.address, k == 1);
      if (k == 1) begin
        wr_msg(dut.address, cmd_bytes(key), ok, 0, 0);
        it.nread = 2; it.inject_byte = 1;
      end else begin it.data = wr_bytes(key, pattern(key)); it.inject_byte = it.data.size(); end
      it.inject = I2C_INJ_HOLD_SCL; it.inject_bit = 2;
      fork
        send(it, ok);
        begin
          i2c_sequencer s;
          void'($cast(s, get_sequencer()));
          wait (v.inject_active); #(s.cfg.hold_low_ns / 1.045 * 1ns);              // hold_low_ns = 1.05 tTIMEOUT,MAX
          if (k == 1) check(v.sda === 1'b1, "SDA still driven tTIMEOUT,MAX after SCL went low");
        end
      join
      check_flag(SMF_TIMEOUT, "clock low time-out");
      verify(key, keep, (k == 1) ? "after a time-out in a read" : "after a time-out in a write");
    end
  endtask

  protected task arp();
    bit [127:0] u;
    bit [6:0]   a, home;
    bit         ok, valid;
    if (!dut.arp_member()) begin
      if (dut.arp_type == ARP_FIXED) begin arp_get_udid_of(dut.address, u, ok); check(ok && u == dut.udid, "directed Get UDID wrong"); end
      return;
    end
    arp_prepare(ok);               check(ok, "Prepare to ARP not acknowledged");
    arp_get_udid(u, a, valid, ok); check(ok, "Get UDID (general) failed");
    check(u == dut.udid || dut.arp_type == ARP_RANDOM, $sformatf("UDID %032h, expected %032h", u, dut.udid));
    dut.udid = u;
    check(u[125:121] == 0 && u[119:118] == 0 && u[117:115] == 3'b001, "reserved bits or version of the UDID wrong (6.6.1)");
    check(valid == dut.av, "device target address field does not reflect the AV flag");
    home = dut.address;
    arp_assign(u ^ 128'h1, arp_addr, ok);  check(!ok, "Assign address with another UDID completely acknowledged");
    bad_pec = 1;
    arp_assign(u, arp_addr, ok);           check(!ok, "Assign address with a wrong PEC acknowledged");
    arp_get_udid(u, a, valid, ok);         check(ok, "the device left ARP although no address was assigned");
    arp_assign(u, arp_addr, ok);           check(ok, "Assign address refused");
    arp_get_udid(u, a, valid, ok);         check(!ok, "a device with AR = 1 answers Get UDID (general)");
    a = (dut.arp_type == ARP_FIXED_DISC) ? home : arp_addr;
    check(dut.address == a, "description and device disagree");
    arp_get_udid_of(a, u, ok);             check(ok && u == dut.udid, "directed Get UDID at the assigned address failed");
    quick_probe(ok);                       check(ok, "the device does not answer at the assigned address");
    if (a != home) begin wr_msg(home, '{8'h00}, ok); check(!ok, "the device still answers at its old address"); end
    arp_prepare(ok);
    arp_get_udid(u, a, valid, ok);         check(ok, "Prepare to ARP does not clear the AR flag");
    arp_assign(u, home, ok);               check(ok, "second Assign address refused");
    if (dut.arp_type inside {ARP_NON_PTA, ARP_RANDOM}) begin
      arp_reset_device(home, ok);          check(ok, "Reset device (directed) refused");
      arp_get_udid_of(home, u, ok);        check(!ok, "volatile address still valid after Reset device");
      arp_get_udid(u, a, valid, ok);       check(ok && !valid, "Get UDID after Reset device");
      arp_assign(u, home, ok);
    end
  endtask

  task body();
    if (dut == null) `vip_fatal("SMB_COMPL", "dut not set")
    if (rw.size() == 0) foreach (dut.cmds[k])
      if (dut.cmds[k].wr != SMB_NONE && dut.cmds[k].rd != SMB_NONE && smb_wr_len(dut.cmds[k].wr) == smb_rd_len(dut.cmds[k].rd) &&
          !(dut.cmds[k].rd inside {SMB_PROC_CALL, SMB_BLOCK_PROC_CALL}) && dut.cmds[k].wr != SMB_SEND_BYTE && rw_allowed(k)) rw.push_back(k);
    pec = dut.pec;
    prologue();
    registers();
    disturbed();
    commands();
    if (check_timeout) time_outs();
    if (check_arp) arp();
    special();
    `vip_info("SMB_COMPL", $sformatf("target 0x%02h: %0d checks, %0d failed", dut.address, n_checks, n_fail), UVM_LOW)
  endtask
  protected virtual function bit rw_allowed(int unsigned key); return 1; endfunction
  protected virtual task special(); endtask
endclass : smbus_target_compliance_seq

// -----------------------------------------------------------------------------
// pmbus_target_compliance_seq - the checks above plus the fault reporting of PMBus (part II sections 10, 11, 15, 17)
//   dut must be a pmbus_device. rw defaults to USER_DATA_00..15 and, if allowed with limits_rw = 1, the limit commands
// -----------------------------------------------------------------------------
class pmbus_target_compliance_seq extends smbus_target_compliance_seq;
  `uvm_object_utils(pmbus_target_compliance_seq)
  bit limits_rw = 0;
  bit check_status = 1;                      // STATUS_CML supported
  function new(string name = "pmbus_target_compliance_seq"); super.new(name); endfunction

  protected virtual function bit rw_allowed(int unsigned key);
    return (key inside {[PMB_USER_DATA_00:PMB_USER_DATA_15]}) || (limits_rw && key inside {[PMB_VOUT_OV_FAULT_LIMIT:PMB_PIN_OP_WARN_LIMIT]});
  endfunction

  protected task prologue();
    bit ok;
    clear_faults(dut.address, ok);
    check(ok, "CLEAR_FAULTS refused");
  endtask

  protected virtual task check_flag(smbus_fault_e f, string what);
    bit [7:0]  cml, want;
    bit [15:0] w;
    bit        ok, keep = pec;
    if (!check_status) return;
    pec = dut.pec;
    case (f)
      SMF_PEC:                  want = 8'h20;
      SMF_BAD_CMD:              want = 8'h80;
      SMF_BAD_DATA, SMF_TOO_MANY: want = 8'h40;
      SMF_TIMEOUT:              want = 8'h00;                                // left to the device
      default:                  want = 8'h02;
    endcase
    read_byte(dut.address, PMB_STATUS_CML, cml, ok);
    check(ok && (cml & want) == want, $sformatf("%s: STATUS_CML 0x%02h, expected 0x%02h", what, cml, want));
    read_word(dut.address, PMB_STATUS_WORD, w, ok);
    check(ok && w[1] == (cml != 0), $sformatf("%s: STATUS_WORD 0x%04h, CML bit does not follow STATUS_CML 0x%02h", what, w, cml));
    if (want != 0) begin
      write_byte(dut.address, PMB_STATUS_CML, want, ok);                      // write 1 to clear
      read_byte(dut.address, PMB_STATUS_CML, cml, ok);
      check((cml & want) == 0, $sformatf("%s: STATUS_CML bit 0x%02h not cleared by writing 1", what, want));
    end
    clear_faults(dut.address, ok);
    pec = keep;
  endtask

  protected virtual task special();
    i2c_vif_t    v = bus();
    bit [6:0]    a = dut.address;
    bit [7:0]    b, q;
    bit [15:0]   w;
    smb_bytes_t  d;
    bit          ok;
    int unsigned key = rw.size() ? rw[0] : PMB_USER_DATA_00;
    pec = dut.pec;
    clear_faults(a, ok);
    // ---- discovery
    read_byte(a, PMB_PMBUS_REVISION, b, ok);    check(ok, "PMBUS_REVISION not readable");
    if (dut.cmds.exists(PMB_CAPABILITY)) begin
      read_byte(a, PMB_CAPABILITY, b, ok);
      check(ok && b[7] == dut.pec && b[6:5] != 2'b11, $sformatf("CAPABILITY 0x%02h does not fit the description", b));
    end
    if (dut.cmds.exists(PMB_QUERY)) for (int c = 0; c < 256; c += 7) begin
      smbus_cmd_t x;
      bit sup = dut.cmds.exists(c);
      if (sup) x = dut.cmds[c];
      query(a, c, q, ok);
      check(ok && q[7] == sup, $sformatf("QUERY(0x%02h) = 0x%02h, command %s", c, q, sup ? "supported" : "not supported"));
      if (sup) check(q[6:5] == {x.wr != SMB_NONE, x.rd != SMB_NONE}, $sformatf("QUERY(0x%02h) = 0x%02h: read / write support wrong", c, q));
    end
    // ---- data transmission faults
    d = cmd_bytes(PMB_WRITE_PROTECT);
    d.push_back(8'h00);
    if (dut.pec) d.push_back(smb_crc8_q(smb_crc8(8'h00, {a, 1'b0}), d));
    d.push_back(8'h66);
    v.smb_inject = 1;                                                         // the monitor must not report it
    wr_msg(a, d, ok, 1, 0);
    check(!ok, "more data bytes than expected acknowledged");
    check_flag(SMF_TOO_MANY, "too many bytes written (10.8.5)");
    v.smb_inject = 1;
    rd_msg(a, cmd_bytes(PMB_STATUS_BYTE), 1, 4, d, ok, 0);
    check(ok && d.size() == 4 && d[2] == 8'hFF && d[3] == 8'hFF, "a device must return FFh when too many bytes are read (10.8.6)");
    check_flag(SMF_OVER_READ, "too many bytes read (10.8.6)");
    begin                                                                     // read without a command (10.9.1)
      i2c_item it = smb_item(a, 1);
      it.nread = 1;
      v.smb_inject = 1;
      send(it, ok);
      check(it.addr_ack && it.data.size() == 1 && it.data[0] == 8'hFF, "read bit set after the START: address must be acknowledged and FFh returned (10.9.1)");
      check_flag(SMF_READ_START, "read bit set after the START (10.9.1)");
    end
    // ---- SMBALERT# and Alert Response
    if (dut.ara_en) begin
      bit [6:0] who;
      wr_msg(a, '{8'h0D}, ok, 1, 0);                                         // reserved command
      #(10us);
      check(v.smbalert_n === 1'b0, "SMBALERT# not asserted after a fault");
      alert_response(who, ok);
      check(ok && who == a, $sformatf("Alert Response Address: %s 0x%02h", ok ? "answered by" : "no valid answer,", who));
      #(1us);
      check(v.smbalert_n === 1'b1, "SMBALERT# still asserted after the Alert Response");
      read_byte(a, PMB_STATUS_CML, b, ok);
      check(b[7], "the Alert Response must not clear the status bits");
      clear_faults(a, ok);
      if (dut.cmds.exists(PMB_SMBALERT_MASK)) begin
        set_alert_mask(a, PMB_STATUS_CML, 8'hFF, ok); check(ok, "SMBALERT_MASK refused");
        get_alert_mask(a, PMB_STATUS_CML, b, ok);     check(ok && b == 8'hFF, "SMBALERT_MASK not read back");
        wr_msg(a, '{8'h0D}, ok, 1, 0);
        #(10us);
        check(v.smbalert_n === 1'b1, "SMBALERT# asserted for a masked bit");
        clear_faults(a, ok);
        set_alert_mask(a, PMB_STATUS_CML, 8'h00, ok);
      end
    end
    // ---- a group command is executed at the STOP (one device: nothing may happen before it)
    begin
      smb_bytes_t x = pattern(key), y = pattern(key);
      group_t     g[$];
      wr_msg(a, wr_bytes(key, x), ok, 1, pec);
      g.push_back('{a, wr_bytes(key, y)});
      group(g, ok);
      check(ok, "group command refused");
      verify(key, y, "after a group command");
    end
    read_word(a, PMB_STATUS_WORD, w, ok);
    check(ok && !w[1], $sformatf("communication fault reported for correct traffic (STATUS_WORD 0x%04h)", w));
  endtask
endclass : pmbus_target_compliance_seq
