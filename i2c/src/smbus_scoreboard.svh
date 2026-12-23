// -----------------------------------------------------------------------------
// smbus_scoreboard - transactions of smbus_monitor against
//   * expect_xfer(): expectations of the test, in order (DUT = controller): SMB_SB_MISMATCH, SMB_SB_MISSING; SMB_SB_EXTRA when
//     strict = 1
//   * the smbus_device models of DUT targets (dut_dev): every accepted write is executed on the model, reads of registers with
//     a known value must return it: SMB_SB_DATA. ignore(address, command) excludes volatile or read-only registers
// -----------------------------------------------------------------------------
class smbus_scoreboard extends uvm_subscriber #(smbus_transfer);
  `uvm_component_utils(smbus_scoreboard)
  smbus_transfer exp_q[$];
  bit            strict = 1'b0;             // every transaction needs an expectation
  smbus_device   dut_dev[$];
  int unsigned   n_match, n_mismatch, n_checked, n_unknown, n_data_err;
  protected bit  m_ign[int unsigned];

  function new(string name, uvm_component parent); super.new(name, parent); endfunction

  function void expect_xfer(smbus_proto_e proto, bit [6:0] addr, int unsigned cmd = 0, smb_bytes_t w = '{}, smb_bytes_t r = '{}, bit pec = 0, bit addr_nack = 0, int nack_at = -1);
    smbus_transfer x = smbus_transfer::type_id::create("exp");
    x.proto = proto; x.addr = addr; x.cmd = cmd; x.wdata = w; x.rdata = r; x.has_pec = pec; x.pec_ok = pec;
    x.addr_nack = addr_nack; x.nack_at = nack_at;
    exp_q.push_back(x);
  endfunction
  function void ignore(bit [6:0] addr, int unsigned cmd); m_ign[{addr, cmd[15:0]}] = 1; endfunction

  protected function bit same(smbus_transfer e, smbus_transfer t);
    if (e.addr != t.addr || e.addr_nack != t.addr_nack || t.incomplete) return 0;
    if (e.addr_nack) return 1;
    return e.proto == t.proto && e.cmd == t.cmd && e.wdata == t.wdata && e.rdata == t.rdata && e.has_pec == t.has_pec &&
           e.pec_ok == t.pec_ok && e.nack_at == t.nack_at;
  endfunction

  function void write(smbus_transfer t);
    foreach (dut_dev[i]) model(dut_dev[i], t);
    if (exp_q.size() != 0) begin
      if (same(exp_q[0], t)) n_match++;
      else begin n_mismatch++; `vip_error("SMB_SB_MISMATCH", $sformatf("expected {%s} got {%s}", exp_q[0].convert2string(), t.convert2string())) end
      void'(exp_q.pop_front());
    end else if (strict) begin
      n_mismatch++;
      `vip_error("SMB_SB_EXTRA", $sformatf("transaction without expectation: %s", t.convert2string()))
    end
  endfunction

  protected function void model(smbus_device d, smbus_transfer t);
    if (!d.addr_valid() || !t.good() || !t.has_cmd) return;
    if (t.addr == PMB_ZONE_WR_ADDR && d.zone_capable()) begin
      bit ok = 1;
      smb_bytes_t wb;
      foreach (t.raw_w[i]) if (i < t.raw_w.size() - (t.has_pec ? 1 : 0)) begin wb.push_back(t.raw_w[i]); ok &= d.zone_wr_accept(wb, 8'h00); end
      if (ok) d.zone_wr_exec(wb);
      return;
    end
    if (t.addr != d.address || !d.cmds.exists(t.cmd)) return;
    if (t.raw_r.size() == 0) begin
      void'(d.exec_write(t.raw_w));
    end else if (!m_ign.exists({d.address, t.cmd[15:0]})) begin
      if (!d.predictable(t.cmd)) n_unknown++;
      else begin
        smb_bytes_t e = d.expected(t.cmd);
        if (smb_rd_len(d.cmds[t.cmd].rd) < 0) void'(e.pop_front());
        n_checked++;
        if (e != t.rdata) begin
          n_data_err++;
          `vip_error("SMB_SB_DATA", $sformatf("device 0x%02h command 0x%0h returned%s, expected%s", d.address, t.cmd, smbus_transfer::hex(t.rdata), smbus_transfer::hex(e)))
        end
      end
    end
  endfunction

  function void check_phase(uvm_phase phase);
    if (exp_q.size() != 0) `vip_error("SMB_SB_MISSING", $sformatf("%0d expected transaction(s) never happened, first: %s", exp_q.size(), exp_q[0].convert2string()))
  endfunction
  function void report_phase(uvm_phase phase);
    `vip_info("SMB_SB", $sformatf("matched=%0d mismatches=%0d model reads checked=%0d (unknown value %0d) wrong=%0d", n_match, n_mismatch, n_checked, n_unknown, n_data_err), UVM_LOW)
  endfunction
endclass : smbus_scoreboard
