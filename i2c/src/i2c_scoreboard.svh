// -----------------------------------------------------------------------------
// i2c_scoreboard - message scoreboard: expected messages (from master drivers or a test, expect_msg()) against the
//   messages decoded by a monitor. Compared: address and its length, direction, speed mode, data bytes, acknowledges,
//   repeated START and STOP (expect_msg(): STOP only when the caller gives it).
//   Not expected / not compared: messages lost in arbitration, aborted or cut by an injected START / STOP.
//   in_order = 0: a message may match any expectation in the queue (several masters)
// -----------------------------------------------------------------------------
class i2c_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(i2c_scoreboard)

  `uvm_analysis_imp_decl(_exp)
  `uvm_analysis_imp_decl(_act)
  uvm_analysis_imp_exp #(i2c_item, i2c_scoreboard) exp_imp;
  uvm_analysis_imp_act #(i2c_item, i2c_scoreboard) act_imp;

  typedef struct { i2c_item it; int stop; int rs; bit drv; } exp_t;      // stop / rs: -1 = not checked; drv: from a VIP master
  exp_t        exp_q[$];
  bit          compare_acks = 1'b1;
  bit          in_order = 1'b1;
  int unsigned n_match, n_mismatch, n_arb_lost, n_not_compared, n_shared;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    exp_imp = new("exp_imp", this);
    act_imp = new("act_imp", this);
  endfunction

  function void write_exp(i2c_item t);
    exp_t e;
    if (t.arb_lost) begin n_arb_lost++; return; end
    if (t.aborted || t.inject inside {I2C_INJ_STOP_MID, I2C_INJ_VOID}) begin n_not_compared++; return; end
    e.it = t; e.stop = t.stop; e.rs = t.repeated_start; e.drv = 1;
    exp_q.push_back(e);
  endfunction

  // stop: 1 = ends with STOP, 0 = with a repeated START, -1 = not checked
  // nack_at: data byte that is not acknowledged; -1 = none for a write, the last one for a read
  function void expect_msg(bit [9:0] addr, bit read, bit [7:0] data[$], bit addr_ack = 1, bit addr10 = 0, int stop = -1,
                           int nack_at = -1, bit hs = 0);
    exp_t e;
    e.it = i2c_item::type_id::create("exp");
    e.it.addr = addr; e.it.read = read; e.it.data = data; e.it.addr_ack = addr_ack; e.it.addr10 = addr10; e.it.hs = hs;
    e.it.stop = (stop != 0);
    e.it.acks = new[data.size()];
    foreach (e.it.acks[i]) e.it.acks[i] = (nack_at >= 0) ? (i != nack_at) : !(read && i == data.size() - 1);
    e.stop = stop; e.rs = -1; e.drv = 0;
    exp_q.push_back(e);
  endfunction

  protected function bit same(exp_t x, i2c_item t);
    i2c_item e = x.it;
    if (e.read != t.read || e.addr_ack != t.addr_ack || e.addr10 != t.addr10 || e.hs != t.hs) return 0;
    if (x.stop >= 0 && t.stop != x.stop) return 0;
    if (x.rs >= 0 && t.repeated_start != x.rs) return 0;
    if (!e.addr_ack) begin
      // an address that nobody acknowledged carries no data; of a refused 10-bit header only A9:A8 may be on the wire
      if (e.addr10) return (e.addr[9:8] == t.addr[9:8]) && (t.addr[7:0] == 0 || t.addr[7:0] == e.addr[7:0]);
      return e.addr == t.addr;
    end
    return e.addr == t.addr && e.data == t.data && (!compare_acks || e.acks == t.acks);
  endfunction

  function void write_act(i2c_item t);
    int k = -1;
    if (t.incomplete) begin n_not_compared++; return; end
    foreach (exp_q[i]) if (k < 0 && (i == 0 || !in_order) && same(exp_q[i], t)) k = i;
    if (k >= 0) begin
      bit drv = exp_q[k].drv;
      n_match++;
      exp_q.delete(k);
      // two masters that send the identical message at the same time both complete it (3.1.8): one message on the bus
      if (drv) for (int i = exp_q.size() - 1; i >= 0; i--)
        if (exp_q[i].drv && exp_q[i].it.start_time <= t.end_time && exp_q[i].it.end_time >= t.start_time && same(exp_q[i], t)) begin
          exp_q.delete(i);
          n_shared++;
        end
      return;
    end
    n_mismatch++;
    if (exp_q.size() == 0) `vip_error("I2C_SB_EXTRA", $sformatf("message without expectation: %s", t.convert2string()))
    else if (in_order) begin
      `vip_error("I2C_SB_MISMATCH", $sformatf("expected {%s} got {%s}", exp_q[0].it.convert2string(), t.convert2string()))
      void'(exp_q.pop_front());
    end else `vip_error("I2C_SB_MISMATCH", $sformatf("none of %0d expected messages matches {%s}", exp_q.size(), t.convert2string()))
  endfunction

  function void check_phase(uvm_phase phase);
    if (exp_q.size() != 0) `vip_error("I2C_SB_MISSING", $sformatf("%0d expected message(s) never happened, first: %s", exp_q.size(), exp_q[0].it.convert2string()))
  endfunction

  function void report_phase(uvm_phase phase);
    `vip_info("I2C_SB", $sformatf("matched=%0d mismatches=%0d arbitration losses=%0d not compared=%0d", n_match, n_mismatch, n_arb_lost, n_not_compared), UVM_LOW)
  endfunction
endclass : i2c_scoreboard
