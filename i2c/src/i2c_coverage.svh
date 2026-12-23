// i2c_coverage - functional coverage of the observed messages; i2c_master_coverage - what a VIP master did
class i2c_coverage extends uvm_subscriber #(i2c_item);
  `uvm_component_utils(i2c_coverage)

  typedef enum { A_NORMAL7, A_NORMAL10, A_GEN_CALL, A_START_BYTE, A_CBUS, A_HS_CODE, A_DEVICE_ID, A_RESERVED } addr_class_e;
  typedef enum { NK_NONE, NK_ADDR, NK_FIRST, NK_LATER, NK_READ_END } nack_e;

  i2c_agent_cfg cfg;
  i2c_item      it;
  bit           any_nack, prev_read;
  i2c_speed_e   spd;
  addr_class_e  acls;
  nack_e        nk;
  bit           stretched;

  covergroup cg_msg;
    option.per_instance = 1;
    cp_dir   : coverpoint it.read;
    cp_a10   : coverpoint it.addr10;
    cp_aack  : coverpoint it.addr_ack;
    cp_len   : coverpoint it.data.size() { bins none = {0}; bins one = {1}; bins few = {[2:4]}; bins many = {[5:16]}; bins long_ = {[17:$]}; }
    cp_nack  : coverpoint any_nack;
    cp_rs    : coverpoint it.repeated_start;
    cp_stop  : coverpoint it.stop;
    cp_speed : coverpoint spd;
    x_dir_len   : cross cp_dir, cp_len;
    x_dir_rs    : cross cp_dir, cp_rs;
    x_a10_dir   : cross cp_a10, cp_dir;
    x_dir_speed : cross cp_dir, cp_speed;
  endgroup

  covergroup cg_proto;
    option.per_instance = 1;
    cp_addr    : coverpoint acls;
    cp_nack_at : coverpoint nk;
    cp_stretch : coverpoint stretched;
    cp_cut     : coverpoint it.incomplete;
    x_stretch_speed : cross cp_stretch, spd;
    // direction change at a repeated START
    cp_turn    : coverpoint {prev_read, it.read} iff (it.repeated_start) {
      bins wr_wr = {2'b00}; bins wr_rd = {2'b01}; bins rd_wr = {2'b10}; bins rd_rd = {2'b11}; }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_msg = new();
    cg_msg.set_inst_name({get_full_name(), ".cg_msg"});
    cg_proto = new();
    cg_proto.set_inst_name({get_full_name(), ".cg_proto"});
  endfunction

  protected function addr_class_e classify(i2c_item t);
    if (t.addr10) return A_NORMAL10;
    if (t.addr == 0) return t.read ? A_START_BYTE : A_GEN_CALL;
    if (t.addr == 1) return A_CBUS;
    if (t.addr inside {[4:7]}) return A_HS_CODE;
    if (t.addr == 7'h7C) return A_DEVICE_ID;
    if (t.addr inside {2, 3, [7'h78:7'h7F]}) return A_RESERVED;
    return A_NORMAL7;
  endfunction

  function void write(i2c_item t);
    if (cfg != null && !cfg.coverage_en) return;
    it = t;
    any_nack = 0;
    nk = t.addr_ack ? NK_NONE : NK_ADDR;
    foreach (t.acks[i]) if (!t.acks[i]) begin
      if (t.read && i == t.acks.size() - 1) nk = NK_READ_END;
      else begin any_nack = 1; nk = (i == 0) ? NK_FIRST : NK_LATER; end
    end
    spd = (cfg == null) ? I2C_FM : t.hs ? cfg.hs_speed : cfg.speed;
    acls = classify(t);
    stretched = (t.max_low_ns > 1.5 * t.min_low_ns);
    cg_msg.sample();
    cg_proto.sample();
    prev_read = t.read;
  endfunction
endclass : i2c_coverage

class i2c_master_coverage extends uvm_subscriber #(i2c_item);
  `uvm_component_utils(i2c_master_coverage)
  i2c_agent_cfg cfg;
  i2c_item      it;
  covergroup cg_master;
    option.per_instance = 1;
    cp_arb    : coverpoint it.arb_lost;
    cp_inject : coverpoint it.inject;
    cp_abort  : coverpoint it.aborted;
  endgroup
  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_master = new();
    cg_master.set_inst_name({get_full_name(), ".cg_master"});
  endfunction
  function void write(i2c_item t);
    if (cfg != null && !cfg.coverage_en) return;
    it = t;
    cg_master.sample();
  endfunction
endclass : i2c_master_coverage
