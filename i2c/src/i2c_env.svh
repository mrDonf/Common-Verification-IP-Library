// i2c_env_cfg / i2c_env - master agents, slave agents, a scoreboard and reference models of DUT slaves, all on one bus
//   mst_cfg, xmst_cfg[$]  a VIP master and further competing masters (multi-master bus): their finished items are the
//                         expectation for the independent monitor
//   slv_cfg[$]            VIP slaves (memory read-back)
//   dut_slv_cfg[$]        description of every DUT slave: one i2c_target_checker each checks its data against a mirror memory
//   mon_cfg               monitor only, e.g. when neither masters nor slaves of the VIP are used
//   DUT as master: slave agents only (or competing masters too); the test pushes expectations with sb.expect_msg()
class i2c_env_cfg extends uvm_object;
  `uvm_object_utils(i2c_env_cfg)
  i2c_agent_cfg mst_cfg;
  i2c_agent_cfg xmst_cfg[$];
  i2c_agent_cfg slv_cfg[$];
  i2c_agent_cfg dut_slv_cfg[$];
  i2c_agent_cfg mon_cfg;
  bit           has_scoreboard = 1'b1;
  function new(string name = "i2c_env_cfg");
    super.new(name);
  endfunction
endclass : i2c_env_cfg

class i2c_env extends uvm_env;
  `uvm_component_utils(i2c_env)

  i2c_env_cfg        cfg;
  i2c_agent          mst;
  i2c_agent          xmst[$];
  i2c_agent          slv[$];
  i2c_agent          mon;
  i2c_scoreboard     sb;
  i2c_target_checker tgt[$];

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  protected i2c_agent src;                                        // its monitor observes the bus

  protected virtual function i2c_agent make(string n, i2c_agent_cfg c);
    uvm_config_db #(i2c_agent_cfg)::set(this, n, "cfg", c);
    return i2c_agent::type_id::create(n, this);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db #(i2c_env_cfg)::get(this, "", "cfg", cfg)) `vip_fatal("I2C_CFG", "no i2c_env_cfg")
    if (cfg.mst_cfg != null) mst = make("mst", cfg.mst_cfg);
    foreach (cfg.xmst_cfg[i]) xmst.push_back(make($sformatf("xmst%0d", i), cfg.xmst_cfg[i]));
    foreach (cfg.slv_cfg[i]) slv.push_back(make($sformatf("slv%0d", i), cfg.slv_cfg[i]));
    if (cfg.mon_cfg != null) begin cfg.mon_cfg.role = VIP_MONITOR; mon = make("mon", cfg.mon_cfg); end
    foreach (cfg.dut_slv_cfg[i]) begin
      i2c_target_checker c = i2c_target_checker::type_id::create($sformatf("tgt%0d", i), this);
      c.cfg = cfg.dut_slv_cfg[i];
      tgt.push_back(c);
    end
    if (cfg.has_scoreboard) begin
      sb = i2c_scoreboard::type_id::create("sb", this);
      sb.in_order = (cfg.xmst_cfg.size() == 0);
    end
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    src = (mst != null) ? mst : (xmst.size() != 0) ? xmst[0] : (slv.size() != 0) ? slv[0] : mon;
    if (src == null) begin
      if (sb != null || tgt.size() != 0) `vip_fatal("I2C_CFG", "no agent on the bus")
      return;
    end
    if (sb != null) begin
      if (mst != null) mst.ap_master.connect(sb.exp_imp);       // what the masters did and received ...
      foreach (xmst[i]) xmst[i].ap_master.connect(sb.exp_imp);
      src.ap.connect(sb.act_imp);                               // ... must be what the independent monitor decoded on the wires
    end
    foreach (tgt[i]) src.ap.connect(tgt[i].analysis_export);
  endfunction
endclass : i2c_env
