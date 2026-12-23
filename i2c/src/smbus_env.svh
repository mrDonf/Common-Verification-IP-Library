// -----------------------------------------------------------------------------
// smbus_agent - an i2c_agent whose slave driver is an smbus_target_driver
// smbus_env   - an i2c_env with one smbus_monitor, smbus_scoreboard and smbus_coverage per bus
//   agent configurations of type smbus_agent_cfg become smbus_agents; plain i2c_agent_cfg slaves may share the bus
//   dut_dev[$]: descriptions of the DUT targets (monitor and reference model)
//   uvm_config_db key "cfg", type i2c_env_cfg, value an smbus_env_cfg
// -----------------------------------------------------------------------------
class smbus_env_cfg extends i2c_env_cfg;
  `uvm_object_utils(smbus_env_cfg)
  smbus_device   dut_dev[$];
  smbus_limits_t lim = smbus_spec_limits();
  bit            smb_checks_en = 1'b1;
  bit            smb_coverage_en = 1'b1;
  function new(string name = "smbus_env_cfg"); super.new(name); endfunction

  // the same limits for the monitor and every agent; call it after the agent configurations are in place
  function void set_limits(smbus_limits_t l);
    smbus_agent_cfg c;
    lim = l;
    if (mst_cfg != null && $cast(c, mst_cfg)) c.lim = l;
    foreach (xmst_cfg[i]) if ($cast(c, xmst_cfg[i])) c.lim = l;
    foreach (slv_cfg[i])  if ($cast(c, slv_cfg[i]))  c.lim = l;
  endfunction
  function void scale_timeouts(real f);
    smbus_limits_t l = smbus_spec_limits();
    l.t_timeout_min *= f; l.t_timeout_max *= f; l.t_low_text *= f; l.t_low_cext *= f;
    set_limits(l);
  endfunction
endclass : smbus_env_cfg

class smbus_agent extends i2c_agent;
  `uvm_component_utils(smbus_agent)
  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function void build_phase(uvm_phase phase);
    i2c_slave_driver::type_id::set_inst_override(smbus_target_driver::get_type(), "sdrv", this);
    super.build_phase(phase);
  endfunction
endclass : smbus_agent

class smbus_env extends i2c_env;
  `uvm_component_utils(smbus_env)
  smbus_env_cfg    scfg;
  smbus_monitor    smon;
  smbus_scoreboard ssb;
  smbus_coverage   scov;

  function new(string name, uvm_component parent); super.new(name, parent); endfunction

  protected virtual function i2c_agent make(string n, i2c_agent_cfg c);
    smbus_agent_cfg s;
    if (!$cast(s, c)) return super.make(n, c);
    uvm_config_db #(i2c_agent_cfg)::set(this, n, "cfg", c);
    return smbus_agent::type_id::create(n, this);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!$cast(scfg, cfg)) `vip_fatal("I2C_CFG", "smbus_env needs an smbus_env_cfg")
    smon = smbus_monitor::type_id::create("smon", this);
    smon.lim = scfg.lim; smon.checks_en = scfg.smb_checks_en;
    ssb = smbus_scoreboard::type_id::create("ssb", this);
    if (scfg.smb_coverage_en) scov = smbus_coverage::type_id::create("scov", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    if (src == null) `vip_fatal("I2C_CFG", "no agent on the bus")
    smon.vif = src.cfg.vif;
    src.ap.connect(smon.imp);
    smon.ap.connect(ssb.analysis_export);
    if (scov != null) begin scov.mon = smon; smon.ap.connect(scov.analysis_export); end
    foreach (slv[i]) begin
      smbus_agent_cfg c;
      if ($cast(c, slv[i].cfg)) smon.devices.push_back(c.dev);
    end
    foreach (scfg.dut_dev[i]) begin
      smon.devices.push_back(scfg.dut_dev[i]);
      ssb.dut_dev.push_back(scfg.dut_dev[i]);
      scfg.dut_dev[i].power_on();
    end
  endfunction
endclass : smbus_env
