// smbus_agent_cfg - configuration of an SMBus / PMBus agent (an i2c_agent_cfg with SMBus rules)
//   VIP_MASTER   controller: STOP after a clock low time-out, bus free after tHIGH,MAX, SCL held low to reset stuck devices
//   VIP_SLAVE    plays `dev`; the memory fields of i2c_agent_cfg are not used, the stretch fields and nack_address are
class smbus_agent_cfg extends i2c_agent_cfg;
  `uvm_object_utils(smbus_agent_cfg)

  smbus_device   dev;                       // VIP_SLAVE: the target to play
  smbus_limits_t lim = smbus_spec_limits(); // shorter time-outs make tests faster; use the same values for all agents
  bit            timeout_en = 1'b1;         // 0: a target that never gives up, or a controller that does not abort

  function new(string name = "smbus_agent_cfg");
    super.new(name);
    // SMBus has no tVD;DAT / tVD;ACK
    set_check("I2C_T_VD_DAT", 0);
    set_check("I2C_T_VD_ACK", 0);
  endfunction

  virtual function bit read_end_ack_ok(bit [9:0] addr); return addr == PMB_ZONE_RD_ADDR; endfunction

  virtual function void post_build();
    if (role == VIP_SLAVE) begin
      if (dev == null) begin dev = smbus_device::type_id::create({get_name(), "_dev"}); dev.address = address[6:0]; end
      address = dev.address;
      if (addr10) `vip_error("I2C_CFG", "10-bit addresses are not allowed on SMBus")
      if (dev.address inside {SMB_ALERT_ADDR, SMB_DEFAULT_ADDR} || (dev.address == SMB_HOST_ADDR) != dev.is_host)
        `vip_error("I2C_CFG", $sformatf("SMBus target address 0x%0h is reserved", dev.address))
      dev.driven = 1;
    end
    if (role == VIP_MASTER) begin
      if (timeout_en && abort_low_ns == 0) abort_low_ns = lim.t_timeout_min;
      if (stretch_timeout_ns == 1000000) stretch_timeout_ns = int'(1.5 * lim.t_timeout_max);
      if (bus_idle_ns == 0) bus_idle_ns = 1.1 * lim.t_high_max;
      if (bus_clear_hold_ns == 0) bus_clear_hold_ns = 1.05 * lim.t_timeout_max;
      if (hold_low_ns == 0) hold_low_ns = 1.05 * lim.t_timeout_max;
    end
    super.post_build();
  endfunction
endclass : smbus_agent_cfg
