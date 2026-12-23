// i2c_agent_cfg - configuration of one I2C agent (uvm_config_db key "cfg")
//   Every field may also be changed during the simulation, between two messages.
class i2c_agent_cfg extends uvm_object;
  `uvm_object_utils(i2c_agent_cfg)

  i2c_vif_t    vif;
  vip_role_e   role        = VIP_SLAVE;
  bit          coverage_en = 1'b1;
  bit          checks_en   = 1'b1;
  i2c_speed_e  speed       = I2C_FM;     // I2C_SM / I2C_FM / I2C_FMP: timing of the master and limits checked by the monitor
  i2c_speed_e  hs_speed    = I2C_HS;     // timing and limits of high-speed transfers (after a master code): I2C_HS / I2C_HS17
  real         filter_ns    = 50.0;      // input filter (tSP) of all VIP components of the bus; 0 = none
  real         filter_hs_ns = 10.0;      // ... during high-speed transfers

  // ---- master
  real         t_low_ns    = 0.0;        // 0 = automatic: spec minimum + 20 %, but never above the maximum SCL frequency
  real         t_high_ns   = 0.0;
  real         t_hd_dat_ns = 100.0;      // SDA change after SCL falls
  real         t_hd_sta_ns = 0.0;        // SCL high after the (repeated) START; 0 = spec minimum + 20 % (F/S-mode only)
  real         hs_low_ns   = 0.0;        // the same for high-speed transfers
  real         hs_high_ns  = 0.0;
  real         hs_hd_dat_ns = 20.0;
  bit [2:0]    hs_code     = 3'b001;     // master code 0000 1xxx (000 is reserved for test)
  int unsigned stretch_timeout_ns = 1000000;   // SCL held low / bus without any activity longer than this: error or bus clear
  bit          bus_clear_en = 1'b1;      // SDA stuck low: up to nine clocks and a STOP (UM10204 3.1.16)
  real         spike_ns    = 20.0;       // width of injected spikes
  real         hold_low_ns = 0.0;        // SCL low time of I2C_INJ_HOLD_SCL
  real         abort_low_ns = 0.0;       // SCL low longer than this: STOP after the current byte, item.timeout (SMBus tTIMEOUT); 0 = off
  real         bus_idle_ns = 0.0;        // both lines high for this long: the bus is free without a STOP (SMBus tHIGH,MAX); 0 = off
  real         bus_clear_hold_ns = 0.0;  // SDA still low after nine clocks: hold SCL low for this long (SMBus 4.2.5); 0 = off

  // ---- slave
  bit [9:0]    address     = 10'h50;
  bit          addr10      = 1'b0;       // 10-bit addressing (11110 A9 A8 R/W, then A7..A0)
  vip_sparse_mem mem;                    // register / EEPROM model (a memory given by the user keeps its init_mode)
  vip_mem_init_e mem_init  = MEM_INIT_ADDR_HASH;
  int unsigned ptr_bytes   = 1;          // the first 0, 1 or 2 bytes of a write set the pointer (MSB first)
  int unsigned mem_size    = 0;          // pointer wrap; 0 = 256 (ptr_bytes <= 1) or 65536 (ptr_bytes = 2)
  int unsigned page_size   = 0;          // writes wrap inside a page of this size (EEPROM); 0 = no pages
  int          nack_after  = -1;         // NACK the n-th byte of a write, pointer bytes included, 0-based (-1 = never)
  int          nack_address = 0;         // refuse the own address: n > 0 = the next n times, -1 = always
  real         write_busy_ns = 0.0;      // after a write the address is refused for this long (EEPROM write cycle, ACK polling)
  real         stretch_ns  = 0.0;        // hold SCL low after every acknowledge for this long
  real         stretch_ack_ns = 0.0;     // ... before every acknowledge the slave gives
  real         stretch_bit_ns = 0.0;     // ... in every other bit (bit-level stretching; not in high-speed mode)
  bit          stretch_random = 1'b0;    // 1: every stretch has a random length between 0 and the value above
  real         slave_hd_dat_ns = 300.0;  // SDA change after SCL falls (slave transmitter / ACK)
  real         slave_hs_hd_dat_ns = 40.0;
  bit          gen_call_en = 1'b0;       // acknowledge the general call address; 06h as second byte resets the pointer
  bit          device_id_en = 1'b0;      // answer the Device ID sequence (7-bit address)
  bit [23:0]   device_id   = 24'h000000; // manufacturer[23:12], part[11:3], revision[2:0]

  // ---- monitor
  bit          check_timing = 1'b1;
  bit          always_report = 1'b0;     // report violations even if another monitor of the same bus already does
  i2c_timing_t user_limits;              // limits used instead of i2c_spec(speed) when use_user_limits = 1
  bit          use_user_limits = 1'b0;
  protected bit m_off[string];           // disabled checks

  function new(string name = "i2c_agent_cfg");
    super.new(name);
  endfunction

  // a read may end with an acknowledged byte (PMBus ZONE_READ); overridden by smbus_agent_cfg
  virtual function bit read_end_ack_ok(bit [9:0] addr); return 0; endfunction

  // switch a single monitor check off / on, e.g. set_check("I2C_T_VD_DAT", 0)
  function void set_check(string id, bit on);
    if (on) m_off.delete(id); else m_off[id] = 1;
  endfunction
  function bit check_on(string id);
    return !m_off.exists(id);
  endfunction

  function i2c_timing_t spec(bit hs = 0);
    if (hs) return i2c_spec(hs_speed);
    return use_user_limits ? user_limits : i2c_spec(speed);
  endfunction

  // SCL low / high time of the master
  function void clk_ns(bit hs, output real lo, output real hi);
    i2c_timing_t s = spec(hs);
    real ulo = hs ? hs_low_ns : t_low_ns, uhi = hs ? hs_high_ns : t_high_ns;
    real period = 1.02e6 / s.f_max_khz;                       // 2 % below the maximum frequency
    hi = (uhi > 0) ? uhi : 1.2 * s.t_high;
    lo = (ulo > 0) ? ulo : 1.2 * s.t_low;
    if (lo + hi < period) begin
      if (ulo <= 0) lo = period - hi;
      else if (uhi <= 0) hi = period - lo;                    // both given by the user: taken as they are
    end
  endfunction
  function real low_ns(bit hs = 0);  real l, h; clk_ns(hs, l, h); return l; endfunction
  function real high_ns(bit hs = 0); real l, h; clk_ns(hs, l, h); return h; endfunction
  function real hd_ns(bit hs = 0);       return hs ? hs_hd_dat_ns : t_hd_dat_ns; endfunction
  function real slave_hd_ns(bit hs = 0); return hs ? slave_hs_hd_dat_ns : slave_hd_dat_ns; endfunction

  // pointer after an access (wr = 1: page wrap applies); shared by the slave model and i2c_target_checker
  function int unsigned next_ptr(int unsigned p, bit wr);
    int unsigned size = (mem_size != 0) ? mem_size : (ptr_bytes >= 2) ? 65536 : 256;
    if (wr && page_size != 0) return (p / page_size) * page_size + (p + 1) % page_size;
    return (p + 1) % size;
  endfunction
  function int unsigned wrap_ptr(int unsigned p);
    int unsigned size = (mem_size != 0) ? mem_size : (ptr_bytes >= 2) ? 65536 : 256;
    return p % size;
  endfunction

  virtual function void post_build();
    if (mem == null) begin mem = new(); mem.init_mode = mem_init; end
    if (speed inside {I2C_HS, I2C_HS17}) `vip_error("I2C_CFG", "speed is the F/S-mode speed; use hs_speed and i2c_item.hs for high-speed transfers")
    if (!(hs_speed inside {I2C_HS, I2C_HS17})) `vip_error("I2C_CFG", "hs_speed must be I2C_HS or I2C_HS17")
    if (ptr_bytes > 2) `vip_error("I2C_CFG", "ptr_bytes must be 0, 1 or 2")
    if (role == VIP_SLAVE && !addr10 && address > 127) `vip_error("I2C_CFG", $sformatf("7-bit slave address 0x%0h", address))
    if (role == VIP_SLAVE && !addr10 && (address < 8 || address > 'h77))
      `vip_warning("I2C_CFG", $sformatf("slave address 0x%0h is a reserved address (UM10204 table 4)", address))
    if (role == VIP_MASTER && hd_ns(0) + spec(0).t_su_dat > low_ns(0))
      `vip_warning("I2C_CFG", "t_hd_dat_ns leaves less than tSU;DAT before SCL rises")
  endfunction
endclass : i2c_agent_cfg
