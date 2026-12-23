// -----------------------------------------------------------------------------
// vip_i2c_if - I2C bus (NXP UM10204 Rev 7.0) of the I2C VIP: open-drain SCL / SDA with pull-ups
//
//   scl, sda        wired-AND bus lines (tri1: pulled up when nobody drives low)
//   drv_scl_oe[],   pull-down enables: every active VIP agent owns one slot (alloc_drv()), so that any number of masters and
//   drv_sda_oe[]    slaves is a true wired-AND. A DUT adds its own driver to the nets (assign scl = dut_scl_oe ? 1'b0 : 1'bz)
//   scl_f, sda_f    the lines behind the input filter: pulses shorter than t_sp are suppressed (tSP, table 10: 50 ns, Hs 10 ns).
//                   All VIP components look at the filtered lines; both are delayed by t_sp, so time differences are exact.
//                   SDA is delayed 1 ps more: with tHD;DAT = 0 the SCL fall is always seen before the SDA change
//   bus_busy        START seen, no STOP yet;  start_ev / stop_ev: START (or Sr) / STOP detected on the filtered lines
//   hs_active       a high-speed mode transfer is running (set by the monitor from the master code)
//   smbalert_n      SMBALERT# (SMBus / PMBus only, see smbus_pkg); drv_alert_oe[]: pull-down enables
//   inject_active   a VIP master is injecting an illegal condition or clearing the bus: the monitor does not report it
//   clk / rst_n     reference clock for the assertions and reset of the testbench
//
//   Checks (violation()):
//     I2C_A_NO_X        SCL / SDA never unknown
//     I2C_A_OPEN_DRAIN  nobody drives SCL / SDA actively high (Hs-mode excepted: SCLH has a current-source pull-up);
//                       reported once per line. check_open_drain = 0 disables it (e.g. pad models with a strong pull-up)
//   Protocol and timing checks are done by i2c_monitor.
// -----------------------------------------------------------------------------
`ifndef VIP_I2C_IF_SV
`define VIP_I2C_IF_SV

interface vip_i2c_if (
  input logic clk,
  input logic rst_n
);
  tri1 scl;
  tri1 sda;
  tri1 smbalert_n;                               // SMBALERT# of SMBus / PMBus (wired-AND, unused on a plain I2C bus)

  // ------------------------------------------------------------- open-drain drivers
  localparam int unsigned N_DRV = 16;
  logic [N_DRV-1:0] drv_scl_oe = '0;
  logic [N_DRV-1:0] drv_sda_oe = '0;
  logic [N_DRV-1:0] drv_alert_oe = '0;
  bit   [N_DRV-1:0] drv_is_mst = '0;               // the slot belongs to a master (attribution of clock stretching)
  int unsigned      n_drv      = 0;
  assign scl = (|drv_scl_oe) ? 1'b0 : 1'bz;
  assign sda = (|drv_sda_oe) ? 1'b0 : 1'bz;
  assign smbalert_n = (|drv_alert_oe) ? 1'b0 : 1'bz;

  // a free driver slot, -1 when all are used
  function automatic int alloc_drv(bit is_master = 0);
    if (n_drv >= N_DRV) return -1;
    drv_is_mst[n_drv] = is_master;
    n_drv++;
    return int'(n_drv) - 1;
  endfunction

  // ------------------------------------------------------------- reporting
  bit          checks_en         = 1'b1;
  bit          check_open_drain  = 1'b1;
  bit          expect_violations = 1'b0;
  int unsigned viol_cnt          = 0;
  string       viol_last         = "";
  int unsigned viol_by_id [string];
  int unsigned n_agents = 0, n_agents_chk = 0;
  bit          reporter_taken = 1'b0;

  function automatic void violation(string id, string msg);
    viol_cnt++;
    viol_last = id;
    viol_by_id[id] = viol_by_id.exists(id) ? viol_by_id[id] + 1 : 1;
    if (!expect_violations) $error("[%s] %s", id, msg);
  endfunction

  // the interface checks run when at least one agent of the bus wants them
  function automatic void register_agent(bit want_checks);
    n_agents++;
    if (want_checks) n_agents_chk++;
    checks_en = (n_agents_chk != 0);
  endfunction

  // several agents share one bus: only the first monitor that asks reports violations (the others count them)
  function automatic bit claim_reporter();
    if (reporter_taken) return 0;
    reporter_taken = 1'b1;
    return 1;
  endfunction

  // ------------------------------------------------------------- input filter
  localparam realtime T_SKEW = 1ps;
  realtime t_sp_fs = 50ns, t_sp_hs = 10ns;
  realtime t_sp    = 50ns;                       // in use
  bit      hs_active     = 1'b0;
  bit      inject_active = 1'b0;
  bit      smb_inject    = 1'b0;                 // a VIP agent corrupts the running SMBus transaction on purpose (cleared at its end)
  wire     scl_f, sda_f;
  assign #(t_sp)          scl_f = scl;           // inertial: shorter pulses vanish
  assign #(t_sp + T_SKEW) sda_f = sda;

  function automatic void set_filter(real fs_ns, real hs_ns);
    t_sp_fs = fs_ns * 1ns; t_sp_hs = hs_ns * 1ns;
    t_sp    = hs_active ? t_sp_hs : t_sp_fs;
  endfunction
  // both lines are stable when the mode changes (SCL just rose for the Sr after the master code / STOP)
  always @(hs_active) begin #1ns; t_sp = hs_active ? t_sp_hs : t_sp_fs; end

  // ------------------------------------------------------------- bus state
  bit      bus_busy = 1'b0;
  bit      start_is_rs = 1'b0;                   // the last START was a repeated START
  realtime t_start = 0, t_stop = -1.0, t_scl_rise = -1.0;   // true times (filter delay removed)
  event    start_ev, stop_ev;

  always @(posedge scl_f) t_scl_rise = $realtime - t_sp;

  always @(sda_f) if (rst_n === 1'b1 && scl_f === 1'b1) begin
    // an SDA change in the very instant of the SCL rise is a missing set-up time, not a START / STOP
    if ($realtime - t_sp - T_SKEW - t_scl_rise > T_SKEW / 2.0) begin
      if (sda_f === 1'b0) begin
        start_is_rs = bus_busy; bus_busy = 1'b1; t_start = $realtime - t_sp - T_SKEW; ->start_ev;
      end else if (sda_f === 1'b1 && bus_busy) begin
        bus_busy = 1'b0; t_stop = $realtime - t_sp - T_SKEW; ->stop_ev;
      end
    end
  end
  always @(negedge rst_n) begin bus_busy = 1'b0; inject_active = 1'b0; smb_inject = 1'b0; end

  // ------------------------------------------------------------- spikes (pulses that the filter removes)
  int unsigned n_spikes = 0;
  event        spike_ev;
  realtime     t_raw_scl = -1.0, t_raw_sda = -1.0;
  always @(scl) begin
    if (rst_n === 1'b1 && t_raw_scl >= 0 && $realtime - t_raw_scl < t_sp) begin n_spikes++; ->spike_ev; end
    t_raw_scl = $realtime;
  end
  always @(sda) begin                            // SDA may bounce while SCL is low (hand-over between two drivers)
    if (rst_n === 1'b1 && scl === 1'b1 && t_raw_sda >= 0 && $realtime - t_raw_sda < t_sp) begin n_spikes++; ->spike_ev; end
    t_raw_sda = $realtime;
  end

  // ------------------------------------------------------------- assertions
  property p_no_x;
    @(posedge clk) disable iff (!(checks_en && rst_n)) !$isunknown({scl, sda});
  endproperty
  A_NO_X: assert property (p_no_x) else violation("I2C_A_NO_X", "SCL / SDA unknown (a driver drives 1 or X instead of releasing)");

  bit od_scl_seen = 1'b0, od_sda_seen = 1'b0;
  function automatic bit driven_high(string strength);     // %v: "St1" / "Su1" = a driver, "Pu1" = only the pull-up
    return strength.len() == 3 && strength.getc(2) == "1" && (strength.substr(0, 1) == "St" || strength.substr(0, 1) == "Su");
  endfunction
  always @(posedge scl) begin
    #1ns;
    if (checks_en && check_open_drain && rst_n === 1'b1 && !hs_active && !od_scl_seen && driven_high($sformatf("%v", scl))) begin
      od_scl_seen = 1'b1;
      violation("I2C_A_OPEN_DRAIN", "SCL is driven high (push-pull): an open-drain output only pulls low or releases");
    end
  end
  always @(posedge sda) begin
    #1ns;
    if (checks_en && check_open_drain && rst_n === 1'b1 && !od_sda_seen && driven_high($sformatf("%v", sda))) begin
      od_sda_seen = 1'b1;
      violation("I2C_A_OPEN_DRAIN", "SDA is driven high (push-pull): an open-drain output only pulls low or releases");
    end
  end

  C_START: cover property (@(posedge clk) disable iff (!rst_n) scl && $fell(sda));
  C_STOP:  cover property (@(posedge clk) disable iff (!rst_n) scl && $rose(sda));

endinterface : vip_i2c_if

`endif
