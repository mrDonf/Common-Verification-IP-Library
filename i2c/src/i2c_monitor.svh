// -----------------------------------------------------------------------------
// i2c_monitor - passive I2C decoder and checker (works on the filtered lines of the interface)
//   one i2c_item per message (START / Sr ... next Sr / STOP): address (7 or 10 bit), R/W, data bytes with ACK/NACK
//   format checks:
//     I2C_FRAME       START or STOP in the middle of a byte, repeated START without an address byte before it
//     I2C_VOID        START immediately followed by STOP (illegal format, 3.1.10 note 5)
//     I2C_NACK_CONT   the master goes on after a NACK instead of sending STOP / Sr (3.1.6)
//     I2C_RD_NO_NACK  a read ends with an acknowledged byte (3.1.10)
//     I2C_RSVD_ACK    START byte, CBUS address or high-speed master code acknowledged (table 4, 5.3.2)
//     I2C_A10_SEQ     11110xx1 acknowledged without the 10-bit address having been sent since the START (3.1.11)
//   timing checks (cfg.check_timing, limits of cfg.speed / cfg.hs_speed, ideal edges):
//     I2C_T_LOW, I2C_T_HIGH, I2C_T_HD_STA, I2C_T_SU_STA, I2C_T_SU_DAT, I2C_T_SU_STO, I2C_T_BUF    minima
//     I2C_T_FSCL                   SCL period shorter than that of the maximum frequency
//     I2C_T_VD_DAT, I2C_T_VD_ACK   SDA settles too late after the SCL fall. Not checked in a stretched low period, i.e. one
//                                  that is 25 % longer than the shortest one of the message (note 3 of table 11)
//   I2C_SPIKE (warning): a pulse shorter than tSP that no VIP master injected
//   With several agents on a bus only one monitor reports (cfg.always_report); all of them count (viol_by_id).
//   A single check is switched off with cfg.set_check(id, 0).
// -----------------------------------------------------------------------------
class i2c_monitor extends uvm_monitor;
  `uvm_component_utils(i2c_monitor)

  i2c_agent_cfg cfg;
  i2c_vif_t     vif;
  uvm_analysis_port #(i2c_item) ap;
  int unsigned n_msgs, n_bytes, n_nacks, n_timing_err, n_frame_err, n_proto_err, n_rstart, n_spikes, n_injected;
  vip_viol_map_t viol_by_id;

  protected bit      reporter;
  protected i2c_item cur;
  protected bit      in_msg, hd_sta_pending, ten_hdr, a10_valid, hs, hs_pending, nacked, have_rise;
  protected int      bitn, byte_no;          // bit 0..7 data, 8 = acknowledge
  protected bit [7:0] sh;
  protected bit [9:0] a10_last;
  protected realtime t_scl_r = 0, t_scl_f = 0, t_sda = 0, t_start = 0, t_stop = -1;
  protected real     vd, low_len;            // data valid time and SCL low length of the running bit
  localparam real    EPS = 0.005;            // ns, rounding of the time arithmetic

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  function void start_of_simulation_phase(uvm_phase phase);
    if (cfg.checks_en) reporter = vif.claim_reporter() || cfg.always_report;
  endfunction

  // ---------------------------------------------------------------- reporting
  protected function bit fail(string id, string msg);
    if (!cfg.check_on(id)) return 0;
    viol_by_id[id] = viol_by_id.exists(id) ? viol_by_id[id] + 1 : 1;
    if (reporter && cfg.checks_en) `uvm_error(get_name(), $sformatf("[%s] %s", id, msg))
    return 1;
  endfunction
  protected function void ferr(string msg);
    if (vif.inject_active) begin n_injected++; return; end
    if (fail("I2C_FRAME", msg)) n_frame_err++;
  endfunction
  protected function void perr(string id, string msg);
    if (vif.inject_active) begin n_injected++; return; end
    if (fail(id, msg)) n_proto_err++;
  endfunction
  protected function string mode(); i2c_speed_e s = hs ? cfg.hs_speed : cfg.speed; return s.name(); endfunction
  protected function void tmin(string id, real got, real lim);
    if (!cfg.check_timing || got >= lim - EPS) return;
    if (fail(id, $sformatf("%0.1f ns, minimum %0.1f ns (%s), measured up to %0t", got, lim, mode(), $realtime))) n_timing_err++;
  endfunction
  protected function void tmax(string id, real got, real lim);
    if (!cfg.check_timing || got <= lim + EPS) return;
    if (fail(id, $sformatf("%0.1f ns, maximum %0.1f ns (%s), measured up to %0t", got, lim, mode(), $realtime))) n_timing_err++;
  endfunction

  // ---------------------------------------------------------------- messages
  protected function void end_msg(bit stop);
    if (cur == null) return;
    if (!cur.incomplete && cur.read && cur.addr_ack && cur.acks.size() != 0 && cur.acks[cur.acks.size() - 1] && !cfg.read_end_ack_ok(cur.addr))
      perr("I2C_RD_NO_NACK", "a read ended without a NACK of the last byte");
    cur.stop = stop;
    cur.end_time = $time;
    n_msgs++;
    `vip_info("I2C_MON", cur.convert2string(), UVM_HIGH)
    ap.write(cur);
    cur = null;
  endfunction

  protected function void new_msg(realtime now, bit rs);
    cur = i2c_item::type_id::create("mon_msg");
    cur.repeated_start = rs; cur.start_time = $time; cur.hs = hs; cur.data = new[0]; cur.acks = new[0];
    in_msg = 1; bitn = 0; byte_no = 0; ten_hdr = 0; nacked = 0; have_rise = 0;
    t_start = now; hd_sta_pending = 1;
  endfunction

  protected function void clear_state();
    cur = null; in_msg = 0; hd_sta_pending = 0; ten_hdr = 0; a10_valid = 0; hs = 0; hs_pending = 0; nacked = 0; have_rise = 0;
    bitn = 0; byte_no = 0;
  endfunction

  protected function void address_byte(bit ack);
    cur.read = sh[0];
    cur.addr = sh[7:1];
    cur.addr_ack = ack;
    if (sh[7:3] == 5'b11110) begin
      cur.addr10 = 1;
      if (!sh[0]) begin cur.addr = {sh[2:1], 8'h00}; ten_hdr = ack; a10_valid = 0; end
      else if (a10_valid && a10_last[9:8] == sh[2:1]) cur.addr = a10_last;
      else begin
        cur.addr = {sh[2:1], 8'h00};
        if (ack) perr("I2C_A10_SEQ", "10-bit read header acknowledged without the 10-bit address before it");
      end
    end else begin
      a10_valid = 0;
      if (ack && sh == 8'h01) perr("I2C_RSVD_ACK", "START byte acknowledged");
      if (ack && sh[7:1] == 7'h01) perr("I2C_RSVD_ACK", "CBUS address acknowledged");
      if (sh[7:3] == 5'b00001) begin
        if (ack) perr("I2C_RSVD_ACK", "high-speed master code acknowledged");
        else if (!hs) hs_pending = 1;
      end
    end
  endfunction

  protected function void byte_done(bit ack);
    if (byte_no == 0) address_byte(ack);
    else if (byte_no == 1 && ten_hdr) begin
      cur.addr[7:0] = sh; ten_hdr = 0;
      cur.addr_ack = ack;
      a10_valid = ack; a10_last = cur.addr;
    end else begin
      cur.data = new[cur.data.size() + 1](cur.data); cur.data[cur.data.size() - 1] = sh;
      cur.acks = new[cur.acks.size() + 1](cur.acks); cur.acks[cur.acks.size() - 1] = ack;
      n_bytes++; if (!ack) n_nacks++;
    end
    byte_no++;
  endfunction

  // ---------------------------------------------------------------- edges (now = time of the edge on the bus)
  protected function void scl_rise(realtime now);
    i2c_timing_t sp = cfg.spec(hs);
    if (in_msg) begin
      low_len = (now - t_scl_f) / 1ns;
      vd = (t_sda > t_scl_f) ? (t_sda - t_scl_f) / 1ns : 0.0;
      if (cur.min_low_ns == 0 || low_len < cur.min_low_ns) cur.min_low_ns = low_len;
      if (low_len > cur.max_low_ns) cur.max_low_ns = low_len;
      tmin("I2C_T_LOW", low_len, sp.t_low);
      if (t_sda > t_scl_f) tmin("I2C_T_SU_DAT", (now - t_sda) / 1ns, sp.t_su_dat);
      if (have_rise) tmin("I2C_T_FSCL", (now - t_scl_r) / 1ns, 1.0e6 / sp.f_max_khz);
      have_rise = 1;
      if (hs_pending) begin hs_pending = 0; hs = 1; vif.hs_active = 1; end          // tH of figure 34: Hs-mode from here
      if (bitn < 8) sh[7 - bitn] = (vif.sda_f !== 1'b0);
      else begin
        nacked = (vif.sda_f !== 1'b0);
        byte_done(!nacked);
      end
    end
    t_scl_r = now;
  endfunction

  protected function void scl_fall(realtime now);
    i2c_timing_t sp = cfg.spec(hs);
    if (hd_sta_pending) begin
      tmin("I2C_T_HD_STA", (now - t_start) / 1ns, sp.t_hd_sta);
      hd_sta_pending = 0;
    end else if (in_msg) begin
      real high = (now - t_scl_r) / 1ns;
      tmin("I2C_T_HIGH", high, sp.t_high);
      if (cur.min_high_ns == 0 || high < cur.min_high_ns) cur.min_high_ns = high;
      // the bit is complete (no START / STOP): it was data or an acknowledge
      if (!(cfg.check_timing && low_len > 1.25 * cur.min_low_ns)) begin
        if (bitn == 8) tmax("I2C_T_VD_ACK", vd, sp.t_vd_ack); else tmax("I2C_T_VD_DAT", vd, sp.t_vd_dat);
      end
      if (bitn == 0 && nacked) begin
        perr("I2C_NACK_CONT", "the master sends another byte after a NACK (only STOP or a repeated START may follow)");
        nacked = 0;
      end
      bitn = (bitn == 8) ? 0 : bitn + 1;
    end
    t_scl_f = now;
  endfunction

  protected function void start_seen(realtime now);
    i2c_timing_t sp = cfg.spec(hs);
    bit rs = in_msg;
    if (rs) begin
      if (bitn != 0) ferr($sformatf("repeated START after bit %0d of a byte", bitn));
      else if (byte_no == 0) ferr("repeated START without an address byte before it");
      cur.incomplete = (bitn != 0) || (byte_no == 0) || ten_hdr || vif.inject_active;
      tmin("I2C_T_SU_STA", (now - t_scl_r) / 1ns, sp.t_su_sta);
      end_msg(0);
      n_rstart++;
    end else if (t_stop >= 0) tmin("I2C_T_BUF", (now - t_stop) / 1ns, sp.t_buf);
    new_msg(now, rs);
  endfunction

  protected function void stop_seen(realtime now);
    i2c_timing_t sp = cfg.spec(hs);
    if (bitn == 0 && byte_no == 0) begin
      perr("I2C_VOID", "START immediately followed by STOP");
      cur = null;                                                                    // no message
    end else begin
      if (bitn != 0) ferr($sformatf("STOP after bit %0d of a byte", bitn));
      cur.incomplete = (bitn != 0) || ten_hdr || vif.inject_active;
      tmin("I2C_T_SU_STO", (now - t_scl_r) / 1ns, sp.t_su_sto);
      end_msg(1);
    end
    clear_state();
    vif.hs_active = 0;
    t_stop = now;
  endfunction

  protected task decode();
    logic scl_p = 1'b1, sda_p = 1'b1;
    forever begin
      logic    scl, sda;
      @(vif.scl_f or vif.sda_f or negedge vif.rst_n);
      scl = vif.scl_f; sda = vif.sda_f;
      if (vif.rst_n !== 1'b1) begin clear_state(); vif.hs_active = 0; t_stop = -1; end
      else begin
        if (scl !== scl_p) begin
          if (scl === 1'b1) scl_rise($realtime - vif.t_sp);
          else if (scl === 1'b0) scl_fall($realtime - vif.t_sp);
        end
        if (sda !== sda_p) begin
          realtime now = $realtime - vif.t_sp - vif.T_SKEW;
          if (scl !== 1'b1) t_sda = now;                                             // data change while SCL is low
          else if (in_msg && now - t_scl_r <= vif.T_SKEW / 2.0) begin                // changed together with the SCL rise
            tmin("I2C_T_SU_DAT", 0.0, cfg.spec(hs).t_su_dat);
            if (bitn < 8) sh[7 - bitn] = (sda !== 1'b0);
          end
          else if (sda === 1'b0 && sda_p === 1'b1) start_seen(now);
          else if (sda === 1'b1 && sda_p === 1'b0 && in_msg) stop_seen(now);
        end
      end
      scl_p = scl; sda_p = sda;
    end
  endtask

  protected task spikes();
    forever begin
      @(vif.spike_ev);
      n_spikes++;
      if (!vif.inject_active && cfg.check_on("I2C_SPIKE") && reporter && cfg.checks_en)
        `vip_warning("I2C_SPIKE", $sformatf("pulse shorter than tSP (%0.1f ns) on SCL or SDA", vif.t_sp / 1ns))
    end
  endtask

  // a master took the idle bus as free although there was no STOP: the message ends here
  protected task given_up();
    forever begin
      @(negedge vif.bus_busy); #(1ps);                                               // after a STOP nothing is left to do
      if (in_msg && !vif.bus_busy && vif.rst_n === 1'b1) begin
        if (byte_no != 0) begin cur.incomplete = 1; end_msg(1); end
        clear_state();
        vif.hs_active = 0;
      end
    end
  endtask

  task run_phase(uvm_phase phase);
    fork decode(); spikes(); given_up(); join
  endtask

  function void report_phase(uvm_phase phase);
    `vip_info("I2C_MON", $sformatf("messages=%0d (repeated starts %0d) data bytes=%0d NACKs=%0d timing errors=%0d framing errors=%0d protocol errors=%0d spikes=%0d interface violations=%0d",
              n_msgs, n_rstart, n_bytes, n_nacks, n_timing_err, n_frame_err, n_proto_err, n_spikes, vif.viol_cnt), UVM_LOW)
    foreach (viol_by_id[id]) `vip_info("I2C_MON", $sformatf("  %s x%0d", id, viol_by_id[id]), UVM_LOW)
  endfunction
endclass : i2c_monitor
