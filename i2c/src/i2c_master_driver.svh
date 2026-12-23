// -----------------------------------------------------------------------------
// i2c_master_driver - I2C master / controller (open drain: it only pulls lines low or releases them)
//   item = one message: (repeated) START, address (7 or 10 bit), data bytes written or read, then STOP or nothing
//   (the next item then begins with a repeated START).
//   * bus state     : a START waits until the bus is free (STOP of any master + tBUF)
//   * clock sync    : the high period starts when SCL is really high (stretching, slower master) and ends early when another
//                     master pulls SCL low; the low period is counted from the common SCL fall (UM10204 3.1.7)
//   * arbitration   : SDA low while the master sends 1 -> item.arb_lost, both lines released, message ended (3.1.8);
//                     item.sync_start joins the START of another master
//   * stuck bus     : SCL low longer than cfg.stretch_timeout_ns -> I2C_STRETCH error; SDA low -> bus clear (3.1.16); item.aborted
//   * high speed    : item.hs sends the master code in F/S-mode, then everything up to the STOP runs with cfg.hs_speed (5.3)
//   * SMBus         : cfg.abort_low_ns (SCL low too long: STOP after the current byte), item.read_block (length in the first byte)
//   * injection     : item.inject (misplaced START / STOP, void message, spikes, SCL held low)
//   blocking handshake: finish_item() returns after the message; item.addr_ack / acks[] / data (read) are filled in
// -----------------------------------------------------------------------------
class i2c_master_driver extends uvm_driver #(i2c_item);
  `uvm_component_utils(i2c_master_driver)

  i2c_agent_cfg cfg;
  i2c_vif_t     vif;
  uvm_analysis_port #(i2c_item) ap;     // a copy of every finished message (a 10-bit read also publishes its address-write
                                        // part, a high-speed transfer its master code)
  int unsigned n_msgs, n_arb_lost, n_bus_clear;

  protected int      slot = -1;         // driver slot of the interface
  protected bit      in_flight, bus_owned, in_hs;
  protected bit      lost, failed, cut; // arbitration lost / bus stuck / cut by an injected START or STOP or by a time-out
  protected bit      timed_out;         // SCL was low longer than cfg.abort_low_ns
  protected realtime t_fall;            // the last SCL fall: start of the low period
  protected bit      a10_valid;         // a10_last was addressed since the last STOP
  protected bit [9:0] a10_last;
  protected i2c_item cur;
  protected int unsigned byte_idx;      // byte of the message, 0 = first byte after the START
  protected int unsigned bit_idx;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap = new("ap", this);
  endfunction

  task run_phase(uvm_phase phase);
    slot = vif.alloc_drv(1);
    if (slot < 0) `vip_fatal("I2C_CFG", "no free driver slot on the interface")
    release_bus();
    forever begin
      wait (vif.rst_n === 1'b1);
      fork
        main_loop();
        @(negedge vif.rst_n);
      join_any
      disable fork;
      release_bus(); bus_owned = 0; in_hs = 0; a10_valid = 0;
      if (in_flight) begin cur.aborted = 1; seq_item_port.item_done(); in_flight = 0; end
    end
  endtask

  protected task main_loop();
    i2c_item req;
    forever begin
      seq_item_port.get_next_item(req);
      cur = req;
      in_flight = 1;
      message(req);
      seq_item_port.item_done();
      in_flight = 0;
    end
  endtask

  // ---------------------------------------------------------------- lines and time
  protected function void scl_low(bit v); vif.drv_scl_oe[slot] = v; endfunction
  protected function void sda_low(bit v); vif.drv_sda_oe[slot] = v; endfunction
  protected function void release_bus(); scl_low(0); sda_low(0); endfunction
  protected function bit msg_over(); return lost || failed || cut; endfunction

  protected task wait_until(realtime t);
    if (t > $realtime) #(t - $realtime);
  endtask

  // waits until SCL is high; t_rise is the time of the edge on the bus
  protected task wait_scl_high(output realtime t_rise);
    bit to = 0;
    if (vif.scl_f !== 1'b1)
      fork begin
        fork
          wait (vif.scl_f === 1'b1);
          begin #(cfg.stretch_timeout_ns * 1ns); to = 1; end
        join_any
        disable fork;
      end join
    t_rise = $realtime - vif.t_sp;
    if (to) begin
      failed = 1;
      `vip_error("I2C_STRETCH", $sformatf("SCL held low longer than the time-out (%0d ns)", cfg.stretch_timeout_ns))
    end
  endtask

  protected function void check_low(realtime t_rise);
    if (cfg.abort_low_ns > 0 && t_rise - t_fall > cfg.abort_low_ns * 1ns) timed_out = 1;
  endfunction

  // waits until time t, or until another master pulls SCL low; then SCL is pulled low too and the low period starts
  protected task end_high(realtime t);
    bit early = 0;
    fork begin
      fork
        wait_until(t);
        begin wait (vif.scl_f !== 1'b1); early = 1; end
      join_any
      disable fork;
    end join
    t_fall = early ? $realtime - vif.t_sp : $realtime;
    scl_low(1);
  endtask

  // ---------------------------------------------------------------- bits and bytes (SCL is low before and after)
  protected task xfer_bit(bit tx, bit arb, output bit rx);
    real         lo, hi;
    realtime     tr;
    i2c_timing_t s = cfg.spec(in_hs);
    i2c_inject_e inj = I2C_INJ_NONE;                          // illegal condition in this very bit
    if (byte_idx == cur.inject_byte && bit_idx == cur.inject_bit) inj = cur.inject;
    rx = 1;
    if (inj == I2C_INJ_STOP_MID || inj == I2C_INJ_START_MID) begin cut = 1; return; end
    cfg.clk_ns(in_hs, lo, hi);
    wait_until(t_fall + cfg.hd_ns(in_hs) * 1ns);
    sda_low(!tx);
    if (inj == I2C_INJ_SPIKE_SCL_LOW) begin
      wait_until(t_fall + (cfg.hd_ns(in_hs) + lo) / 2.0 * 1ns);
      vif.inject_active = 1; scl_low(0); #(cfg.spike_ns * 1ns); scl_low(1); #(1ns); vif.inject_active = 0;
    end
    wait_until(t_fall + lo * 1ns);
    if (inj == I2C_INJ_HOLD_SCL) begin vif.inject_active = 1; wait_until(t_fall + cfg.hold_low_ns * 1ns); end
    scl_low(0);
    wait_scl_high(tr);
    check_low(tr);
    if (failed) begin if (inj == I2C_INJ_HOLD_SCL) vif.inject_active = 0; return; end
    wait_until(tr + s.t_high / 2.0 * 1ns);                    // every compliant master keeps SCL high at least this long
    if (inj == I2C_INJ_HOLD_SCL) vif.inject_active = 0;
    rx = (vif.sda_f !== 1'b0);
    if (arb && tx && !rx) begin lost = 1; return; end
    if (inj == I2C_INJ_SPIKE_SDA || inj == I2C_INJ_SPIKE_SCL) begin
      vif.inject_active = 1;
      if (inj == I2C_INJ_SPIKE_SDA) sda_low(tx); else scl_low(1);
      #(cfg.spike_ns * 1ns);
      if (inj == I2C_INJ_SPIKE_SDA) sda_low(!tx); else scl_low(0);
      #(1ns); vif.inject_active = 0;
    end
    end_high(tr + hi * 1ns);
  endtask

  // returns the acknowledge (1 = ACK)
  protected task byte_out(bit [7:0] v, output bit ack);
    bit r;
    ack = 0;
    for (int i = 7; i >= 0; i--) begin bit_idx = 7 - i; xfer_bit(v[i], 1, r); if (msg_over()) return; end
    bit_idx = 8;
    xfer_bit(1'b1, 0, r);
    if (msg_over()) return;
    ack = !r;
    byte_idx++;
    if (timed_out) cut = 1;                                   // the STOP follows after this byte
  endtask

  // byte number i of a read; ack = the acknowledge the master gave
  protected task byte_in(i2c_item it, int unsigned i, output bit [7:0] v, output bit ack);
    bit r;
    ack = 0;
    v = '0;
    for (int b = 7; b >= 0; b--) begin bit_idx = 7 - b; xfer_bit(1'b1, 0, r); if (msg_over()) return; v[b] = r; end
    if (it.read_block && i == 0) it.nread = 1 + v + it.block_extra;
    ack = !(it.nack_last && i == it.nread - 1) && !timed_out;
    bit_idx = 8;
    xfer_bit(!ack, 1, r);                                     // two masters may read the same slave: NACK against ACK loses
    byte_idx++;
    if (timed_out && !msg_over()) cut = 1;
  endtask

  // ---------------------------------------------------------------- START / STOP
  // returns when the bus is free since tBUF; a bus without any activity for cfg.stretch_timeout_ns is stuck
  protected task wait_bus_free();
    real t_buf = 1.2 * cfg.spec(0).t_buf;
    forever begin
      bit      to = 0, reached = 0;
      bit      idle = !vif.bus_busy && vif.scl === 1'b1 && vif.sda === 1'b1 && vif.scl_f === 1'b1 && vif.sda_f === 1'b1;
      bit      lines_high = vif.scl === 1'b1 && vif.sda === 1'b1;
      realtime t_free = (vif.t_stop >= 0) ? vif.t_stop + t_buf * 1ns : 0;
      if (idle && $realtime >= t_free) return;
      fork begin
        fork
          @(vif.scl or vif.sda or vif.scl_f or vif.sda_f or vif.bus_busy);
          if (idle) begin wait_until(t_free); reached = 1; end   // (a remainder below 1 ps never elapses: no second compare)
          else begin #(((lines_high && cfg.bus_idle_ns > 0) ? cfg.bus_idle_ns : 1.0 * cfg.stretch_timeout_ns) * 1ns); to = 1; end
        join_any
        disable fork;
      end join
      if (reached && !vif.bus_busy && vif.scl === 1'b1 && vif.sda === 1'b1) return;
      if (to) begin
        if (vif.scl !== 1'b1) begin
          failed = 1;
          `vip_error("I2C_STRETCH", $sformatf("SCL stuck low for %0d ns: no START possible", cfg.stretch_timeout_ns))
          return;
        end else if (vif.sda !== 1'b1) begin
          bus_clear();
          if (failed) return;
        end else begin
          if (cfg.bus_idle_ns <= 0) `vip_warning("I2C_BUS_IDLE", "a message was never ended by a STOP; both lines are high, the bus is taken as free")
          vif.bus_busy = 0;
        end
      end
    end
  endtask

  // SDA stuck low: up to nine clocks until SDA is released, then a STOP (UM10204 3.1.16)
  protected task bus_clear();
    real         lo, hi;
    realtime     tr;
    int unsigned n = 0;
    cfg.clk_ns(0, lo, hi);
    if (!cfg.bus_clear_en) begin
      failed = 1;
      `vip_error("I2C_SDA_STUCK", "SDA stuck low (cfg.bus_clear_en = 0)")
      return;
    end
    `vip_warning("I2C_BUS_CLEAR", "SDA stuck low: sending up to nine clocks")
    n_bus_clear++;
    vif.inject_active = 1;
    sda_low(0);
    while (n < 9 && vif.sda !== 1'b1) begin
      scl_low(1); #(lo * 1ns); scl_low(0);
      wait_scl_high(tr);
      if (failed) break;
      #(hi * 1ns);
      n++;
    end
    if (!failed && vif.sda !== 1'b1 && cfg.bus_clear_hold_ns > 0) begin
      `vip_info("I2C_BUS_CLEAR", "SDA still low: holding SCL low to make every device time out", UVM_LOW)
      scl_low(1); #(cfg.bus_clear_hold_ns * 1ns); scl_low(0);
      wait_scl_high(tr);
      #(hi * 1ns);
    end
    if (!failed && vif.sda === 1'b1) begin
      scl_low(1); #(cfg.t_hd_dat_ns * 1ns); sda_low(1); #((lo - cfg.t_hd_dat_ns) * 1ns); scl_low(0);
      wait_scl_high(tr);
      #(1.2 * cfg.spec(0).t_su_sto * 1ns);
      sda_low(0);
      #(vif.t_sp + 2ns);
      `vip_info("I2C_BUS_CLEAR", $sformatf("SDA released after %0d clock(s)", n), UVM_LOW)
    end else begin
      failed = 1;
      `vip_error("I2C_SDA_STUCK", $sformatf("SDA still low after %0d clocks", n))
    end
    vif.inject_active = 0;
    bus_owned = 0; in_hs = 0; a10_valid = 0;
  endtask

  protected task start_cond(bit join_other = 0);
    i2c_timing_t s = cfg.spec(in_hs);
    realtime     ts;
    if (bus_owned) begin                                     // repeated START: SCL is low, release SDA then SCL
      realtime tr;
      wait_until(t_fall + cfg.hd_ns(in_hs) * 1ns);
      sda_low(0);
      wait_until(t_fall + cfg.low_ns(in_hs) * 1ns);
      scl_low(0);
      wait_scl_high(tr);
      if (failed) return;
      wait_until(tr + 1.2 * s.t_su_sta * 1ns);
      if (vif.sda !== 1'b1) begin                            // a slave still drives data: no START possible
        bus_clear();
        if (failed) return;
      end
    end
    if (!bus_owned) begin
      if (join_other) begin
        bit to = 0;
        fork begin
          fork
            do @(vif.start_ev); while (vif.start_is_rs);
            begin #(cfg.stretch_timeout_ns * 1ns); to = 1; end
          join_any
          disable fork;
        end join
        if (to) begin failed = 1; `vip_error("I2C_SYNC_START", "no START of another master to join") return; end
      end else begin
        wait_bus_free();
        if (failed) return;
      end
    end
    ts = (join_other && !bus_owned) ? vif.t_start : $realtime;
    s = cfg.spec(in_hs);
    sda_low(1);
    end_high(ts + ((cfg.t_hd_sta_ns > 0 && !in_hs) ? cfg.t_hd_sta_ns : 1.2 * s.t_hd_sta) * 1ns);
    bus_owned = 1;
    byte_idx = 0;
  endtask

  protected task stop_cond();
    realtime tr;
    i2c_timing_t s = cfg.spec(in_hs);
    wait_until(t_fall + cfg.hd_ns(in_hs) * 1ns);
    sda_low(1);
    wait_until(t_fall + cfg.low_ns(in_hs) * 1ns);
    scl_low(0);
    wait_scl_high(tr);
    check_low(tr);
    if (failed) return;
    wait_until(tr + 1.2 * s.t_su_sto * 1ns);
    sda_low(0);
    bus_owned = 0; in_hs = 0; a10_valid = 0;
  endtask

  // after a STOP: SDA must go high; if a slave holds it (e.g. a read that ended with ACK), the bus is cleared
  // (the wait also lets the monitor and the slaves see the STOP before finish_item() returns)
  protected task check_stop();
    #(vif.t_sp + 1ns);
    if (vif.sda !== 1'b1) begin
      bit to = 0;
      fork begin
        fork
          @(vif.sda or vif.scl);                              // another master ends the same message, or goes on
          begin #(4.0 * cfg.low_ns(0) * 1ns); to = 1; end
        join_any
        disable fork;
      end join
      if (to) bus_clear();
    end
  endtask

  // ---------------------------------------------------------------- messages
  protected function void publish(i2c_item it);
    i2c_item c;
    $cast(c, it.clone());
    c.end_time = $time;
    n_msgs++;
    ap.write(c);
  endfunction

  // S 0000 1xxx NACK in F/S-mode; the repeated START that follows already has high-speed timing
  protected task hs_entry(i2c_item it);
    bit ack, rs = bus_owned;
    i2c_item c;
    i2c_inject_e inj = it.inject;
    it.inject = I2C_INJ_NONE;
    start_cond(it.sync_start);
    if (!failed) begin
      it.start_time = $time;
      byte_out({5'b00001, cfg.hs_code}, ack);
    end
    it.inject = inj;
    if (msg_over()) return;
    $cast(c, it.clone());
    c.addr = {5'b00001, cfg.hs_code[2:1]}; c.addr10 = 0; c.read = cfg.hs_code[0]; c.hs = 0; c.data = new[0]; c.acks = new[0];
    c.addr_ack = ack; c.stop = 0; c.repeated_start = rs; c.inject = I2C_INJ_NONE;
    publish(c);
    wait_until(t_fall + (cfg.low_ns(0) - cfg.low_ns(1)) * 1ns);   // the low period before tH keeps its F/S-mode length
    t_fall = $realtime;
    in_hs = 1;
  endtask

  protected task void_message();
    wait_bus_free();
    if (failed) return;
    vif.inject_active = 1;
    sda_low(1); #(1.2 * cfg.spec(0).t_hd_sta * 1ns); sda_low(0);
    #(vif.t_sp + 2ns);
    vif.inject_active = 0;
  endtask

  // address and data; returns early when msg_over(). hdr_only: only the write part of a 10-bit read was sent (address refused)
  protected task body(i2c_item it, output bit hdr_only);
    bit ack, rs = bus_owned, short_hdr;
    hdr_only = 0;
    short_hdr = it.addr10 && it.read && it.a10_short && bus_owned && a10_valid && a10_last == it.addr;
    start_cond(it.sync_start);
    if (failed) return;
    it.start_time = $time;
    it.repeated_start = rs;
    it.hs = in_hs;                                            // stays in high-speed mode until the STOP
    if (it.addr10 && !short_hdr) begin
      hdr_only = it.read;
      a10_valid = 0;
      byte_out({5'b11110, it.addr[9:8], 1'b0}, ack);
      if (!msg_over() && ack) byte_out(it.addr[7:0], ack);
      if (msg_over()) return;
      if (ack) begin a10_valid = 1; a10_last = it.addr; end
      if (ack && it.read) begin
        i2c_item h;
        $cast(h, it.clone()); h.read = 0; h.data = new[0]; h.acks = new[0]; h.addr_ack = 1; h.stop = 0; h.inject = I2C_INJ_NONE;
        publish(h);
        hdr_only = 0;
        start_cond();
        if (failed) return;
        it.start_time = $time;
        it.repeated_start = 1;
        byte_out({5'b11110, it.addr[9:8], 1'b1}, ack);
      end
    end else if (it.addr10) byte_out({5'b11110, it.addr[9:8], 1'b1}, ack);
    else begin
      a10_valid = 0;
      byte_out({it.addr[6:0], it.read}, ack);
    end
    it.addr_ack = ack && !msg_over();
    if (msg_over() || !ack) return;
    if (it.read) begin
      bit [7:0] v, q[$];
      bit       a, aq[$];
      for (int unsigned i = 0; i < it.nread; i++) begin
        byte_in(it, i, v, a);
        if (msg_over() && !timed_out) break;
        q.push_back(v); aq.push_back(a);
        if (msg_over()) break;
      end
      it.data = q; it.acks = aq;
    end else begin
      it.acks = new[it.data.size()];
      foreach (it.data[i]) begin
        byte_out(it.data[i], it.acks[i]);
        if (msg_over() || !it.acks[i]) begin                     // the rest of the message is not sent
          it.data = new[i + 1](it.data); it.acks = new[i + 1](it.acks);
          return;
        end
      end
    end
  endtask

  protected task message(i2c_item it);
    bit hdr_only = 0, stopped = 0, again = 0;
    i2c_inject_e inj = it.inject;
    bit [7:0] wdata[] = it.data;
    lost = 0; failed = 0; cut = 0; timed_out = 0;
    it.timeout = 0; it.addr_ack = 0; it.arb_lost = 0; it.aborted = 0; it.acks = new[0];
    it.start_time = $time;
    if (inj == I2C_INJ_VOID && bus_owned) begin
      `vip_warning("I2C_INJECT", "a void message needs a free bus: the item is sent without injection")
      inj = I2C_INJ_NONE; it.inject = I2C_INJ_NONE;
    end
    if (inj == I2C_INJ_VOID) void_message();
    else begin
      if (it.hs && !in_hs) hs_entry(it);
      if (!msg_over()) body(it, hdr_only);
      if (cut && !timed_out && inj == I2C_INJ_START_MID) begin             // misplaced repeated START, then the whole message
        cut = 0; again = 1;
        it.inject = I2C_INJ_NONE;
        if (!it.read) it.data = wdata;
        it.acks = new[0];
        vif.inject_active = 1;
        fork begin @(vif.start_ev); #(2ns); vif.inject_active = 0; end join_none
        body(it, hdr_only);
      end
    end
    if (lost) begin
      release_bus(); bus_owned = 0; in_hs = 0; a10_valid = 0;
      it.arb_lost = 1; n_arb_lost++;
    end else if (failed) begin
      release_bus(); bus_owned = 0; in_hs = 0; a10_valid = 0;
      it.aborted = 1;
    end else if (inj != I2C_INJ_VOID && (it.stop || cut || (!it.addr_ack && it.stop_on_nack) || (it.stop_on_data_nack && !it.ok()))) begin
      if (cut) vif.inject_active = 1;
      if (cut && timed_out) it.aborted = 1;
      stop_cond();
      if (failed) begin release_bus(); bus_owned = 0; in_hs = 0; it.aborted = 1; end
      it.stop = 1;
      stopped = 1;
    end
    it.timeout = timed_out;
    it.end_time = $time;
    if (again) it.inject = inj;
    if (hdr_only && !it.addr_ack) begin                       // on the wires this was a write header that nobody accepted
      i2c_item h;
      $cast(h, it.clone()); h.read = 0; h.data = new[0]; h.acks = new[0];
      publish(h);
    end else publish(it);
    if (stopped && !failed) begin
      check_stop();
      if (failed) it.aborted = 1;
    end
    if (cut) begin #(vif.t_sp + 2ns); vif.inject_active = 0; end
  endtask
endclass : i2c_master_driver
