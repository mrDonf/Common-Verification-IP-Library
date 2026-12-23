// -----------------------------------------------------------------------------
// i2c_slave_driver - I2C slave / target with an EEPROM-like register model
//   * 7-bit address (cfg.address) or 10-bit address (cfg.addr10); other addresses are not acknowledged
//   * write: the first cfg.ptr_bytes bytes set the pointer, the following bytes are stored at pointer++ (cfg.mem);
//     the byte number cfg.nack_after (0-based) is not acknowledged
//   * read : bytes from pointer++ until the master answers NACK
//   * address NACK: cfg.nack_address, or for cfg.write_busy_ns after a write (ACK polling)
//   * clock stretching after an acknowledge, before an acknowledge and in every bit (cfg.stretch*_ns)
//   * general call (cfg.gen_call_en; 06h = software reset) and Device ID (cfg.device_id_en)
//   * START / repeated START / STOP are detected at any time and restart / end the message
//   ap_rx publishes every message as the slave saw it. The data can be replaced in a derived class (tx_byte / rx_byte).
// -----------------------------------------------------------------------------
class i2c_slave_driver extends uvm_component;
  `uvm_component_utils(i2c_slave_driver)

  i2c_agent_cfg cfg;
  i2c_vif_t     vif;
  uvm_analysis_port #(i2c_item) ap_rx;
  int unsigned  n_msgs, n_naks, n_addr_naks, n_gen_call, n_sw_reset;
  int unsigned  ptr;

  protected int       slot = -1;
  protected bit       ten_bit_ok;       // the 10-bit address matched and no STOP / other address came since
  protected bit       id_armed;         // Device ID sequence: address matched, the read may follow
  protected bit       got_start;        // the message ended with a repeated START
  protected bit       stored;           // the message wrote to the memory
  protected bit       is_gc;            // general call
  protected realtime  t_busy = 0;       // end of the internal write cycle
  protected i2c_item  cur;              // message in progress (published when STOP / Sr ends it)
  protected int unsigned nbits;         // clocks of the byte in progress, the one of the START / STOP itself included

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    ap_rx = new("ap_rx", this);
  endfunction

  // ---------------------------------------------------------------- data hooks
  protected virtual function bit [7:0] tx_byte(int unsigned p); return cfg.mem.read_byte(p); endfunction
  protected virtual function void rx_byte(int unsigned p, bit [7:0] d); cfg.mem.write_byte(p, d); endfunction

  // ---------------------------------------------------------------- hooks for protocols on top of I2C (SMBus)
  // returns when the running message has to be given up (e.g. SCL low too long); never for plain I2C
  protected virtual task bus_abort(); wait (0); endtask
  // after every message: stop = 0: a repeated START follows; partial = it was cut in the middle of a byte
  protected virtual function void msg_end(bit stop, bit partial, bit aborted); endfunction
  protected virtual function void on_reset(); endfunction

  // ---------------------------------------------------------------- lines and time
  protected function void scl_low(bit v); vif.drv_scl_oe[slot] = v; endfunction
  protected function void sda_low(bit v); vif.drv_sda_oe[slot] = v; endfunction
  protected task wait_until(realtime t); if (t > $realtime) #(t - $realtime); endtask
  protected function real stretch_len(real ns);
    return (cfg.stretch_random && ns > 0) ? $urandom_range(int'(ns)) : ns;
  endfunction

  // called right after an SCL fall: SDA changes after the hold time; optionally SCL is held low, always with SDA settled
  // before SCL is released (note 4 of table 11)
  protected task low_phase(bit pull_sda, real stretch);
    realtime t0 = $realtime - vif.t_sp;
    real     hd = cfg.slave_hd_ns(vif.hs_active);
    real     su = (!vif.hs_active && cfg.speed == I2C_SM) ? 1250.0 : 1.2 * cfg.spec(vif.hs_active).t_su_dat;
    if (stretch > 0) scl_low(1);
    wait_until(t0 + hd * 1ns);
    sda_low(pull_sda);
    if (stretch > 0) begin
      wait_until(t0 + ((stretch > hd + su) ? stretch : hd + su) * 1ns);
      scl_low(0);
    end
  endtask
  protected function real bit_stretch(); return vif.hs_active ? 0.0 : stretch_len(cfg.stretch_bit_ns); endfunction
  protected function real ack_stretch(); return vif.hs_active ? 0.0 : stretch_len(cfg.stretch_ack_ns); endfunction

  task run_phase(uvm_phase phase);
    slot = vif.alloc_drv();
    if (slot < 0) `vip_fatal("I2C_CFG", "no free driver slot on the interface")
    forever begin
      scl_low(0); sda_low(0);
      cur = null; got_start = 0; ten_bit_ok = 0; id_armed = 0; ptr = 0; t_busy = 0; nbits = 0;
      on_reset();
      wait (vif.rst_n === 1'b1);
      fork
        main_loop();
        @(negedge vif.rst_n);
      join_any
      disable fork;
    end
  endtask

  protected task main_loop();
    forever begin
      bit rs = got_start, aborted = 0;
      if (!got_start) @(vif.start_ev);
      got_start = 0; stored = 0; is_gc = 0; nbits = 0;
      fork
        handle(rs);
        @(vif.start_ev or vif.stop_ev);
        begin bus_abort(); aborted = 1; end
      join_any
      disable fork;
      got_start = vif.bus_busy && !aborted;                        // START / Sr sets it, STOP clears it
      sda_low(0); scl_low(0);
      if (!got_start) begin ten_bit_ok = 0; id_armed = 0; end
      msg_end(!got_start, nbits > 1, aborted);
      if (cur != null) begin
        cur.stop = !got_start; cur.aborted = aborted;
        if (is_gc && cur.data.size() == 1 && cur.data[0] == 8'h06) begin n_sw_reset++; ptr = 0; end
        if (stored && cfg.write_busy_ns > 0) t_busy = $realtime + cfg.write_busy_ns * 1ns;
        publish();
      end
    end
  endtask

  // ---------------------------------------------------------------- bytes
  // before the first SCL rise of a byte; returns right after the 8th SCL fall: only now the 8th bit is a data bit and not
  // the SCL high phase of a misplaced START / STOP
  protected task recv_byte(output bit [7:0] v);
    for (int i = 7; i >= 0; i--) begin
      if (i != 7 && cfg.stretch_bit_ns > 0) begin @(negedge vif.scl_f); low_phase(0, bit_stretch()); end
      @(posedge vif.scl_f); v[i] = (vif.sda_f !== 1'b0); nbits++;
    end
    @(negedge vif.scl_f);
    nbits = 0;
  endtask

  // right after the SCL fall that completes a byte: drives the acknowledge clock and returns right after its SCL fall
  protected task send_ack(bit ack);
    low_phase(ack, ack_stretch());
    @(negedge vif.scl_f);
  endtask

  // right after an SCL fall: 8 bits, then the master's acknowledge (1 = ACK); returns right after the 9th fall
  protected task send_byte(bit [7:0] v, output bit ack);
    for (int i = 7; i >= 0; i--) begin
      low_phase(!v[i], (i == 7) ? stretch_len(cfg.stretch_ns) : bit_stretch());
      @(negedge vif.scl_f);
      nbits = 9 - i;
    end
    low_phase(0, 0.0);
    @(posedge vif.scl_f);
    ack = (vif.sda_f === 1'b0);
    @(negedge vif.scl_f);
    nbits = 0;
  endtask

  protected function void add_byte(bit [7:0] d, bit ack);
    cur.data = new[cur.data.size() + 1](cur.data); cur.data[cur.data.size() - 1] = d;
    cur.acks = new[cur.acks.size() + 1](cur.acks); cur.acks[cur.acks.size() - 1] = ack;
  endfunction

  // ---------------------------------------------------------------- one message, ended by the caller at Sr / STOP
  protected virtual task handle(bit rs);
    bit [7:0] b;
    bit       rd, match = 0, dev_id = 0, ack;
    i2c_item  it = i2c_item::type_id::create("slave_msg");
    int unsigned nbytes = 0, p = 0;
    it.start_time = $time; it.repeated_start = rs; it.hs = vif.hs_active;
    it.data = new[0]; it.acks = new[0];
    recv_byte(b);
    rd = b[0];
    it.addr = b[7:1]; it.read = rd;
    if (b[7:1] == 7'h00) begin is_gc = !rd && cfg.gen_call_en; match = is_gc; end          // 01h (START byte) is never acknowledged
    else if (b[7:1] == 7'h7C && cfg.device_id_en && !cfg.addr10) begin dev_id = 1; match = rd ? id_armed : 1; end
    else if (!cfg.addr10) match = (b[7:1] == cfg.address[6:0]);
    else begin
      match = (b[7:3] == 5'b11110) && (b[2:1] == cfg.address[9:8]) && (!rd || ten_bit_ok);
      it.addr = cfg.address; it.addr10 = 1;
    end
    if (!(dev_id && rd)) id_armed = 0;
    if (!rd || !match) ten_bit_ok = 0;                               // Sr followed by a different address ends the selection
    if (!match) wait (0);                                            // not for us: stay silent until STOP / START
    if (!is_gc && !dev_id && (cfg.nack_address != 0 || $realtime < t_busy)) begin
      if ($realtime >= t_busy && cfg.nack_address > 0) cfg.nack_address--;
      n_addr_naks++;
      cur = it;
      wait (0);
    end
    send_ack(1'b1);
    if (dev_id && !rd) begin                                         // the address of the device to identify follows
      low_phase(0, 0.0);
      recv_byte(b);
      if (b[7:1] != cfg.address[6:0]) wait (0);
      send_ack(1'b1); low_phase(0, 0.0);
      id_armed = 1;
      wait (0);
    end
    if (cfg.addr10 && !rd && !is_gc) begin                           // second address byte
      low_phase(0, stretch_len(cfg.stretch_ns));
      recv_byte(b);
      if (b != cfg.address[7:0]) wait (0);
      send_ack(1'b1);
      ten_bit_ok = 1;
    end
    it.addr_ack = 1;
    cur = it;
    if (is_gc) n_gen_call++;
    if (rd) begin
      do begin
        bit [7:0] v = dev_id ? cfg.device_id[8 * (2 - nbytes % 3) +: 8] : tx_byte(ptr);
        send_byte(v, ack);
        add_byte(v, ack);
        nbytes++;
        if (!dev_id) ptr = cfg.next_ptr(ptr, 0);
      end while (ack);
      wait (0);                                                      // NACK: the master ends with STOP or Sr
    end
    forever begin
      low_phase(0, stretch_len(cfg.stretch_ns));
      recv_byte(b);
      ack = !(cfg.nack_after >= 0 && nbytes == cfg.nack_after);
      if (ack && !is_gc) begin
        if (nbytes < cfg.ptr_bytes) begin
          p = (p << 8) | b;
          if (nbytes == cfg.ptr_bytes - 1) ptr = cfg.wrap_ptr(p);
        end else begin rx_byte(ptr, b); ptr = cfg.next_ptr(ptr, 1); stored = 1; end
      end
      add_byte(b, ack);
      nbytes++;
      if (!ack) n_naks++;
      send_ack(ack);
      if (!ack) begin low_phase(0, 0.0); wait (0); end
    end
  endtask

  protected virtual function void publish();
    cur.end_time = $time;
    n_msgs++;
    ap_rx.write(cur);
    cur = null;
  endfunction
endclass : i2c_slave_driver
