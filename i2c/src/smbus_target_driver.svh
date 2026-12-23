// -----------------------------------------------------------------------------
// smbus_target_driver - VIP target: plays cfg.dev (smbus_device / pmbus_device) on the bus
//   * own address, Alert Response Address (while SMBALERT# is asserted), Device Default Address (ARP), host address
//     (Host Notify), ZONE_WRITE / ZONE_READ addresses; several devices may answer: bitwise arbitration of the data
//   * a write is executed at the STOP (also a group command), never after a wrong PEC, a refused byte or a cut message
//   * SCL low longer than tTIMEOUT,MIN: both lines are released and the message is forgotten (4.2.2)
//   * clock stretching with the stretch fields of the configuration
// -----------------------------------------------------------------------------
class smbus_target_driver extends i2c_slave_driver;
  `uvm_component_utils(smbus_target_driver)

  typedef enum { W_NONE, W_OWN, W_ARP, W_HOST, W_ZONE_WR, W_ZONE_RD, W_ALERT } kind_e;
  smbus_agent_cfg scfg;
  smbus_device    dev;
  int unsigned    n_timeout, n_lost;

  protected kind_e      pend;               // write part received in this transaction and not consumed yet
  protected smb_bytes_t wb;
  protected bit         bad;                // a byte of it was refused
  protected bit [7:0]   crc;                // over the write part (address included)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  function void start_of_simulation_phase(uvm_phase phase);
    super.start_of_simulation_phase(phase);
    if (!$cast(scfg, cfg)) `vip_fatal("I2C_CFG", "smbus_target_driver needs an smbus_agent_cfg")
    dev = scfg.dev;
    dev.vif = cfg.vif;
    dev.power_on();
  endfunction

  task run_phase(uvm_phase phase);
    fork
      super.run_phase(phase);
      begin
        wait (slot >= 0);
        forever begin
          vif.drv_alert_oe[slot] = dev.alert;
          wait (dev.alert !== vif.drv_alert_oe[slot]);
        end
      end
    join
  endtask

  protected virtual function void on_reset();
    clear_pending();
    if (vif.rst_n === 1'b0) dev.power_on();
  endfunction
  protected function void clear_pending(); pend = W_NONE; wb.delete(); bad = 0; crc = 0; endfunction

  // SCL low longer than tTIMEOUT,MIN: ready for a START before tTIMEOUT,MAX
  protected virtual task bus_abort();
    real t = scfg.lim.t_timeout_min + 0.2 * (scfg.lim.t_timeout_max - scfg.lim.t_timeout_min);
    bit  hit = 0;
    if (!scfg.timeout_en) wait (0);
    while (!hit) begin
      wait (vif.scl_f === 1'b0);
      fork begin
        fork
          wait (vif.scl_f === 1'b1);
          begin #(t * 1ns); hit = 1; end
        join_any
        disable fork;
      end join
    end
    n_timeout++;
  endtask

  // ---------------------------------------------------------------- end of a message
  protected virtual function void msg_end(bit stop, bit partial, bit aborted);
    if (aborted) begin
      if (cur != null || pend != W_NONE) dev.fault(SMF_TIMEOUT);      // not a fault of a device that was not addressed
      dev.zone_end(); clear_pending();
      return;
    end
    if (partial && cur != null) begin dev.fault(SMF_FEW_BITS); bad = 1; end
    if (cur != null && cur.read) begin
      if (pend == W_OWN) pend = W_NONE;                               // the command was consumed by the read
      if (cur.data.size() == 0 && cur.addr == dev.address && !partial) dev.quick(1);
    end
    if (!stop) begin
      if (cur != null && !cur.read && pend == W_ZONE_RD && !bad && wb.size() == 2) dev.zone_prepare(wb);
      return;
    end
    if (!bad && !dev.rx_bad) case (pend)
      W_OWN:     if (wb.size() == 0) dev.quick(0); else void'(dev.exec_write(wb));
      W_ARP:     if (wb.size() != 0) dev.arp_exec(wb);
      W_HOST:    if (wb.size() == 3) begin
                   smbus_device::notify_t n;
                   n.addr = wb[0][7:1]; n.data = {wb[2], wb[1]};
                   dev.notify_q.push_back(n);
                 end
      W_ZONE_WR: if (wb.size() != 0) dev.zone_wr_exec(wb);
      default: ;
    endcase
    dev.zone_end();
    clear_pending();
  endfunction

  // ---------------------------------------------------------------- address decoding
  protected function kind_e classify(bit [6:0] a, bit rd, bit rs);
    if (!dev.present) return W_NONE;
    if (dev.is_host) return (a == SMB_HOST_ADDR && !rd) ? W_HOST : W_NONE;
    if (a == SMB_ALERT_ADDR) return (rd && dev.alert && dev.ara_en && dev.addr_valid()) ? W_ALERT : W_NONE;
    if (a == SMB_DEFAULT_ADDR && dev.arp_type != ARP_NONE) begin
      if (!rd) return W_ARP;
      return (rs && pend == W_ARP && !bad && dev.arp_can_read(wb)) ? W_ARP : W_NONE;
    end
    if (dev.zone_capable() && dev.addr_valid()) begin
      if (a == PMB_ZONE_WR_ADDR && !rd) return W_ZONE_WR;
      if (a == PMB_ZONE_RD_ADDR) begin
        if (!rd) return dev.zone_rd_active() ? W_ZONE_RD : W_NONE;
        return (rs && dev.zone_pending()) ? W_ZONE_RD : W_NONE;
      end
    end
    return (dev.addr_valid() && a == dev.address) ? W_OWN : W_NONE;
  endfunction

  protected function bit accept(bit [7:0] c);
    case (pend)
      W_OWN:     return dev.wr_accept(wb, c);
      W_ARP:     return dev.arp_accept(wb, c);
      W_HOST:    return wb.size() <= 3;
      W_ZONE_WR: return dev.zone_wr_accept(wb, c);
      W_ZONE_RD: return dev.zone_ctl_accept(wb);
      default:   return 0;
    endcase
  endfunction

  // sends a byte that other devices may send too: lost = another device pulled SDA low where this one sent 1
  protected task send_arb(bit [7:0] v, output bit ack, output bit lost);
    lost = 0; ack = 0;
    for (int i = 7; i >= 0; i--) begin
      low_phase(!v[i], (i == 7) ? stretch_len(cfg.stretch_ns) : bit_stretch());
      @(posedge vif.scl_f);
      if (v[i] && vif.sda_f === 1'b0) begin lost = 1; return; end
      @(negedge vif.scl_f);
      nbits = 9 - i;
    end
    low_phase(0, 0.0);
    @(posedge vif.scl_f);
    ack = (vif.sda_f === 1'b0);
    @(negedge vif.scl_f);
    nbits = 0;
  endtask

  // ---------------------------------------------------------------- one message (ended by main_loop at START / STOP)
  protected virtual task handle(bit rs);
    bit [7:0] b;
    bit       ack;
    kind_e    k;
    i2c_item  it = i2c_item::type_id::create("target_msg");
    it.start_time = $time; it.repeated_start = rs; it.data = new[0]; it.acks = new[0];
    if (!rs) begin clear_pending(); dev.zone_end(); end
    recv_byte(b);
    it.addr = b[7:1]; it.read = b[0];
    k = classify(b[7:1], b[0], rs);
    if (k == W_NONE) wait (0);
    if (k == W_OWN && cfg.nack_address != 0) begin                 // against the rules (5.2): a device must acknowledge its address
      if (cfg.nack_address > 0) cfg.nack_address--;
      n_addr_naks++;
      cur = it;
      wait (0);
    end
    send_ack(1'b1);
    it.addr_ack = 1;
    cur = it;
    if (!b[0]) begin
      pend = k; wb.delete(); bad = 0; dev.rx_bad = 0;
      crc = smb_crc8(8'h00, b);
      forever begin
        low_phase(0, stretch_len(cfg.stretch_ns));
        recv_byte(b);
        wb.push_back(b);
        ack = accept(crc);
        crc = smb_crc8(crc, b);
        add_byte(b, ack);
        send_ack(ack);
        if (!ack) begin bad = 1; n_naks++; low_phase(0, 0.0); wait (0); end
      end
    end else read_part(k, b, rs);
  endtask

  protected task read_part(kind_e k, bit [7:0] a, bit rs);
    smb_bytes_t  r;
    bit          ack, lost, with_pec = dev.pec;
    bit [7:0]    c;
    int unsigned i = 0;
    c = smb_crc8((k inside {W_OWN, W_ARP} && rs && pend == k) ? crc : 8'h00, a);
    case (k)
      W_OWN: begin
        bit dead = bad;                                              // the command was refused: nothing to return
        r = dead ? '{} : dev.respond(wb, rs && pend == W_OWN);
        if (r.size() == 0) with_pec = 0;
      end
      W_ARP:     begin r = dev.arp_response(); with_pec = 1; end     // ARP always uses PEC
      W_ALERT:   r = '{{dev.address, 1'b0}};
      W_ZONE_RD: r = dev.zone_response();
      default: ;
    endcase
    forever begin
      bit [7:0] v = (i < r.size()) ? r[i] : (i == r.size() && with_pec) ? c : 8'hFF;
      if (i == r.size() && with_pec && dev.corrupt_pec != 0) begin v = ~v; dev.corrupt_pec--; vif.smb_inject = 1; end
      if (k == W_OWN) begin send_byte(v, ack); lost = 0; end else send_arb(v, ack, lost);
      if (lost) begin n_lost++; sda_low(0); cur = null; wait (0); end
      if (i < r.size()) c = smb_crc8(c, v);
      if (r.size() != 0 && i == r.size() + (with_pec ? 1 : 0)) dev.fault(SMF_OVER_READ);
      add_byte(v, ack);
      i++;
      if (k == W_ZONE_RD && i == r.size()) dev.zone_sent();                  // the controller may leave out the PEC
      if (!ack) break;
    end
    if (k == W_ALERT) dev.ara_done();
    wait (0);
  endtask
endclass : smbus_target_driver
