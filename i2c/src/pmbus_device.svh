// -----------------------------------------------------------------------------
// pmbus_device - SMBus target with the PMBus 1.3.1 command set
//   commands  : every standard command of table 31 (support(code, 0) removes one); MFR_SPECIFIC and extended commands with
//               set_cmd(); values are stored per PAGE
//   status    : STATUS_* registers per page (CML, OTHER, BUSY for the whole device), STATUS_BYTE / STATUS_WORD derived,
//               write 1 to clear, CLEAR_FAULTS, SMBALERT_MASK; raise_fault() sets bits as the hardware would
//   faults    : communication faults of sections 10.8 / 10.9 set STATUS_CML / BUSY and SMBALERT#
//   protocols : PAGE_PLUS, QUERY, COEFFICIENTS, group command (executed at the STOP), extended commands, ZONE_WRITE / ZONE_READ
//   Not modelled: the power stage (OPERATION, limits and sequencing are plain registers), CONTROL and WP pins, AVSBus.
// -----------------------------------------------------------------------------
class pmbus_device extends smbus_device;
  `uvm_object_utils(pmbus_device)

  int unsigned  n_pages = 1;
  bit           zones_en = 1'b1;
  bit [1:0]     max_speed = 2'b10;          // CAPABILITY[6:5]: 00 = 100 kHz, 01 = 400 kHz, 10 = 1 MHz
  bit [7:0]     revision  = 8'h33;          // PMBUS_REVISION: parts I and II 1.3
  pmbus_coeff_t coeff[int unsigned];        // DIRECT coefficients per command (default m = 1, b = 0, R = 0)
  bit [2:0]     fmt[int unsigned];          // QUERY data format bits [4:2] per command (default 000, blocks and Send Byte 111)

  bit [7:0]     page;
  bit [7:0]     st[int unsigned];           // {page, status command code}
  bit [7:0]     mask[int unsigned];         // SMBALERT_MASK, same key
  bit           st_busy, off, pg_n;         // BUSY; OFF and PG_STATUS# follow the device
  bit [31:0]    st_unknown;                 // UNKNOWN per page
  bit [7:0]     zone_wr[32], zone_rd[32];   // configured zones per page (FEh = no zone)
  bit [7:0]     act_wr, act_rd;             // active zones
  int unsigned  n_wp_ignored;               // writes dropped by WRITE_PROTECT

  protected smb_bytes_t store_user[int unsigned], store_def[int unsigned];
  protected smb_bytes_t zq[$];              // responses this device still has to send in the running ZONE_READ
  protected bit [7:0]   zctl;
  protected bit         m_powered;
  protected bit         m_zone;             // the running write came through the ZONE_WRITE address

  function new(string name = "pmbus_device");
    super.new(name);
    address = 7'h40; recv_byte_en = 0;
    for (int c = 0; c < 256; c++) support(c, 1);
    foreach (zone_wr[i]) begin zone_wr[i] = 8'hFE; zone_rd[i] = 8'hFE; end
  endfunction

  function void support(bit [7:0] code, bit on);
    smbus_cmd_t c = pmbus_std_cmd(code);
    if (on) set_cmd(code, c.wr, c.rd); else cmds.delete(code);
  endfunction

  virtual function bit is_ext(bit [7:0] code); return code >= 8'hFE; endfunction
  protected function bit global_status(bit [7:0] c); return c inside {PMB_STATUS_CML, PMB_STATUS_OTHER}; endfunction
  protected function int unsigned skey(bit [7:0] p, bit [7:0] c); return {global_status(c) ? 8'h00 : p, c}; endfunction
  protected function bit [7:0] rpage(); return (page == 8'hFF) ? 8'h00 : page; endfunction       // page of a read
  // register key: {page, command}; the commands of the device itself have no page
  protected function bit unpaged(int unsigned key);
    return key inside {PMB_PAGE, PMB_WRITE_PROTECT, PMB_CAPABILITY, PMB_QUERY, PMB_PMBUS_REVISION, PMB_ZONE_ACTIVE};
  endfunction
  function int unsigned rkey(bit [7:0] p, int unsigned key); return ((unpaged(key) ? 32'h0 : 32'(p)) << 16) | key; endfunction

  // ================================================================ status
  function bit [7:0] status(bit [7:0] c, bit [7:0] p);
    return st.exists(skey(p, c)) ? st[skey(p, c)] : 8'h00;
  endfunction
  function bit [15:0] status_word(bit [7:0] p);
    bit [15:0] w = 0;
    w[15] = |status(PMB_STATUS_VOUT, p);
    w[14] = |status(PMB_STATUS_IOUT, p);
    w[13] = |status(PMB_STATUS_INPUT, p);
    w[12] = |status(PMB_STATUS_MFR_SPECIFIC, p);
    w[11] = pg_n;
    w[10] = |{status(PMB_STATUS_FANS_1_2, p), status(PMB_STATUS_FANS_3_4, p)};
    w[9]  = |status(PMB_STATUS_OTHER, p);
    w[8]  = st_unknown[p[4:0]];
    w[7]  = st_busy;
    w[6]  = off;
    w[5]  = status(PMB_STATUS_VOUT, p)[7];
    w[4]  = status(PMB_STATUS_IOUT, p)[7];
    w[3]  = status(PMB_STATUS_INPUT, p)[4];
    w[2]  = |status(PMB_STATUS_TEMPERATURE, p);
    w[1]  = |status(PMB_STATUS_CML, p);
    // a fault or warning that bits 7:1 of this byte do not show
    w[0]  = |{status(PMB_STATUS_VOUT, p) & 8'h7F, status(PMB_STATUS_IOUT, p) & 8'h7F, status(PMB_STATUS_INPUT, p) & 8'hEF,
              w[12], w[10:8]};
    return w;
  endfunction
  // a warning / fault event: latches status bits, asserts SMBALERT# unless masked (10.3)
  function void raise_fault(bit [7:0] status_cmd, bit [7:0] bits, bit [7:0] p = 0);
    int unsigned k = skey(p, status_cmd);
    bit [7:0]    fresh = bits & ~status(status_cmd, p);
    st[k] = status(status_cmd, p) | bits;
    if (|(fresh & ~(mask.exists(k) ? mask[k] : 8'h00))) assert_alert();
  endfunction
  protected function void assert_alert();
    if (!ara_en || alert) return;
    if (vif != null && vif.smbalert_n === 1'b1) st[skey(0, PMB_STATUS_OTHER)] = status(PMB_STATUS_OTHER, 0) | 8'h01;   // first to assert
    alert = 1;
  endfunction
  virtual function void fault(smbus_fault_e f);
    super.fault(f);
    case (f)
      SMF_PEC:                              raise_fault(PMB_STATUS_CML, 8'h20);
      SMF_BAD_CMD:                          raise_fault(PMB_STATUS_CML, 8'h80);
      SMF_BAD_DATA, SMF_TOO_MANY:           raise_fault(PMB_STATUS_CML, 8'h40);
      SMF_OVER_READ, SMF_FEW_BITS, SMF_READ_START, SMF_TIMEOUT: raise_fault(PMB_STATUS_CML, 8'h02);
      SMF_BUSY: begin if (!st_busy) assert_alert(); st_busy = 1; end
      default: ;                                                       // too few bytes: not an error (10.8.4)
    endcase
  endfunction
  function void clear_faults();
    for (int unsigned p = 0; p < n_pages; p++) if (page == 8'hFF || page == p) begin
      for (bit [7:0] c = PMB_STATUS_VOUT; c <= PMB_STATUS_FANS_3_4; c++) st.delete(skey(p, c));
      st_unknown[p] = 0;
    end
    st_busy = 0; alert = 0;
  endfunction

  virtual function void power_on();
    super.power_on();
    page = 0; st.delete(); mask.delete(); st_busy = 0; st_unknown = 0; act_wr = 0; act_rd = 0; zq.delete();
    if (!m_powered) store_user = regs;                                 // values given before the simulation: as stored by the user
    m_powered = 1;
    regs = store_user;
  endfunction
  // value returned by a read command, e.g. telemetry (blocks without the count)
  function void preset(int unsigned key, smb_bytes_t d, bit [7:0] p = 0); regs[rkey(p, key)] = d; endfunction

  // ================================================================ checks of command and data
  virtual function bit cmd_ok(int unsigned key, bit zone);
    if (key == PMB_ZONE_ACTIVE) return zones_en;                       // written: zone address only, see data_ok
    if (key == PMB_ZONE_CONFIG) return zones_en && !zone;
    if (zone) return !(key inside {PMB_PAGE, PMB_PAGE_PLUS_READ}) && cmds[key].wr != SMB_NONE &&
                     !(cmds[key].rd inside {SMB_PROC_CALL, SMB_BLOCK_PROC_CALL} && key != PMB_SMBALERT_MASK);
    return 1;
  endfunction
  virtual function bit data_ok(int unsigned key, smb_bytes_t d);
    int unsigned n = d.size();
    case (key)
      PMB_PAGE:            return d[0] < n_pages || d[0] == 8'hFF;
      PMB_WRITE_PROTECT:   return d[0] inside {8'h80, 8'h40, 8'h20, 8'h00};
      PMB_ZONE_CONFIG:     return d[n - 1] <= 8'hBF || d[n - 1] == 8'hFE;
      PMB_ZONE_ACTIVE:     return m_zone && (d[n - 1] <= 8'hBF || d[n - 1] == 8'hFF);
      PMB_PAGE_PLUS_WRITE: begin
        if (n == 1) return d[0] >= 2;
        if (n == 2) return d[1] < n_pages || d[1] == 8'hFF;
        if (n == 3) return cmds.exists(d[2]) && cmds[d[2]].wr != SMB_NONE && !(d[2] inside {PMB_PAGE, PMB_PAGE_PLUS_WRITE, PMB_ZONE_ACTIVE});
        return 1;
      end
      PMB_PAGE_PLUS_READ: begin
        if (n == 2) return d[1] < n_pages;
        if (n == 3) return cmds.exists(d[2]) && cmds[d[2]].rd != SMB_NONE && !(d[2] inside {PMB_PAGE, PMB_PAGE_PLUS_READ});
        return 1;
      end
      default: return 1;
    endcase
  endfunction

  // ================================================================ execution
  protected function bit write_protected(int unsigned key);
    int unsigned k = rkey(0, PMB_WRITE_PROTECT);
    bit [7:0] wp = regs.exists(k) ? regs[k][0] : 8'h00;
    if (key == PMB_WRITE_PROTECT || wp == 0) return 0;
    if (key inside {PMB_OPERATION, PMB_PAGE}) return wp == 8'h80;
    if (key inside {PMB_ON_OFF_CONFIG, PMB_VOUT_COMMAND}) return wp != 8'h20;
    return 1;
  endfunction
  virtual function void do_write(int unsigned key, smb_bytes_t d);
    if (write_protected(key)) begin n_wp_ignored++; return; end
    case (key)
      PMB_PAGE:             page = d[0];
      PMB_CLEAR_FAULTS:     clear_faults();
      PMB_PAGE_PLUS_WRITE:  begin
        bit [7:0]     keep = page;
        smbus_proto_e p = cmds[d[1]].wr;
        smb_bytes_t   x;
        int           l = smb_wr_len(p);
        for (int i = 2; i < d.size(); i++) x.push_back(d[i]);
        if (l < 0) begin if (x.size() == 0 || x[0] != x.size() - 1) begin fault(SMF_BAD_DATA); return; end void'(x.pop_front()); end
        else if (x.size() != l) begin fault(SMF_BAD_DATA); return; end
        page = d[0]; do_write(d[1], x); page = keep;
      end
      PMB_ZONE_CONFIG:      foreach (zone_wr[p]) if (sel(p)) begin zone_wr[p] = d[0]; zone_rd[p] = d[1]; end
      PMB_ZONE_ACTIVE:      begin act_wr = d[0]; act_rd = d[1]; end
      PMB_STORE_USER_ALL:       store_user = regs;
      PMB_RESTORE_USER_ALL:     regs = store_user;
      PMB_STORE_DEFAULT_ALL:    store_def = regs;
      PMB_RESTORE_DEFAULT_ALL:  regs = store_def;
      PMB_STORE_USER_CODE:      for (int p = 0; p < n_pages; p++) if (sel(p)) copy_code(regs, store_user, rkey(p, d[0]));
      PMB_RESTORE_USER_CODE:    for (int p = 0; p < n_pages; p++) if (sel(p)) copy_code(store_user, regs, rkey(p, d[0]));
      PMB_STORE_DEFAULT_CODE:   for (int p = 0; p < n_pages; p++) if (sel(p)) copy_code(regs, store_def, rkey(p, d[0]));
      PMB_RESTORE_DEFAULT_CODE: for (int p = 0; p < n_pages; p++) if (sel(p)) copy_code(store_def, regs, rkey(p, d[0]));
      PMB_SMBALERT_MASK:    for (int p = 0; p < n_pages; p++) if (sel(p)) set_mask(d[0], p, d[1]);
      PMB_STATUS_BYTE:      if (d[0][7]) st_busy = 0;
      PMB_STATUS_WORD:      for (int p = 0; p < n_pages; p++) if (sel(p) && d[1][0]) st_unknown[p] = 0;
      default:
        if (key inside {[PMB_STATUS_VOUT:PMB_STATUS_FANS_3_4]}) begin           // write 1 to clear (10.2.4)
          for (int p = 0; p < n_pages; p++) if (sel(p)) st[skey(p, key)] = status(key, p) & ~d[0];
        end else for (int p = 0; p < n_pages; p++) if (sel(p)) regs[rkey(p, key)] = d;
    endcase
  endfunction
  protected function bit sel(int unsigned p); return p < n_pages && (page == 8'hFF || page == p); endfunction
  protected function void copy_code(ref smb_bytes_t src[int unsigned], ref smb_bytes_t dst[int unsigned], input int unsigned k);
    if (src.exists(k)) dst[k] = src[k];
  endfunction
  protected function void set_mask(bit [7:0] c, int unsigned p, bit [7:0] v);
    int unsigned k = skey(p, c);
    bit [7:0] old = mask.exists(k) ? mask[k] : 8'h00;
    mask[k] = v;
    if (|(status(c, p) & old & ~v)) assert_alert();                            // an unmasked latched fault asserts SMBALERT# (10.3)
  endfunction

  virtual function smb_bytes_t do_read(int unsigned key, smb_bytes_t args);
    bit [7:0]    p = rpage();
    bit [15:0]   w;
    case (key)
      PMB_PAGE:            return '{page};
      PMB_CAPABILITY:      return '{{pec, max_speed, ara_en, 4'h0}};
      PMB_PMBUS_REVISION:  return '{revision};
      PMB_QUERY:           return '{query(args[0])};
      PMB_ZONE_CONFIG:     return '{zone_wr[p], zone_rd[p]};
      PMB_ZONE_ACTIVE:     return '{act_wr, act_rd};
      PMB_SMBALERT_MASK:   return '{mask.exists(skey(p, args[0])) ? mask[skey(p, args[0])] : 8'h00};
      PMB_COEFFICIENTS:    begin
        pmbus_coeff_t c = '{16'd1, 16'd0, 8'd0};
        if (coeff.exists(args[0])) c = coeff[args[0]];
        return '{c.m[7:0], c.m[15:8], c.b[7:0], c.b[15:8], c.r};
      end
      PMB_PAGE_PLUS_READ:  begin
        bit [7:0]   keep = page;
        smb_bytes_t none, r;
        page = args[0];
        for (int i = 2; i < args.size(); i++) none.push_back(args[i]);
        r = format_read(cmds[args[1]].rd, do_read(args[1], none));
        if (smb_rd_len(cmds[args[1]].rd) < 0) void'(r.pop_front());
        page = keep;
        return r;
      end
      PMB_STATUS_BYTE:     begin w = status_word(p); return '{w[7:0]}; end
      PMB_STATUS_WORD:     begin w = status_word(p); return '{w[7:0], w[15:8]}; end
      default:
        if (key inside {[PMB_STATUS_VOUT:PMB_STATUS_FANS_3_4]}) return '{status(key, p)};
        else if (cmds[key].rd == SMB_PROC_CALL || cmds[key].rd == SMB_BLOCK_PROC_CALL) return process_call(key, args);
        else return regs.exists(rkey(p, key)) ? regs[rkey(p, key)] : '{};
    endcase
  endfunction
  virtual function bit [7:0] query(bit [7:0] c);
    smbus_cmd_t x;
    bit [2:0]   f;
    if (!cmds.exists(c) || is_ext(c)) return 8'h00;
    x = cmds[c];
    f = (x.wr inside {SMB_BLOCK_WRITE, SMB_SEND_BYTE} || x.rd inside {SMB_BLOCK_READ, SMB_BLOCK_PROC_CALL}) ? 3'b111 : 3'b000;
    if (fmt.exists(c)) f = fmt[c];
    return {1'b1, x.wr != SMB_NONE, x.rd != SMB_NONE, f, 2'b00};
  endfunction
  virtual function bit predictable(int unsigned key);
    if (!cmds.exists(key) || cmds[key].rd inside {SMB_NONE, SMB_PROC_CALL, SMB_BLOCK_PROC_CALL}) return 0;
    if (key inside {PMB_PAGE, PMB_CAPABILITY}) return 1;
    return regs.exists(rkey(rpage(), key));
  endfunction

  // ================================================================ zones (part I 5.6.3, part II 11.16)
  virtual function bit zone_capable(); return zones_en; endfunction
  protected function bit in_zone(bit [7:0] cfgd, bit [7:0] act); return cfgd != 8'hFE && (act == 8'hFF || act == cfgd); endfunction
  virtual function bit zone_wr_accept(smb_bytes_t wb, bit [7:0] crc);
    bit any = 0, ack;
    for (int p = 0; p < n_pages; p++) any |= in_zone(zone_wr[p], act_wr);
    if (!any && wb[0] != PMB_ZONE_ACTIVE) begin rx_bad = 1; return 0; end                // not addressed: silent, no fault
    m_zone = 1;
    ack = wr_accept(wb, crc, 1);
    m_zone = 0;
    return ack;
  endfunction
  virtual function void zone_wr_exec(smb_bytes_t wb);
    bit [7:0] keep = page;
    if (wb[0] == PMB_ZONE_ACTIVE) begin void'(exec_write(wb)); return; end
    for (int p = 0; p < n_pages; p++) if (in_zone(zone_wr[p], act_wr)) begin page = p; void'(exec_write(wb)); end
    page = keep;
  endfunction
  virtual function bit zone_rd_active();
    if (zones_en) for (int p = 0; p < n_pages; p++) if (in_zone(zone_rd[p], act_rd)) return 1;
    return 0;
  endfunction
  // ZONE_READ, write part: COMMAND CONTROL CODE, then STATUS MASK (ST = 1) or a command code
  virtual function bit zone_ctl_accept(smb_bytes_t wb);
    if (wb.size() == 1) return 1;
    if (wb.size() == 2) begin
      if (wb[0][6]) return 1;
      return (cmds.exists(wb[1]) && cmds[wb[1]].rd inside {SMB_READ_BYTE, SMB_READ_WORD, SMB_READ_32, SMB_READ_64, SMB_BLOCK_READ})
             ? 1 : reject(SMF_BAD_CMD);
    end
    return reject(SMF_TOO_MANY);
  endfunction
  virtual function void zone_prepare(smb_bytes_t wb);
    bit [7:0] keep = page;
    smb_bytes_t none;
    zq.delete(); zctl = wb[0];
    for (int p = 0; p < n_pages; p++) if (in_zone(zone_rd[p], act_rd)) begin
      smb_bytes_t r, x;
      page = p;
      if (zctl[6]) begin
        bit [15:0] w = status_word(p);
        r = '{(zctl[4] ? w[7:0] : w[15:8]) & ~wb[1]};
      end else r = format_read(cmds[wb[1]].rd, do_read(wb[1], none));
      if (zctl[4] && !zctl[6]) begin foreach (r[i]) x.push_front(r[i]); r = x; end                 // most significant byte first
      if (zctl[5]) foreach (r[i]) r[i] = ~r[i];
      r.push_back({address, n_pages > 1});
      r.push_back((n_pages > 1) ? 8'(p) : 8'hFF);
      zq.push_back(r);
    end
    page = keep;
  endfunction
  virtual function bit zone_pending(); return zq.size() != 0; endfunction
  virtual function smb_bytes_t zone_response(); return zq[0]; endfunction
  virtual function void zone_sent();                                    // sent without losing: AR = 0: once per device, AR = 1: next page
    void'(zq.pop_front());
    if (!zctl[7]) zq.delete();
  endfunction
  virtual function void zone_end(); zq.delete(); endfunction
endclass : pmbus_device
