// -----------------------------------------------------------------------------
// PMBus sequence library (controller side), on top of smbus_base_seq
//   pm_write / pm_read      any standard command by its transaction type
//   linear11 / vout helpers engineering units; vout_mode is read once per device
//   group(), page helpers, PAGE_PLUS, QUERY, COEFFICIENTS, SMBALERT_MASK, extended commands, zones
// -----------------------------------------------------------------------------
class pmbus_base_seq extends smbus_base_seq;
  `uvm_object_utils(pmbus_base_seq)
  typedef struct { bit [6:0] addr; smb_bytes_t bytes; } group_t;        // bytes: command, data (blocks with the count)
  typedef struct { smb_bytes_t data; bit [6:0] addr; bit paged; bit [7:0] page; } zone_rsp_t;

  function new(string name = "pmbus_base_seq"); super.new(name); endfunction

  // d without the count of a block
  task pm_write(bit [6:0] a, bit [7:0] c, smb_bytes_t d, output bit ok);
    smbus_cmd_t x = pmbus_std_cmd(c);
    if (x.wr == SMB_BLOCK_WRITE) d.push_front(8'(d.size()));
    write_cmd(a, c, d, ok);
  endtask
  task pm_read(bit [6:0] a, bit [7:0] c, output smb_bytes_t d, output bit ok);
    smbus_cmd_t x = pmbus_std_cmd(c);
    read_cmd(a, c, smb_rd_len(x.rd), d, ok);
  endtask

  task set_page(bit [6:0] a, bit [7:0] p, output bit ok); write_byte(a, PMB_PAGE, p, ok); endtask
  task clear_faults(bit [6:0] a, output bit ok); send_byte(a, PMB_CLEAR_FAULTS, ok); endtask

  task write_lin11(bit [6:0] a, bit [7:0] c, real x, output bit ok); write_word(a, c, pmb_real_to_lin11(x), ok); endtask
  task read_lin11(bit [6:0] a, bit [7:0] c, output real x, output bit ok);
    bit [15:0] v;
    read_word(a, c, v, ok);
    x = pmb_lin11_to_real(v);
  endtask
  // output voltage in the ULINEAR16 format, exponent from VOUT_MODE
  task write_vout(bit [6:0] a, bit [7:0] c, real x, output bit ok);
    bit [7:0] m;
    read_byte(a, PMB_VOUT_MODE, m, ok);
    if (ok && m[6:5] != 0) begin `vip_error("PMB_SEQ", $sformatf("VOUT_MODE 0x%02h is not ULINEAR16", m)) ok = 0; end
    if (ok) write_word(a, c, pmb_real_to_ulin16(x, m[4:0]), ok);
  endtask
  task read_vout(bit [6:0] a, bit [7:0] c, output real x, output bit ok);
    bit [7:0] m; bit [15:0] v;
    x = 0;
    read_byte(a, PMB_VOUT_MODE, m, ok);
    if (ok && m[6:5] != 0) begin `vip_error("PMB_SEQ", $sformatf("VOUT_MODE 0x%02h is not ULINEAR16", m)) ok = 0; end
    if (ok) begin read_word(a, c, v, ok); x = pmb_ulin16_to_real(v, m[4:0]); end
  endtask

  // Group Command Protocol: one command per device, executed by all of them at the STOP
  task group(group_t g[$], output bit ok);
    ok = 1;
    foreach (g[i]) begin
      bit k;
      wr_msg(g[i].addr, g[i].bytes, k, i == g.size() - 1, pec);
      if (!k) begin ok = 0; return; end                                  // the controller gave up with a STOP
    end
  endtask

  // Extended Command Protocol: ext = FEh (manufacturer) or FFh (PMBus)
  task ext_write(bit [6:0] a, bit [7:0] ext, bit [7:0] c, smb_bytes_t d, output bit ok);
    wr_msg(a, {ext, c, d}, ok, 1, pec);
  endtask
  task ext_read(bit [6:0] a, bit [7:0] ext, bit [7:0] c, int n, output smb_bytes_t d, output bit ok);
    rd_msg(a, '{ext, c}, 1, n, d, ok, pec);
  endtask

  // d: data bytes of the command (blocks with their count)
  task page_plus_write(bit [6:0] a, bit [7:0] p, bit [7:0] c, smb_bytes_t d, output bit ok); block_write(a, PMB_PAGE_PLUS_WRITE, {p, c, d}, ok); endtask
  task page_plus_read(bit [6:0] a, bit [7:0] p, bit [7:0] c, output smb_bytes_t d, output bit ok); block_process_call(a, PMB_PAGE_PLUS_READ, '{p, c}, d, ok); endtask
  task query(bit [6:0] a, bit [7:0] c, output bit [7:0] v, output bit ok);
    smb_bytes_t d;
    block_process_call(a, PMB_QUERY, '{c}, d, ok);
    if (d.size() != 1) ok = 0;
    v = d.size() ? d[0] : 8'h00;
  endtask
  task coefficients(bit [6:0] a, bit [7:0] c, bit for_read, output pmbus_coeff_t k, output bit ok);
    smb_bytes_t d;
    block_process_call(a, PMB_COEFFICIENTS, '{c, 8'(for_read)}, d, ok);
    if (d.size() != 5) begin ok = 0; return; end
    k.m = {d[1], d[0]}; k.b = {d[3], d[2]}; k.r = d[4];
  endtask
  task set_alert_mask(bit [6:0] a, bit [7:0] status_cmd, bit [7:0] m, output bit ok); write_cmd(a, PMB_SMBALERT_MASK, '{status_cmd, m}, ok); endtask
  task get_alert_mask(bit [6:0] a, bit [7:0] status_cmd, output bit [7:0] m, output bit ok);
    smb_bytes_t d;
    block_process_call(a, PMB_SMBALERT_MASK, '{status_cmd}, d, ok);
    m = d.size() ? d[0] : 8'h00;
  endtask

  // zones (part I 5.6.3)
  task zone_config(bit [6:0] a, bit [7:0] wr_zone, bit [7:0] rd_zone, output bit ok); write_cmd(a, PMB_ZONE_CONFIG, '{wr_zone, rd_zone}, ok); endtask
  task zone_active(bit [7:0] wr_zone, bit [7:0] rd_zone, output bit ok); write_cmd(PMB_ZONE_WR_ADDR, PMB_ZONE_ACTIVE, '{wr_zone, rd_zone}, ok); endtask
  task zone_write(bit [7:0] c, smb_bytes_t d, output bit ok); write_cmd(PMB_ZONE_WR_ADDR, c, d, ok); endtask
  // ctl = COMMAND CONTROL CODE, arg = STATUS MASK or command; n = data bytes per device. ctl[7] (AR): until nobody answers
  task zone_read(bit [7:0] ctl, bit [7:0] arg, int unsigned n, output zone_rsp_t rsp[$], output bit ok);
    rsp.delete();
    wr_msg(PMB_ZONE_RD_ADDR, '{ctl, arg}, ok, 0, 0);
    if (!ok) return;
    forever begin
      i2c_item   it = smb_item(PMB_ZONE_RD_ADDR, 1);
      zone_rsp_t z;
      bit        k;
      it.nread = n + 2 + pec;
      it.stop = !ctl[7];
      it.nack_last = !ctl[7] || !pec;                                     // figure 12: ACK, then a repeated START for the next device.
                                                                          // Without PEC a NACK: the device would go on with its PEC
      send(it, k); result(it);
      if (!k) begin ok = (rsp.size() != 0); return; end                   // nobody left: the driver sent the STOP
      if (pec) begin
        bit [7:0] c = smb_crc8(8'h00, {PMB_ZONE_RD_ADDR, 1'b1});
        for (int unsigned i = 0; i < it.data.size() - 1; i++) c = smb_crc8(c, it.data[i]);
        if (c != it.data[it.data.size() - 1]) begin pec_err = 1; ok = 0; end
      end
      for (int unsigned i = 0; i < n; i++) z.data.push_back(it.data[i]);
      z.addr = it.data[n][7:1]; z.paged = it.data[n][0]; z.page = it.data[n + 1];
      rsp.push_back(z);
      if (!ctl[7]) return;
      if (rsp.size() > 1024) begin `vip_error("PMB_SEQ", "ZONE_READ never ends: a device answers again and again") ok = 0; return; end
    end
  endtask
endclass : pmbus_base_seq

class pmbus_api_seq extends pmbus_base_seq;
  `uvm_object_utils(pmbus_api_seq)
  bit stop_seq;
  function new(string name = "pmbus_api_seq"); super.new(name); endfunction
  task body(); wait (stop_seq); endtask
endclass : pmbus_api_seq
