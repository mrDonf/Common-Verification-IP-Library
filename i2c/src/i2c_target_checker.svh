// -----------------------------------------------------------------------------
// i2c_target_checker - reference model of a DUT that is an I2C slave with a pointer + memory (register file, EEPROM)
//   cfg describes the DUT with the fields of a VIP slave: address, addr10, ptr_bytes, mem_size, page_size.
//   Fed by a monitor. Accepted writes go into a mirror memory; bytes read from written locations must match it:
//     I2C_TGT_DATA   the DUT returned something else than what was written
//     I2C_TGT_NACK   the DUT refused its own address (allow_busy = 1: allowed, e.g. an EEPROM write cycle)
//   Read-only, self-changing or side-effect registers: exclude them with ignore(first, last), or preload mirror.
// -----------------------------------------------------------------------------
class i2c_target_checker extends uvm_subscriber #(i2c_item);
  `uvm_component_utils(i2c_target_checker)

  i2c_agent_cfg  cfg;
  vip_sparse_mem mirror;
  bit            allow_busy = 1'b0;
  int unsigned   n_checked, n_unknown, n_mismatch;
  protected int unsigned ptr;
  protected bit  m_ign[int unsigned];

  function new(string name, uvm_component parent);
    super.new(name, parent);
    mirror = new();
  endfunction

  function void ignore(int unsigned first, int unsigned last);
    for (int unsigned a = first; a <= last; a++) m_ign[a] = 1;
  endfunction
  function void reset_model(bit clear_mem = 0);
    ptr = 0;
    if (clear_mem) mirror.clear();
  endfunction

  function void write(i2c_item t);
    int unsigned p = 0;
    if (t.addr != cfg.address || t.addr10 != cfg.addr10) return;
    if (!t.addr_ack) begin
      if (!allow_busy && !t.incomplete) `vip_error("I2C_TGT_NACK", $sformatf("the DUT did not acknowledge its address 0x%0h", cfg.address))
      return;
    end
    foreach (t.data[i]) begin
      if (!t.read) begin
        if (!t.acks[i]) break;
        if (i < cfg.ptr_bytes) begin
          p = (p << 8) | t.data[i];
          if (i == cfg.ptr_bytes - 1) ptr = cfg.wrap_ptr(p);
        end else begin mirror.write_byte(ptr, t.data[i]); ptr = cfg.next_ptr(ptr, 1); end
      end else begin
        if (!mirror.is_written(ptr) || m_ign.exists(ptr)) n_unknown++;
        else begin
          n_checked++;
          if (mirror.read_byte(ptr) != t.data[i]) begin
            n_mismatch++;
            `vip_error("I2C_TGT_DATA", $sformatf("location 0x%0h: written 0x%02h, the DUT returned 0x%02h", ptr, mirror.read_byte(ptr), t.data[i]))
          end
        end
        ptr = cfg.next_ptr(ptr, 0);
      end
    end
  endfunction

  function void report_phase(uvm_phase phase);
    `vip_info("I2C_TGT", $sformatf("DUT 0x%0h: %0d byte(s) checked, %0d of unknown locations, %0d mismatches", cfg.address, n_checked, n_unknown, n_mismatch), UVM_LOW)
  endfunction
endclass : i2c_target_checker
