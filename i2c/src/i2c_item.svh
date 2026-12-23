// i2c_item - one I2C message: START (or repeated START), address, R/W, data bytes, then STOP or repeated START
class i2c_item extends uvm_sequence_item;
  rand bit [9:0]    addr;
  rand bit          addr10;
  rand bit          read;
  rand bit [7:0]    data[];            // write: bytes to send (none = address only); read: filled with the bytes received
  rand int unsigned nread;             // read: number of bytes (0 = address only, e.g. a START byte)
  rand bit          stop;              // 1: STOP at the end, 0: the next message starts with a repeated START
  rand bit          nack_last;         // read: NACK the last byte (required before STOP / Sr)
  rand bit          stop_on_nack;      // a refused address ends with a STOP even if stop = 0
  rand bit          stop_on_data_nack; // write: a refused data byte ends with a STOP even if stop = 0 (SMBus rule)
  rand bit          read_block;        // read: the first byte gives the number of further bytes (SMBus block read) ...
  rand bit [7:0]    block_extra;       // ... plus this many (1 = PEC)
  rand bit          a10_short;         // 10-bit read after a write to the same address without STOP: Sr + 11110xx1 only
  rand bit          hs;                // high-speed mode: the master sends its master code first (once per START ... STOP)
  rand bit          sync_start;        // wait for a START of another master and start together with it (arbitration)
  rand i2c_inject_e inject;            // illegal condition at byte inject_byte, before / in bit inject_bit
  rand int unsigned inject_byte, inject_bit;

  // observation (master response / monitor)
  bit          addr_ack;
  bit          acks[];                 // ACK (1) / NACK (0) of every data byte
  bit          arb_lost;
  bit          aborted;                // master: bus stuck, stretch time-out or reset
  bit          timeout;                // master: SCL was low longer than cfg.abort_low_ns (aborted too, if data was cut)
  bit          incomplete;             // monitor: cut by a START / STOP in the middle of a byte or by an injected one
  bit          repeated_start;         // the message began with a repeated START
  time         start_time, end_time;
  real         min_low_ns, min_high_ns, max_low_ns;    // monitor: SCL low / high times (0 = none measured)

  `uvm_object_utils(i2c_item)

  constraint c_addr  { !addr10 -> addr < 128; soft addr10 == 0; }
  constraint c_len   { nread <= 65536; data.size() <= 65536; read -> data.size() == 0; }
  constraint c_len_s { soft nread inside {[1:16]}; soft data.size() <= 16; soft (!read -> data.size() >= 1); }
  constraint c_misc  { soft stop == 1; soft nack_last == 1; soft stop_on_nack == 1; soft a10_short == 0; soft stop_on_data_nack == 0; soft read_block == 0; soft block_extra == 0; soft hs == 0; soft sync_start == 0; }
  constraint c_inj   { soft inject == I2C_INJ_NONE; inject_bit <= 7; soft inject_byte <= 2; }

  function new(string name = "i2c_item");
    super.new(name);
    stop = 1; nack_last = 1; stop_on_nack = 1; nread = 1;       // usable without randomize()
  endfunction

  // the message went through: address and all written bytes acknowledged
  function bit ok();
    if (!addr_ack || arb_lost || aborted) return 0;
    if (!read) foreach (acks[i]) if (!acks[i]) return 0;
    return 1;
  endfunction

  virtual function void do_copy(uvm_object rhs);
    i2c_item r;
    super.do_copy(rhs);
    if (!$cast(r, rhs)) `vip_fatal("I2C_ITEM", "do_copy: type mismatch")
    addr = r.addr; addr10 = r.addr10; read = r.read; data = r.data; nread = r.nread; stop = r.stop; nack_last = r.nack_last;
    stop_on_nack = r.stop_on_nack; a10_short = r.a10_short; stop_on_data_nack = r.stop_on_data_nack;
    read_block = r.read_block; block_extra = r.block_extra; timeout = r.timeout; hs = r.hs; sync_start = r.sync_start;
    inject = r.inject; inject_byte = r.inject_byte; inject_bit = r.inject_bit;
    addr_ack = r.addr_ack; acks = r.acks; arb_lost = r.arb_lost; aborted = r.aborted; incomplete = r.incomplete;
    repeated_start = r.repeated_start; start_time = r.start_time; end_time = r.end_time;
    min_low_ns = r.min_low_ns; min_high_ns = r.min_high_ns; max_low_ns = r.max_low_ns;
  endfunction

  // the content on the bus: address, direction, data and acknowledges, STOP / Sr
  virtual function bit do_compare(uvm_object rhs, uvm_comparer comparer);
    i2c_item r;
    if (!$cast(r, rhs)) return 0;
    return addr == r.addr && addr10 == r.addr10 && read == r.read && hs == r.hs && addr_ack == r.addr_ack &&
           data == r.data && acks == r.acks && stop == r.stop && repeated_start == r.repeated_start;
  endfunction

  virtual function string convert2string();
    string s = $sformatf("%s%s%s 0x%0h %s%s %0d byte(s)", repeated_start ? "Sr " : "S ", hs ? "Hs " : "", addr10 ? "A10" : "A7", addr, read ? "RD" : "WR",
                         addr_ack ? "" : " (addr NACK)", data.size());
    foreach (data[i]) if (i < 8) s = {s, $sformatf(" %02h%s", data[i], (i < acks.size() && !acks[i]) ? "N" : "")};
    if (arb_lost) s = {s, " ARB_LOST"};
    if (aborted) s = {s, " ABORTED"};
    if (incomplete) s = {s, " INCOMPLETE"};
    if (inject != I2C_INJ_NONE) s = {s, " ", inject.name()};
    return {s, stop ? " P" : ""};
  endfunction
endclass : i2c_item
