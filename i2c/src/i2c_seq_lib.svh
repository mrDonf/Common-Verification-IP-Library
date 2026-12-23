// -----------------------------------------------------------------------------
// I2C sequence library (master side)
//   i2c_base_seq    write(addr, bytes), read(addr, n), write_read(addr, reg, n) (write + repeated START + read),
//                   probe(), ack_poll(), start_byte(), general_call(), software_reset(), read_device_id(), send() (any item)
//   i2c_api_seq     stays alive; the helpers can be called from any thread
//   i2c_rand_seq    n random messages to one address (writes of a pointer + data, reads from the pointer)
//   i2c_target_compliance_seq   conformance checks of a slave (DUT) against UM10204
// -----------------------------------------------------------------------------
class i2c_base_seq extends uvm_sequence #(i2c_item);
  `uvm_object_utils(i2c_base_seq)
  bit          addr10 = 0;
  bit          a10_short = 0;            // write_read() with a 10-bit address: only 11110xx1 after the repeated START
  bit          hs = 0;                   // high-speed mode transfers
  int unsigned arb_retry = 0;            // repeat a message that lost the arbitration up to n times
  int unsigned n_arb_lost;
  function new(string name = "i2c_base_seq");
    super.new(name);
  endfunction

  // sends an item built by the caller; ok = address and all written bytes acknowledged
  task send(i2c_item it, output bit ok);
    bit [7:0] d[] = it.data;
    for (int unsigned k = 0; k <= arb_retry; k++) begin
      if (!it.read) it.data = d;
      start_item(it);
      finish_item(it);
      if (!it.arb_lost) break;
      n_arb_lost++;
    end
    ok = it.ok();
  endtask

  protected function i2c_item make(string name, bit [9:0] addr, bit read);
    i2c_item it = i2c_item::type_id::create(name);
    it.addr = addr; it.read = read; it.addr10 = addr10; it.hs = hs;
    return it;
  endfunction

  task write(bit [9:0] addr, bit [7:0] bytes[$], output bit ok, input bit stop = 1);
    i2c_item it = make("wr", addr, 0);
    it.data = bytes; it.stop = stop;
    send(it, ok);
  endtask

  task read(bit [9:0] addr, int unsigned n, output bit [7:0] bytes[$], output bit ok);
    i2c_item it = make("rd", addr, 1);
    it.nread = n; it.a10_short = a10_short;
    send(it, ok);
    bytes = it.data;
  endtask

  // register read: write the pointer, repeated START, read n bytes
  task write_read(bit [9:0] addr, bit [7:0] reg_ptr, int unsigned n, output bit [7:0] bytes[$], output bit ok);
    write_read_q(addr, '{reg_ptr}, n, bytes, ok);
  endtask

  // ... with any number of bytes before the repeated START (e.g. a 16-bit pointer)
  task write_read_q(bit [9:0] addr, bit [7:0] wbytes[$], int unsigned n, output bit [7:0] bytes[$], output bit ok);
    bit ok1;
    write(addr, wbytes, ok1, 0);
    read(addr, n, bytes, ok);
    ok = ok && ok1;
  endtask

  // address only (write direction), then STOP
  task probe(bit [9:0] addr, output bit ack);
    i2c_item it = make("probe", addr, 0);
    it.data = new[0];
    send(it, ack);
  endtask

  // repeats the address until it is acknowledged (EEPROM write cycle)
  task ack_poll(bit [9:0] addr, int unsigned max_tries, output bit ok, output int unsigned tries);
    ok = 0;
    for (tries = 0; tries < max_tries && !ok; tries++) probe(addr, ok);
  endtask

  // START byte 0000 0001 (3.1.15); the next message begins with the repeated START. ack must be 0
  task start_byte(output bit ack);
    i2c_item it = make("start_byte", 0, 1);
    it.addr10 = 0; it.nread = 0; it.stop = 0; it.stop_on_nack = 0;
    send(it, ack);
  endtask

  task general_call(bit [7:0] bytes[$], output bit ok);
    i2c_item it = make("gen_call", 0, 0);
    it.addr10 = 0; it.data = bytes;
    send(it, ok);
  endtask

  task software_reset(output bit ok); general_call('{8'h06}, ok); endtask

  // Device ID (3.1.17): 1111 1000, address, Sr, 1111 1001, three bytes
  task read_device_id(bit [6:0] addr, output bit [23:0] id, output bit ok);
    i2c_item it = make("id_wr", 10'h7C, 0);
    bit ok1;
    it.addr10 = 0; it.data = '{{addr, 1'b0}}; it.stop = 0;
    send(it, ok1);
    it = make("id_rd", 10'h7C, 1);
    it.addr10 = 0; it.nread = 3;
    send(it, ok);
    ok = ok && ok1 && it.data.size() == 3;
    id = ok ? {it.data[0], it.data[1], it.data[2]} : 24'h0;
  endtask
endclass : i2c_base_seq

class i2c_api_seq extends i2c_base_seq;
  `uvm_object_utils(i2c_api_seq)
  bit stop_seq;
  function new(string name = "i2c_api_seq"); super.new(name); endfunction
  task body(); wait (stop_seq); endtask
endclass : i2c_api_seq

class i2c_rand_seq extends i2c_base_seq;
  `uvm_object_utils(i2c_rand_seq)
  rand int unsigned n = 10;
  bit [9:0] addr = 10'h50;
  int unsigned max_len = 6;
  int unsigned n_mismatch;
  constraint c_n { n inside {[1:200]}; }
  function new(string name = "i2c_rand_seq"); super.new(name); endfunction
  task body();
    repeat (n) begin
      bit [7:0] p = $urandom, d[$], q[$];
      bit ok;
      int unsigned len = $urandom_range(1, max_len);
      d.push_back(p);
      repeat (len) d.push_back($urandom);
      write(addr, d, ok);
      if (!ok) `vip_error("I2C_SEQ", "write not acknowledged")
      write_read(addr, p, len, q, ok);
      if (!ok) `vip_error("I2C_SEQ", "read not acknowledged")
      foreach (q[i]) if (q[i] !== d[i + 1]) begin
        n_mismatch++;
        `vip_error("I2C_SEQ_MISMATCH", $sformatf("pointer 0x%0h + %0d: wrote 0x%0h read 0x%0h", p, i, d[i + 1], q[i]))
      end
    end
  endtask
endclass : i2c_rand_seq

// -----------------------------------------------------------------------------
// i2c_target_compliance_seq - run it on the sequencer of a VIP master whose bus has the DUT slave
//   The DUT needs `win_size` writable and readable bytes at pointer `win_ptr`. Every failure is an I2C_COMPL error.
//   addresses       only the DUT (and other_addr) acknowledges; START byte and CBUS address never
//   write / read    with repeated START and with STOP between pointer write and read, long transfers, read lengths 1..4
//   3.1.10 note 4   a START or STOP in any bit of the address, pointer and data bytes resets the bus logic
//   3.1.10 note 5   void message (check_void)
//   tSP             spikes on SCL and SDA are ignored (check_spikes; Fm / Fm+ devices)
// -----------------------------------------------------------------------------
class i2c_target_compliance_seq extends i2c_base_seq;
  `uvm_object_utils(i2c_target_compliance_seq)
  bit [9:0]    dut_addr   = 10'h50;
  bit          dut_addr10 = 0;
  int unsigned ptr_bytes  = 1;
  int unsigned win_ptr    = 0;
  int unsigned win_size   = 16;
  bit [6:0]    other_addr[$];             // further 7-bit devices on the bus
  bit          scan = 1, check_void = 1, check_spikes = 1;
  int unsigned n_checks, n_fail;

  function new(string name = "i2c_target_compliance_seq"); super.new(name); endfunction

  protected function void check(bit cond, string what);
    n_checks++;
    if (!cond) begin n_fail++; `vip_error("I2C_COMPL", what) end
  endfunction

  typedef bit [7:0] bytes_t[$];
  protected function bytes_t with_ptr(bytes_t d);
    bytes_t q;
    for (int i = int'(ptr_bytes) - 1; i >= 0; i--) q.push_back(8'(win_ptr >> (8 * i)));
    foreach (d[i]) q.push_back(d[i]);
    return q;
  endfunction
  protected function bytes_t pattern(int unsigned n);
    bytes_t q;
    repeat (n) q.push_back($urandom);
    return q;
  endfunction

  protected task verify(bytes_t d, string what);
    bytes_t q, none;
    bit ok;
    addr10 = dut_addr10;
    if (ptr_bytes != 0) write_read_q(dut_addr, with_ptr(none), d.size(), q, ok); else read(dut_addr, d.size(), q, ok);
    check(ok, {what, ": read-back not acknowledged"});
    check(q == d, {what, ": wrong data read back"});
  endtask

  protected task scan_addresses();
    bit ack;
    addr10 = 0;
    start_byte(ack);  check(!ack, "START byte acknowledged");
    for (int a = 1; a < 128; a++) begin
      bit exp_ack = (!dut_addr10 && a == dut_addr) || (a inside {other_addr});
      if (a == 2 || a == 3 || a >= 'h78) continue;             // free for special use; 11110xx is the 10-bit header
      if (a inside {[4:7]}) continue;                          // master codes start a high-speed transfer (use hs = 1 for those)
      probe(a, ack);
      check(ack == exp_ack, $sformatf("7-bit address 0x%02h %s", a, ack ? "acknowledged" : "not acknowledged"));
    end
    if (dut_addr10) begin
      addr10 = 1;
      probe(dut_addr, ack);          check(ack, "10-bit address not acknowledged");
      probe(dut_addr ^ 10'h001, ack); check(!ack, "10-bit address with wrong A7:A0 acknowledged");
      probe(dut_addr ^ 10'h100, ack); check(!ack, "10-bit address with wrong A9:A8 acknowledged");
    end
  endtask

  protected task transfers();
    bytes_t d, q, none;
    bit ok;
    addr10 = dut_addr10;
    d = pattern(win_size);
    write(dut_addr, with_ptr(d), ok);  check(ok, "write not acknowledged");
    verify(d, "write + Sr + read");
    if (ptr_bytes != 0) begin
      write(dut_addr, with_ptr(none), ok); check(ok, "pointer write not acknowledged");
      read(dut_addr, win_size, q, ok);     check(ok && q == d, "pointer write, STOP, START, read: wrong data");
      for (int unsigned n = 1; n <= 4 && n <= win_size; n++) begin
        write_read_q(dut_addr, with_ptr(none), n, q, ok);
        check(ok && q == d[0:n-1], $sformatf("read of %0d byte(s) wrong", n));
      end
    end
  endtask

  protected task disturbed(i2c_inject_e inj, string what);
    int unsigned last = 1 + (dut_addr10 ? 1 : 0) + ptr_bytes;   // the first data byte
    bytes_t base = pattern(2), d = base;
    bit ok;
    i2c_item it;
    addr10 = dut_addr10;
    write(dut_addr, with_ptr(base), ok);
    for (int unsigned by = 0; by <= last; by++)
      for (int unsigned b = 0; b < 8; b += (by == last) ? 1 : 3) begin
        bit restart = (inj == I2C_INJ_START_MID), spike = (inj inside {I2C_INJ_SPIKE_SDA, I2C_INJ_SPIKE_SCL, I2C_INJ_SPIKE_SCL_LOW});
        bytes_t n = pattern(2);
        if (by == 0 && b == 0 && !spike) continue;              // that is the void message
        it = make("cut", dut_addr, 0);
        it.data = with_ptr(n); it.inject = inj; it.inject_byte = by; it.inject_bit = b;
        send(it, ok);
        if (restart || spike) begin
          check(ok, $sformatf("%s in byte %0d bit %0d: message not acknowledged", what, by, b));
          d = n;
        end
        // a message cut before the first data byte is complete must not change the memory
        verify(d, $sformatf("%s in byte %0d bit %0d", what, by, b));
      end
  endtask

  task body();
    i2c_item it;
    bit ok;
    if (scan) scan_addresses();
    transfers();
    disturbed(I2C_INJ_START_MID, "misplaced START");
    disturbed(I2C_INJ_STOP_MID, "misplaced STOP");
    if (check_void) begin
      bytes_t d = pattern(2);
      write(dut_addr, with_ptr(d), ok);
      it = make("void", dut_addr, 0);
      it.inject = I2C_INJ_VOID;
      send(it, ok);
      verify(d, "after a void message");
    end
    if (check_spikes) begin
      disturbed(I2C_INJ_SPIKE_SDA, "spike on SDA");
      disturbed(I2C_INJ_SPIKE_SCL, "spike on SCL high");
      disturbed(I2C_INJ_SPIKE_SCL_LOW, "spike on SCL low");
    end
    `vip_info("I2C_COMPL", $sformatf("target 0x%0h: %0d checks, %0d failed", dut_addr, n_checks, n_fail), UVM_LOW)
  endtask
endclass : i2c_target_compliance_seq
