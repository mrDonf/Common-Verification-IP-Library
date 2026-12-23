// smbus_coverage - functional coverage of the decoded SMBus / PMBus transactions
class smbus_coverage extends uvm_subscriber #(smbus_transfer);
  `uvm_component_utils(smbus_coverage)
  typedef enum { R_GOOD, R_ADDR_NACK, R_CMD_NACK, R_DATA_NACK, R_PEC_BAD, R_CUT, R_TIMEOUT } result_e;
  typedef enum { C_PREPARE, C_RESET, C_GET_UDID, C_ASSIGN, C_GET_UDID_DIR, C_RESET_DIR, C_OTHER } arp_e;

  smbus_transfer x;
  result_e       res;
  arp_e          arp;
  int unsigned   blk;

  covergroup cg_smbus;
    option.per_instance = 1;
    cp_proto  : coverpoint x.proto { ignore_bins none = {SMB_NONE}; }
    cp_pec    : coverpoint x.has_pec;
    cp_result : coverpoint res;
    cp_group  : coverpoint x.group;
    // protocols that have a variant with PEC; the write-only shapes are listed once
    x_proto_pec : cross cp_proto, cp_pec {
      ignore_bins no_pec_variant  = binsof(cp_proto) intersect {SMB_QUICK, SMB_HOST_NOTIFY, SMB_UNKNOWN} && binsof(cp_pec) intersect {1};
    }
    cp_block  : coverpoint blk iff (x.proto inside {SMB_BLOCK_WRITE, SMB_BLOCK_READ, SMB_BLOCK_PROC_CALL}) {
      bins zero = {0}; bins one = {1}; bins some = {[2:31]}; bins b32 = {32}; bins more = {[33:254]}; bins max = {255}; }
  endgroup
  covergroup cg_arp;
    option.per_instance = 1;
    cp_cmd : coverpoint arp { ignore_bins other = {C_OTHER}; }
    cp_ack : coverpoint (x.good());
    x_arp  : cross cp_cmd, cp_ack;
  endgroup
  covergroup cg_pmbus with function sample(bit [7:0] c, bit ext);
    option.per_instance = 1;
    cp_cmd : coverpoint c iff (!ext) {
      bins page_cmds[]  = {[8'h00:8'h08]};
      bins memory[]     = {[8'h10:8'h1B]};
      bins vout         = {[8'h20:8'h2B]};
      bins others       = {[8'h30:8'h3F]};
      bins limits       = {[8'h40:8'h6B]};
      bins status[]     = {[8'h78:8'h82]};
      bins telemetry    = {[8'h83:8'h97]};
      bins revision     = {8'h98};
      bins mfr          = {[8'h99:8'hAE]};
      bins user_data    = {[8'hB0:8'hBF]};
      bins mfr_specific = {[8'hC0:8'hFD]};
    }
    cp_ext : coverpoint ext;
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    cg_smbus = new(); cg_smbus.set_inst_name({get_full_name(), ".cg_smbus"});
    cg_arp   = new(); cg_arp.set_inst_name({get_full_name(), ".cg_arp"});
    cg_pmbus = new(); cg_pmbus.set_inst_name({get_full_name(), ".cg_pmbus"});
  endfunction

  smbus_monitor mon;                       // tells which targets are PMBus devices
  function void write(smbus_transfer t);
    pmbus_device p;
    x = t;
    res = t.timeout ? R_TIMEOUT : t.incomplete ? R_CUT : t.addr_nack ? R_ADDR_NACK : (t.nack_at == 0) ? R_CMD_NACK :
          (t.has_pec && !t.pec_ok) ? R_PEC_BAD : (t.nack_at > 0) ? R_DATA_NACK : R_GOOD;
    blk = (t.proto == SMB_BLOCK_WRITE) ? t.wdata.size() : t.rdata.size();
    cg_smbus.sample();
    if (t.proto == SMB_ARP && t.has_cmd) begin
      case (t.cmd) 1: arp = C_PREPARE; 2: arp = C_RESET; 3: arp = C_GET_UDID; 4: arp = C_ASSIGN;
        default: arp = (t.cmd < 'h20 || t.cmd > 'hFD) ? C_OTHER : t.cmd[0] ? C_GET_UDID_DIR : C_RESET_DIR; endcase
      cg_arp.sample();
    end
    if (mon != null && t.has_cmd && t.good() && (t.addr == PMB_ZONE_WR_ADDR || (mon.find(t.addr) != null && $cast(p, mon.find(t.addr)))))
      cg_pmbus.sample(t.cmd[7:0], t.cmd > 255);
  endfunction
endclass : smbus_coverage
