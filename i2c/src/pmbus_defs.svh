// -----------------------------------------------------------------------------
// pmbus_defs - command codes and transaction types (PMBus 1.3.1 part II, table 31), data formats (sections 7 and 8)
// -----------------------------------------------------------------------------
typedef enum bit [7:0] {
  PMB_PAGE                       = 8'h00,
  PMB_OPERATION                  = 8'h01,
  PMB_ON_OFF_CONFIG              = 8'h02,
  PMB_CLEAR_FAULTS               = 8'h03,
  PMB_PHASE                      = 8'h04,
  PMB_PAGE_PLUS_WRITE            = 8'h05,
  PMB_PAGE_PLUS_READ             = 8'h06,
  PMB_ZONE_CONFIG                = 8'h07,
  PMB_ZONE_ACTIVE                = 8'h08,
  PMB_WRITE_PROTECT              = 8'h10,
  PMB_STORE_DEFAULT_ALL          = 8'h11,
  PMB_RESTORE_DEFAULT_ALL        = 8'h12,
  PMB_STORE_DEFAULT_CODE         = 8'h13,
  PMB_RESTORE_DEFAULT_CODE       = 8'h14,
  PMB_STORE_USER_ALL             = 8'h15,
  PMB_RESTORE_USER_ALL           = 8'h16,
  PMB_STORE_USER_CODE            = 8'h17,
  PMB_RESTORE_USER_CODE          = 8'h18,
  PMB_CAPABILITY                 = 8'h19,
  PMB_QUERY                      = 8'h1A,
  PMB_SMBALERT_MASK              = 8'h1B,
  PMB_VOUT_MODE                  = 8'h20,
  PMB_VOUT_COMMAND               = 8'h21,
  PMB_VOUT_TRIM                  = 8'h22,
  PMB_VOUT_CAL_OFFSET            = 8'h23,
  PMB_VOUT_MAX                   = 8'h24,
  PMB_VOUT_MARGIN_HIGH           = 8'h25,
  PMB_VOUT_MARGIN_LOW            = 8'h26,
  PMB_VOUT_TRANSITION_RATE       = 8'h27,
  PMB_VOUT_DROOP                 = 8'h28,
  PMB_VOUT_SCALE_LOOP            = 8'h29,
  PMB_VOUT_SCALE_MONITOR         = 8'h2A,
  PMB_VOUT_MIN                   = 8'h2B,
  PMB_COEFFICIENTS               = 8'h30,
  PMB_POUT_MAX                   = 8'h31,
  PMB_MAX_DUTY                   = 8'h32,
  PMB_FREQUENCY_SWITCH           = 8'h33,
  PMB_POWER_MODE                 = 8'h34,
  PMB_VIN_ON                     = 8'h35,
  PMB_VIN_OFF                    = 8'h36,
  PMB_INTERLEAVE                 = 8'h37,
  PMB_IOUT_CAL_GAIN              = 8'h38,
  PMB_IOUT_CAL_OFFSET            = 8'h39,
  PMB_FAN_CONFIG_1_2             = 8'h3A,
  PMB_FAN_COMMAND_1              = 8'h3B,
  PMB_FAN_COMMAND_2              = 8'h3C,
  PMB_FAN_CONFIG_3_4             = 8'h3D,
  PMB_FAN_COMMAND_3              = 8'h3E,
  PMB_FAN_COMMAND_4              = 8'h3F,
  PMB_VOUT_OV_FAULT_LIMIT        = 8'h40,
  PMB_VOUT_OV_FAULT_RESPONSE     = 8'h41,
  PMB_VOUT_OV_WARN_LIMIT         = 8'h42,
  PMB_VOUT_UV_WARN_LIMIT         = 8'h43,
  PMB_VOUT_UV_FAULT_LIMIT        = 8'h44,
  PMB_VOUT_UV_FAULT_RESPONSE     = 8'h45,
  PMB_IOUT_OC_FAULT_LIMIT        = 8'h46,
  PMB_IOUT_OC_FAULT_RESPONSE     = 8'h47,
  PMB_IOUT_OC_LV_FAULT_LIMIT     = 8'h48,
  PMB_IOUT_OC_LV_FAULT_RESPONSE  = 8'h49,
  PMB_IOUT_OC_WARN_LIMIT         = 8'h4A,
  PMB_IOUT_UC_FAULT_LIMIT        = 8'h4B,
  PMB_IOUT_UC_FAULT_RESPONSE     = 8'h4C,
  PMB_OT_FAULT_LIMIT             = 8'h4F,
  PMB_OT_FAULT_RESPONSE          = 8'h50,
  PMB_OT_WARN_LIMIT              = 8'h51,
  PMB_UT_WARN_LIMIT              = 8'h52,
  PMB_UT_FAULT_LIMIT             = 8'h53,
  PMB_UT_FAULT_RESPONSE          = 8'h54,
  PMB_VIN_OV_FAULT_LIMIT         = 8'h55,
  PMB_VIN_OV_FAULT_RESPONSE      = 8'h56,
  PMB_VIN_OV_WARN_LIMIT          = 8'h57,
  PMB_VIN_UV_WARN_LIMIT          = 8'h58,
  PMB_VIN_UV_FAULT_LIMIT         = 8'h59,
  PMB_VIN_UV_FAULT_RESPONSE      = 8'h5A,
  PMB_IIN_OC_FAULT_LIMIT         = 8'h5B,
  PMB_IIN_OC_FAULT_RESPONSE      = 8'h5C,
  PMB_IIN_OC_WARN_LIMIT          = 8'h5D,
  PMB_POWER_GOOD_ON              = 8'h5E,
  PMB_POWER_GOOD_OFF             = 8'h5F,
  PMB_TON_DELAY                  = 8'h60,
  PMB_TON_RISE                   = 8'h61,
  PMB_TON_MAX_FAULT_LIMIT        = 8'h62,
  PMB_TON_MAX_FAULT_RESPONSE     = 8'h63,
  PMB_TOFF_DELAY                 = 8'h64,
  PMB_TOFF_FALL                  = 8'h65,
  PMB_TOFF_MAX_WARN_LIMIT        = 8'h66,
  PMB_POUT_OP_FAULT_LIMIT        = 8'h68,
  PMB_POUT_OP_FAULT_RESPONSE     = 8'h69,
  PMB_POUT_OP_WARN_LIMIT         = 8'h6A,
  PMB_PIN_OP_WARN_LIMIT          = 8'h6B,
  PMB_STATUS_BYTE                = 8'h78,
  PMB_STATUS_WORD                = 8'h79,
  PMB_STATUS_VOUT                = 8'h7A,
  PMB_STATUS_IOUT                = 8'h7B,
  PMB_STATUS_INPUT               = 8'h7C,
  PMB_STATUS_TEMPERATURE         = 8'h7D,
  PMB_STATUS_CML                 = 8'h7E,
  PMB_STATUS_OTHER               = 8'h7F,
  PMB_STATUS_MFR_SPECIFIC        = 8'h80,
  PMB_STATUS_FANS_1_2            = 8'h81,
  PMB_STATUS_FANS_3_4            = 8'h82,
  PMB_READ_KWH_IN                = 8'h83,
  PMB_READ_KWH_OUT               = 8'h84,
  PMB_READ_KWH_CONFIG            = 8'h85,
  PMB_READ_EIN                   = 8'h86,
  PMB_READ_EOUT                  = 8'h87,
  PMB_READ_VIN                   = 8'h88,
  PMB_READ_IIN                   = 8'h89,
  PMB_READ_VCAP                  = 8'h8A,
  PMB_READ_VOUT                  = 8'h8B,
  PMB_READ_IOUT                  = 8'h8C,
  PMB_READ_TEMPERATURE_1         = 8'h8D,
  PMB_READ_TEMPERATURE_2         = 8'h8E,
  PMB_READ_TEMPERATURE_3         = 8'h8F,
  PMB_READ_FAN_SPEED_1           = 8'h90,
  PMB_READ_FAN_SPEED_2           = 8'h91,
  PMB_READ_FAN_SPEED_3           = 8'h92,
  PMB_READ_FAN_SPEED_4           = 8'h93,
  PMB_READ_DUTY_CYCLE            = 8'h94,
  PMB_READ_FREQUENCY             = 8'h95,
  PMB_READ_POUT                  = 8'h96,
  PMB_READ_PIN                   = 8'h97,
  PMB_PMBUS_REVISION             = 8'h98,
  PMB_MFR_ID                     = 8'h99,
  PMB_MFR_MODEL                  = 8'h9A,
  PMB_MFR_REVISION               = 8'h9B,
  PMB_MFR_LOCATION               = 8'h9C,
  PMB_MFR_DATE                   = 8'h9D,
  PMB_MFR_SERIAL                 = 8'h9E,
  PMB_APP_PROFILE_SUPPORT        = 8'h9F,
  PMB_MFR_VIN_MIN                = 8'hA0,
  PMB_MFR_VIN_MAX                = 8'hA1,
  PMB_MFR_IIN_MAX                = 8'hA2,
  PMB_MFR_PIN_MAX                = 8'hA3,
  PMB_MFR_VOUT_MIN               = 8'hA4,
  PMB_MFR_VOUT_MAX               = 8'hA5,
  PMB_MFR_IOUT_MAX               = 8'hA6,
  PMB_MFR_POUT_MAX               = 8'hA7,
  PMB_MFR_TAMBIENT_MAX           = 8'hA8,
  PMB_MFR_TAMBIENT_MIN           = 8'hA9,
  PMB_MFR_EFFICIENCY_LL          = 8'hAA,
  PMB_MFR_EFFICIENCY_HL          = 8'hAB,
  PMB_MFR_PIN_ACCURACY           = 8'hAC,
  PMB_IC_DEVICE_ID               = 8'hAD,
  PMB_IC_DEVICE_REV              = 8'hAE,
  PMB_USER_DATA_00               = 8'hB0,
  PMB_USER_DATA_01               = 8'hB1,
  PMB_USER_DATA_02               = 8'hB2,
  PMB_USER_DATA_03               = 8'hB3,
  PMB_USER_DATA_04               = 8'hB4,
  PMB_USER_DATA_05               = 8'hB5,
  PMB_USER_DATA_06               = 8'hB6,
  PMB_USER_DATA_07               = 8'hB7,
  PMB_USER_DATA_08               = 8'hB8,
  PMB_USER_DATA_09               = 8'hB9,
  PMB_USER_DATA_10               = 8'hBA,
  PMB_USER_DATA_11               = 8'hBB,
  PMB_USER_DATA_12               = 8'hBC,
  PMB_USER_DATA_13               = 8'hBD,
  PMB_USER_DATA_14               = 8'hBE,
  PMB_USER_DATA_15               = 8'hBF,
  PMB_MFR_MAX_TEMP_1             = 8'hC0,
  PMB_MFR_MAX_TEMP_2             = 8'hC1,
  PMB_MFR_MAX_TEMP_3             = 8'hC2,
  PMB_MFR_SPECIFIC_COMMAND_EXT   = 8'hFE,
  PMB_PMBUS_COMMAND_EXT          = 8'hFF
} pmbus_cmd_e;

// transaction types of a standard command; {SMB_NONE, SMB_NONE}: reserved or manufacturer specific
function automatic smbus_cmd_t pmbus_std_cmd(bit [7:0] code);
  smbus_cmd_t c;
  c.wr = SMB_NONE; c.rd = SMB_NONE;
  case (code)
    8'h00, 8'h01, 8'h02, 8'h04, 8'h10, 8'h20, 8'h34, 8'h3A, 8'h3D, 8'h41, 8'h45, 8'h47, 8'h49, 8'h4C, 8'h50, 8'h54,
    8'h56, 8'h5A, 8'h5C, 8'h63, 8'h69, 8'h78, 8'h7A, 8'h7B, 8'h7C, 8'h7D, 8'h7E, 8'h7F, 8'h80, 8'h81, 8'h82:
      begin c.wr = SMB_WRITE_BYTE; c.rd = SMB_READ_BYTE; end
    8'h03, 8'h11, 8'h12, 8'h15, 8'h16:
      begin c.wr = SMB_SEND_BYTE; c.rd = SMB_NONE; end
    8'h05:
      begin c.wr = SMB_BLOCK_WRITE; c.rd = SMB_NONE; end
    8'h06, 8'h1A, 8'h30:
      begin c.wr = SMB_NONE; c.rd = SMB_BLOCK_PROC_CALL; end
    8'h07, 8'h08, 8'h21, 8'h22, 8'h23, 8'h24, 8'h25, 8'h26, 8'h27, 8'h28, 8'h29, 8'h2A, 8'h2B, 8'h31, 8'h32, 8'h33,
    8'h35, 8'h36, 8'h37, 8'h38, 8'h39, 8'h3B, 8'h3C, 8'h3E, 8'h3F, 8'h40, 8'h42, 8'h43, 8'h44, 8'h46, 8'h48, 8'h4A,
    8'h4B, 8'h4F, 8'h51, 8'h52, 8'h53, 8'h55, 8'h57, 8'h58, 8'h59, 8'h5B, 8'h5D, 8'h5E, 8'h5F, 8'h60, 8'h61, 8'h62,
    8'h64, 8'h65, 8'h66, 8'h68, 8'h6A, 8'h6B, 8'h79, 8'h85, 8'hC0, 8'hC1, 8'hC2:
      begin c.wr = SMB_WRITE_WORD; c.rd = SMB_READ_WORD; end
    8'h13, 8'h14, 8'h17, 8'h18:
      begin c.wr = SMB_WRITE_BYTE; c.rd = SMB_NONE; end
    8'h19, 8'h98, 8'hAC:
      begin c.wr = SMB_NONE; c.rd = SMB_READ_BYTE; end
    8'h1B:
      begin c.wr = SMB_WRITE_WORD; c.rd = SMB_BLOCK_PROC_CALL; end
    8'h83, 8'h84:
      begin c.wr = SMB_NONE; c.rd = SMB_READ_32; end
    8'h86, 8'h87, 8'h9F, 8'hAA, 8'hAB, 8'hAD, 8'hAE:
      begin c.wr = SMB_NONE; c.rd = SMB_BLOCK_READ; end
    8'h88, 8'h89, 8'h8A, 8'h8B, 8'h8C, 8'h8D, 8'h8E, 8'h8F, 8'h90, 8'h91, 8'h92, 8'h93, 8'h94, 8'h95, 8'h96, 8'h97,
    8'hA0, 8'hA1, 8'hA2, 8'hA3, 8'hA4, 8'hA5, 8'hA6, 8'hA7, 8'hA8, 8'hA9:
      begin c.wr = SMB_NONE; c.rd = SMB_READ_WORD; end
    8'h99, 8'h9A, 8'h9B, 8'h9C, 8'h9D, 8'h9E, 8'hB0, 8'hB1, 8'hB2, 8'hB3, 8'hB4, 8'hB5, 8'hB6, 8'hB7, 8'hB8, 8'hB9,
    8'hBA, 8'hBB, 8'hBC, 8'hBD, 8'hBE, 8'hBF:
      begin c.wr = SMB_BLOCK_WRITE; c.rd = SMB_BLOCK_READ; end
    default: ;
  endcase
  return c;
endfunction

function automatic string pmbus_cmd_name(int unsigned key);
  pmbus_cmd_e e;
  if (key > 255) return $sformatf("EXT_%02h_%02h", key[15:8], key[7:0]);
  if ($cast(e, key[7:0])) return e.name().substr(4, e.name().len() - 1);
  return (key inside {[8'hC4:8'hFD]}) ? $sformatf("MFR_SPECIFIC_%02h", key[7:0]) : $sformatf("RESERVED_%02h", key[7:0]);
endfunction

// ---------------------------------------------------------------- data formats
// LINEAR11 (7.3): X = Y * 2^N, Y = [10:0], N = [15:11], both two's complement
function automatic real pmb_lin11_to_real(bit [15:0] v);
  int y = int'($signed(v[10:0])), n = int'($signed(v[15:11]));
  return y * (2.0 ** n);
endfunction
// the smallest exponent (best resolution) that can hold the value; out of range: saturated
function automatic bit [15:0] pmb_real_to_lin11(real x);
  for (int n = -16; n <= 15; n++) begin
    real y = x / (2.0 ** n);
    y = (y < 0) ? -$floor(-y + 0.5) : $floor(y + 0.5);
    if (y >= -1024.0 && y <= 1023.0) return {5'(n), 11'(int'(y))};
  end
  return (x < 0) ? {5'd15, 11'h400} : {5'd15, 11'h3FF};
endfunction
// ULINEAR16 / SLINEAR16 (8.4.1): the exponent is the parameter of VOUT_MODE
function automatic real pmb_ulin16_to_real(bit [15:0] v, bit [4:0] n); return v * (2.0 ** int'($signed(n))); endfunction
function automatic real pmb_slin16_to_real(bit [15:0] v, bit [4:0] n); return int'($signed(v)) * (2.0 ** int'($signed(n))); endfunction
function automatic bit [15:0] pmb_real_to_ulin16(real x, bit [4:0] n);
  real y = $floor(x / (2.0 ** int'($signed(n))) + 0.5);
  return (y < 0) ? 16'h0000 : (y > 65535.0) ? 16'hFFFF : 16'(longint'(y));
endfunction
function automatic bit [15:0] pmb_real_to_slin16(real x, bit [4:0] n);
  real y = $floor(x / (2.0 ** int'($signed(n))) + 0.5);
  return (y < -32768.0) ? 16'h8000 : (y > 32767.0) ? 16'h7FFF : 16'(longint'(y));
endfunction
// DIRECT (7.4): X = (Y * 10^-R - b) / m,  Y = (m X + b) * 10^R
typedef struct { shortint m; shortint b; byte r; } pmbus_coeff_t;
function automatic real pmb_direct_to_real(bit [15:0] v, pmbus_coeff_t c);
  return (int'($signed(v)) * (10.0 ** (-int'(c.r))) - c.b) / c.m;
endfunction
function automatic bit [15:0] pmb_real_to_direct(real x, pmbus_coeff_t c);
  real y = $floor((c.m * x + c.b) * (10.0 ** int'(c.r)) + 0.5);
  return (y < -32768.0) ? 16'h8000 : (y > 32767.0) ? 16'h7FFF : 16'(longint'(y));
endfunction
// IEEE 754 half precision (7.6)
function automatic real pmb_half_to_real(bit [15:0] v);
  real f = v[9:0] / 1024.0, s = v[15] ? -1.0 : 1.0;
  if (v[14:10] == 0)  return s * f * (2.0 ** -14);
  if (v[14:10] == 31) return s * 1.0e300;                       // infinity / NaN
  return s * (1.0 + f) * (2.0 ** (int'(v[14:10]) - 15));
endfunction
function automatic bit [15:0] pmb_real_to_half(real x);
  bit  s = (x < 0);
  real a = s ? -x : x;
  int  e = 0, m;
  if (a >= 65520.0) return {s, 5'd31, 10'd0};
  if (a < 2.0 ** -14) begin m = int'($floor(a * (2.0 ** 24) + 0.5)); return {s, 15'(m)}; end
  while (a >= 2.0) begin a /= 2.0; e++; end
  while (a < 1.0)  begin a *= 2.0; e--; end
  m = int'($floor((a - 1.0) * 1024.0 + 0.5));
  return {s, 15'(((e + 15) << 10) + m)};
endfunction
