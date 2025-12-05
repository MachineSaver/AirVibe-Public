/* AirVibe — TS013 Portable Codec v1.0.0
   API (per LoRa Alliance TS013):
     decodeUplink(input)   -> { data, warnings, errors }
     encodeDownlink(input) -> { fPort, bytes, errors, warnings }
     decodeDownlink(input) -> { data, warnings, errors }
  
   Notes
   - Endianness: Big-endian for multi-byte values. 
   - Except: Time_Waveform_Missing_Segments Downlink (fPort 21) when mode=1 → segment indices are LITTLE-ENDIAN u16.
*/

"use strict";

var CODEC_VERSION = "0.0.4";
var MIN_LEN = { 1: 4, 2: 19, 3: 12, 4: 41, 5: 4, 7: 19, 17: 3 };
var INVALID_AXIS_MASKS = { 3: true, 5: true, 6: true };

var PUSH_MODE_TXT = { 1: "Overall Data Only", 2: "Time Waveform Data Only", 3: "Dual - Overall + Time Waveform" };
var WINDOW_TXT    = { 0: "None", 1: "Hanning", 2: "Inverse Hanning", 3: "Hamming", 4: "Inverse Hamming" };
var AXIS_LABELS   = { 1: "Axis 1", 2: "Axis 2", 4: "Axis 3", 7: "Axis 1,2,3" };

var HW_FILTER_TXT = {
   0: "No filter", 23: "High-pass 33 Hz", 22: "High-pass 67 Hz", 21: "High-pass 134 Hz",
  20: "High-pass 267 Hz", 19: "High-pass 593 Hz", 18: "High-pass 1335 Hz", 17: "High-pass 2670 Hz",
 135: "Low-pass 33 Hz", 134: "Low-pass 67 Hz", 133: "Low-pass 134 Hz", 132: "Low-pass 267 Hz",
 131: "Low-pass 593 Hz", 130: "Low-pass 1335 Hz", 129: "Low-pass 2670 Hz", 128: "Low-pass 6675 Hz"
};

var DL20_OP_TXT = { 0x01: "Time_Waveform_Data_Acknowledge", 0x03: "Time_Waveform_Infomation_Acknowledge" };
var CMD22_TXT = {
  0x0001: "Request Current Time Waveform Information Uplink",
  0x0002: "Request Current Configuration Uplink",
  0x0003: "Request New Time Waveform Capture",
  0x0005: "Initialize AirVibe VSM/TPM Upgrade Session",
  0x0006: "Verify Updated Upgrade Image Data"
};

// ==================== BYTE HELPERS ====================
function u8(b, i)   { return b[i] & 0xFF; }
function i8(b, i)   { var v = b[i]; return v & 0x80 ? v - 0x100 : v; }
function u16be(b, i){ return ((b[i] << 8) | b[i+1]) & 0xFFFF; }
function u16le(b, i){ return ((b[i+1] << 8) | b[i]) & 0xFFFF; }
function i16be(b, i){ var v = u16be(b, i); return v & 0x8000 ? v - 0x10000 : v; }

function hexToBytes(hex) {
  var s = String(hex || "").replace(/\s|0x/gi, "");
  if (s.length % 2) s = "0" + s;
  var out = [];
  for (var i = 0; i < s.length; i += 2) out.push(parseInt(s.substr(i, 2), 16));
  return out;
}

function validateBytesArray(b, res, context) {
  if (!Array.isArray(b)) {
    res.errors.push(context + ": 'bytes' must be an array");
    return false;
  }
  if (b.length === 0) {
    res.errors.push(context + ": 'bytes' array is empty");
    return false;
  }
  for (var i = 0; i < b.length; i++) {
    var v = b[i];
    if (typeof v !== "number" || !isFinite(v) || v < 0 || v > 255) {
      res.errors.push(
        context + ": bytes[" + i + "] invalid (" + v + "), expected integer 0–255"
      );
      return false;
    }
  }
  return true;
}

// ==================== UTILITIES ====================
function fwToStr(v) {
  return (v >>> 8) + "." + (v & 0xFF); 
}

function byteToVoltage(v) {
  return (v * 10 + 2000) / 1000.0;
}

function normalizeRecvTime(rt) {
  // Return an ISO8601 string or null
  if (!rt) return null;

  // TS013 says platforms pass a Date, but be defensive.
  if (rt instanceof Date) {
    var t = rt.getTime();
    if (!isNaN(t)) return rt.toISOString();
    return null;
  }

  // Some runners may pass it as a string (e.g. test harnesses)
  if (typeof rt === "string") {
    var d = new Date(rt);
    var t2 = d.getTime();
    if (!isNaN(t2)) return d.toISOString();
  }

  // Anything else (number, object, garbage) → ignore
  return null;
}

function axisMaskToList(mask) {
  var list = [];
  if (mask & 1) list.push("Axis 1");
  if (mask & 2) list.push("Axis 2");
  if (mask & 4) list.push("Axis 3");
  return list;
}

function validateAxisMask(mask, context, res) {
  if (INVALID_AXIS_MASKS[mask]) {
    res.errors.push("Invalid axis combination 0x" + mask.toString(16) + " (" + context + ")");
  }
}

function parseOverallAlarmMask(mask) {
  return {
    Raw: mask,
    Temperature:    !!(mask & 0x01),
    AccAxis1:       !!(mask & 0x02),
    AccAxis2:       !!(mask & 0x04),
    AccAxis3:       !!(mask & 0x08),
    VelAxis1:       !!(mask & 0x10),
    VelAxis2:       !!(mask & 0x20),
    VelAxis3:       !!(mask & 0x40)
  };
}

// ==================== SHARED OVERALL DECODER (Type 2 & 7) ====================
function decodeOverallCommon(b, packetType, res) {
  var status      = u8(b, 1);
  var alarmFlag   = u8(b, 2);
  var alarms      = parseOverallAlarmMask(alarmFlag);

  var tempC       = i8(b, 3);
  var voltageRaw  = u8(b, 4);
  var chargePct   = u8(b, 5);
  // Note: Byte 6 appears to be padding/reserved based on original code skipping to 7

  var accX = u16be(b, 7),  accY = u16be(b, 9),  accZ = u16be(b, 11);
  var velX = u16be(b, 13), velY = u16be(b, 15), velZ = u16be(b, 17);
  var voltage = byteToVoltage(voltageRaw);

  var data = {
    PacketType: packetType,
    CodecVersion: CODEC_VERSION,
    Status: status,
    AlarmFlag: alarmFlag,
    Alarms: {
      Raw: alarmFlag,
      Temperature: alarms.Temperature,
      Acceleration: { Axis1: alarms.AccAxis1, Axis2: alarms.AccAxis2, Axis3: alarms.AccAxis3 },
      Velocity:     { Axis1: alarms.VelAxis1, Axis2: alarms.VelAxis2, Axis3: alarms.VelAxis3 },
      ActiveList: []
    },

    Temperature_C: tempC,
    batteryVoltage_V: voltage,
    batteryLevel_pct: chargePct,

    Overall: {
      Acceleration_milli_g_rms: [accX, accY, accZ],
      Velocity_milli_ips_rms:   [velX, velY, velZ]
    },

    temperature: tempC,
    batteryVoltage: voltage,
    batteryLevel: chargePct,
    vibration_rms_acc_x_mg: accX,
    vibration_rms_acc_y_mg: accY,
    vibration_rms_acc_z_mg: accZ,
    vibration_rms_vel_x_mips: velX,
    vibration_rms_vel_y_mips: velY,
    vibration_rms_vel_z_mips: velZ
  };

  // Build human-readable active alarm list
  if (alarms.Temperature) data.Alarms.ActiveList.push("Temperature");
  if (alarms.AccAxis1)    data.Alarms.ActiveList.push("Acceleration Axis 1");
  if (alarms.AccAxis2)    data.Alarms.ActiveList.push("Acceleration Axis 2");
  if (alarms.AccAxis3)    data.Alarms.ActiveList.push("Acceleration Axis 3");
  if (alarms.VelAxis1)    data.Alarms.ActiveList.push("Velocity Axis 1");
  if (alarms.VelAxis2)    data.Alarms.ActiveList.push("Velocity Axis 2");
  if (alarms.VelAxis3)    data.Alarms.ActiveList.push("Velocity Axis 3");

  // TYPE 7: Alarm-Only — null out ALL non-alarmed channels
  if (packetType === 7) {
    if (!alarms.Temperature) {
      data.Temperature_C = null;
      data.temperature   = null;
    }
    if (!alarms.AccAxis1) { data.Overall.Acceleration_milli_g_rms[0] = null; data.vibration_rms_acc_x_mg      = null; }
    if (!alarms.AccAxis2) { data.Overall.Acceleration_milli_g_rms[1] = null; data.vibration_rms_acc_y_mg      = null; }
    if (!alarms.AccAxis3) { data.Overall.Acceleration_milli_g_rms[2] = null; data.vibration_rms_acc_z_mg      = null; }
    if (!alarms.VelAxis1) { data.Overall.Velocity_milli_ips_rms[0]   = null; data.vibration_rms_vel_x_mips    = null; }
    if (!alarms.VelAxis2) { data.Overall.Velocity_milli_ips_rms[1]   = null; data.vibration_rms_vel_y_mips    = null; }
    if (!alarms.VelAxis3) { data.Overall.Velocity_milli_ips_rms[2]   = null; data.vibration_rms_vel_z_mips    = null; }
  }

  return data;
}

// ==================== UPLINK ====================
function decodeUplink(input) {
  var res = { data: {}, warnings: [], errors: [] };

  try {
    var b     = input && input.bytes;
    var port  = input && input.fPort;
    var rt    = input && input.recvTime;
    var rtIso = normalizeRecvTime(rt);

    // Basic input validation
    if (!validateBytesArray(b, res, "decodeUplink")) {
      return res;
    }
    if (typeof port !== "number") {
      res.errors.push("decodeUplink: missing or non-numeric fPort");
      return res;
    }

    // fPort routing (easy to extend later)
    if (port === 8) {
      // AirVibe main application port (overall, waveform, config, etc.)
      var type = u8(b, 0);

      if (MIN_LEN[type] && b.length < MIN_LEN[type]) {
        throw new Error(
          "Payload too short for type " + type +
          " (got " + b.length + ", need >= " + MIN_LEN[type] + ")"
        );
      }

      if (type === 2 || type === 7) {
        res.data = decodeOverallCommon(b, type, res);
      }
      else if (type === 3) {
        var transactionId   = u8(b, 1);
        var segmentNumber   = u8(b, 2);
        var errorCode       = u8(b, 3);
        var axisSel         = u8(b, 4);
        var numSegments     = u16be(b, 5);
        var hwFilter        = u8(b, 7);
        var samplingRate    = u16be(b, 8);
        var samplesEachAxis = u16be(b, 10);

        validateAxisMask(axisSel, "TWIU", res);
        if (segmentNumber !== 0) {
          res.warnings.push("TWIU segmentNumber expected 0, got " + segmentNumber);
        }

        res.data = {
          PacketType: 3,
          CodecVersion: CODEC_VERSION,
          TransactionID: transactionId,
          SegmentNumber: segmentNumber,
          ErrorCode: errorCode,
          AxisSelection: axisSel,
          AxisSelectionText: AXIS_LABELS[axisSel] || "Unknown",
          NumberOfSegments: numSegments,
          HardwareFilterCode: hwFilter,
          HardwareFilterText: HW_FILTER_TXT[hwFilter] || String(hwFilter),
          SamplingRate_Hz: samplingRate,
          NumberOfSamplesEachAxis: samplesEachAxis
        };
      }
      else if (type === 1 || type === 5) {
        var transactionIdSeg = u8(b, 1);
        var segmentNumberSeg = u16be(b, 2);
        var isLast           = (type === 5);

        var samples = [];
        var i;
        for (i = 4; i + 1 < b.length; i += 2) {
          samples.push(i16be(b, i));
        }

        var triplets = [];
        if (samples.length > 0 && samples.length % 3 === 0) {
          for (i = 0; i < samples.length; i += 3) {
            triplets.push([samples[i], samples[i+1], samples[i+2]]);
          }
        } else if (samples.length > 0) {
          res.warnings.push(
            "Sample count " + samples.length + " not divisible by 3"
          );
        }

        res.data = {
          PacketType: type,
          CodecVersion: CODEC_VERSION,
          TransactionID: transactionIdSeg,
          SegmentNumber: segmentNumberSeg,
          LastSegment: isLast,
          Samples_i16: samples,
          Samples_Triplets_i16: triplets,
          SampleCount: samples.length
        };
      }
      else if (type === 4) {
        var axisMask = u8(b, 3);
        validateAxisMask(axisMask, "Configuration Uplink", res);

        res.data = {
          PacketType: 4,
          CodecVersion: CODEC_VERSION,
          Version: u8(b, 1),
          PushMode: {
            Value: u8(b, 2),
            Text: PUSH_MODE_TXT[u8(b, 2)] || "Unknown"
          },
          AxisMask: axisMask,
          AxisList: axisMaskToList(axisMask),
          AccelerationRange_g: u8(b, 4),
          HardwareFilterCode: u8(b, 5),
          HardwareFilterText: HW_FILTER_TXT[u8(b, 5)] || String(u8(b, 5)),
          TimeWaveformPushPeriod_min: u16be(b, 6),
          OverallPushPeriod_min:      u16be(b, 8),
          NumberOfSamples:            u16be(b, 10),
          HighPassFilter_Hz:          u16be(b, 12),
          LowPassFilter_Hz:           u16be(b, 14),
          WindowFunction: {
            Value: u8(b, 16),
            Text: WINDOW_TXT[u8(b, 16)] || "Unknown"
          },
          AlarmTestPeriod_min:        u16be(b, 17),
          AlarmsBitmask:              u16be(b, 19),
          TemperatureAlarmLevel_C:    i16be(b, 21),
          AccelerationAlarmLevels_milli_g: [
            u16be(b, 23), u16be(b, 25), u16be(b, 27)
          ],
          VelocityAlarmLevels_milli_ips: [
            u16be(b, 29), u16be(b, 31), u16be(b, 33)
          ],
          VSM_Firmware:              fwToStr(u16be(b, 35)),
          TPM_Firmware:              fwToStr(u16be(b, 37)),
          MachineOffThreshold_mg:    u16be(b, 39)
        };
      }
      else if (type === 17) {
        var missedFlag = u8(b, 1);
        var count      = u8(b, 2);
        var missed     = [];
        var j;
        for (j = 3; j + 1 < b.length && missed.length < count; j += 2) {
          missed.push(u16be(b, j));
        }
        if (count > missed.length) {
          res.warnings.push(
            "Type 17: declared " + count + " missed blocks, parsed " + missed.length
          );
        }

        res.data = {
          PacketType: 17,
          CodecVersion: CODEC_VERSION,
          MissedDataFlag:   missedFlag,
          MissedBlockCount: count,
          MissedBlocks:     missed
        };
      }
      else {
        res.errors.push("Unsupported Packet Type on fPort 8: " + type);
      }
    }
    else {
      // Unknown/unsupported uplink port today — easy to extend later
      // by adding more `else if (port === X) { ... }` blocks.
      res.errors.push("Unsupported uplink fPort: " + port);
    }

    // Attach normalized receive time (if available)
    if (rtIso && res.data && typeof res.data === "object") {
      res.data.UplinkRecvTime        = rtIso;
      res.data.UplinkRecvTimeEpochMs = new Date(rtIso).getTime();
    }

  } catch (e) {
    res.errors.push(e.message || String(e));
  }

  return res;
}

// ==================== DOWNLINK DECODE ====================
function decodeDownlink(input) {
  var res = { data: {}, warnings: [], errors: [] };

  try {
    var b     = input && input.bytes;
    var port  = input && input.fPort;
    var rt    = input && input.recvTime;
    var rtIso = normalizeRecvTime(rt);

    if (!validateBytesArray(b, res, "decodeDownlink")) {
      return res;
    }
    if (typeof port !== "number") {
      res.errors.push("decodeDownlink: missing or non-numeric fPort");
      return res;
    }

    if (port === 30) {
      if (b.length < 20) throw new Error("Port 30 too short");
      validateAxisMask(u8(b, 2), "Downlink Port 30", res);

      res.data = {
        fPort: 30,
        Version:  u8(b, 0),
        PushMode: { Value: u8(b, 1), Text: PUSH_MODE_TXT[u8(b, 1)] || "Unknown" },
        AxisMask: u8(b, 2),
        AxisList: axisMaskToList(u8(b, 2)),
        AccelerationRange_g:      u8(b, 3),
        HardwareFilterCode:       u8(b, 4),
        HardwareFilterText:       HW_FILTER_TXT[u8(b, 4)] || String(u8(b, 4)),
        TimeWaveformPushPeriod_min: u16be(b, 5),
        OverallPushPeriod_min:      u16be(b, 7),
        NumberOfSamples:            u16be(b, 9),
        HighPassFilter_Hz:          u16be(b, 11),
        LowPassFilter_Hz:           u16be(b, 13),
        WindowFunction: { Value: u8(b, 15), Text: WINDOW_TXT[u8(b, 15)] || "Unknown" },
        AlarmTestPeriod_min:        u16be(b, 16),
        MachineOffThreshold_mg:     u16be(b, 18)
      };
    }
    else if (port === 31) {
      if (b.length < 16) throw new Error("Port 31 too short");

      res.data = {
        fPort: 31,
        AlarmsBitmask:             u16be(b, 0),
        TemperatureAlarmLevel_C:   u16be(b, 2),
        AccelerationAlarmLevels_mg: [
          u16be(b, 4), u16be(b, 6), u16be(b, 8)
        ],
        VelocityAlarmLevels_milli_ips: [
          u16be(b, 10), u16be(b, 12), u16be(b, 14)
        ]
      };
    }
    else if (port === 22) {
      if (b.length < 2) throw new Error("Port 22 too short");

      var cmd    = u16be(b, 0);
      var params = [];
      var i;
      for (i = 2; i < b.length; i++) params.push(u8(b, i));

      res.data = {
        fPort: 22,
        CommandID:   cmd,
        CommandText: CMD22_TXT[cmd] || null,
        Parameters:       params,
        Parameters_hex:   params.map(function (x) {
          return (x < 16 ? "0" : "") + x.toString(16);
        }).join(" ")
      };
    }
    else if (port === 21) {
      if (b.length < 2) throw new Error("Port 21 too short");

      var mode  = u8(b, 0);
      var count = u8(b, 1);
      var vals  = [];
      var o     = 2;

      if (mode === 0) {
        for (; o < b.length && vals.length < count; o++) {
          vals.push(u8(b, o));
        }
      } else {
        for (; o + 1 < b.length && vals.length < count; o += 2) {
          vals.push(u16le(b, o));
        }
      }

      if (count > vals.length) {
        res.warnings.push(
          "Port 21: declared " + count + " segments, parsed " + vals.length
        );
      }

      res.data = {
        fPort: 21,
        ValueSizeMode: mode,
        Count:         count,
        Segments:      vals
      };
    }
    else if (port === 20) {
      if (b.length !== 2) throw new Error("Port 20 must be exactly 2 bytes");

      res.data = {
        fPort: 20,
        Opcode:       u8(b, 0),
        OpcodeText:   DL20_OP_TXT[u8(b, 0)] || null,
        TransactionID: u8(b, 1)
      };
    }
    else {
      res.errors.push("Unsupported downlink fPort: " + port);
    }

    // Attach normalized receive time (if available)
    if (rtIso && res.data && typeof res.data === "object") {
      res.data.DownlinkRecvTime        = rtIso;
      res.data.DownlinkRecvTimeEpochMs = new Date(rtIso).getTime();
    }

  } catch (e) {
    res.errors.push(e.message || String(e));
  }

  return res;
}

// ==================== DOWNLINK ENCODE ====================
function encodeDownlink(input) {
  // Initialize result structure with error arrays as per TS013
  var res = {
    fPort: null,
    bytes: [],
    errors: [],
    warnings: []
  };

  try {
    if (!input || typeof input !== "object") {
      throw new Error("encodeDownlink: input must be an object");
    }
    if (!("data" in input) || typeof input.data !== "object" || input.data === null) {
      throw new Error("encodeDownlink: missing required 'data' property");
    }

    var d    = input.data;
    var port = input.fPort != null ? input.fPort : d.fPort;
    var out  = [];

    // Helper functions inside try block so they can throw to catch block
    function pushU8(v, name) {
      if (v == null || typeof v !== "number" || v < 0 || v > 255) {
        throw new Error("Missing/invalid " + name);
      }
      out.push(v & 0xFF);
    }
    function pushU16(v, name) {
      if (v == null || typeof v !== "number" || v < 0 || v > 65535) {
        throw new Error("Missing/invalid " + name);
      }
      out.push((v >> 8) & 0xFF, v & 0xFF);
    }
    function pushU16le(v, name) {
      if (v == null || typeof v !== "number" || v < 0 || v > 65535) {
        throw new Error("Missing/invalid " + name);
      }
      out.push(v & 0xFF, (v >> 8) & 0xFF);
    }
    function pushBytes(arrOrHex) {
      if (!arrOrHex) return;
      var bytes = (typeof arrOrHex === "string") ? hexToBytes(arrOrHex) : arrOrHex;
      if (!Array.isArray(bytes)) throw new Error("Invalid byte array format");
      for (var i = 0; i < bytes.length; i++) pushU8(bytes[i], "param");
    }

    if (port == null) {
      if (d.Opcode != null)                     port = 20;
      else if (d.CommandID != null)            port = 22;
      else if (d.AlarmsBitmask != null)        port = 31;
      else if (d.Segments != null)             port = 21;
      else if (d.PushMode != null || d.Version != null) port = 30;
      else throw new Error("Cannot infer fPort from data properties");
    }

    // Encoding Logic
    if (port === 30) {
      pushU8(d.Version || 1, "Version");
      pushU8(d.PushMode, "PushMode");
      pushU8(d.AxisMask, "AxisMask");
      pushU8(d.AccelerationRange_g, "AccelerationRange_g");
      pushU8(d.HardwareFilterCode, "HardwareFilterCode");
      pushU16(d.TimeWaveformPushPeriod_min, "TimeWaveformPushPeriod_min");
      pushU16(d.OverallPushPeriod_min, "OverallPushPeriod_min");
      pushU16(d.NumberOfSamples, "NumberOfSamples");
      pushU16(d.HighPassFilter_Hz, "HighPassFilter_Hz");
      pushU16(d.LowPassFilter_Hz, "LowPassFilter_Hz");
      pushU8(d.WindowFunction, "WindowFunction");
      pushU16(d.AlarmTestPeriod_min, "AlarmTestPeriod_min");
      pushU16(d.MachineOffThreshold_mg, "MachineOffThreshold_mg");
    }
    else if (port === 31) {
      pushU16(d.AlarmsBitmask || 0, "AlarmsBitmask");
      pushU16(d.TemperatureAlarmLevel_C || 0, "TemperatureAlarmLevel_C");

      var a = d.AccelerationAlarmLevels_mg    || [];
      var v = d.VelocityAlarmLevels_milli_ips || [];

      pushU16(a[0] || 0, "Acc1");
      pushU16(a[1] || 0, "Acc2");
      pushU16(a[2] || 0, "Acc3");
      pushU16(v[0] || 0, "Vel1");
      pushU16(v[1] || 0, "Vel2");
      pushU16(v[2] || 0, "Vel3");
    }
    else if (port === 22) {
      pushU16(d.CommandID, "CommandID");
      pushBytes(d.Parameters);
    }
    else if (port === 21) {
      var mode = (d.ValueSizeMode != null) ? d.ValueSizeMode : 0;
      var segs = d.Segments || [];

      pushU8(mode, "Mode");
      pushU8(segs.length, "Count");

      for (var i = 0; i < segs.length; i++) {
        if (mode === 0) {
          pushU8(segs[i], "Segment");
        } else {
          pushU16le(segs[i], "SegmentLE");
        }
      }
    }
    else if (port === 20) {
      pushU8(d.Opcode, "Opcode");
      pushU8(d.TransactionID, "TransactionID");
    }
    else {
      throw new Error("Unsupported fPort " + port);
    }

    // Success: Populate result
    res.fPort = Number(port);
    res.bytes = out;

  } catch (e) {
    // Failure: Push error message, do not throw
    res.errors.push(e.message || String(e));
  }

  return res;
}

// ==================== OPTIONAL HELPERS ====================
function mapAxes(decoded, mapping) {
  if (!mapping) return { data: decoded, warnings: ["No mapping"], errors: [] };
  var out = JSON.parse(JSON.stringify(decoded || {}));
  var seen = {}, warnings = [];
  ["Axis 1", "Axis 2", "Axis 3"].forEach(function (k) {
    var l = mapping[k];
    if (l && seen[l]) warnings.push("Duplicate label: " + l);
    seen[l] = true;
  });
  out.AxisListUser = Object.keys(mapping)
    .map(function (k) { return mapping[k]; })
    .filter(Boolean);
  return { data: out, warnings: warnings, errors: [] };
}

function consume(event) {} // ThingPark Connected compatibility

// ==================== CODEC METADATA HELPER ====================
function getCodecMetadata() {
  // This is intentionally simple & static so it’s safe to call anywhere.
  // Update fields (like codecId or description) as your ecosystem evolves.
  return {
    codecId: "AIRVIBE01",  // Your own stable ID for this codec
    name: "AirVibe — TS013 Portable Codec",
    codecVersion: CODEC_VERSION,
    specVersion: "1.0.0",  // TS013 spec version this was written against

    description: "Payload codec for Machine Saver AirVibe overall, waveform, configuration, and alarm packets.",

    capabilities: {
      decodeUplink:   true,
      encodeDownlink: true,
      decodeDownlink: true
    },

    // Optional vendor-ish info – tweak as you like
    vendor: {
      name: "Machine Saver Inc.",
      website: "https://machinesaver.com"
    }
  };
}


// ==================== EXPORT ====================
if (typeof module !== "undefined") {
  module.exports = {
    decodeUplink:      decodeUplink,
    encodeDownlink:    encodeDownlink,
    decodeDownlink:    decodeDownlink,
    mapAxes:           mapAxes,
    consume:           consume,
    getCodecMetadata:  getCodecMetadata
  };
}
