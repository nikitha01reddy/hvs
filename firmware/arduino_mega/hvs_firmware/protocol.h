#ifndef HVS_PROTOCOL_H
#define HVS_PROTOCOL_H
#include <Arduino.h>

// =====================================================================
// HVS-Bot host link protocol (Raspberry Pi <-> Arduino Mega)
// Mirrored by hvs_ws/src/hvs_motor_driver/hvs_motor_driver/protocol.py
// and documented in docs/PROTOCOL.md. Keep the three in sync.
//
// Frame: 0xAA 0x55 | LEN | MSG_ID | SEQ | PAYLOAD[LEN] | CRC16_L CRC16_H
// CRC16-CCITT (poly 0x1021, init 0xFFFF) over LEN..PAYLOAD.
// All multi-byte payload fields are little-endian.
// =====================================================================

#define PROTO_SOF1 0xAA
#define PROTO_SOF2 0x55
#define PROTO_MAX_PAYLOAD 64
#define PROTO_VERSION_MAJOR 1
#define PROTO_VERSION_MINOR 0

// Host -> MCU
#define MSG_CMD_VEL      0x01  // int16 left_tps, int16 right_tps
#define MSG_CMD_PUMP     0x02  // u8 enable, u16 max_duration_ms
#define MSG_CMD_ESTOP    0x03  // u8 assert(1)/clear-request(0)
#define MSG_CMD_RESET    0x04  // (empty) reset latched faults
#define MSG_CMD_CONFIG   0x05  // u8 param_id, float32 value
#define MSG_CMD_PING     0x06  // (empty) watchdog heartbeat

// MCU -> Host
#define MSG_TELEMETRY    0x81
#define MSG_ACK          0x82  // u8 msg_id, u8 seq, u8 result
#define MSG_HELLO        0x83  // u8 ver_major, u8 ver_minor

#define ACK_OK            0
#define ACK_REJECTED      1
#define ACK_BAD_PARAM     2

// CONFIG param ids
#define CFG_KP            0
#define CFG_KI            1
#define CFG_KD            2
#define CFG_ACCEL_LIMIT   3
#define CFG_BATT_SCALE    4
#define CFG_BATT_LOW_V    5
#define CFG_CURRENT_LIM_A 6

// TELEMETRY status bits
#define ST_ESTOP_PHYSICAL (1 << 0)
#define ST_ESTOP_SOFTWARE (1 << 1)
#define ST_MOTORS_ENABLED (1 << 2)
#define ST_PUMP_ON        (1 << 3)
#define ST_WATCHDOG       (1 << 4)
#define ST_RESET_REQUIRED (1 << 5)

// TELEMETRY fault bits
#define FLT_STALL_FL   (1 << 0)
#define FLT_STALL_FR   (1 << 1)
#define FLT_STALL_RL   (1 << 2)
#define FLT_STALL_RR   (1 << 3)
#define FLT_LOW_BATT   (1 << 4)
#define FLT_ULTRASONIC (1 << 5)
#define FLT_OVERCURR   (1 << 6)

static inline uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
  }
  return crc;
}

// ------------------------- Frame transmitter -------------------------
static inline void proto_send(Stream &s, uint8_t msg_id, uint8_t seq,
                              const uint8_t *payload, uint8_t len) {
  uint8_t hdr[3] = {len, msg_id, seq};
  uint16_t crc = 0xFFFF;
  // incremental CRC over LEN, MSG_ID, SEQ, PAYLOAD
  uint8_t tmp[3 + PROTO_MAX_PAYLOAD];
  tmp[0] = len; tmp[1] = msg_id; tmp[2] = seq;
  for (uint8_t i = 0; i < len; i++) tmp[3 + i] = payload[i];
  crc = crc16_ccitt(tmp, 3 + len);
  s.write(PROTO_SOF1); s.write(PROTO_SOF2);
  s.write(hdr, 3);
  if (len) s.write(payload, len);
  s.write((uint8_t)(crc & 0xFF));
  s.write((uint8_t)(crc >> 8));
}

// ------------------------- Frame receiver ----------------------------
// Byte-wise parser; call proto_feed() for every received byte. Returns
// true when a complete, CRC-valid frame is available in out_* fields.
typedef struct {
  uint8_t state;
  uint8_t len, msg_id, seq, idx;
  uint8_t payload[PROTO_MAX_PAYLOAD];
  uint8_t crc_lo;
  uint32_t crc_errors;
  uint32_t frames_ok;
} ProtoParser;

static inline void proto_parser_init(ProtoParser *p) {
  memset(p, 0, sizeof(*p));
}

static inline bool proto_feed(ProtoParser *p, uint8_t byte_in) {
  switch (p->state) {
    case 0: if (byte_in == PROTO_SOF1) p->state = 1; break;
    case 1: p->state = (byte_in == PROTO_SOF2) ? 2 : 0; break;
    case 2:
      if (byte_in > PROTO_MAX_PAYLOAD) { p->state = 0; break; }
      p->len = byte_in; p->state = 3; break;
    case 3: p->msg_id = byte_in; p->state = 4; break;
    case 4: p->seq = byte_in; p->idx = 0;
            p->state = (p->len > 0) ? 5 : 6; break;
    case 5:
      p->payload[p->idx++] = byte_in;
      if (p->idx >= p->len) p->state = 6;
      break;
    case 6: p->crc_lo = byte_in; p->state = 7; break;
    case 7: {
      uint16_t rx_crc = (uint16_t)byte_in << 8 | p->crc_lo;
      uint8_t tmp[3 + PROTO_MAX_PAYLOAD];
      tmp[0] = p->len; tmp[1] = p->msg_id; tmp[2] = p->seq;
      memcpy(tmp + 3, p->payload, p->len);
      p->state = 0;
      if (crc16_ccitt(tmp, 3 + p->len) == rx_crc) {
        p->frames_ok++;
        return true;
      }
      p->crc_errors++;
      break;
    }
    default: p->state = 0;
  }
  return false;
}

// little-endian readers
static inline int16_t  rd_i16(const uint8_t *b) { return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8)); }
static inline uint16_t rd_u16(const uint8_t *b) { return (uint16_t)b[0] | ((uint16_t)b[1] << 8); }
static inline float    rd_f32(const uint8_t *b) { float f; memcpy(&f, b, 4); return f; }
static inline void wr_i16(uint8_t *b, int16_t v)  { b[0] = v & 0xFF; b[1] = (uint16_t)v >> 8; }
static inline void wr_u16(uint8_t *b, uint16_t v) { b[0] = v & 0xFF; b[1] = v >> 8; }
static inline void wr_i32(uint8_t *b, int32_t v)  { b[0]=v&0xFF; b[1]=(v>>8)&0xFF; b[2]=(v>>16)&0xFF; b[3]=(v>>24)&0xFF; }

#endif // HVS_PROTOCOL_H
