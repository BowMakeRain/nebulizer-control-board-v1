/*
  PDB CAN TEST  -  bench test firmware for the Avionics PDB (ESP32-S3) <-> Nebulizer PCB V1 over CAN.
  *** TEST CODE ONLY. Standalone; NOT the PDB flight firmware and NOT derived from mono/seraphim. Flashing it replaces the PDB's firmware
      on the bench board; reflash the normal PDB image afterwards. ***

  Hardware (from the PDB Requirement_HW_SW): TWAI TX = GPIO40, RX = GPIO39 -> CAN transceiver, 1 Mbit/s classic CAN, USB Serial/JTAG console.
  All payload 5V / VBAT enables, fan, nav LED, camera enable and IPS PWM pins are driven LOW at boot and never touched again.

  Same USB grammar as FeatherCanBridge (so tools/bridge.py --can and pdb_lab.html work unchanged): every board command (PING OFF CA FUSE M D S G F X C SOL MS MA MP ME MD ML MR MC TH RATE),
  INFO, OTA,<size>,<crc>, ARM,<0|1>, STAT, STREAM,<ms>, JSON,<ms>, RATES, RAW,<0|1>, TEST.
  PDB-test-only additions:
      AUTORATE,<ms>  telemetry period the PDB requests from the nebulizer (default 0 = off; 25 ms = 40 Hz is experimental)
      PL,<ch 1-4>,<5v 0|1>,<vbat 0|1>   payload rails (ch1 = payload C): on = 5V, 1 s, VBAT; off = VBAT, 5V.  PLOFF = all rails off
      BUS            TWAI controller state, error counters, rx-missed/overrun, bus-off count
      SOAK,<sec>     telemetry soak: counts frames per ID vs expected, heartbeat gaps, online->offline events, ack of PINGs; prints PASS/FAIL
      DEADMAN        non-energizing dead-man check: stop PINGs for 4 s, expect SYS flag DEADMAN_OK to clear, then resume and expect it to set
*/
#include "driver/twai.h"
#include <Wire.h>
#include <stdarg.h>
#include "NebCanProto.h"
using namespace nc;
static uint32_t loopsPerSec = 0, loopCnt = 0;

static const int PIN_CAN_TX = 40, PIN_CAN_RX = 39;
static const int SAFE_LOW_PINS[] = {6, 5, 4, 7, 13, 17, 16, 14, 18, 9, 10, 8, 1, 15, 42, 37};   // PL 5V en, PL VBAT en, IPS PWM, fan, nav LED, cam en, cam LED
static const int PL_5V_PIN[4] = {6, 5, 4, 7}, PL_VBAT_PIN[4] = {13, 17, 16, 14};   // PDB channel 1..4 (payload C, B, A, D); active high
static bool pl5v[4], plVbat[4];
static int autoRateMs = 0;                        // telemetry period the PDB asks the nebulizer for (0 = leave it alone); re-sent after every nebulizer reboot
static uint32_t lastAuto = 0;
static uint32_t busOffCount = 0, rxOverflowSeen = 0;
static const char *HNAME[6] = {"reg", "nozzle", "extra1", "extra2", "extra3", "extra4"};

struct Frm { uint32_t last = 0, n = 0, prevN = 0; float hz = 0; };
static Frm fHb, fSys, fHeat[6], fPow[6], fPress, fEnv, fMot, fMot2, fAdc, fDev;

struct State {
  uint32_t upMs = 0; uint8_t sysFlags = 0, rst = 0, hMask = 0, tMask = 0;
  struct H { uint8_t mode = 0, trip = 0; bool tok = false; float T = NAN, sp = NAN, duty = NAN, V = NAN, mA = NAN, W = NAN, die = NAN; } h[6];
  float p[2] = {NAN, NAN}, pt[2] = {NAN, NAN}, flow = NAN, flowT = NAN, shtT = NAN, rh = NAN;
  uint32_t mHz = 0, mTarget10 = 0, mAccel = 0; uint16_t trq = 0; uint8_t mFlags = 0, mStl = 0; bool haveMotor = false;
  uint8_t boot[4] = {0, 0, 0, 0}; uint16_t boots = 0; uint8_t bootFlags = 0; bool haveBoot = false;
  float imon = NAN, ftemp = NAN; uint16_t i2cKhz = 0, periodMs = 0, live = 0, ok = 0, cycMs = 0; uint8_t tec = 0, rec = 0;
} S;

static uint32_t rxTotal = 0, txTotal = 0, txFail = 0;
static bool armed = false, rawOn = false;
static uint32_t streamMs = 0, lastStream = 0, lastPing = 0, jsonMs = 0, lastJson = 0;
static volatile uint32_t otaAckNext = 0, otaAckGot = 0; static volatile uint8_t otaAckSt = 0; static volatile bool otaAckNew = false;
static volatile uint8_t ackOp = 0, ackSt = 0xFF; static volatile bool ackNew = false; static uint8_t ackEcho[6];

static float f16(int16_t v, float s) { return v == INV16 ? NAN : v / s; }
static float fu16(uint16_t v, float s) { return v == INVU16 ? NAN : v / s; }
static void pv(const char *fmt, float v) { if (isnan(v)) Serial.print("  --"); else Serial.printf(fmt, v); }

static void onFrame(uint32_t id, const uint8_t *d, int len) {
  rxTotal++;
  if (rawOn) { Serial.printf("RX %03lX:", id); for (int i = 0; i < len; i++) Serial.printf(" %02X", d[i]); Serial.println(); }
  Frm *f = nullptr; uint32_t now = millis();
  if (id == ID_ACK && len >= 2) { ackOp = d[0]; ackSt = d[1]; memcpy(ackEcho, d + 2, len - 2 > 6 ? 6 : len - 2); ackNew = true; return; }
  if (len < 8) return;
  if (id == ID_OTA_ACK) { otaAckNext = d[0] | (d[1] << 8) | (d[2] << 16); otaAckSt = d[3]; otaAckGot = get32(d + 4); otaAckNew = true; return; }
  if (id == ID_BOOT) { for (int i = 0; i < 4; i++) S.boot[i] = d[i]; S.boots = get16(d + 4); S.bootFlags = d[6]; S.haveBoot = true; return; }
  if (id == ID_HB) { f = &fHb; }
  else if (id == ID_SYS) { f = &fSys; S.upMs = get32(d); S.sysFlags = d[4]; S.rst = d[5]; S.hMask = d[6]; S.tMask = d[7]; }
  else if (id >= ID_HEAT && id < ID_HEAT + 6) {
    int i = id - ID_HEAT; f = &fHeat[i]; auto &h = S.h[i];
    h.mode = d[0] & 3; h.tok = d[0] & 4; h.trip = (d[0] >> 4) & 7; h.T = f16(geti16(d + 1), 100); h.sp = f16(geti16(d + 3), 100);
    h.duty = get16(d + 5) / 100.0f;
  } else if (id >= ID_POWER && id < ID_POWER + 6) {
    int i = id - ID_POWER; f = &fPow[i]; auto &h = S.h[i];
    h.V = fu16(get16(d), 1000); h.mA = f16(geti16(d + 2), 1); h.W = fu16(get16(d + 4), 100); h.die = f16(geti16(d + 6), 10);
  } else if (id == ID_PRESS) { f = &fPress; S.p[0] = f16(geti16(d), 100); S.p[1] = f16(geti16(d + 2), 100); S.pt[0] = f16(geti16(d + 4), 100); S.pt[1] = f16(geti16(d + 6), 100); }
  else if (id == ID_ENV) { f = &fEnv; S.flow = f16(geti16(d), 100); S.flowT = f16(geti16(d + 2), 100); S.shtT = f16(geti16(d + 4), 100); S.rh = fu16(get16(d + 6), 100); }
  else if (id == ID_MOTOR) { f = &fMot; S.mHz = get32(d); S.trq = get16(d + 4); S.mFlags = d[6]; S.mStl = d[7]; S.haveMotor = true; }
  else if (id == ID_MOTOR2) { f = &fMot2; S.mTarget10 = get32(d); S.mAccel = get32(d + 4); }
  else if (id == ID_ADC) { f = &fAdc; S.imon = fu16(get16(d), 1000); S.ftemp = fu16(get16(d + 2), 1000); S.i2cKhz = get16(d + 4); S.periodMs = get16(d + 6); }
  else if (id == ID_DEV) { f = &fDev; S.live = get16(d); S.ok = get16(d + 2); S.cycMs = get16(d + 4); S.tec = d[6]; S.rec = d[7]; }
  if (f) { f->last = now; f->n++; }
}

static void pump() {                                   // drain the TWAI RX queue (call often)
  twai_message_t m;
  for (int guard = 0; guard < 64 && twai_receive(&m, 0) == ESP_OK; guard++) if (!m.rtr) onFrame(m.identifier, m.data, m.data_length_code);
  static uint32_t lastChk = 0; uint32_t now = millis();
  if (now - lastChk > 200) { lastChk = now; twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK) {
      if (st.state == TWAI_STATE_BUS_OFF) { busOffCount++; twai_initiate_recovery(); }
      else if (st.state == TWAI_STATE_STOPPED) twai_start(); } }
}
static bool sendFrame(uint32_t id, const uint8_t *d, int n) {
  twai_message_t m = {}; m.identifier = id & 0x7FF; m.data_length_code = n; memcpy(m.data, d, n);
  bool ok = twai_transmit(&m, pdMS_TO_TICKS(5)) == ESP_OK; ok ? txTotal++ : txFail++; return ok;
}
static void sendCmd(uint8_t op, uint8_t a1 = 0, uint8_t a2 = 0, uint8_t a3 = 0, uint8_t a4 = 0, uint8_t a5 = 0, uint8_t a6 = 0, uint8_t a7 = 0, int n = 8) {
  uint8_t d[8] = {op, a1, a2, a3, a4, a5, a6, a7}; sendFrame(ID_CMD, d, n);
}
static void sendCmdBuf(uint8_t op, const uint8_t *args, int na) {
  uint8_t d[8] = {op}; memcpy(d + 1, args, na); sendFrame(ID_CMD, d, 1 + na);
}
// wait for the ACK of 'op'; returns status or 0xFF on timeout
static uint8_t waitAck(uint8_t op, uint32_t ms = 400) {
  uint32_t t = millis();
  while (millis() - t < ms) { pump(); if (ackNew) { ackNew = false; if (ackOp == op) return ackSt; } }
  return 0xFF;
}

// ---- motor config is one frame on the wire: keep the other fields from telemetry when a single one changes
static void motorCfg(int sleepHi, int en, int dir, int stl, int stlDis) {
  uint8_t a[5] = {(uint8_t)sleepHi, (uint8_t)en, (uint8_t)dir, (uint8_t)stl, (uint8_t)stlDis}; sendCmdBuf(OP_M_CFG, a, 5);
}
static bool motorShadow(int &sl, int &en, int &dir, int &stl, int &dis) {
  if (!S.haveMotor) { Serial.println("no motor telemetry yet"); return false; }
  sl = S.mFlags & 1; en = (S.mFlags >> 1) & 3; dir = (S.mFlags >> 3) & 1; dis = (S.mFlags >> 4) & 1; stl = S.mStl; return true;
}


// ---------------------------------------------------------------- firmware update of the Nebulizer board over CAN
// PC (tools/can_ota.py) -> USB serial -> here -> CAN. The PC sends 4000-byte blocks when asked ("BLK,<n>").
static bool otaFail(const char *why) { Serial.printf("OTA FAIL %s\n", why); uint8_t x = 0; sendCmdBuf(OP_OTA_ABORT, &x, 0); return false; }
static bool otaRun(uint32_t size, uint32_t crc) {
  jsonMs = 0; streamMs = 0; static uint8_t blk[OTA_BLOCK]; uint8_t a[4];
  put32(a, size); ackNew = false; sendCmdBuf(OP_OTA_BEGIN, a, 4);
  uint8_t st = waitAck(OP_OTA_BEGIN, 20000);                       // the board erases the spare slot first
  if (st != ST_OK) { Serial.printf("OTA FAIL begin status=%u%s\n", st, st == ST_BUSY ? " (USB has control of the board)" : st == 0xFF ? " (no ack)" : ""); return false; }
  Serial.println("OTA READY");
  uint32_t off = 0, t0 = millis(); Serial.setTimeout(8000);
  while (off < size) {
    int len = size - off < (uint32_t)OTA_BLOCK ? (int)(size - off) : OTA_BLOCK;
    Serial.printf("BLK,%d\n", len);
    if ((int)Serial.readBytes((char *)blk, len) != len) return otaFail("timeout reading block from PC");
    int nF = (len + OTA_PAYLOAD - 1) / OTA_PAYLOAD, acked = 0, tries = 0; uint32_t seq0 = off / OTA_PAYLOAD;
    otaAckNew = false;
    while (acked < nF) {
      int wend = acked + OTA_WINDOW < nF ? acked + OTA_WINDOW : nF;
      for (int i = acked; i < wend; i++) {
        uint32_t sq = seq0 + i; uint8_t d[8] = {(uint8_t)sq, (uint8_t)(sq >> 8), (uint8_t)(sq >> 16), 0, 0, 0, 0, 0};
        int n = len - i * OTA_PAYLOAD < OTA_PAYLOAD ? len - i * OTA_PAYLOAD : OTA_PAYLOAD; memcpy(d + 3, blk + i * OTA_PAYLOAD, n);
        if (!sendFrame(ID_OTA_DATA, d, 8)) { delay(2); }
      }
      uint32_t t = millis(); bool prog = false;
      while (millis() - t < 150) {
        pump();
        if (otaAckNew) {
          otaAckNew = false; if (otaAckSt != OTA_OK) { char b[40]; snprintf(b, sizeof b, "board write error %u", otaAckSt); return otaFail(b); }
          int pr = (int)(otaAckNext - seq0); if (pr > nF) pr = nF;
          if (pr > acked) { acked = pr; prog = true; if (acked >= wend) break; }
        }
      }
      if (prog) tries = 0; else if (++tries > 40) return otaFail("no ack from board (CAN link?)");
    }
    off += len; Serial.printf("PROG,%lu,%lu\n", (unsigned long)off, (unsigned long)(millis() - t0));
  }
  put32(a, crc); ackNew = false; sendCmdBuf(OP_OTA_END, a, 4);
  st = waitAck(OP_OTA_END, 10000);
  if (st != ST_OK) { Serial.printf("OTA FAIL end status=%u (CRC/verify)\n", st); return false; }
  Serial.printf("OTA DONE %lu bytes in %lu ms\n", (unsigned long)size, (unsigned long)(millis() - t0)); return true;
}
static void otaInfo() {
  ackNew = false; sendCmd(OP_OTA_INFO, 0, 0, 0, 0, 0, 0, 0, 1);
  uint8_t st = waitAck(OP_OTA_INFO, 500);
  if (st == 0xFF) { Serial.println("INFO timeout"); return; }
  Serial.printf("INFO slot=%u pending=%u ota_active=%u build=%08lX\n", ackEcho[0], ackEcho[1] & 1, (ackEcho[1] >> 1) & 1, (unsigned long)get32(ackEcho + 2));
}

static void handleCmd(char *s) {
  int i, m, v; float a, b, c, d;
  uint8_t x[8];
  if (!strcmp(s, "PING")) { sendCmd(OP_PING, 0, 0, 0, 0, 0, 0, 0, 1); return; }
  if (!strcmp(s, "OFF")) { sendCmd(OP_OFF, 0, 0, 0, 0, 0, 0, 0, 1); return; }
  if (!strcmp(s, "CA")) { sendCmd(OP_CLEAR_ALL, 0, 0, 0, 0, 0, 0, 0, 1); return; }
  if (!strcmp(s, "MC")) { sendCmd(OP_M_CLEAR, 0, 0, 0, 0, 0, 0, 0, 1); return; }
  if (!strcmp(s, "STAT")) { extern void printStatus(); printStatus(); return; }
  if (!strcmp(s, "RATES")) { extern void printRates(); printRates(); return; }
  if (!strcmp(s, "INFO")) { otaInfo(); return; }
  { unsigned long sz, cr; if (sscanf(s, "OTA,%lu,%lx", &sz, &cr) == 2) { otaRun(sz, cr); return; } }
  if (!strcmp(s, "PLOFF")) { for (int k = 0; k < 4; k++) { digitalWrite(PL_VBAT_PIN[k], LOW); digitalWrite(PL_5V_PIN[k], LOW); pl5v[k] = plVbat[k] = false; } Serial.println("PL all rails OFF"); return; }
  { int ch, r5, rv; if (sscanf(s, "PL,%d,%d,%d", &ch, &r5, &rv) == 3 && ch >= 1 && ch <= 4) { extern void setRails(int, int, int); setRails(ch - 1, r5, rv); return; } }
  { int ar; if (sscanf(s, "AUTORATE,%d", &ar) == 1) { autoRateMs = ar < 0 ? 0 : (ar > 0 && ar < 10 ? 10 : ar); Serial.printf("autorate %d ms\n", autoRateMs); return; } }
  if (!strcmp(s, "PDB")) { printPdb(); return; }
  if (!strcmp(s, "BUS")) { extern void printBus(); printBus(); return; }
  if (!strcmp(s, "DEADMAN")) { extern void deadmanTest(); deadmanTest(); return; }
  { int sec; if (sscanf(s, "SOAK,%d", &sec) == 1) { extern void soak(int); soak(sec); return; } }
  if (!strcmp(s, "LPS")) { Serial.printf("loops/s %lu  rx %lu\n", (unsigned long)loopsPerSec, (unsigned long)rxTotal); return; }
  if (!strcmp(s, "TEST")) { extern void selfTest(); selfTest(); return; }
  if (sscanf(s, "ARM,%d", &v) == 1) { armed = v; Serial.printf("armed=%d\n", armed); return; }
  if (sscanf(s, "JSON,%d", &v) == 1) { jsonMs = v < 0 ? 0 : v; return; }
  if (sscanf(s, "STREAM,%d", &v) == 1) { streamMs = v < 0 ? 0 : v; return; }
  if (sscanf(s, "RAW,%d", &v) == 1) { rawOn = v; return; }
  if (sscanf(s, "FUSE,%d", &v) == 1) { sendCmd(OP_FUSE, v == 2 ? 2 : (v ? 1 : 0), 0, 0, 0, 0, 0, 0, 2); return; }
  if (sscanf(s, "M,%d,%d", &i, &m) == 2) { sendCmd(OP_H_MODE, i, m, 0, 0, 0, 0, 0, 3); return; }
  if (sscanf(s, "D,%d,%f", &i, &a) == 2) { x[0] = i; put16(x + 1, (uint16_t)constrain(lroundf(a * 100), 0L, 10000L)); sendCmdBuf(OP_H_DUTY, x, 3); return; }
  if (sscanf(s, "S,%d,%f", &i, &a) == 2) { x[0] = i; put16(x + 1, (uint16_t)(int16_t)constrain(lroundf(a * 100), -2000L, 15000L)); sendCmdBuf(OP_H_SP, x, 3); return; }
  if (sscanf(s, "G,%d,%f,%f,%f", &i, &a, &b, &c) == 4) {
    x[0] = i; put16(x + 1, constrain(lroundf(a * 100), 0L, 65535L)); put16(x + 3, constrain(lroundf(b * 100), 0L, 65535L)); put16(x + 5, constrain(lroundf(c * 100), 0L, 65535L));
    sendCmdBuf(OP_H_PID, x, 7); return; }
  if (sscanf(s, "F,%d,%f", &i, &a) == 2) { x[0] = i; put16(x + 1, constrain(lroundf(a), 1L, 20000L)); sendCmdBuf(OP_H_FREQ, x, 3); return; }
  if (sscanf(s, "X,%d,%f,%f", &i, &a, &b) == 3) { x[0] = i; put16(x + 1, constrain(lroundf(a * 100), 0L, 10000L)); put16(x + 3, (uint16_t)(int16_t)constrain(lroundf(b * 10), 0L, 1500L)); sendCmdBuf(OP_H_LIM, x, 5); return; }
  if (sscanf(s, "C,%d", &i) == 1) { sendCmd(OP_H_CLEAR, i, 0, 0, 0, 0, 0, 0, 2); return; }
  if (sscanf(s, "SOL,%d", &v) == 1) { sendCmd(OP_SOL, v ? 1 : 0, 0, 0, 0, 0, 0, 0, 2); return; }
  if (sscanf(s, "MS,%f", &a) == 1) { put32(x, (uint32_t)constrain(lroundf(a * 10), 0L, 1000000L)); sendCmdBuf(OP_M_SPEED, x, 4); return; }
  if (sscanf(s, "MA,%f", &a) == 1) { put32(x, (uint32_t)constrain(lroundf(a), 10L, 1000000L)); sendCmdBuf(OP_M_ACCEL, x, 4); return; }
  int sl, en, dr, st, dis;
  if (sscanf(s, "MP,%d", &v) == 1) { if (motorShadow(sl, en, dr, st, dis)) motorCfg(v ? 1 : 0, en, dr, st, dis); return; }
  if (sscanf(s, "ME,%d", &v) == 1) { if (motorShadow(sl, en, dr, st, dis)) motorCfg(sl, v, dr, st, dis); return; }
  if (sscanf(s, "MD,%d", &v) == 1) { if (motorShadow(sl, en, dr, st, dis)) motorCfg(sl, en, v ? 1 : 0, st, dis); return; }
  if (sscanf(s, "ML,%d", &v) == 1) { if (motorShadow(sl, en, dr, st, dis)) motorCfg(sl, en, dr, v, dis); return; }
  if (sscanf(s, "MR,%d", &v) == 1) { if (motorShadow(sl, en, dr, st, dis)) motorCfg(sl, en, dr, st, v ? 1 : 0); return; }
  if (sscanf(s, "TH,%f,%f", &a, &b) == 2) { put16(x, lroundf(a)); put32(x + 2, (uint32_t)lroundf(b)); sendCmdBuf(OP_THERM, x, 6); return; }
  if (sscanf(s, "RATE,%d", &v) == 1) { put16(x, v); sendCmdBuf(OP_RATE, x, 2); return; }
  (void)d; Serial.println("? unknown command");
}

void printStatus() {
  uint32_t now = millis();
  Serial.printf("PDB payload rails: "); for (int k = 0; k < 4; k++) Serial.printf("PL%d 5V=%d VBAT=%d  ", k + 1, pl5v[k], plVbat[k]); Serial.println();
  bool alive = fHb.n && now - fHb.last < 2500;
  Serial.printf("---- board %s", alive ? "ONLINE" : "NO HEARTBEAT");
  if (fSys.n) {
    uint8_t f = S.sysFlags;
    Serial.printf("  up=%.1fs  fusePG=%d fuseFLT=%d cut=%d sol=%d motor-nFAULT=%s deadman=%s control=%s  reset=%d\n", S.upMs / 1000.0f,
      !!(f & SF_FUSE_PG), !!(f & SF_FUSE_FLT), !!(f & SF_INHIBIT), !!(f & SF_SOL), (f & SF_NFAULT_OK) ? "ok" : "FAULT",
      (f & SF_DEADMAN_OK) ? "ok" : "EXPIRED", (f & SF_USB_ACTIVE) ? "USB (CAN cmds refused)" : "CAN free", S.rst);
  } else Serial.println();
  static const char *RS[16] = {"?", "power-on", "ext-pin", "software", "panic", "int-wdt", "task-wdt", "wdt", "deepsleep", "BROWN-OUT", "sdio", "usb", "jtag", "efuse", "glitch", "cpu-lockup"};
  if (S.haveBoot) Serial.printf("boots=%u  last reset reasons (newest first): %s, %s, %s, %s   brown-out reset %s%s\n", S.boots, RS[S.boot[0] & 15], RS[S.boot[1] & 15], RS[S.boot[2] & 15], RS[S.boot[3] & 15], (S.bootFlags & 1) ? "DISABLED" : "enabled", (S.bootFlags & 2) ? "" : "  (history just initialised = power was lost)");
  static const char *MODE[4] = {"OFF", "MAN", "PID", "?"};
  for (int i = 0; i < 6; i++) {
    auto &h = S.h[i];
    Serial.printf("H%d %-7s %s trip=%d T=", i, HNAME[i], MODE[h.mode & 3], h.trip); pv("%5.1fC", h.T);
    Serial.print(" sp="); pv("%5.1f", h.sp); Serial.print(" duty="); pv("%5.1f%%", h.duty);
    Serial.print(" | "); pv("%5.2fV", h.V); pv(" %6.0fmA", h.mA); pv(" %6.2fW", h.W); pv(" die %4.1fC", h.die); Serial.println();
  }
  Serial.print("pressure psi: "); pv("%7.2f", S.p[0]); pv("%7.2f", S.p[1]); Serial.print("  temp C: "); pv("%6.2f", S.pt[0]); pv("%6.2f", S.pt[1]);
  Serial.print("  flow ml/min: "); pv("%6.2f", S.flow); Serial.print("  SHT45: "); pv("%5.1fC", S.shtT); pv(" %4.1f%%RH", S.rh); Serial.println();
  Serial.printf("motor: %lu Hz (target %.1f, accel %lu) sleep=%d en=%d dir=%d stlMode=%d stallRepOff=%d nFAULT=%s STL_REP=%d trq=%umV\n",
    (unsigned long)S.mHz, S.mTarget10 / 10.0f, (unsigned long)S.mAccel, S.mFlags & 1, (S.mFlags >> 1) & 3, (S.mFlags >> 3) & 1, S.mStl,
    (S.mFlags >> 4) & 1, (S.mFlags & 32) ? "ok" : "FAULT", (S.mFlags >> 6) & 1, S.trq);
  Serial.print("efuse IMON/TEMP V: "); pv("%5.3f", S.imon); pv("%6.3f", S.ftemp);
  Serial.printf("   I2C %ukHz live=0x%03X ok=0x%03X cycle=%ums   board CAN tec/rec=%u/%u   period=%ums   (rx %lu tx %lu txfail %lu)\n",
    S.i2cKhz, S.live, S.ok, S.cycMs, S.tec, S.rec, S.periodMs, (unsigned long)rxTotal, (unsigned long)txTotal, (unsigned long)txFail);
}

static void rateTick() {                               // 1 s window per ID
  static uint32_t t0 = 0; uint32_t now = millis();
  loopCnt++;
  if (now - t0 < 1000) return; loopsPerSec = loopCnt; loopCnt = 0; float dt = (now - t0) / 1000.0f; t0 = now;
  Frm *all[] = {&fHb, &fSys, &fPress, &fEnv, &fMot, &fMot2, &fAdc, &fDev, &fHeat[0], &fHeat[1], &fHeat[2], &fHeat[3], &fHeat[4], &fHeat[5],
                &fPow[0], &fPow[1], &fPow[2], &fPow[3], &fPow[4], &fPow[5]};
  for (Frm *f : all) { f->hz = (f->n - f->prevN) / dt; f->prevN = f->n; }
}
static char jb[2600]; static size_t jl = 0;
static void jp(const char *f, ...) { va_list a; va_start(a, f); int n = vsnprintf(jb + jl, sizeof(jb) - jl, f, a); va_end(a); if (n > 0) jl = min(jl + (size_t)n, sizeof(jb) - 1); }
static void jn(float v, int dec = 2) { if (isnan(v)) jp("null"); else jp("%.*f", dec, v); }
void printJson() {                                      // one decoded line for the PC bridge/GUI (lab.html via bridge.py --can)
  uint32_t now = millis(); bool alive = fHb.n && now - fHb.last < 2500; jl = 0;
  jp("{\"can\":1,\"alive\":%d,\"up\":%lu,\"sf\":%u,\"rst\":%u,\"h\":[", alive, (unsigned long)S.upMs, S.sysFlags, S.rst);
  for (int i = 0; i < 6; i++) { auto &h = S.h[i];
    jp("%s[%u,%d,%u,", i ? "," : "", h.mode, h.tok, h.trip); jn(h.T); jp(","); jn(h.sp); jp(","); jn(h.duty); jp(",");
    jn(h.V, 3); jp(","); jn(h.mA, 0); jp(","); jn(h.W); jp(","); jn(h.die, 1); jp("]"); }
  jp("],\"p\":["); jn(S.p[0]); jp(","); jn(S.p[1]); jp("],\"pt\":["); jn(S.pt[0]); jp(","); jn(S.pt[1]);
  jp("],\"fl\":["); jn(S.flow); jp(","); jn(S.flowT); jp("],\"sht\":["); jn(S.shtT); jp(","); jn(S.rh);
  jp("],\"m\":[%lu,%lu,%lu,%u,%u,%u],\"adc\":[", (unsigned long)S.mHz, (unsigned long)S.mTarget10, (unsigned long)S.mAccel, S.trq, S.mFlags, S.mStl);
  jn(S.imon, 3); jp(","); jn(S.ftemp, 3);
  jp(",%u,%u],\"dev\":[%u,%u,%u,%u,%u],\"n\":{\"sys\":%lu,\"heat\":[", S.i2cKhz, S.periodMs, S.live, S.ok, S.cycMs, S.tec, S.rec, (unsigned long)fSys.n);
  for (int i = 0; i < 6; i++) jp("%s%lu", i ? "," : "", (unsigned long)fHeat[i].n);
  jp("],\"pow\":["); for (int i = 0; i < 6; i++) jp("%s%lu", i ? "," : "", (unsigned long)fPow[i].n);
  jp("],\"press\":%lu,\"env\":%lu,\"mot\":%lu,\"adc\":%lu,\"dev\":%lu},\"rx\":%lu,\"tx\":%lu,\"txf\":%lu,\"lps\":%lu}\n",
    (unsigned long)fPress.n, (unsigned long)fEnv.n, (unsigned long)fMot.n, (unsigned long)fAdc.n, (unsigned long)fDev.n,
    (unsigned long)rxTotal, (unsigned long)txTotal, (unsigned long)txFail, (unsigned long)loopsPerSec);
  Serial.write((const uint8_t *)jb, jl);
}
void printRates() {
  Serial.printf("frames/s: HB %.1f SYS %.1f PRESS %.1f ENV %.1f MOT %.1f MOT2 %.1f ADC %.1f DEV %.1f\n", fHb.hz, fSys.hz, fPress.hz, fEnv.hz, fMot.hz, fMot2.hz, fAdc.hz, fDev.hz);
  Serial.print("  heater:"); for (int i = 0; i < 6; i++) Serial.printf(" %.1f", fHeat[i].hz);
  Serial.print("   power:"); for (int i = 0; i < 6; i++) Serial.printf(" %.1f", fPow[i].hz); Serial.println();
}

// ---------------------------------------------------------------- self-test (does not energize any heater or the motor)
static int tPass = 0, tFail = 0;
static void check(const char *name, bool ok, const char *extra = "") {
  Serial.printf("  [%s] %s %s\n", ok ? "PASS" : "FAIL", name, extra); ok ? tPass++ : tFail++;
}
static void settle(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms) { pump(); rateTick(); } }
void selfTest() {
  tPass = tFail = 0; Serial.println("== TEST (no heaters/motor energized) ==");
  const int CP = S.periodMs >= 10 ? S.periodMs : DEFAULT_PERIOD_MS;   // board telemetry period now (autorate may have changed it)
  for (Frm *f : {&fHb, &fSys, &fPress, &fEnv, &fMot, &fMot2, &fAdc, &fDev}) { f->n = 0; }
  for (int i = 0; i < 6; i++) { fHeat[i].n = 0; fPow[i].n = 0; }
  settle(CP * 10 + 1500); rateTick();
  check("heartbeat from board", fHb.n >= 1);
  bool all = fSys.n && fPress.n && fEnv.n && fMot.n && fMot2.n && fAdc.n && fDev.n;
  for (int i = 0; i < 6; i++) all = all && fHeat[i].n && fPow[i].n;
  { char b[64]; snprintf(b, sizeof b, "(SYS %lu HEAT0 %lu PRESS %lu MOT %lu)", (unsigned long)fSys.n, (unsigned long)fHeat[0].n, (unsigned long)fPress.n, (unsigned long)fMot.n);
    check("all 19 telemetry frames arriving", all, b); }
  if (!all) { Serial.println("  telemetry missing: check wiring/termination/bitrate, then retry"); }
  uint8_t st;
  sendCmd(OP_PING, 0, 0, 0, 0, 0, 0, 0, 1); st = waitAck(OP_PING);
  check("PING acked", st == ST_OK || st == ST_BUSY, st == 0xFF ? "(no ack)" : "");
  bool usb = S.sysFlags & SF_USB_ACTIVE;
  if (usb) { Serial.println("  USB is controlling the board: CAN commands will be refused (BUSY). Stop/idle the USB host (3 s) and rerun for the command tests."); }
  else {
    uint8_t x[3]; x[0] = 0; put16(x + 1, (uint16_t)1234);
    sendCmdBuf(OP_H_SP, x, 3); st = waitAck(OP_H_SP); settle(CP * 2 + 200);
    { char b[48]; snprintf(b, sizeof b, "(sp now %.2f)", S.h[0].sp); check("heater0 setpoint 12.34 C acked + read back", st == ST_OK && fabsf(S.h[0].sp - 12.34f) < 0.02f, b); }
    sendCmd(OP_SOL, 1, 0, 0, 0, 0, 0, 0, 2); st = waitAck(OP_SOL); settle(CP * 2 + 200);
    check("solenoid ON acked + flag set", st == ST_OK && (S.sysFlags & SF_SOL));
    sendCmd(OP_SOL, 0, 0, 0, 0, 0, 0, 0, 2); st = waitAck(OP_SOL); settle(CP * 2 + 200);
    check("solenoid OFF acked + flag clear", st == ST_OK && !(S.sysFlags & SF_SOL));
    uint8_t y[4]; put32(y, 3000); sendCmdBuf(OP_M_ACCEL, y, 4); st = waitAck(OP_M_ACCEL); settle(CP * 2 + 200);
    check("motor accel 3000 acked + read back", st == ST_OK && S.mAccel == 3000);
    put32(y, 2000); sendCmdBuf(OP_M_ACCEL, y, 4); waitAck(OP_M_ACCEL);
    sendCmd(0x7E, 0, 0, 0, 0, 0, 0, 0, 1); st = waitAck(0x7E);
    check("unknown opcode rejected", st == ST_UNKNOWN);
    sendCmd(OP_H_MODE, 9, 1, 0, 0, 0, 0, 0, 3); st = waitAck(OP_H_MODE);
    check("bad heater index rejected", st == ST_BAD_ARG);
    uint8_t r[2]; put16(r, CP / 2 < 10 ? 10 : CP / 2); sendCmdBuf(OP_RATE, r, 2); waitAck(OP_RATE);
    settle(300); uint32_t n0 = fHeat[0].n; settle(2000); float hz = (fHeat[0].n - n0) / 2.0f, ex = 2000.0f / (CP / 2 < 10 ? 10 : CP / 2);
    { char b[48]; snprintf(b, sizeof b, "(%.1f Hz, expect ~%.1f)", hz, ex); check("telemetry period halved doubles frame rate", hz > 0.7f * ex && hz < 1.3f * ex, b); }
    put16(r, CP); sendCmdBuf(OP_RATE, r, 2); waitAck(OP_RATE);
    sendCmd(OP_H_SP, 0, 0, 0, 0, 0, 0, 0, 1);   // short frame: bad arg
    st = waitAck(OP_H_SP); check("short command rejected", st == ST_BAD_ARG);
    x[0] = 0; put16(x + 1, 4000); sendCmdBuf(OP_H_SP, x, 3); waitAck(OP_H_SP);     // restore default setpoint 40 C
  }
  Serial.printf("== %d passed, %d failed ==\n", tPass, tFail);
}

// payload rails: turn-on = 5V first, 1 s later VBAT; turn-off = VBAT first, then 5V. Nothing else on the PDB is touched.
void setRails(int k, int r5, int rv) {
  r5 = r5 ? 1 : 0; rv = rv ? 1 : 0;
  if (!rv && plVbat[k]) { digitalWrite(PL_VBAT_PIN[k], LOW); plVbat[k] = false; }
  if (r5 != pl5v[k]) { digitalWrite(PL_5V_PIN[k], r5); pl5v[k] = r5; }
  if (rv && !plVbat[k]) { if (r5) settle(1000); digitalWrite(PL_VBAT_PIN[k], HIGH); plVbat[k] = true; }
  Serial.printf("PL%d: 5V %s (GPIO%d)  VBAT %s (GPIO%d)\n", k + 1, pl5v[k] ? "ON" : "off", PL_5V_PIN[k], plVbat[k] ? "ON" : "off", PL_VBAT_PIN[k]);
}

// ---------------------------------------------------------------- PDB sensors (read-only I2C; register map from the PDB Requirement_HW_SW)
// I2C0 (SDA11/SCL12): INA740 x4 = IPS 1..4 (V, I, die temp) + external BMS ADS1115 0x48/0x49.  I2C1 (SDA35/SCL36): INA745 x3 (5 V rails) + payload-current ADS1115 0x48/0x49.
static bool rd16(TwoWire &w, uint8_t a, uint8_t r, uint16_t &v) {
  w.beginTransmission(a); w.write(r); if (w.endTransmission(false)) return false;
  if (w.requestFrom((int)a, 2) != 2) return false; v = (uint16_t)(w.read() << 8); v |= w.read(); return true;
}
static bool wr16(TwoWire &w, uint8_t a, uint8_t r, uint16_t v) { w.beginTransmission(a); w.write(r); w.write(v >> 8); w.write(v & 0xFF); return w.endTransmission() == 0; }
struct Ina { TwoWire *w; uint8_t addr; const char *name; uint16_t adcCfg; bool ok = false; float v = NAN, i = NAN, t = NAN; uint16_t diag = 0; };
static Ina inas[7] = {{&Wire, 0x41, "IPS1", 0xF001}, {&Wire, 0x40, "IPS2", 0xF001}, {&Wire, 0x44, "IPS3", 0xF001}, {&Wire, 0x45, "IPS4", 0xF001},
                      {&Wire1, 0x40, "5V Jetson", 0xFB68}, {&Wire1, 0x41, "5V Periph", 0xFB68}, {&Wire1, 0x44, "5V Radio", 0xFB68}};
struct Ads { TwoWire *w; uint8_t addr; uint16_t cfg; float fsr; const char *name; bool ok = false; float volts = NAN; };
// 0..3 payload current (PDB ch4, ch1, ch2, ch3), 4..9 battery A/B: temp, current, voltage
static Ads ads[10] = {{&Wire1, 0x48, 0xC383, 4.096f, "PL4 I"}, {&Wire1, 0x48, 0xD383, 4.096f, "PL1 I"}, {&Wire1, 0x49, 0xC383, 4.096f, "PL2 I"}, {&Wire1, 0x49, 0xD383, 4.096f, "PL3 I"},
  {&Wire, 0x48, 0xC183, 6.144f, "BATA T"}, {&Wire, 0x48, 0xD183, 6.144f, "BATA I"}, {&Wire, 0x48, 0xE183, 6.144f, "BATA V"},
  {&Wire, 0x49, 0xC183, 6.144f, "BATB T"}, {&Wire, 0x49, 0xD183, 6.144f, "BATB I"}, {&Wire, 0x49, 0xE183, 6.144f, "BATB V"}};
static void pdbSensorsInit() {
  Wire.begin(11, 12, 400000); Wire1.begin(35, 36, 400000); Wire.setTimeOut(20); Wire1.setTimeOut(20);
  for (auto &d : inas) wr16(*d.w, d.addr, 0x01, d.adcCfg);
}
static void inaPoll() {
  for (auto &d : inas) {
    uint16_t vb, dt, cu, dg; d.ok = rd16(*d.w, d.addr, 0x05, vb) && rd16(*d.w, d.addr, 0x06, dt) && rd16(*d.w, d.addr, 0x07, cu);
    if (!d.ok) { d.v = d.i = d.t = NAN; continue; }
    d.v = vb * 0.003125f; d.t = ((int16_t)dt >> 4) * 0.125f; d.i = (int16_t)cu * 0.0012f; d.diag = rd16(*d.w, d.addr, 0x0B, dg) ? dg : 0;
  }
}
static void adsStep() {                                // one ADS1115 conversion at a time, never blocks (18 ms per channel)
  static int k = 0; static bool started = false; static uint32_t t0 = 0; Ads &d = ads[k];
  if (!started) { started = wr16(*d.w, d.addr, 0x01, d.cfg); t0 = millis(); if (!started) { d.ok = false; d.volts = NAN; k = (k + 1) % 10; } return; }
  if (millis() - t0 < 20) return;
  uint16_t raw; d.ok = rd16(*d.w, d.addr, 0x00, raw); d.volts = d.ok ? (int16_t)raw / 32768.0f * d.fsr : NAN; started = false; k = (k + 1) % 10;
}
static float plA(int idx) { int ch = idx == 0 ? 3 : idx - 1; if (!plVbat[ch]) return NAN;     // spec: None while that payload's VBAT enable is off
  return isnan(ads[idx].volts) ? NAN : ads[idx].volts * 30.8371940415f - 0.0185017104681f; }
static bool batPresent(int a) { float v = ads[a * 3 + 6].volts; return !isnan(v) && v * 11.0f >= 5.0f; }
static float batV(int a) { float v = ads[a * 3 + 6].volts; return isnan(v) || !batPresent(a) ? NAN : v * 11.0f; }              // approximate: uncalibrated (divider x11)
static float batI(int a) { float v = ads[a * 3 + 5].volts; return isnan(v) || !batPresent(a) ? NAN : (v - 0.5f) / 0.0204f; }   // approximate: uncalibrated
static float batT(int a) { float v = ads[a * 3 + 4].volts; if (!batPresent(a) || isnan(v) || v <= 0 || v >= 5.0f) return NAN;
  float r = 10000.0f * (5.0f / v - 1.0f); return 1.0f / (1.0f / 298.15f + logf(r / 10000.0f) / 3435.0f) - 273.15f; }
static void pdbPoll() { static uint32_t lastIna = 0; adsStep(); if (millis() - lastIna >= 250) { lastIna = millis(); inaPoll(); } }
static void pn(float v, int dec) { if (isnan(v)) jp("null"); else jp("%.*f", dec, v); }
void printPdbJson() {
  jl = 0; jp("{\"pdb\":1,\"rail5v\":[%d,%d,%d,%d],\"railvb\":[%d,%d,%d,%d],\"ina\":[", pl5v[0], pl5v[1], pl5v[2], pl5v[3], plVbat[0], plVbat[1], plVbat[2], plVbat[3]);
  for (int i = 0; i < 7; i++) { auto &d = inas[i]; jp("%s[%d,", i ? "," : "", d.ok); pn(d.v, 3); jp(","); pn(d.i, 3); jp(","); pn(d.t, 1); jp(",%u]", d.diag); }
  jp("],\"plI\":["); int order[4] = {1, 2, 3, 0}; for (int i = 0; i < 4; i++) { jp("%s", i ? "," : ""); pn(plA(order[i]), 3); }
  jp("],\"adsok\":["); for (int i = 0; i < 10; i++) jp("%s%d", i ? "," : "", ads[i].ok);
  jp("],\"bat\":["); for (int a = 0; a < 2; a++) { jp("%s[", a ? "," : ""); pn(batV(a), 2); jp(","); pn(batI(a), 2); jp(","); pn(batT(a), 1); jp("]"); }
  jp("],\"up\":%lu,\"twai\":", (unsigned long)millis()); twai_status_info_t st; if (twai_get_status_info(&st) == ESP_OK) jp("[%lu,%lu,%lu,%lu]", (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter, (unsigned long)st.rx_missed_count, (unsigned long)busOffCount); else jp("null");
  jp("}\n"); Serial.write((const uint8_t *)jb, jl);
}
void printPdb() {
  Serial.println("---- PDB sensors");
  for (auto &d : inas) { if (d.ok) Serial.printf("  %-10s 0x%02X  %6.3f V %7.3f A  die %5.1f C  diag 0x%04X\n", d.name, d.addr, d.v, d.i, d.t, d.diag); else Serial.printf("  %-10s 0x%02X  not responding\n", d.name, d.addr); }
  for (int i = 0; i < 4; i++) { int o[4] = {1, 2, 3, 0}; Serial.printf("  payload %d current %7.3f A (ADS1115 %s)\n", i + 1, plA(o[i]), ads[o[i]].ok ? "ok" : "not responding"); }
  for (int a = 0; a < 2; a++) Serial.printf("  battery %c  %6.2f V %7.2f A %6.1f C   (approx, uncalibrated; ADS %s)\n", 'A' + a, batV(a), batI(a), batT(a), ads[a * 3 + 6].ok ? "ok" : "not responding");
}
void printBus() {
  twai_status_info_t st; if (twai_get_status_info(&st) != ESP_OK) { Serial.println("TWAI status unavailable"); return; }
  static const char *S[] = {"STOPPED", "RUNNING", "BUS_OFF", "RECOVERING"};
  Serial.printf("TWAI %s  tec=%lu rec=%lu  tx_err=%lu rx_missed=%lu rx_overrun=%lu arb_lost=%lu bus_err=%lu  tx_queue=%lu rx_queue=%lu  busoff_recoveries=%lu\n", S[st.state],
    (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter, (unsigned long)st.tx_failed_count, (unsigned long)st.rx_missed_count, (unsigned long)st.rx_overrun_count,
    (unsigned long)st.arb_lost_count, (unsigned long)st.bus_error_count, (unsigned long)st.msgs_to_tx, (unsigned long)st.msgs_to_rx, (unsigned long)busOffCount);
}
// ---- soak: frames per ID vs expected for the board's telemetry period; heartbeat gaps; PING acks. Non-energizing.
void soak(int sec) {
  if (sec < 5) sec = 5; int T = S.periodMs ? S.periodMs : DEFAULT_PERIOD_MS;
  Serial.printf("== SOAK %d s, telemetry period %d ms (no outputs energized; PING sent every 500 ms) ==\n", sec, T);
  uint32_t jm = jsonMs, sm = streamMs; jsonMs = 0; streamMs = 0;
  Frm *all[] = {&fHb, &fSys, &fPress, &fEnv, &fMot, &fMot2, &fAdc, &fDev, &fHeat[0], &fHeat[1], &fHeat[2], &fHeat[3], &fHeat[4], &fHeat[5], &fPow[0], &fPow[1], &fPow[2], &fPow[3], &fPow[4], &fPow[5]};
  const char *nm[] = {"HB", "SYS", "PRESS", "ENV", "MOT", "MOT2", "ADC", "DEV", "HEAT0", "HEAT1", "HEAT2", "HEAT3", "HEAT4", "HEAT5", "POW0", "POW1", "POW2", "POW3", "POW4", "POW5"};
  uint32_t n0[20], last[20], maxGap[20] = {0}; for (int i = 0; i < 20; i++) { n0[i] = all[i]->n; last[i] = all[i]->last; }
  uint32_t rx0 = rxTotal, tx0 = txTotal, txf0 = txFail, t0 = millis(), lp = 0, acks = 0, pings = 0, lastCnt[20]; for (int i = 0; i < 20; i++) lastCnt[i] = all[i]->n;
  twai_status_info_t s0; twai_get_status_info(&s0); uint32_t bo0 = busOffCount; bool wasAlive = fHb.n && millis() - fHb.last < 2500; int offEvents = 0; uint32_t lastProg = 0;
  while (millis() - t0 < (uint32_t)sec * 1000) {
    uint32_t now = millis(); pump(); rateTick();
    for (int i = 0; i < 20; i++) { if (all[i]->n != lastCnt[i]) { uint32_t g = now - last[i]; if (lastCnt[i] != n0[i] && g > maxGap[i]) maxGap[i] = g; last[i] = now; lastCnt[i] = all[i]->n; } }
    bool alive = fHb.n && now - fHb.last < 2500; if (wasAlive && !alive) offEvents++; wasAlive = alive;
    if (now - lp >= 500) { lp = now; pings++; ackNew = false; sendCmd(OP_PING, 0, 0, 0, 0, 0, 0, 0, 1); }
    if (ackNew && ackOp == OP_PING) { acks++; ackNew = false; }
    if (now - lastProg >= 10000) { lastProg = now; Serial.printf("  ... %lu s  rx %lu\n", (unsigned long)((now - t0) / 1000), (unsigned long)(rxTotal - rx0)); }
  }
  float el = (millis() - t0) / 1000.0f; int bad = 0;
  for (int i = 0; i < 20; i++) {
    float exp = i == 0 ? el : el * 1000.0f / T; float got = all[i]->n - n0[i]; bool ok = got >= 0.97f * exp - 2 && got <= 1.05f * exp + 2; if (!ok) bad++;
    Serial.printf("  %-6s got %6.0f expect %6.0f  max gap %5lu ms  [%s]\n", nm[i], got, exp, (unsigned long)maxGap[i], ok ? "PASS" : "FAIL");
  }
  twai_status_info_t s1; twai_get_status_info(&s1);
  Serial.printf("  rx %lu frames  tx %lu  tx fail %lu  PING acks %lu/%lu  board offline events %d  bus-off recoveries %lu  TWAI rx_missed %lu rx_overrun %lu  err tec/rec %lu/%lu\n",
    (unsigned long)(rxTotal - rx0), (unsigned long)(txTotal - tx0), (unsigned long)(txFail - txf0), (unsigned long)acks, (unsigned long)pings, offEvents, (unsigned long)(busOffCount - bo0),
    (unsigned long)(s1.rx_missed_count - s0.rx_missed_count), (unsigned long)(s1.rx_overrun_count - s0.rx_overrun_count), (unsigned long)s1.tx_error_counter, (unsigned long)s1.rx_error_counter);
  bool pass = bad == 0 && offEvents == 0 && txFail == txf0 && acks + 2 >= pings;
  Serial.printf("== SOAK %s (%d of 20 frame IDs out of tolerance) ==\n", pass ? "PASS" : "FAIL", bad);
  jsonMs = jm; streamMs = sm;
}
// ---- dead-man: board must clear SYS DEADMAN_OK after ~3 s without PINGs and restore it after a PING. Non-energizing.
void deadmanTest() {
  tPass = tFail = 0; Serial.println("== DEADMAN (stop PING 4 s; no outputs energized) ==");
  settle(1500); sendCmd(OP_PING, 0, 0, 0, 0, 0, 0, 0, 1); settle(DEFAULT_PERIOD_MS * 2 + 300);
  check("deadman OK after a PING", S.sysFlags & SF_DEADMAN_OK);
  uint32_t t = millis(); bool cleared = false; while (millis() - t < 5000) { pump(); rateTick(); if (!(S.sysFlags & SF_DEADMAN_OK)) { cleared = true; break; } }
  { char b[40]; snprintf(b, sizeof b, "(after %lu ms)", (unsigned long)(millis() - t)); check("deadman flag clears with no PING (expect ~3 s)", cleared && millis() - t > 2000, b); }
  sendCmd(OP_PING, 0, 0, 0, 0, 0, 0, 0, 1); settle(DEFAULT_PERIOD_MS * 2 + 300);
  check("deadman flag restored by PING", S.sysFlags & SF_DEADMAN_OK);
  uint32_t n0 = fHb.n; settle(2500); check("heartbeat kept running during the test", fHb.n - n0 >= 2);
  Serial.printf("== %d passed, %d failed ==\n", tPass, tFail);
}

void setup() {
  for (int p : SAFE_LOW_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);
  uint32_t t = millis(); while (!Serial && millis() - t < 2000) delay(10);
  pdbSensorsInit();
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 128; g.tx_queue_len = 32;
  twai_timing_config_t tm = TWAI_TIMING_CONFIG_1MBITS(); twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &tm, &f) != ESP_OK || twai_start() != ESP_OK) { while (1) { Serial.println("TWAI init FAILED"); delay(1000); } }
  Serial.printf("PDB CAN TEST READY %d kbit/s  TWAI TX=GPIO%d RX=GPIO%d  (TEST code, not flight firmware)  commands: PL,<1-4>,<5v>,<vbat> PLOFF STAT STREAM,<ms> RATES RAW,1 TEST DEADMAN SOAK,<s> BUS ARM,1 + board commands\n", CAN_KBPS, PIN_CAN_TX, PIN_CAN_RX);
}

void loop() {
  static char buf[80]; static int n = 0; uint32_t now = millis();
  pump(); rateTick(); pdbPoll();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; handleCmd(buf); } n = 0; }
    else if (n < (int)sizeof(buf) - 1) buf[n++] = c;
  }
  if (autoRateMs && now - lastAuto >= 1000 && fHb.n && now - fHb.last < 2500 && S.periodMs && S.periodMs != autoRateMs) { lastAuto = now; uint8_t r[2]; put16(r, autoRateMs); sendCmdBuf(OP_RATE, r, 2); }
  if (armed && now - lastPing >= 500) { lastPing = now; sendCmd(OP_PING, 0, 0, 0, 0, 0, 0, 0, 1); }
  if (jsonMs && now - lastJson >= jsonMs) { lastJson = now; printJson(); static uint32_t lp2 = 0; if (now - lp2 >= 250) { lp2 = now; printPdbJson(); } }
  if (streamMs && now - lastStream >= streamMs) { lastStream = now; printStatus(); }
  { static uint32_t lastErr = 0; static bool seen = false; if (!seen && ackNew) { seen = true; }
    if (ackNew && now - lastErr > 0) { ackNew = false; lastErr = now;
      Serial.printf("ACK op=0x%02X %s\n", ackOp, ackSt == ST_OK ? "ok" : ackSt == ST_BUSY ? "BUSY (USB has control)" : ackSt == ST_REJECTED ? "REJECTED (trip latched?)" : ackSt == ST_BAD_ARG ? "BAD_ARG" : "UNKNOWN_OP"); } }
}
