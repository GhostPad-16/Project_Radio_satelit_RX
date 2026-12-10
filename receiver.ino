#include <Arduino.h>
#include <ArduinoJson.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// RECEIVER FINAL - based on Test 14 | E220-400T22D | ESP32 RX
// Wiring: E220 TXD->GPIO16, RXD->GPIO17, M0->25, M1->26, AUX->27.
// Serial Monitor: 115200, New Line. UART E220: 9600 8N1.
#define LORA_RX 16
#define LORA_TX 17
#define M0 25
#define M1 26
#define AUX 27
HardwareSerial LoRa(2);

// Prefix every diagnostic line, including multiline printf, with '# '.
class DiagnosticPrint : public Print {
  bool atLineStart = true;
public:
  using Print::write;
  size_t write(uint8_t b) override {
    if (atLineStart) { Serial.print("# "); atLineStart = false; }
    size_t n = Serial.write(b);
    if (b == '\n') atLineStart = true;
    return n;
  }
  size_t write(const uint8_t *data, size_t size) override {
    size_t done = 0;
    while (done < size) {
      if (atLineStart) { Serial.print("# "); atLineStart = false; }
      size_t end = done;
      while (end < size && data[end] != '\n') ++end;
      bool newline = end < size;
      if (newline) ++end;
      size_t n = Serial.write(data + done, end - done);
      done += n;
      if (n == 0 || done != end) break;
      if (newline) atLineStart = true;
    }
    return done;
  }
  void finishLine() { if (!atLineStart) write((uint8_t)'\n'); }
};
DiagnosticPrint Diag;
bool debugMode = false; // Default: normal; DEBUG,ON enables verbose logs.

constexpr uint8_t N = 10;
constexpr uint32_t FRAME_TIMEOUT = 150;
constexpr uint32_t TX_INTERVAL = 1000;
uint8_t rxBuffer[256];
size_t rxLength = 0;
bool overflow = false, ready = false, active = false, exists = false;
uint32_t lastByteAt = 0, lastDebug = 0, startSeq = 0, started = 0, ended = 0;
uint32_t packetCount = 0, totalBytes = 0, validCount = 0, invalidCount = 0;
uint32_t crcOK = 0, crcFail = 0, formatErrors = 0, mismatch = 0;
uint32_t rssiOK = 0, rssiFail = 0, rssiSaturated = 0;
volatile uint32_t auxFalling = 0;
String input;

struct Session {
  bool observed[N] = {}, valid[N] = {};
  uint32_t frames = 0, good = 0, bad = 0, duplicates = 0, unknown = 0, outside = 0;
  uint32_t bytes = 0;
  int ambientMin = 0, ambientMax = 0;
  uint8_t ambientCount = 0;
  float ambientSum = 0, ambientAvg = 0;
  uint8_t signalCount = 0, saturated = 0;
  int signalMin = 0, signalMax = 0;
  float signalSum = 0;
  uint8_t snrCount = 0;
  float snrSum = 0, snrMin = 0, snrMax = 0;
  bool hasPrevious = false;
  uint32_t prevIndex = 0, prevTx = 0, prevRx = 0;
  uint32_t jitterCount = 0, jitterSkipped = 0, jitterMin = 0, jitterMax = 0;
  uint64_t jitterSum = 0;
};
Session s;

void IRAM_ATTR onAux() { auxFalling++; }

bool waitReady(uint32_t timeout = 3000) {
  uint32_t t = millis();
  while (digitalRead(AUX) == LOW) {
    if (millis() - t >= timeout) return false;
    delay(1);
  }
  delay(20);
  return true;
}
void clearUART() { while (LoRa.available()) LoRa.read(); }

bool readResponse(uint8_t response[4], uint32_t timeout = 1500) {
  size_t count = 0;
  uint32_t t = millis();
  while (count < 4 && millis() - t < timeout) {
    if (LoRa.available()) response[count++] = (uint8_t)LoRa.read();
    else delay(1);
  }
  if (debugMode || count != 4 || response[0] != 0xC1) {
    Diag.print("Response:");
    for (size_t i = 0; i < count; ++i) Diag.printf(" %02X", response[i]);
    Diag.println();
  }
  return count == 4;
}

bool readReg(uint8_t addr, uint8_t &v) {
  if (!waitReady()) return false;
  clearUART();
  const uint8_t cmd[] = {0xC1, addr, 0x01};
  LoRa.write(cmd, sizeof(cmd)); LoRa.flush();
  uint8_t r[4];
  if (!readResponse(r) || r[0] != 0xC1 || r[1] != addr || r[2] != 1) return false;
  v = r[3]; return true;
}

// Temporary configuration; preserve all other bits, verify after writing.
bool enableBit(uint8_t addr, uint8_t mask) {
  for (int attempt = 1; attempt <= 3; ++attempt) {
    uint8_t oldValue = 0, verified = 0;
    if (debugMode) { Diag.printf("Register 0x%02X, percobaan %d\n", addr, attempt); }
    if (readReg(addr, oldValue)) {
      const uint8_t wanted = oldValue | mask;
      bool ack = true;
      if (wanted != oldValue) {
        delay(100);
        if (!waitReady()) { delay(200); continue; }
        clearUART();
        const uint8_t cmd[] = {0xC2, addr, 0x01, wanted};
        LoRa.write(cmd, sizeof(cmd)); LoRa.flush();
        uint8_t r[4];
        ack = readResponse(r) && r[0] == 0xC1 && r[1] == addr && r[2] == 1 && r[3] == wanted;
        delay(200);
      }
      // A lost acknowledgement does not prove a write failed: read back.
      if (readReg(addr, verified) && verified == wanted) {
        if (debugMode) { Diag.printf("Register akhir: 0x%02X\n", verified); }
        if (!ack) Diag.println("INFO: ACK tidak lengkap, readback sesuai.");
        return true;
      }
    }
    delay(250);
  }
  return false;
}

bool configure() {
  pinMode(M0, OUTPUT); pinMode(M1, OUTPUT); pinMode(AUX, INPUT);
  digitalWrite(M0, HIGH); digitalWrite(M1, HIGH);
  LoRa.setRxBufferSize(1024);
  LoRa.begin(9600, SERIAL_8N1, LORA_RX, LORA_TX);
  delay(1500);
  if (!waitReady()) return false;
  if (debugMode) { Diag.println("Mode: CONFIGURATION"); }
  bool packet = enableBit(0x05, 0x80);
  bool ambient = enableBit(0x03, 0x20);
  Diag.printf("PACKET RSSI: %s\nAMBIENT RSSI: %s\n", packet ? "ON" : "FAIL", ambient ? "ON" : "FAIL");
  if (!packet || !ambient || !waitReady()) return false;
  digitalWrite(M0, LOW); digitalWrite(M1, LOW);
  delay(200);
  if (!waitReady()) return false;
  delay(500); clearUART();
  Diag.println("Mode: NORMAL");
  return true;
}

uint16_t crc16(const String &str) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < str.length(); ++i) {
    crc ^= (uint8_t)str[i];
    for (int b = 0; b < 8; ++b) crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
  }
  return crc;
}
String crcHex(uint16_t crc) { char b[5]; snprintf(b, sizeof(b), "%04X", (unsigned)crc); return String(b); }
bool checkCRC(const String &json, String &tx, String &rx, String &base) {
  tx = rx = base = "";
  const String marker = ",\"crc\":\"";
  int p = json.lastIndexOf(marker);
  if (p < 0 || !json.endsWith("\"}")) return false;
  int pos = p + marker.length();
  if (pos + 6 != (int)json.length()) return false;
  tx = json.substring(pos, pos + 4); tx.toUpperCase();
  for (size_t i = 0; i < tx.length(); ++i) {
    char c = tx[i]; if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return false;
  }
  base = json.substring(0, p) + "}"; rx = crcHex(crc16(base)); return tx == rx;
}
bool selfTest() {
  String tx, rx, base;
  String good = "{\"header\":\"K\",\"seq\":1,\"suhu\":29.0,\"lembab\":60.0,\"crc\":\"A196\"}";
  String bad = good; bad.replace("29.0", "29.5");
  bool a = crcHex(crc16("123456789")) == "4B37";
  bool b = checkCRC(good, tx, rx, base), c = !checkCRC(bad, tx, rx, base);
  Diag.printf("[SELF TEST CRC]\nUji standar: %s\nPaket valid: %s\nPaket rusak: %s\n", a?"LULUS":"GAGAL", b?"LULUS":"GAGAL", c?"LULUS":"GAGAL");
  return a && b && c;
}

bool parseUint(const String &v, uint32_t &out) {
  if (!v.length()) return false;
  out = 0;
  for (size_t i = 0; i < v.length(); ++i) {
    char c = v[i]; if (c < '0' || c > '9') return false;
    uint32_t d = c - '0'; if (out > (UINT32_MAX - d) / 10) return false;
    out = out * 10 + d;
  }
  return true;
}
bool parseFloatValue(const String &v, float &out) {
  if (!v.length()) return false;
  char *end; out = strtof(v.c_str(), &end);
  return end != v.c_str() && *end == '\0' && isfinite(out);
}
bool parseCSV(const String &line, uint32_t &seq, uint32_t &tick, float &temp, float &hum, String &json) {
  int p[4], prev = -1;
  for (int i = 0; i < 4; ++i) { p[i] = line.indexOf(',', prev + 1); if (p[i] < 0) return false; prev = p[i]; }
  if (!parseUint(line.substring(0,p[0]),seq) || !parseUint(line.substring(p[0]+1,p[1]),tick) ||
      !parseFloatValue(line.substring(p[1]+1,p[2]),temp) || !parseFloatValue(line.substring(p[2]+1,p[3]),hum)) return false;
  String msg = line.substring(p[3]+1); json = "";
  if (msg.length()<2 || !msg.startsWith("\"") || !msg.endsWith("\"")) return false;
  for (size_t i=1; i<msg.length()-1; ++i) {
    char c=msg[i];
    if (c=='"') { if (i+1>=msg.length()-1 || msg[i+1]!='"') return false; ++i; }
    json += c;
  }
  return true;
}

// This function is only called while TX is idle, before an active session.
bool readAmbient(int &dbm) {
  if (!waitReady()) return false;
  clearUART();
  const uint8_t cmd[]={0xC0,0xC1,0xC2,0xC3,0x00,0x01};
  LoRa.write(cmd,sizeof(cmd)); LoRa.flush();
  uint8_t r[4];
  if (!readResponse(r) || r[0]!=0xC1 || r[1]!=0 || r[2]!=1 || r[3]==0) return false;
  dbm=(int)r[3]-256; return true;
}
bool measureAmbient() {
  Diag.println("[AMBIENT RSSI] TX HARUS STANDBY");
  for (uint8_t i=0;i<N;++i) {
    int dbm;
    if (debugMode) { Diag.printf("Sampel %u/%u\n", (unsigned)(i+1), (unsigned)N); }
    if (!readAmbient(dbm)) { Diag.println("ERROR: Ambient RSSI gagal. Sesi dibatalkan. Ulangi START saat TX standby."); return false; }
    if (!s.ambientCount) s.ambientMin=s.ambientMax=dbm;
    if (dbm<s.ambientMin) s.ambientMin=dbm;
    if (dbm>s.ambientMax) s.ambientMax=dbm;
    s.ambientSum+=dbm; ++s.ambientCount;
    if (debugMode) { Diag.printf("Ambient RSSI: %d dBm\n", dbm); }
    if (i+1<N) delay(1000);
  }
  s.ambientAvg=s.ambientSum/s.ambientCount;
  Diag.printf("Ambient RSSI: %u/%u sampel | min: %d | max: %d | avg: %.2f dBm\n",(unsigned)s.ambientCount,(unsigned)N,s.ambientMin,s.ambientMax,s.ambientAvg);
  return true;
}

float goodput() { return s.bytes*8.0f/(N*TX_INTERVAL/1000.0f); }
float pdr() { return 100.0f*s.good/N; }
float avgJitter() { return s.jitterCount ? (double)s.jitterSum/s.jitterCount : NAN; }

void updateJitter(uint32_t idx,uint32_t tx,uint32_t rx) {
  if (debugMode) { Diag.println("[JITTER]"); Diag.printf("Timestamp TX: %lu ms | RX: %lu ms\n",(unsigned long)tx,(unsigned long)rx); }
  if (!s.hasPrevious) {
    s.hasPrevious=true; s.prevIndex=idx; s.prevTx=tx; s.prevRx=rx;
    if (debugMode) Diag.println("Jitter: NA (paket pertama)"); return;
  }
  if (idx<=s.prevIndex) { ++s.jitterSkipped; Diag.println("Jitter: NA (tidak berurutan)"); return; }
  uint32_t dt=tx-s.prevTx, dr=rx-s.prevRx;
  bool consecutive=idx==s.prevIndex+1;
  s.prevIndex=idx; s.prevTx=tx; s.prevRx=rx;
  if (!consecutive || dt==0 || dt>0x7FFFFFFFUL || dr>0x7FFFFFFFUL) {
    ++s.jitterSkipped; Diag.println("Jitter: NA (interval tidak sesuai)"); return;
  }
  uint32_t j=dr>=dt?dr-dt:dt-dr;
  if (!s.jitterCount) s.jitterMin=s.jitterMax=j;
  if (j<s.jitterMin) s.jitterMin=j;
  if (j>s.jitterMax) s.jitterMax=j;
  s.jitterSum+=j; ++s.jitterCount;
  if (debugMode) { Diag.printf("Delta TX: %lu ms | Delta RX: %lu ms | Jitter: %lu ms | Avg: %.2f ms\n",(unsigned long)dt,(unsigned long)dr,(unsigned long)j,avgJitter()); }
}

bool recordSession(bool identified, uint32_t seq, bool valid, size_t bytes, uint32_t tx, uint32_t rx, uint8_t rawRSSI) {
  if (!active) return false;
  ++s.frames; if (!valid) ++s.bad;
  if (!identified) { ++s.unknown; return false; }
  uint32_t idx=seq-startSeq;
  if (idx>=N) { ++s.outside; Diag.println("INFO: Sequence di luar sesi."); return false; }
  if (s.observed[idx]) ++s.duplicates;
  s.observed[idx]=true;
  if (!valid || s.valid[idx]) return false;
  s.valid[idx]=true; ++s.good; s.bytes+=bytes;
  if (rawRSSI==0) ++s.saturated;
  else {
    int signal=(int)rawRSSI-256;
    if (!s.signalCount) s.signalMin=s.signalMax=signal;
    if (signal<s.signalMin) s.signalMin=signal;
    if (signal>s.signalMax) s.signalMax=signal;
    s.signalSum+=signal; ++s.signalCount;
    if (s.ambientCount==N) {
      float snr=signal-s.ambientAvg;
      if (!s.snrCount) s.snrMin=s.snrMax=snr;
      if (snr<s.snrMin) s.snrMin=snr;
      if (snr>s.snrMax) s.snrMax=snr;
      s.snrSum+=snr; ++s.snrCount;
      if (debugMode) { Diag.printf("Estimasi SNR sesi: %.2f dB\n",snr); }
    }
  }
  updateJitter(idx,tx,rx);
  if (debugMode) { Diag.printf("[STATISTIK SESI]\nProgress: %lu/%u | Payload: %lu byte | PDR: %.2f %% | PLR: %.2f %% | Throughput: %.2f bps\n",(unsigned long)s.good,(unsigned)N,(unsigned long)s.bytes,pdr(),100-pdr(),goodput()); }
  return true;
}


// The incoming CSV already contains the first 5 fields and correctly escaped JSON.
// Output only unique, validated packets inside the active session.
void printMetric(float v) {
  if (isfinite(v)) Serial.print(v, 2); else Serial.print("NA");
}
void emitCSV(const String &line, uint8_t rawRSSI) {
  Diag.finishLine();
  Serial.print(line);
  Serial.print(',');
  if (rawRSSI == 0) Serial.print("NA"); else Serial.print((int)rawRSSI - 256);
  Serial.print(',');
  printMetric(s.ambientCount == N ? s.ambientAvg : NAN);
  Serial.print(',');
  printMetric(rawRSSI != 0 && s.ambientCount == N ? ((int)rawRSSI - 256) - s.ambientAvg : NAN);
  Serial.print(','); printMetric(pdr());
  Serial.print(','); printMetric(100.0f - pdr());
  Serial.print(','); printMetric(goodput());
  Serial.print(','); printMetric(avgJitter());
  Serial.println();
}

// Keep forensic information for invalid frames even when DEBUG is OFF.
void dumpRawFrame() {
  Diag.printf("RX PACKET %lu | Jumlah byte: %u\n",(unsigned long)packetCount,(unsigned)rxLength);
  Diag.print("[RAW DATA] ");
  for (size_t i=0;i<rxLength;++i) {
    uint8_t b=rxBuffer[i];
    if (b>=32 && b<=126) Diag.write(b); else Diag.printf("<%02X>",(unsigned)b);
  }
  Diag.println();
}
void formatError(const char *reason) {
  ++formatErrors; ++invalidCount; Diag.println(reason);
  dumpRawFrame();
  recordSession(false,0,false,0,0,0,0);
}
void processPacket(uint32_t rxTick) {
  ++packetCount;
  if (debugMode) Diag.printf("\n================================\nRX PACKET %lu | Jumlah byte: %u\n",(unsigned long)packetCount,(unsigned)rxLength);
  if (overflow || rxLength<4 || rxBuffer[rxLength-3]!=0x0D || rxBuffer[rxLength-2]!=0x0A) {
    ++rssiFail; formatError("ERROR: Struktur CR LF RSSI/buffer invalid"); return;
  }
  uint8_t rawRSSI=rxBuffer[rxLength-1];
  if (rawRSSI==0) ++rssiSaturated; else ++rssiOK;
  size_t bytes=rxLength-3;
  String line; line.reserve(bytes);
  for (size_t i=0;i<bytes;++i) {
    if (rxBuffer[i]<32 || rxBuffer[i]>126) { formatError("ERROR: Karakter payload invalid"); return; }
    line+=(char)rxBuffer[i];
  }
  if (debugMode) { Diag.println("[RAW DATA]"); Diag.println(line); }
  uint32_t seq,tick; float temp,hum; String json;
  if (!parseCSV(line,seq,tick,temp,hum,json)) { formatError("ERROR: Format CSV tidak valid"); return; }
  if (debugMode) Diag.printf("[CSV]\nSequence: %lu | Timestamp TX: %lu ms | Suhu: %.1f C | Kelembapan: %.1f %%\n",(unsigned long)seq,(unsigned long)tick,temp,hum);
  JsonDocument doc;
  if (deserializeJson(doc,json) || !doc["header"].is<const char*>() || !doc["seq"].is<uint32_t>() ||
      !doc["suhu"].is<float>() || !doc["lembab"].is<float>() || !doc["tag"].is<const char*>() || !doc["crc"].is<const char*>()) {
    formatError("ERROR: JSON tidak valid/field tidak lengkap"); return;
  }
  const char *header=doc["header"], *tag=doc["tag"];
  uint32_t js=doc["seq"]; float jt=doc["suhu"], jh=doc["lembab"];
  bool h=strcmp(header,"K")==0, q=seq==js, t=fabsf(temp-jt)<0.01f, m=fabsf(hum-jh)<0.01f;
  bool dataValid=h&&q&&t&&m; if (!dataValid) ++mismatch;
  if (debugMode) Diag.printf("[JSON]\nHeader: %s | Sequence: %lu | Suhu: %.1f C | Kelembapan: %.1f %% | Tag: %s\n",header,(unsigned long)js,jt,jh,tag);
  if (debugMode) Diag.printf("[VALIDASI DATA]\nHeader: %s | Sequence: %s | Suhu: %s | Kelembapan: %s\n",h?"SESUAI":"SALAH",q?"SESUAI":"SALAH",t?"SESUAI":"SALAH",m?"SESUAI":"SALAH");
  String txCRC,rxCRC,base; bool crc=checkCRC(json,txCRC,rxCRC,base);
  if (crc) ++crcOK; else ++crcFail;
  if (debugMode) Diag.printf("[CRC-16/MODBUS]\nCRC TX: %s | CRC RX: %s | Status: %s\n",txCRC.c_str(),rxCRC.c_str(),crc?"VALID":"INVALID");
  if (debugMode) Diag.printf("[RSSI]\nHEX: 0x%02X | DEC: %u\n",(unsigned)rawRSSI,(unsigned)rawRSSI);
  if (debugMode) {
    if (rawRSSI==0) Diag.println("Packet RSSI: NA (byte 0x00; indikasi saturasi; estimasi SNR NA)");
    else Diag.printf("Packet RSSI: %d dBm\n",(int)rawRSSI-256);
    if (active && s.ambientCount==N) Diag.printf("Ambient RSSI baseline: %.2f dBm\n",s.ambientAvg);
    else Diag.println("Ambient RSSI baseline: NA");
  }
  bool valid=dataValid&&crc;
  if (valid) ++validCount; else ++invalidCount;
  if (debugMode) Diag.printf("STATUS PAKET: %s\n",valid?"VALID":"INVALID");
  if (!valid) {
    Diag.printf("ERROR: Seq %lu | Header: %s | Seq: %s | Suhu: %s | Lembap: %s | CRC TX/RX: %s/%s\n",
      (unsigned long)seq,h?"OK":"FAIL",q?"OK":"FAIL",t?"OK":"FAIL",m?"OK":"FAIL",txCRC.c_str(),rxCRC.c_str());
    dumpRawFrame();
  }
  bool emit = recordSession(h&&q,seq,valid,bytes,tick,rxTick,rawRSSI);
  if (!debugMode) {
    Diag.printf("RX | Seq: %lu | Suhu: %.1f C | Lembap: %.1f %% | Tag: %s | CRC: %s | RSSI: ",
      (unsigned long)seq,temp,hum,tag,crc?"VALID":"INVALID");
    if (rawRSSI) Diag.printf("%d dBm",(int)rawRSSI-256); else Diag.print("NA (0x00)");
    Diag.print(" | SNR est: ");
    if (rawRSSI && active && s.ambientCount==N) Diag.printf("%.2f dB",(int)rawRSSI-256-s.ambientAvg); else Diag.print("NA");
    Diag.printf(" | %s",valid?"VALID":"INVALID");
    if (active) {
      Diag.printf(" | Progress: %lu/%u | Jitter avg: ",(unsigned long)s.good,(unsigned)N);
      if (s.jitterCount) Diag.printf("%.2f ms",avgJitter()); else Diag.print("NA");
    }
    Diag.println();
  }
  if (emit) emitCSV(line,rawRSSI);
}

void summary(bool finalResult) {
  if (!exists) { Diag.println("Belum ada sesi pengujian."); return; }
  uint32_t observed=0, invalidOnly=0;
  for (int i=0;i<N;++i) { if (s.observed[i]) ++observed; if (s.observed[i]&&!s.valid[i]) ++invalidOnly; }
  float nominal=N*TX_INTERVAL/1000.0f, elapsed=((active?millis():ended)-started)/1000.0f;
  Diag.printf("\n================================\n%s\n================================\n",finalResult?"HASIL AKHIR PENGUJIAN":"STATISTIK SEMENTARA");
  Diag.printf("[INFORMASI SESI]\nSequence awal: %lu\nSequence akhir: %lu\nPaket diharapkan: %u\nFrame diterima: %lu\nSequence teramati: %lu\nPaket valid unik: %lu\nSequence rusak saja: %lu\nFrame invalid: %lu\nFrame tak dikenal: %lu\nPaket duplikat: %lu\nDi luar sesi: %lu\nSeq tidak teramati: %lu\nPaket belum valid: %lu\n",(unsigned long)startSeq,(unsigned long)(startSeq+N-1),(unsigned)N,(unsigned long)s.frames,(unsigned long)observed,(unsigned long)s.good,(unsigned long)invalidOnly,(unsigned long)s.bad,(unsigned long)s.unknown,(unsigned long)s.duplicates,(unsigned long)s.outside,(unsigned long)(N-observed),(unsigned long)(N-s.good));
  Diag.printf("[PDR DAN PLR]\nPDR: %.2f %%\nPLR: %.2f %%\nSequence belum valid:",pdr(),100-pdr());
  if (s.good==N) Diag.print(" TIDAK ADA");
  else for(int i=0;i<N;++i) if(!s.valid[i]) Diag.printf(" %lu",(unsigned long)(startSeq+i));
  Diag.println();
  Diag.printf("[THROUGHPUT]\nPayload valid: %lu byte\nTotal bit valid: %lu bit\nRata-rata payload: %.2f byte/paket\nDurasi nominal: %.3f detik\nDurasi START-END (setelah ambient): %.3f detik\nThroughput nominal: %.2f bps\nThroughput nominal: %.3f kbps\nThroughput START-END: %.2f bps\n",(unsigned long)s.bytes,(unsigned long)(s.bytes*8UL),s.good?(float)s.bytes/s.good:0.0f,nominal,elapsed,goodput(),goodput()/1000,elapsed>0?s.bytes*8.0f/elapsed:0.0f);
  Diag.printf("[JITTER]\nJumlah sampel: %lu\nInterval dilewati: %lu\n",(unsigned long)s.jitterCount,(unsigned long)s.jitterSkipped);
  if (s.jitterCount) Diag.printf("Total jitter: %.0f ms\nJitter minimum: %lu ms\nJitter maksimum: %lu ms\nJitter rata-rata: %.2f ms\n",(double)s.jitterSum,(unsigned long)s.jitterMin,(unsigned long)s.jitterMax,avgJitter());
  else Diag.println("Total/min/max/rata-rata jitter: NA");
  Diag.printf("[AMBIENT RSSI]\nSampel valid: %u/%u\nMinimum: %d dBm\nMaksimum: %d dBm\nRata-rata: %.2f dBm\n",(unsigned)s.ambientCount,(unsigned)N,s.ambientMin,s.ambientMax,s.ambientAvg);
  Diag.printf("[PACKET RSSI - PAKET VALID UNIK]\nSampel non-saturasi: %u\nIndikasi saturasi: %u\n",(unsigned)s.signalCount,(unsigned)s.saturated);
  if (s.signalCount) Diag.printf("Minimum: %d dBm\nMaksimum: %d dBm\nRata-rata: %.2f dBm\n",s.signalMin,s.signalMax,s.signalSum/s.signalCount);
  else Diag.println("Minimum/maksimum/rata-rata: NA");
  Diag.printf("[ESTIMASI SNR]\nJumlah sampel: %u\n",(unsigned)s.snrCount);
  if (s.snrCount) Diag.printf("Minimum: %.2f dB\nMaksimum: %.2f dB\nRata-rata: %.2f dB\n",s.snrMin,s.snrMax,s.snrSum/s.snrCount);
  else Diag.println("Minimum/maksimum/rata-rata: NA");
  Diag.println("================================");
}

void command(String cmd) {
  cmd.trim(); cmd.toUpperCase(); if (!cmd.length()) return;
  if (cmd=="DEBUG,ON" || cmd=="DEBUG,OFF") {
    debugMode=(cmd=="DEBUG,ON");
    lastDebug=millis();
    Diag.printf("DEBUG: %s\n",debugMode?"ON":"OFF");
    return;
  }
  if (cmd.startsWith("START,")) {
    if (active) { Diag.println("Akhiri sesi sebelumnya dengan END."); return; }
    uint32_t seq; String arg=cmd.substring(6); arg.trim();
    if (!parseUint(arg,seq) || seq>UINT32_MAX-(N-1)) { Diag.println("Sequence tidak valid."); return; }
    if (rxLength || LoRa.available() || digitalRead(AUX)==LOW) { Diag.println("UART/AUX sibuk. Ulangi START saat TX standby."); return; }
    s=Session{}; exists=false; startSeq=seq;
    if (!measureAmbient()) return;
    started=millis(); ended=0; lastDebug=started; exists=true; active=true;
    Diag.printf("SESSION_START,%lu,%u,%.2f\n",(unsigned long)startSeq,(unsigned)N,s.ambientAvg);
    Diag.printf("SESI PENGUJIAN DIMULAI\nSequence awal: %lu\nSequence akhir: %lu\nTarget paket: %u\nSTATUS: SIAP MENERIMA DATA\n",(unsigned long)startSeq,(unsigned long)(startSeq+N-1),(unsigned)N);
  } else if (cmd=="END") {
    if (!active) { Diag.println("Tidak ada sesi aktif."); return; }
    if (rxLength || LoRa.available() || digitalRead(AUX)==LOW) { Diag.println("Penerimaan belum selesai. Ulangi END."); return; }
    ended=millis(); active=false; summary(true);
    // Machine-readable final session summary, including losses at end of session.
    Diag.printf("SESSION_END,%lu,%u,%lu,%lu,%lu,%lu,%.2f,%.2f,%.2f\n",(unsigned long)startSeq,(unsigned)N,(unsigned long)s.good,(unsigned long)s.frames,(unsigned long)s.bad,(unsigned long)s.saturated,pdr(),100-pdr(),goodput());
    Diag.println("SESI PENGUJIAN SELESAI.");
  } else if (cmd=="STATUS") summary(!active);
  else Diag.println("Perintah: START,sequence / STATUS / END / DEBUG,ON / DEBUG,OFF");
}
void handleSerial() {
  while (Serial.available()) {
    char c=Serial.read(); if(c=='\r') continue;
    if(c=='\n') { command(input); input=""; }
    else if(input.length()<64) input+=c;
  }
}

void setup() {
  Serial.begin(115200); delay(500);
  Diag.println("================================\nLORA RECEIVER FINAL - KELOMPOK 3\nE220-400T22D | ESP32\n================================");
  if (!selfTest()) { Diag.println("Ready: NO (CRC)"); return; }
  ready=configure(); if(!ready) { Diag.println("Ready: NO (konfigurasi E220)"); return; }
  attachInterrupt(digitalPinToInterrupt(AUX),onAux,FALLING);
  Diag.println("CSV_HEADER,seq_num,tick_ms,temp,hum,message,rssi_dBm,ambient_rssi_dBm,snr_est_dB,pdr_percent,plr_percent,throughput_bps,jitter_ms");
  Diag.println("Receiver siap.\nReady: YES\nSession: STANDBY\nDEBUG: OFF\nSTART,sequence / STATUS / END / DEBUG,ON / DEBUG,OFF");
}
void loop() {
  if (!ready) { delay(100); return; }
  // Timestamp saat byte terakhir dibaca dari UART, bukan waktu parsing.
  while (LoRa.available()) {
    int v=LoRa.read(); if(v<0) break;
    ++totalBytes; lastByteAt=millis();
    if(rxLength<sizeof(rxBuffer)) rxBuffer[rxLength++]=(uint8_t)v; else overflow=true;
  }
  if(rxLength && millis()-lastByteAt>=FRAME_TIMEOUT) {
    processPacket(lastByteAt); rxLength=0; overflow=false;
  }
  handleSerial();
  if(debugMode && millis()-lastDebug>=2000) {
    lastDebug=millis();
    Diag.printf("DEBUG RX | Packets: %lu | Valid: %lu | Invalid: %lu | CRC OK: %lu | CRC FAIL: %lu | RSSI OK: %lu | RSSI FAIL: %lu | RSSI 0x00: %lu | Format Error: %lu | Data Mismatch: %lu | Bytes: %lu | AUX Falling: %lu | Session Valid: %lu/%u | Ready: YES\n",(unsigned long)packetCount,(unsigned long)validCount,(unsigned long)invalidCount,(unsigned long)crcOK,(unsigned long)crcFail,(unsigned long)rssiOK,(unsigned long)rssiFail,(unsigned long)rssiSaturated,(unsigned long)formatErrors,(unsigned long)mismatch,(unsigned long)totalBytes,(unsigned long)auxFalling,(unsigned long)s.good,(unsigned)N);
  }
}