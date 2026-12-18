#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <SoftwareSerial.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

// ============================================================================
// KONFIGURASI PORT & PARAMETER KOMUNIKASI (WEMOS D1 / ESP8266)
// ============================================================================
// Jalur 1: Inverter Voltronic (Modbus RTU Slave) -> Hardware Serial (UART0)
// Di Wemos D1: TX = GPIO1 (D1), RX = GPIO3 (D3) -> swap ke secondary uart RX = D7, TX = D8
// Catatan: Lepaskan kabel ke modul RS485 Inverter saat upload sketch lewat USB!
constexpr uint8_t VOLTRONIC_SLAVE_ID = 0x01;
constexpr uint32_t VOLTRONIC_BAUD = 9600;
constexpr auto VOLTRONIC_SERIAL_CFG = SERIAL_8N1;

// Jalur 2: BMS ZTE R321 (Modbus RTU Master) -> SoftwareSerial
// Di Wemos D1: RX = D5 (GPIO14), TX = D6 (GPIO12)
constexpr uint8_t ZTE_SW_RX_PIN = D5;  // GPIO14
constexpr uint8_t ZTE_SW_TX_PIN = D6;  // GPIO12
constexpr uint32_t ZTE_BAUD = 9600;
constexpr auto ZTE_SERIAL_CFG = SWSERIAL_8E1;

// Konfigurasi WiFi Access Point (AP) & Web Server
constexpr const char* WIFI_AP_SSID = "ZTE-Voltronic-Bridge";
constexpr const char* WIFI_AP_PASS = "12345678";  // Minimal 8 karakter (atau "" untuk open AP)
constexpr uint16_t HTTP_SERVER_PORT = 80;

// Rentang ID baterai ZTE yang dipindai (maks 5 baterai)
constexpr uint8_t ZTE_SCAN_START_ID = 0x01;
constexpr uint8_t ZTE_MAX_BATTERIES = 5;

// Kapasitas nominal default jika register kapasitas ZTE tidak terbaca
constexpr double NOMINAL_PACK_AH = 100.0;

// Jumlah sampel moving average arus (0.1A)
constexpr size_t CURRENT_MA_WINDOW = 4;

// Jeda singkat agar modul TTL-to-RS485 autoflow aman berpindah arah TX/RX
constexpr uint16_t AUTOFLOW_TURNAROUND_MS = 5;

// Interval minimum antar-polling otomatis ke BMS ZTE agar web UI tetap segar
// saat inverter sedang tidak mengirim request terus-menerus
constexpr uint32_t IDLE_WEB_POLL_MS = 2500;

SoftwareSerial zteSerial(ZTE_SW_RX_PIN, ZTE_SW_TX_PIN);
ESP8266WebServer webServer(HTTP_SERVER_PORT);

// ============================================================================
// STRUKTUR DATA BATERAI & REGISTER VOLTRONIC
// ============================================================================
struct SingleBatteryData {
  uint8_t id = 0;
  bool ok_rt = false;
  bool ok_alm = false;

  uint16_t vbat_001v = 0;      // rt[0] (0.01V)
  int16_t temp_main_01c = 0;   // rt[2] (0.1C)
  int16_t ibat_001a = 0;       // rt[3] (0.01A, signed: +charge / -discharge)
  uint16_t cells_001v[15]{};   // rt[4..18] (0.01V)
  int16_t temps_ext_01c[4]{};  // rt[19..22] (0.1C)
  uint16_t soc = 0;            // rt[24] (%)

  uint16_t vlow_prot_state = 0;      // 0x0061 (0 atau 1)
  uint16_t cell_dsg_volt_state = 0;  // 0x0063 (0 atau 1)
  uint16_t alarm_or_bits = 0;        // Akumulasi bit alarm (OR)

  double cap_ah = NOMINAL_PACK_AH;
  uint16_t chg_v_01v = 0;  // 0x0070 (0.1V)
  uint16_t dsg_v_01v = 0;  // 0x0071 (0.1V)
  uint16_t chg_i_01a = 0;  // 0x0072 (0.1A)
  uint16_t dsg_i_01a = 0;  // 0x0073 (0.1A)
};

constexpr uint16_t MAX_VOLTRONIC_REGS = 128;

struct VoltronicRegMap {
  uint16_t w[MAX_VOLTRONIC_REGS]{};

  uint16_t get(uint16_t addr) const {
    return (addr < MAX_VOLTRONIC_REGS) ? w[addr] : 0x0000;
  }

  void set(uint16_t addr, uint16_t val) {
    if (addr < MAX_VOLTRONIC_REGS) {
      w[addr] = val;
    }
  }

  void set_u32(uint16_t hi_addr, uint16_t lo_addr, uint32_t val) {
    set(hi_addr, static_cast<uint16_t>((val >> 16) & 0xFFFF));
    set(lo_addr, static_cast<uint16_t>(val & 0xFFFF));
  }
};

struct CurrentMovingAverage {
  std::deque<double> chg_hist_01a;
  std::deque<double> dsg_hist_01a;

  void reset() {
    chg_hist_01a.clear();
    dsg_hist_01a.clear();
  }

  static double push_and_avg(std::deque<double>& hist, double val, size_t window) {
    size_t win = std::max<size_t>(1, window);
    hist.push_back(val);
    while (hist.size() > win) {
      hist.pop_front();
    }
    double sum = 0.0;
    for (double v : hist) sum += v;
    return sum / static_cast<double>(hist.size());
  }

  void apply(VoltronicRegMap& regs, size_t window = CURRENT_MA_WINDOW) {
    double raw_chg = static_cast<double>(regs.get(0x0030));
    double raw_dsg = static_cast<double>(regs.get(0x0031));

    double avg_chg = push_and_avg(chg_hist_01a, raw_chg, window);
    double avg_dsg = push_and_avg(dsg_hist_01a, raw_dsg, window);

    uint16_t chg_01a = static_cast<uint16_t>(std::min(std::round(avg_chg), 65535.0));
    uint16_t dsg_01a = static_cast<uint16_t>(std::min(std::round(avg_dsg), 65535.0));

    regs.set(0x0030, chg_01a);
    regs.set(0x0031, dsg_01a);

    uint16_t soc = regs.get(0x0033);
    uint16_t status_bits = 0;
    if (chg_01a == 0 || soc < 100) status_bits |= (1u << 7);
    if (dsg_01a == 0 || soc > 0) status_bits |= (1u << 6);
    if (soc <= 9) status_bits |= (1u << 5);
    else if (soc <= 14) status_bits |= (1u << 4);
    regs.set(0x0074, status_bits);
  }
};

std::vector<uint8_t> g_online_ids;
std::vector<SingleBatteryData> g_latest_batteries;
VoltronicRegMap g_merged_regs;
CurrentMovingAverage g_current_ma;
bool g_web_ready = false;
bool g_rescan_requested = false;
uint32_t g_last_poll_ms = 0;
uint32_t g_inverter_req_count = 0;
uint32_t g_scan_count = 0;

// ============================================================================
// UTILITAS CRC-16 & ENCODING/DECODING
// ============================================================================
uint16_t calc_crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]);
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void append_crc(std::vector<uint8_t>& frame) {
  uint16_t crc = calc_crc16(frame.data(), frame.size());
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
}

bool verify_crc(const std::vector<uint8_t>& frame) {
  if (frame.size() < 4) return false;
  uint16_t expected = calc_crc16(frame.data(), frame.size() - 2);
  uint16_t actual = static_cast<uint16_t>(frame[frame.size() - 2]) | (static_cast<uint16_t>(frame[frame.size() - 1]) << 8);
  return expected == actual;
}

uint16_t read_u16_be(const uint8_t* p) {
  return (static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]);
}

void push_u16_be(std::vector<uint8_t>& out, uint16_t v) {
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>(v & 0xFF));
}

uint16_t zte_crate_to_voltronic_01a(double raw_crate, double crate_scale, double capacity_ah) {
  if (capacity_ah <= 0.0 || crate_scale <= 0.0) {
    return 0;
  }
  double c_rate = raw_crate * crate_scale;
  double current_a = c_rate * capacity_ah;
  double scaled_01a = std::round(current_a * 10.0);
  if (scaled_01a <= 0.0) return 0;
  return static_cast<uint16_t>(std::min(scaled_01a, 65535.0));
}

bool is_zte_cell_low_active(const std::vector<uint8_t>& alarm_bytes) {
  auto check_range = [&](uint16_t start_addr, uint16_t end_addr) -> bool {
    for (uint16_t addr = start_addr; addr <= end_addr; ++addr) {
      size_t bit_idx = static_cast<size_t>(addr - 0x0668);
      size_t byte_idx = bit_idx / 8;
      uint8_t bit_mask = static_cast<uint8_t>(1u << (bit_idx % 8));
      if (byte_idx < alarm_bytes.size() && (alarm_bytes[byte_idx] & bit_mask) != 0) {
        return true;
      }
    }
    return false;
  };

  return check_range(0x0699, 0x06A0) || check_range(0x06B0, 0x06B6);
}

// ============================================================================
// HELPER SERIAL AUTOFLOW (HARDWARE SERIAL & SOFTWARESERIAL)
// ============================================================================
void flush_rx_stream(Stream& s) {
  while (s.available() > 0) {
    s.read();
    yield();
  }
}

void write_autoflow_stream(Stream& s, const std::vector<uint8_t>& data) {
  s.write(data.data(), data.size());
  s.flush();
  if (AUTOFLOW_TURNAROUND_MS > 0) {
    delay(AUTOFLOW_TURNAROUND_MS);
  }
  yield();
}

bool read_exact_stream(Stream& s, size_t expected_len, uint32_t first_byte_timeout_ms,
                       uint32_t inter_byte_timeout_ms, std::vector<uint8_t>& out) {
  out.clear();
  out.reserve(expected_len);

  uint32_t start_wait = millis();
  while (s.available() == 0) {
    webServer.handleClient();
    yield();
    if ((millis() - start_wait) >= first_byte_timeout_ms) {
      return false;
    }
  }

  uint32_t last_byte_time = millis();
  while (out.size() < expected_len) {
    if (s.available() > 0) {
      out.push_back(static_cast<uint8_t>(s.read()));
      last_byte_time = millis();
    } else {
      webServer.handleClient();
      yield();
      if ((millis() - last_byte_time) >= inter_byte_timeout_ms) {
        return false;
      }
    }
  }
  return true;
}

// ============================================================================
// CLIENT BMS ZTE R321 (MASTER KE BMS VIA SOFTWARESERIAL)
// ============================================================================
bool zte_read_fc03(uint8_t slave_id, uint16_t start_reg, uint16_t count,
                   std::vector<uint16_t>& out_regs, uint32_t first_timeout_ms = 160) {
  std::vector<uint8_t> req;
  req.reserve(8);
  req.push_back(slave_id);
  req.push_back(0x03);
  push_u16_be(req, start_reg);
  push_u16_be(req, count);
  append_crc(req);

  flush_rx_stream(zteSerial);
  write_autoflow_stream(zteSerial, req);

  std::vector<uint8_t> resp;
  if (!read_exact_stream(zteSerial, 3, first_timeout_ms, 25, resp)) return false;

  if (resp[1] == (0x03 | 0x80)) {
    std::vector<uint8_t> exc_tail;
    read_exact_stream(zteSerial, 2, 60, 20, exc_tail);
    return false;
  }

  if (resp[0] != slave_id || resp[1] != 0x03) return false;
  uint8_t byte_cnt = resp[2];
  if (byte_cnt != count * 2) return false;

  std::vector<uint8_t> tail;
  if (!read_exact_stream(zteSerial, static_cast<size_t>(byte_cnt) + 2, 100, 25, tail)) {
    return false;
  }
  resp.insert(resp.end(), tail.begin(), tail.end());
  if (!verify_crc(resp)) return false;

  out_regs.clear();
  out_regs.reserve(count);
  for (uint16_t i = 0; i < count; ++i) {
    out_regs.push_back(read_u16_be(&resp[3 + i * 2]));
  }
  return true;
}

bool zte_read_fc04(uint8_t slave_id, uint16_t start_reg, uint16_t count,
                   std::vector<uint16_t>& out_regs, uint32_t first_timeout_ms = 160) {
  std::vector<uint8_t> req;
  req.reserve(8);
  req.push_back(slave_id);
  req.push_back(0x04);
  push_u16_be(req, start_reg);
  push_u16_be(req, count);
  append_crc(req);

  flush_rx_stream(zteSerial);
  write_autoflow_stream(zteSerial, req);

  std::vector<uint8_t> resp;
  if (!read_exact_stream(zteSerial, 3, first_timeout_ms, 25, resp)) return false;

  if (resp[1] == (0x04 | 0x80)) {
    std::vector<uint8_t> exc_tail;
    read_exact_stream(zteSerial, 2, 60, 20, exc_tail);
    return false;
  }

  if (resp[0] != slave_id || resp[1] != 0x04) return false;
  uint8_t byte_cnt = resp[2];
  if (byte_cnt != count * 2) return false;

  std::vector<uint8_t> tail;
  if (!read_exact_stream(zteSerial, static_cast<size_t>(byte_cnt) + 2, 100, 25, tail)) {
    return false;
  }
  resp.insert(resp.end(), tail.begin(), tail.end());
  if (!verify_crc(resp)) return false;

  out_regs.clear();
  out_regs.reserve(count);
  for (uint16_t i = 0; i < count; ++i) {
    out_regs.push_back(read_u16_be(&resp[3 + i * 2]));
  }
  return true;
}

bool zte_read_fc02(uint8_t slave_id, uint16_t start_addr, uint16_t bit_count,
                   std::vector<uint8_t>& out_bytes, uint32_t first_timeout_ms = 160) {
  std::vector<uint8_t> req;
  req.reserve(8);
  req.push_back(slave_id);
  req.push_back(0x02);
  push_u16_be(req, start_addr);
  push_u16_be(req, bit_count);
  append_crc(req);

  flush_rx_stream(zteSerial);
  write_autoflow_stream(zteSerial, req);

  std::vector<uint8_t> resp;
  if (!read_exact_stream(zteSerial, 3, first_timeout_ms, 25, resp)) {
    return false;
  }

  if (resp[1] == (0x02 | 0x80)) {
    std::vector<uint8_t> exc_tail;
    read_exact_stream(zteSerial, 2, 60, 20, exc_tail);
    return false;
  }

  if (resp[0] != slave_id || resp[1] != 0x02) return false;
  uint8_t byte_cnt = resp[2];

  std::vector<uint8_t> tail;
  if (!read_exact_stream(zteSerial, static_cast<size_t>(byte_cnt) + 2, 100, 25, tail)) {
    return false;
  }
  resp.insert(resp.end(), tail.begin(), tail.end());
  if (!verify_crc(resp)) return false;

  out_bytes.assign(resp.begin() + 3, resp.begin() + 3 + byte_cnt);
  return true;
}

// ============================================================================
// 1. SCAN ID BATERAI ONLINE (MAKS 10 BATERAI, BISA DI-RESCAN DARI WEB)
// ============================================================================
std::vector<uint8_t> scan_online_zte_batteries() {
  std::vector<uint8_t> found_ids;
  uint8_t end_id = static_cast<uint8_t>(ZTE_SCAN_START_ID + ZTE_MAX_BATTERIES - 1);

  for (uint8_t id = ZTE_SCAN_START_ID; id <= end_id; ++id) {
    if (found_ids.size() >= ZTE_MAX_BATTERIES) break;

    webServer.handleClient();
    std::vector<uint16_t> probe;
    bool ok = zte_read_fc04(id, 0x0080, 1, probe, 150);
    if (!ok) {
      delay(8);
      ok = zte_read_fc04(id, 0x0080, 1, probe, 150);
    }
    if (ok && !probe.empty()) {
      found_ids.push_back(id);
    }
    delay(10);
    yield();
  }
  ++g_scan_count;
  return found_ids;
}

// ============================================================================
// 2. BACA DATA SATU BATERAI (BLOK GABUNGAN FC 0x03 0x0473..0x04A0)
// ============================================================================
SingleBatteryData read_single_zte_battery(uint8_t id) {
  SingleBatteryData d;
  d.id = id;

  std::vector<uint16_t> rt;
  d.ok_rt = zte_read_fc04(id, 0x0080, 31, rt, 160);
  if (!d.ok_rt) {
    delay(10);
    d.ok_rt = zte_read_fc04(id, 0x0080, 31, rt, 160);
  }
  webServer.handleClient();
  yield();

  delay(8);
  std::vector<uint8_t> alarms;
  d.ok_alm = zte_read_fc02(id, 0x0668, 129, alarms, 160);
  webServer.handleClient();
  yield();

  delay(8);
  // Gabungkan pembacaan FC 0x03 (0x0473..0x04A0 = 46 register) menjadi 1 transaksi
  constexpr uint16_t FC03_START = 0x0473;
  constexpr uint16_t FC03_COUNT = 0x04A0 - 0x0473 + 1;  // 46 regs
  std::vector<uint16_t> cfg_regs;
  if (zte_read_fc03(id, FC03_START, FC03_COUNT, cfg_regs, 170) && cfg_regs.size() == FC03_COUNT) {
    constexpr size_t IDX_VDSG = 0x0473 - FC03_START;  // 0
    constexpr size_t IDX_VCHG = 0x0487 - FC03_START;  // 20
    constexpr size_t IDX_ICHG = 0x048E - FC03_START;  // 27
    constexpr size_t IDX_CAP = 0x0495 - FC03_START;   // 34
    constexpr size_t IDX_IDSG = 0x04A0 - FC03_START;  // 45

    if (cfg_regs[IDX_CAP] > 0) {
      d.cap_ah = static_cast<double>(cfg_regs[IDX_CAP]);
    }
    d.chg_v_01v = static_cast<uint16_t>(std::round((cfg_regs[IDX_VCHG] / 100.0) * 10.0));
    d.dsg_v_01v = static_cast<uint16_t>(std::round((cfg_regs[IDX_VDSG] / 100.0) * 10.0));
    d.chg_i_01a = zte_crate_to_voltronic_01a(static_cast<double>(cfg_regs[IDX_ICHG]), 0.01, d.cap_ah);
    d.dsg_i_01a = zte_crate_to_voltronic_01a(static_cast<double>(cfg_regs[IDX_IDSG]), 0.01, d.cap_ah);
  }
  yield();

  if (d.ok_rt && rt.size() >= 25) {
    d.vbat_001v = rt[0];
    d.temp_main_01c = static_cast<int16_t>(rt[2]);
    d.ibat_001a = static_cast<int16_t>(rt[3]);
    for (size_t c = 0; c < 15; ++c) {
      d.cells_001v[c] = rt[4 + c];
    }
    for (size_t t = 0; t < 4; ++t) {
      d.temps_ext_01c[t] = static_cast<int16_t>(rt[19 + t]);
    }
    d.soc = rt[24];
  }

  if (d.ok_alm && !alarms.empty()) {
    if ((alarms[0] & (1u << 2)) != 0) {
      d.vlow_prot_state = 1;
    }
    if (is_zte_cell_low_active(alarms)) {
      d.cell_dsg_volt_state = 1;
    }
    for (size_t i = 0; i < alarms.size(); ++i) {
      uint16_t shifted = static_cast<uint16_t>(alarms[i]) << ((i % 2) * 8);
      d.alarm_or_bits |= shifted;
    }
  }

  return d;
}

// ============================================================================
// 3. GABUNGKAN DATA SELURUH BATERAI MENJADI 1 BUAH BATERAI VIRTUAL VOLTRONIC
//    - Tegangan: rata-rata
//    - Arus & Kapasitas Ah: penjumlahan (+ moving average arus)
//    - Suhu & SOC: rata-rata
//    - Alarm: logika OR
// ============================================================================
VoltronicRegMap build_merged_voltronic_regs(const std::vector<SingleBatteryData>& items,
                                            bool apply_ma = false) {
  VoltronicRegMap regs;

  regs.set(0x0001, 0);
  regs.set(0x0002, 0);
  regs.set_u32(0x0003, 0x0004, 0);
  regs.set_u32(0x0005, 0x0006, 0);

  regs.set(0x0010, 15);
  for (uint16_t addr = 0x0011; addr <= 0x0024; ++addr) regs.set(addr, 0);

  regs.set(0x0025, 6);
  for (uint16_t addr = 0x0026; addr <= 0x002F; ++addr) regs.set(addr, 0);

  regs.set(0x0030, 0);
  regs.set(0x0031, 0);
  regs.set(0x0032, 0);
  regs.set(0x0033, 0);
  regs.set_u32(0x0034, 0x0035, 0);
  regs.set(0x0036, 1);  // Inverter mengenali 1 buah baterai gabungan
  regs.set(0x0037, 0);
  regs.set(0x0038, 0);
  regs.set(0x0039, 1);
  regs.set(0x003A, 0);
  regs.set(0x003B, 1);
  regs.set(0x003C, 0);
  regs.set(0x003D, 0);
  regs.set_u32(0x003E, 0x003F, 0);

  regs.set(0x0040, 15);
  for (uint16_t addr = 0x0041; addr <= 0x004A; ++addr) regs.set(addr, 0);
  regs.set(0x0050, 6);
  for (uint16_t addr = 0x0051; addr <= 0x0055; ++addr) regs.set(addr, 0);
  for (uint16_t addr = 0x0060; addr <= 0x0069; ++addr) regs.set(addr, 0);

  regs.set(0x0070, 0);
  regs.set(0x0071, 0);
  regs.set(0x0072, 0);
  regs.set(0x0073, 0);
  regs.set(0x0074, 0x00C0);
  regs.set(0x0075, 0);
  regs.set_u32(0x0076, 0x0077, 0);

  std::vector<const SingleBatteryData*> valid_rt;
  for (const auto& b : items) {
    if (b.ok_rt) valid_rt.push_back(&b);
  }
  if (valid_rt.empty()) {
    if (apply_ma) g_current_ma.reset();
    return regs;
  }

  const size_t n_rt = valid_rt.size();

  double sum_vbat_001v = 0.0;
  double sum_chg_v_01v = 0.0;
  double sum_dsg_v_01v = 0.0;
  double sum_cell_001v[15]{};
  double sum_temp_main_01c = 0.0;
  double sum_temp_ext_01c[4]{};
  double sum_soc = 0.0;
  double sum_cap_ah = 0.0;

  int64_t sum_signed_ibat_001a = 0;
  double sum_chg_limit_01a = 0.0;
  double sum_dsg_limit_01a = 0.0;

  uint16_t or_vlow_prot = 0;
  uint16_t or_cell_dsg_volt = 0;
  uint16_t or_raw_alarm = 0;

  for (const auto* b : valid_rt) {
    sum_vbat_001v += static_cast<double>(b->vbat_001v);
    sum_chg_v_01v += static_cast<double>(b->chg_v_01v);
    sum_dsg_v_01v += static_cast<double>(b->dsg_v_01v);

    for (size_t c = 0; c < 15; ++c) {
      sum_cell_001v[c] += static_cast<double>(b->cells_001v[c]);
    }

    sum_temp_main_01c += static_cast<double>(b->temp_main_01c);
    for (size_t t = 0; t < 4; ++t) {
      sum_temp_ext_01c[t] += static_cast<double>(b->temps_ext_01c[t]);
    }

    sum_soc += static_cast<double>(b->soc);
    sum_cap_ah += b->cap_ah;

    sum_signed_ibat_001a += static_cast<int64_t>(b->ibat_001a);
    sum_chg_limit_01a += static_cast<double>(b->chg_i_01a);
    sum_dsg_limit_01a += static_cast<double>(b->dsg_i_01a);

    or_vlow_prot |= b->vlow_prot_state;
    or_cell_dsg_volt |= b->cell_dsg_volt_state;
    or_raw_alarm |= b->alarm_or_bits;
  }

  for (const auto& b : items) {
    if (!b.ok_rt && b.ok_alm) {
      or_vlow_prot |= b.vlow_prot_state;
      or_cell_dsg_volt |= b.cell_dsg_volt_state;
      or_raw_alarm |= b.alarm_or_bits;
    }
  }

  // Rata-rata tegangan paket (0.01V -> 0.1V)
  double avg_vbat_001v = sum_vbat_001v / static_cast<double>(n_rt);
  uint16_t merged_vol_01v = static_cast<uint16_t>(std::round(avg_vbat_001v / 10.0));

  // Rata-rata tegangan sel (0.01V)
  for (size_t c = 0; c < 15; ++c) {
    double avg_c = sum_cell_001v[c] / static_cast<double>(n_rt);
    regs.set(static_cast<uint16_t>(0x0011 + c),
             static_cast<uint16_t>(std::min(std::round(avg_c), 65535.0)));
  }

  // Rata-rata batas tegangan charge & discharge (0.1V)
  uint16_t merged_chg_v_01v = static_cast<uint16_t>(
    std::min(std::round(sum_chg_v_01v / static_cast<double>(n_rt)), 65535.0));
  uint16_t merged_dsg_v_01v = static_cast<uint16_t>(
    std::min(std::round(sum_dsg_v_01v / static_cast<double>(n_rt)), 65535.0));

  // Rata-rata suhu (0.1C -> 0.1K)
  auto c01_to_k01 = [](double temp_01c) -> uint16_t {
    double k01 = (temp_01c / 10.0 + 273.15) * 10.0;
    return (k01 > 0.0) ? static_cast<uint16_t>(std::min(std::round(k01), 65535.0)) : 0;
  };
  regs.set(0x0026, c01_to_k01(sum_temp_main_01c / static_cast<double>(n_rt)));
  for (size_t t = 0; t < 4; ++t) {
    regs.set(static_cast<uint16_t>(0x0027 + t),
             c01_to_k01(sum_temp_ext_01c[t] / static_cast<double>(n_rt)));
  }

  // Penjumlahan arus aktual (0.01A -> 0.1A charge / discharge)
  uint16_t chg_curr_01a = 0;
  uint16_t dsg_curr_01a = 0;
  if (sum_signed_ibat_001a > 0) {
    double c_01a = std::round(static_cast<double>(sum_signed_ibat_001a) / 10.0);
    chg_curr_01a = static_cast<uint16_t>(std::min(c_01a, 65535.0));
  } else if (sum_signed_ibat_001a < 0) {
    double d_01a = std::round(static_cast<double>(-sum_signed_ibat_001a) / 10.0);
    dsg_curr_01a = static_cast<uint16_t>(std::min(d_01a, 65535.0));
  }

  // Penjumlahan batas arus charge & discharge (0.1A)
  uint16_t merged_chg_i_01a = static_cast<uint16_t>(
    std::min(std::round(sum_chg_limit_01a), 65535.0));
  uint16_t merged_dsg_i_01a = static_cast<uint16_t>(
    std::min(std::round(sum_dsg_limit_01a), 65535.0));

  // Rata-rata SOC dan penjumlahan kapasitas Ah -> mAh
  double avg_soc_raw = std::round(sum_soc / static_cast<double>(n_rt));
  uint16_t merged_soc = static_cast<uint16_t>(std::max(0.0, std::min(avg_soc_raw, 100.0)));
  uint32_t total_cap_mah = static_cast<uint32_t>(std::round(sum_cap_ah * 1000.0));
  uint32_t rem_cap_mah = static_cast<uint32_t>(
    std::round(static_cast<double>(total_cap_mah) * (static_cast<double>(merged_soc) / 100.0)));

  uint16_t status_bits = 0;
  if (chg_curr_01a == 0 || merged_soc < 100) status_bits |= (1u << 7);
  if (dsg_curr_01a == 0 || merged_soc > 0) status_bits |= (1u << 6);
  if (merged_soc <= 9) status_bits |= (1u << 5);
  else if (merged_soc <= 14) status_bits |= (1u << 4);

  regs.set(0x0030, chg_curr_01a);
  regs.set(0x0031, dsg_curr_01a);
  regs.set(0x0032, merged_vol_01v);
  regs.set(0x0033, merged_soc);
  regs.set_u32(0x0034, 0x0035, total_cap_mah);
  regs.set(0x0036, 1);  // 1 baterai gabungan
  regs.set_u32(0x003E, 0x003F, total_cap_mah);
  regs.set_u32(0x0076, 0x0077, rem_cap_mah);

  // Logika OR untuk alarm/proteksi
  regs.set(0x0061, (or_vlow_prot != 0) ? 0x0001 : 0x0000);
  regs.set(0x0063, (or_cell_dsg_volt != 0) ? 0x0001 : 0x0000);
  if (or_raw_alarm != 0) {
    regs.set(0x0060, static_cast<uint16_t>(regs.get(0x0060) | (or_raw_alarm & 0x00FF)));
  }

  regs.set(0x0070, merged_chg_v_01v);
  regs.set(0x0071, merged_dsg_v_01v);
  regs.set(0x0072, merged_chg_i_01a);
  regs.set(0x0073, merged_dsg_i_01a);
  regs.set(0x0074, status_bits);

  if (apply_ma) {
    g_current_ma.apply(regs, CURRENT_MA_WINDOW);
  }

  return regs;
}

void poll_all_online_batteries() {
  std::vector<SingleBatteryData> batch;
  batch.reserve(g_online_ids.size());

  for (uint8_t id : g_online_ids) {
    batch.push_back(read_single_zte_battery(id));
    webServer.handleClient();
    delay(5);
    yield();
  }

  g_latest_batteries = batch;
  g_merged_regs = build_merged_voltronic_regs(batch, true);
  g_last_poll_ms = millis();
}

void perform_rescan_and_poll() {
  g_online_ids = scan_online_zte_batteries();
  poll_all_online_batteries();
  g_rescan_requested = false;
}

// ============================================================================
// WI-FI AP & WEB SERVER (JALAN DULU SEBELUM MENERIMA REQUEST INVERTER)
// ============================================================================
String build_status_json() {
  String j = "{";
  j += "\"ap_ip\":\"" + WiFi.softAPIP().toString() + "\",";
  j += "\"battery_count\":" + String(g_latest_batteries.size()) + ",";
  j += "\"scan_count\":" + String(g_scan_count) + ",";
  j += "\"rescan_pending\":" + String(g_rescan_requested ? "true" : "false") + ",";
  j += "\"inverter_requests\":" + String(g_inverter_req_count) + ",";
  j += "\"age_ms\":" + String(millis() - g_last_poll_ms) + ",";

  float v_avg = g_merged_regs.get(0x0032) / 10.0f;
  float i_chg = g_merged_regs.get(0x0030) / 10.0f;
  float i_dsg = g_merged_regs.get(0x0031) / 10.0f;
  float net_i = i_chg - i_dsg;
  uint16_t soc_avg = g_merged_regs.get(0x0033);
  uint32_t cap_mah = (static_cast<uint32_t>(g_merged_regs.get(0x0034)) << 16) | static_cast<uint32_t>(g_merged_regs.get(0x0035));
  float cap_ah_sum = cap_mah / 1000.0f;
  float temp_c_avg = (g_merged_regs.get(0x0026) > 0)
                       ? (g_merged_regs.get(0x0026) / 10.0f - 273.15f)
                       : 0.0f;
  bool alm_or = (g_merged_regs.get(0x0060) != 0) || (g_merged_regs.get(0x0061) != 0) || (g_merged_regs.get(0x0063) != 0);

  j += "\"merged\":{";
  j += "\"packs\":1,";
  j += "\"volt_avg\":" + String(v_avg, 1) + ",";
  j += "\"curr_net\":" + String(net_i, 1) + ",";
  j += "\"curr_chg\":" + String(i_chg, 1) + ",";
  j += "\"curr_dsg\":" + String(i_dsg, 1) + ",";
  j += "\"cap_ah_sum\":" + String(cap_ah_sum, 1) + ",";
  j += "\"temp_c_avg\":" + String(temp_c_avg, 1) + ",";
  j += "\"soc_avg\":" + String(soc_avg) + ",";
  j += "\"alarm_or\":" + String(alm_or ? "true" : "false");
  j += "},";

  j += "\"batteries\":[";
  for (size_t i = 0; i < g_latest_batteries.size(); ++i) {
    const auto& b = g_latest_batteries[i];
    if (i > 0) j += ",";
    float bv = b.vbat_001v / 100.0f;
    float bi = b.ibat_001a / 100.0f;
    float bt = b.temp_main_01c / 10.0f;
    bool balarm = (b.alarm_or_bits != 0) || (b.vlow_prot_state != 0) || (b.cell_dsg_volt_state != 0);
    j += "{";
    j += "\"id\":" + String(b.id) + ",";
    j += "\"online\":" + String(b.ok_rt ? "true" : "false") + ",";
    j += "\"volt\":" + String(bv, 2) + ",";
    j += "\"curr\":" + String(bi, 2) + ",";
    j += "\"cap_ah\":" + String(b.cap_ah, 1) + ",";
    j += "\"temp_c\":" + String(bt, 1) + ",";
    j += "\"soc\":" + String(b.soc) + ",";
    j += "\"alarm\":" + String(balarm ? "true" : "false");
    j += "}";
  }
  j += "]}";
  return j;
}

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BMS ZTE & Voltronic Table</title>
<style>
  body {
    font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
    background: #111317;
    color: #e6edf3;
    margin: 0;
    padding: 16px;
  }
  .bar {
    display: flex;
    flex-wrap: wrap;
    gap: 10px;
    align-items: center;
    margin-bottom: 14px;
    font-size: 13px;
    color: #9da7b3;
  }
  .badge {
    padding: 3px 8px;
    border: 1px solid #30363d;
    border-radius: 4px;
    background: #161b22;
    color: #7ee787;
  }
  button {
    font-family: inherit;
    font-size: 13px;
    padding: 5px 12px;
    border: 1px solid #388bfd;
    border-radius: 4px;
    background: #1f6feb;
    color: #ffffff;
    cursor: pointer;
  }
  button:hover { background: #388bfd; }
  button:disabled { opacity: 0.6; cursor: wait; }
  h3 {
    margin: 14px 0 8px 0;
    font-size: 14px;
    color: #c9d1d9;
  }
  table {
    width: 100%;
    border-collapse: collapse;
    background: #0b0e13;
    font-size: 13px;
    margin-bottom: 16px;
  }
  th, td {
    border: 1px solid #262c36;
    padding: 7px 10px;
    text-align: left;
  }
  th {
    background: #161b22;
    color: #9da7b3;
  }
  .alm { color: #f85149; font-weight: bold; }
  .ok { color: #7ee787; }
</style>
</head>
<body>
  <div class="bar">
    <span class="badge">AP ONLINE</span>
    <button id="btnRescan" type="button" onclick="triggerRescan()">Rescan Baterai</button>
    <span id="metaInfo">Memuat data...</span>
  </div>

  <h3>Data Baterai ZTE</h3>
  <table>
    <thead>
      <tr>
        <th>ID</th>
        <th>Status</th>
        <th>Tegangan</th>
        <th>Arus</th>
        <th>Kapasitas</th>
        <th>Suhu</th>
        <th>SOC</th>
        <th>Alarm</th>
      </tr>
    </thead>
    <tbody id="batRows">
      <tr><td colspan="8">Menunggu data...</td></tr>
    </tbody>
  </table>

  <h3>Data Gabungan (1 Paket ke Inverter Voltronic)</h3>
  <table>
    <thead>
      <tr>
        <th>Paket</th>
        <th>Tegangan (Rata-rata)</th>
        <th>Arus (Jumlah)</th>
        <th>Kapasitas (Jumlah)</th>
        <th>Suhu (Rata-rata)</th>
        <th>SOC (Rata-rata)</th>
        <th>Alarm (OR)</th>
      </tr>
    </thead>
    <tbody id="mergedRow">
      <tr><td colspan="7">Menunggu data...</td></tr>
    </tbody>
  </table>

<script>
function fmtSigned(v, unit) {
  const num = Number(v);
  const sign = num > 0 ? "+" : "";
  return `${sign}${num.toFixed(1)}${unit}`;
}

function renderTables(data) {
  const bats = Array.isArray(data.batteries) ? data.batteries : [];
  const m = data.merged || {};
  const btn = document.getElementById("btnRescan");
  btn.disabled = Boolean(data.rescan_pending);

  document.getElementById("metaInfo").textContent =
    `Baterai: ${bats.length} | Scan ke-${data.scan_count || 0} | Req Inverter: ${data.inverter_requests || 0} | Update: ${data.age_ms || 0} ms lalu`;

  const tbody = document.getElementById("batRows");
  if (bats.length === 0) {
    tbody.innerHTML = `<tr><td colspan="8">Tidak ada baterai ZTE terdeteksi</td></tr>`;
  } else {
    tbody.innerHTML = bats.map(b => {
      const hexId = "0x" + Number(b.id).toString(16).toUpperCase().padStart(2, "0");
      const st = b.online ? `<span class="ok">ONLINE</span>` : `OFFLINE`;
      const alm = b.alarm ? `<span class="alm">ALARM</span>` : `NORMAL`;
      return `<tr>
        <td>${hexId}</td>
        <td>${st}</td>
        <td>${Number(b.volt).toFixed(2)} V</td>
        <td>${fmtSigned(b.curr, " A")}</td>
        <td>${Number(b.cap_ah).toFixed(1)} Ah</td>
        <td>${Number(b.temp_c).toFixed(1)} °C</td>
        <td>${Number(b.soc)}%</td>
        <td>${alm}</td>
      </tr>`;
    }).join("");
  }

  const mAlm = m.alarm_or ? `<span class="alm">ALARM (OR)</span>` : `<span class="ok">NORMAL (OR)</span>`;
  document.getElementById("mergedRow").innerHTML = `<tr>
    <td>1 Baterai Virtual (N=${bats.length})</td>
    <td>${Number(m.volt_avg || 0).toFixed(1)} V</td>
    <td>${fmtSigned(m.curr_net || 0, " A")}</td>
    <td>${Number(m.cap_ah_sum || 0).toFixed(1)} Ah</td>
    <td>${Number(m.temp_c_avg || 0).toFixed(1)} °C</td>
    <td>${Number(m.soc_avg || 0)}%</td>
    <td>${mAlm}</td>
  </tr>`;
}

async function triggerRescan() {
  const btn = document.getElementById("btnRescan");
  btn.disabled = true;
  try {
    await fetch("/api/rescan", { method: "POST", cache: "no-store" });
  } catch (e) {
    // Abaikan error sesaat
  }
  await refreshStatus();
}

async function refreshStatus() {
  try {
    const res = await fetch("/api/status", { cache: "no-store" });
    if (!res.ok) return;
    const data = await res.json();
    renderTables(data);
  } catch (e) {
    // Abaikan error sesaat saat polling jaringan
  }
}

refreshStatus();
setInterval(refreshStatus, 1000);
</script>
</body>
</html>
)HTML";

void handle_root() {
  webServer.send(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handle_api_status() {
  webServer.send(200, "application/json; charset=utf-8", build_status_json());
}

void handle_api_rescan() {
  g_rescan_requested = true;
  webServer.send(200, "application/json; charset=utf-8", "{\"ok\":true,\"rescan\":\"queued\"}");
}

void start_wifi_ap_and_web_server() {
  WiFi.mode(WIFI_AP);
  if (strlen(WIFI_AP_PASS) >= 8) {
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
  } else {
    WiFi.softAP(WIFI_AP_SSID);
  }

  webServer.on("/", HTTP_GET, handle_root);
  webServer.on("/api/status", HTTP_GET, handle_api_status);
  webServer.on("/api/rescan", HTTP_POST, handle_api_rescan);
  webServer.on("/api/rescan", HTTP_GET, handle_api_rescan);
  webServer.onNotFound(handle_root);
  webServer.begin();
  g_web_ready = true;
}

// ============================================================================
// SERVER VOLTRONIC (SLAVE VIA HARDWARE SERIAL UART0)
// ============================================================================
void send_voltronic_exception(uint8_t slave_id, uint8_t cmd, uint8_t err_code) {
  std::vector<uint8_t> resp;
  resp.push_back(slave_id);
  resp.push_back(static_cast<uint8_t>(cmd | 0x80));
  resp.push_back(err_code);
  append_crc(resp);
  write_autoflow_stream(Serial, resp);
}

void handle_inverter_request_if_any() {
  webServer.handleClient();
  yield();

  std::vector<uint8_t> req;
  if (!read_exact_stream(Serial, 8, 80, 20, req)) {
    return;
  }

  uint8_t slave_id = req[0];
  uint8_t cmd = req[1];

  if (slave_id == 0 || slave_id > 16) {
    if (verify_crc(req)) {
      send_voltronic_exception(slave_id, cmd, 0x01);
    }
    return;
  }

  if (slave_id != VOLTRONIC_SLAVE_ID && slave_id != 0x01) {
    return;
  }

  if (!verify_crc(req)) {
    send_voltronic_exception(slave_id, cmd, 0x03);
    return;
  }

  uint16_t start_addr = read_u16_be(&req[2]);
  uint16_t length = read_u16_be(&req[4]);

  if (cmd == 0x03) {
    if (length == 0 || length > 125) {
      send_voltronic_exception(slave_id, cmd, 0x02);
      return;
    }

    ++g_inverter_req_count;

    // Setiap ada request inverter, baca data semua baterai online lalu gabungkan
    poll_all_online_batteries();

    std::vector<uint8_t> resp;
    resp.reserve(4 + static_cast<size_t>(length) * 2 + 2);
    resp.push_back(slave_id);
    resp.push_back(0x03);
    push_u16_be(resp, length);

    for (uint16_t i = 0; i < length; ++i) {
      uint16_t addr = static_cast<uint16_t>(start_addr + i);
      push_u16_be(resp, g_merged_regs.get(addr));
    }

    append_crc(resp);
    write_autoflow_stream(Serial, resp);
  } else if (cmd == 0x10) {
    if (length == 0 || length > 123) {
      send_voltronic_exception(slave_id, cmd, 0x02);
      return;
    }

    std::vector<uint8_t> bc_buf;
    if (!read_exact_stream(Serial, 1, 100, 20, bc_buf)) {
      return;
    }
    uint8_t byte_cnt = bc_buf[0];

    std::vector<uint8_t> data_and_crc;
    if (!read_exact_stream(Serial, static_cast<size_t>(byte_cnt) + 2, 150, 20,
                           data_and_crc)) {
      return;
    }

    std::vector<uint8_t> full_write = req;
    full_write.push_back(byte_cnt);
    full_write.insert(full_write.end(), data_and_crc.begin(), data_and_crc.end());

    if (!verify_crc(full_write)) {
      send_voltronic_exception(slave_id, cmd, 0x03);
      return;
    }

    for (uint16_t i = 0; i < length && (i * 2 + 1) < byte_cnt; ++i) {
      uint16_t addr = static_cast<uint16_t>(start_addr + i);
      g_merged_regs.set(addr, read_u16_be(&data_and_crc[i * 2]));
    }

    std::vector<uint8_t> resp;
    resp.push_back(slave_id);
    resp.push_back(0x10);
    push_u16_be(resp, start_addr);
    push_u16_be(resp, length);
    append_crc(resp);
    write_autoflow_stream(Serial, resp);
  } else {
    send_voltronic_exception(slave_id, cmd, 0x02);
  }
}

void setup() {
  // 1. Jalankan Wi-Fi AP & Web Server terlebih dahulu sebelum melayani request inverter
  start_wifi_ap_and_web_server();
  g_merged_regs = build_merged_voltronic_regs({}, false);
  g_last_poll_ms = millis();

  // Layani sebentar client web agar halaman sudah siap diakses sejak awal
  for (int i = 0; i < 10; ++i) {
    webServer.handleClient();
    delay(10);
    yield();
  }

  // 2. Inisialisasi port serial BMS ZTE dan scan ID baterai online sekali saat startup
  zteSerial.begin(ZTE_BAUD, ZTE_SERIAL_CFG, ZTE_SW_RX_PIN, ZTE_SW_TX_PIN);
  delay(80);
  g_online_ids = scan_online_zte_batteries();
  poll_all_online_batteries();

  // 3. Aktifkan Hardware Serial (UART0) lalu swap ke pin sekunder D8 (TX) / D7 (RX)
  Serial.begin(VOLTRONIC_BAUD, VOLTRONIC_SERIAL_CFG);
  Serial.swap();  // TX -> GPIO15 (D8), RX -> GPIO13 (D7)
  delay(40);
}

void loop() {
  webServer.handleClient();
  yield();

  if (g_rescan_requested) {
    perform_rescan_and_poll();
  }

  // Perbarui data ke web UI secara berkala bila belum ada request inverter dalam IDLE_WEB_POLL_MS
  if (!g_online_ids.empty() && (millis() - g_last_poll_ms) >= IDLE_WEB_POLL_MS) {
    poll_all_online_batteries();
  }

  handle_inverter_request_if_any();
}