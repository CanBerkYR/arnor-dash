// Arnor Dash — ELM327 uyumlu komut yorumlayıcı + ISO-TP (ISO 15765-2)
// Donanımdan bağımsız: CAN erişimi CanIf üzerinden. Masaüstünde test edilebilir.
// Desteklenen: 11 bit CAN 500k, fiziksel/fonksiyonel adresleme, BMW genişletilmiş
// adresleme (ATCEA), çok çerçeveli cevaplar, 0x78 "cevap bekleniyor" yönetimi.
#pragma once
#include <stdint.h>
#include <cstdio>
#include <string>
#include <vector>
#include <functional>

struct CanFrame {
  uint32_t id = 0;
  uint8_t len = 0;
  uint8_t d[8] = {0};
};

// Donanım katmanı: ESP32'de TWAI, testte sahte ECU.
struct CanIf {
  virtual bool send(const CanFrame& f) = 0;               // true: gönderildi
  virtual bool recv(CanFrame& f, uint32_t timeoutMs) = 0;  // true: çerçeve geldi
  virtual uint32_t ms() = 0;                               // monoton milisaniye
  virtual void delayMs(uint32_t ms) = 0;
  virtual ~CanIf() {}
};

class Elm {
 public:
  explicit Elm(CanIf& c) : can(c) { defaults(); }

  // Dışarıya yazmak için (TCP / BLE / seri). Cevap bu fonksiyonla gider.
  std::function<void(const std::string&)> out;
  // ATMA (bus dinleme) açık mı? Ana döngü buna bakıp frame basar.
  bool monitoring = false;
  // İsteğe bağlı: akü voltajı okuma (ATRV). <0 ise "?".
  std::function<float()> voltage;
  // İsteğe bağlı: cihaza özel AT komutları (ör. ATZSLEEP0). Boş dönerse "?".
  std::function<std::string(const std::string&)> extAt;

  // Bir satır komut işle (\r olmadan). Cevabı out() ile yazar ve ">" ile bitirir.
  void line(std::string in) {
    std::string c;
    for (char ch : in) {
      if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') continue;
      if (ch >= 'a' && ch <= 'z') ch = ch - 'a' + 'A';
      c += ch;
    }
    if (echo) emit(in + "\r");
    if (c.empty()) c = last;
    if (c.empty()) { prompt(); return; }
    if (c.rfind("AT", 0) == 0) at(c.substr(2));
    else { last = c; request(c); }
  }

  // ATMA sırasında gelen frame'i yazdır (ana döngü çağırır).
  void monitorFrame(const CanFrame& f) {
    std::string s = hex3(f.id);
    for (int i = 0; i < f.len; i++) { s += spaces ? " " : ""; s += hex2(f.d[i]); }
    emit(s + "\r");
  }
  void stopMonitor() {
    if (!monitoring) return;
    monitoring = false;
    emit("STOPPED\r\r>");
  }

  // Durum (test ve teşhis için)
  uint32_t header = 0x7DF;
  int cra = -1;    // -1: otomatik
  int cea = -1;    // -1: kapalı
  int cer = -1;    // -1: kontrol yok
  bool headers = false, spaces = true, echo = true, linefeed = false, caf = true;
  uint32_t stMs = 200;
  uint8_t pad = 0x00;
  bool noPad = false;  // ATPADOFF: DLC = veri uzunluğu (BMW tester gibi), ATPADON: 8 bayt

 private:
  CanIf& can;
  std::string last;

  void defaults() {
    header = 0x7DF; cra = -1; cea = -1; cer = -1;
    headers = false; spaces = true; echo = true; linefeed = false; caf = true;
    stMs = 200; pad = 0x00; noPad = false; monitoring = false;
  }

  void emit(const std::string& s) {
    if (!out) return;
    if (linefeed) {
      std::string t;
      for (char ch : s) { t += ch; if (ch == '\r') t += '\n'; }
      out(t);
    } else out(s);
  }
  void reply(const std::string& s) { emit(s + "\r\r>"); }
  void prompt() { emit("\r>"); }

  static int hexv(char ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
  }
  static bool isHex(const std::string& s) {
    for (char ch : s) if (hexv(ch) < 0) return false;
    return true;
  }
  static long hexNum(const std::string& s) {
    long v = 0;
    for (char ch : s) { int h = hexv(ch); if (h < 0) return -1; v = v * 16 + h; }
    return v;
  }
  static std::string hex2(uint8_t b) {
    const char* H = "0123456789ABCDEF";
    std::string s; s += H[b >> 4]; s += H[b & 15]; return s;
  }
  static std::string hex3(uint32_t id) {
    const char* H = "0123456789ABCDEF";
    std::string s; s += H[(id >> 8) & 15]; s += H[(id >> 4) & 15]; s += H[id & 15]; return s;
  }

  // ---------------- AT komutları ----------------
  void at(const std::string& a) {
    auto is = [&](const char* p) { return a == p; };
    auto pre = [&](const char* p) { return a.rfind(p, 0) == 0; };
    if (is("Z")) { defaults(); emit("\r\rELM327 v1.5\r\r>"); return; }
    if (is("WS")) { defaults(); reply("ELM327 v1.5"); return; }
    if (is("D")) { bool e = echo; defaults(); echo = e; reply("OK"); return; }
    if (is("I")) { reply("ELM327 v1.5"); return; }
    if (is("@1")) { reply("Arnor ESP32 OBD"); return; }
    if (is("@2")) { reply("ARNOR"); return; }
    if (is("E0")) { echo = false; reply("OK"); return; }
    if (is("E1")) { echo = true; reply("OK"); return; }
    if (is("L0")) { linefeed = false; reply("OK"); return; }
    if (is("L1")) { linefeed = true; reply("OK"); return; }
    if (is("S0")) { spaces = false; reply("OK"); return; }
    if (is("S1")) { spaces = true; reply("OK"); return; }
    if (is("H0")) { headers = false; reply("OK"); return; }
    if (is("H1")) { headers = true; reply("OK"); return; }
    if (is("CAF0")) { caf = false; reply("OK"); return; }
    if (is("CAF1")) { caf = true; reply("OK"); return; }
    if (is("DP")) { reply("ISO 15765-4 (CAN 11/500)"); return; }
    if (is("DPN")) { reply("6"); return; }
    if (is("RV")) {
      float v = voltage ? voltage() : -1;
      if (v < 0) { reply("?"); return; }
      char b[16]; snprintf(b, sizeof b, "%.1fV", v); reply(b); return;
    }
    if (is("MA")) { monitoring = true; return; }  // ana döngü frame basar
    if (is("CRA")) { cra = -1; reply("OK"); return; }
    if (is("CEA")) { cea = -1; reply("OK"); return; }
    if (pre("CRA") && a.size() == 6 && isHex(a.substr(3))) { cra = (int)hexNum(a.substr(3)); reply("OK"); return; }
    if (pre("CEA") && a.size() == 5 && isHex(a.substr(3))) { cea = (int)hexNum(a.substr(3)); reply("OK"); return; }
    if (pre("CER") && a.size() == 5 && isHex(a.substr(3))) { cer = (int)hexNum(a.substr(3)); reply("OK"); return; }
    if (pre("SH") && a.size() == 5 && isHex(a.substr(2))) { header = (uint32_t)hexNum(a.substr(2)) & 0x7FF; reply("OK"); return; }
    if (pre("ST") && a.size() == 4 && isHex(a.substr(2))) {
      long v = hexNum(a.substr(2)); stMs = v ? (uint32_t)v * 4 : 200; reply("OK"); return;
    }
    if (is("PADOFF")) { noPad = true; reply("OK"); return; }
    if (is("PADON")) { noPad = false; reply("OK"); return; }
    if (pre("PAD") && a.size() == 5 && isHex(a.substr(3))) { pad = (uint8_t)hexNum(a.substr(3)); reply("OK"); return; }
    // Kabul edilip yok sayılanlar
    if (pre("SP") || pre("TP") || pre("AT") || pre("M") || pre("CFC") || pre("CSM") || pre("AL") ||
        pre("NL") || pre("R") || pre("V") || pre("FC") || pre("PP") || pre("IIA") || pre("SW") || pre("KW")) {
      reply("OK"); return;
    }
    if (extAt) { std::string r = extAt(a); if (!r.empty()) { reply(r); return; } }
    reply("?");
  }

  // ---------------- ISO-TP ----------------
  bool functional() const { return header == 0x7DF; }
  // Tek ECU bekleniyorsa ilk cevapta dön (CRA verilmişse ya da fiziksel adres)
  bool single() const { return !functional() || cra >= 0; }

  bool accept(const CanFrame& f) const {
    if (cra >= 0) return f.id == (uint32_t)cra;
    if (functional()) return f.id >= 0x7E8 && f.id <= 0x7EF;
    if (header >= 0x7E0 && header <= 0x7E7) return f.id == header + 8;
    return true;
  }

  bool sendFrame(const uint8_t* b, int n) {
    CanFrame f; f.id = header; f.len = noPad ? n : 8;
    for (int i = 0; i < 8; i++) f.d[i] = i < n ? b[i] : pad;
    return can.send(f);
  }

  void request(const std::string& c) {
    if (c.size() % 2 || !isHex(c) || c.size() > 4095 * 2) { reply("?"); return; }
    std::vector<uint8_t> p;
    for (size_t i = 0; i < c.size(); i += 2) p.push_back((uint8_t)hexNum(c.substr(i, 2)));
    const int ext = cea >= 0 ? 1 : 0;

    // Gönder
    if ((int)p.size() <= 7 - ext) {
      uint8_t b[8]; int n = 0;
      if (ext) b[n++] = (uint8_t)cea;
      b[n++] = (uint8_t)p.size();
      for (uint8_t x : p) b[n++] = x;
      if (!sendFrame(b, n)) { reply("CAN ERROR"); return; }
    } else {
      if (!sendMulti(p, ext)) return;
    }

    // Cevapları topla
    std::vector<std::pair<uint32_t, std::vector<uint8_t>>> msgs;
    struct Asm { uint32_t id; int ea; std::vector<uint8_t> buf; size_t want; uint8_t sn; };
    std::vector<Asm> open;
    uint32_t deadline = can.ms() + stMs;
    uint32_t pendingUntil = 0;
    bool pending = false;
    while (true) {
      uint32_t now = can.ms();
      uint32_t lim = pending ? pendingUntil : deadline;
      if ((int32_t)(lim - now) <= 0) break;
      CanFrame f;
      if (!can.recv(f, lim - now)) continue;
      if (!accept(f)) continue;
      int o = 0, ea = -1;
      if (ext) { ea = f.d[0]; if (cer >= 0 && ea != cer) continue; o = 1; }
      if (f.len < o + 1) continue;
      uint8_t pci = f.d[o] >> 4;
      if (pci == 0) {  // tek çerçeve
        int n = f.d[o] & 15;
        if (n == 0 || n > f.len - o - 1) continue;
        std::vector<uint8_t> m(f.d + o + 1, f.d + o + 1 + n);
        if (n >= 3 && m[0] == 0x7F && m[2] == 0x78) {  // cevap bekleniyor
          pending = true; pendingUntil = can.ms() + 5000; continue;
        }
        msgs.push_back({f.id, m});
        pending = false;
        if (single()) break;
        deadline = can.ms() + 30;  // diğer ECU'lar için kısa bekleme
      } else if (pci == 1) {  // ilk çerçeve
        size_t want = ((size_t)(f.d[o] & 15) << 8) | f.d[o + 1];
        Asm a{f.id, ea, {}, want, 1};
        for (int i = o + 2; i < f.len && a.buf.size() < want; i++) a.buf.push_back(f.d[i]);
        open.push_back(a);
        // Akış kontrolü: devam et, blok yok, bekleme yok
        uint8_t fc[8]; int n = 0;
        if (ext) fc[n++] = (uint8_t)cea;
        fc[n++] = 0x30; fc[n++] = 0x00; fc[n++] = 0x00;
        uint32_t save = header;
        if (functional()) header = f.id - 8;  // fonksiyonelde FC fiziksel adrese
        sendFrame(fc, n);
        header = save;
        deadline = can.ms() + (stMs > 1000 ? stMs : 1000);
        pending = false;
      } else if (pci == 2) {  // ardışık çerçeve
        for (size_t k = 0; k < open.size(); k++) {
          Asm& a = open[k];
          if (a.id != f.id) continue;
          if ((f.d[o] & 15) != (a.sn & 15)) { open.erase(open.begin() + k); break; }
          a.sn++;
          for (int i = o + 1; i < f.len && a.buf.size() < a.want; i++) a.buf.push_back(f.d[i]);
          if (a.buf.size() >= a.want) {
            bool pend78 = a.buf.size() >= 3 && a.buf[0] == 0x7F && a.buf[2] == 0x78;
            if (!pend78) msgs.push_back({a.id, a.buf});
            open.erase(open.begin() + k);
            if (single() && !pend78) { deadline = can.ms(); }
            else deadline = can.ms() + 30;
          } else deadline = can.ms() + (stMs > 1000 ? stMs : 1000);
          break;
        }
        if (single() && !msgs.empty()) break;
      }
    }

    if (msgs.empty()) { reply("NO DATA"); return; }
    std::string r;
    for (size_t k = 0; k < msgs.size(); k++) {
      if (k) r += "\r";
      if (headers) { r += hex3(msgs[k].first); if (spaces) r += " "; }
      const auto& m = msgs[k].second;
      for (size_t i = 0; i < m.size(); i++) { if (i && spaces) r += " "; r += hex2(m[i]); }
    }
    reply(r);
  }

  bool sendMulti(const std::vector<uint8_t>& p, int ext) {
    size_t n = p.size(), i = 0;
    uint8_t b[8]; int k = 0;
    if (ext) b[k++] = (uint8_t)cea;
    b[k++] = 0x10 | (uint8_t)((n >> 8) & 15);
    b[k++] = (uint8_t)(n & 0xFF);
    while (k < 8 && i < n) b[k++] = p[i++];
    if (!sendFrame(b, k)) { reply("CAN ERROR"); return false; }
    uint8_t sn = 1;
    while (i < n) {
      // akış kontrolü bekle
      CanFrame f; bool got = false; uint8_t bs = 0, st = 0;
      uint32_t until = can.ms() + 1000;
      while ((int32_t)(until - can.ms()) > 0) {
        if (!can.recv(f, until - can.ms())) continue;
        if (!accept(f)) continue;
        int o = ext ? 1 : 0;
        if ((f.d[o] >> 4) != 3) continue;
        if ((f.d[o] & 15) == 1) { until = can.ms() + 1000; continue; }  // bekle
        if ((f.d[o] & 15) == 2) { reply("BUFFER FULL"); return false; }
        bs = f.d[o + 1]; st = f.d[o + 2]; got = true; break;
      }
      if (!got) { reply("NO DATA"); return false; }
      uint32_t gap = st <= 0x7F ? st : 1;
      int sent = 0;
      while (i < n && (bs == 0 || sent < bs)) {
        k = 0;
        if (ext) b[k++] = (uint8_t)cea;
        b[k++] = 0x20 | (sn++ & 15);
        while (k < 8 && i < n) b[k++] = p[i++];
        if (!sendFrame(b, k)) { reply("CAN ERROR"); return false; }
        sent++;
        if (gap) can.delayMs(gap);
      }
    }
    return true;
  }
};
