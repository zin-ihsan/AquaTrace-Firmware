#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <math.h>

namespace asamp {

// Satu baris data mentah di ring buffer (28 byte)
struct Row {
  uint32_t ms;       // waktu (millis)
  int32_t  lat_e7;   // lintang x 1e7 (int supaya presisi ~1 cm tanpa double)
  int32_t  lon_e7;   // bujur x 1e7
  float    S;        // jarak kumulatif saat baris direkam (m)
  float    v;        // kecepatan setelah ZUPT (m/s), 0 jika diam
  float    ph;       // pH terakhir (NAN jika data pH basi / tidak ada)
  float    temp;     // suhu terakhir (NAN jika tidak valid)
};

// Hasil satu titik sampel
struct SampleResult {
  uint32_t k;          // nomor sampel (1, 2, 3, ...)
  float    s_star;     // posisi sampel = k * dx (m)
  float    S_at;       // jarak kumulatif saat sampel dihitung (= s* + db, kira-kira)
  uint32_t ms;         // waktu sampel dihitung
  int32_t  lat_e7;     // posisi baris terdekat ke s*
  int32_t  lon_e7;
  float    ph_mean;    // NAN jika tidak ada pH valid di jendela
  float    temp_mean;  // NAN jika tidak ada suhu valid
  float    v_mean;
  float    v_var;      // sigma_v^2
  bool     high;       // quality flag
  uint16_t n;          // jumlah baris di jendela
  uint16_t n_ph;       // baris dengan pH valid
  uint16_t n_temp;     // baris dengan suhu valid
};

struct Config {
  float    dx       = 100.0f;  // jarak antar sampel (m)
  float    db       = 20.0f;   // setengah lebar jendela (m), harus < dx/2
  float    eps_v    = 0.02f;   // ambang variansi kecepatan (m/s)^2
  float    v_still  = 0.30f;   // ambang kecepatan diam GPS (m/s)
  uint8_t  still_n  = 3;       // berapa update berturut-turut di bawah v_still -> diam
  float    dt_max   = 1.5f;    // batas selang integrasi (s), ~1.5x periode GPS
};

class AdaptiveSampler {
 public:
  void begin(Row* storage, size_t capacity, const Config& cfg) {
    buf_ = storage;
    cap_ = capacity;
    cfg_ = cfg;
    if (cfg_.db >= cfg_.dx * 0.5f) cfg_.db = cfg_.dx * 0.5f * 0.9f;  // syarat db < dx/2
    reset();
  }

  void reset() {
    head_ = 0; count_ = 0;
    S_ = 0.0; last_ms_ = 0; have_last_ = false;
    last_trigger_ = 0.0f; k_ = 0;
    still_cnt_ = 0; stationary_ = false; v_ = 0.0f;
  }

  // Panggil SETIAP ada update kecepatan GPS baru.
  //   fix_ok : GPS fix valid (dan HDOP/satelit memenuhi syarat)
  // Mengembalikan true jika satu sampel baru selesai dihitung (hasil di *out).
  bool update(uint32_t ms, bool fix_ok, int32_t lat_e7, int32_t lon_e7,
              float speed_mps, float ph, float temp, SampleResult* out) {
    if (!fix_ok) {
      // Tanpa fix: jarak ditahan, tidak ada baris baru. dt berikutnya dihitung ulang.
      have_last_ = false;
      fix_ok_ = false;
      return false;
    }
    fix_ok_ = true;

    // --- ZUPT (versi GPS): diam jika kecepatan < v_still sebanyak still_n kali berturut-turut
    if (speed_mps < cfg_.v_still) {
      if (still_cnt_ < 255) still_cnt_++;
    } else {
      still_cnt_ = 0;
    }
    stationary_ = (still_cnt_ >= cfg_.still_n);
    v_ = stationary_ ? 0.0f : speed_mps;                  // v_k = 0 jika D_k = 1

    // --- Jarak kumulatif S_k = S_{k-1} + v_k * dt_k
    float dt = 0.0f;
    if (have_last_) {
      int32_t d = (int32_t)(ms - last_ms_);
      dt = (d > 0) ? d * 0.001f : 0.0f;
      if (dt > cfg_.dt_max) dt = cfg_.dt_max;
    }
    last_ms_ = ms; have_last_ = true; last_dt_ = dt;
    if (!stationary_) S_ += (double)v_ * dt;

    // --- Blok 1: simpan ke ring buffer
    Row r{ms, lat_e7, lon_e7, (float)S_, v_, ph, temp};
    buf_[head_] = r;
    head_ = (head_ + 1) % cap_;
    if (count_ < cap_) count_++;

    // --- Trigger: sampel ke-(k+1) dihitung setelah melewati s* + db
    float target = last_trigger_ + cfg_.dx;
    if (S_ >= (double)(target + cfg_.db)) {
      computeWindow(target, ms, out);
      last_trigger_ = target;                              // setara S <- S - dx
      return true;
    }
    return false;
  }

  // --- Getter untuk LCD / status
  float    distance()   const { return (float)S_; }
  float    velocity()   const { return v_; }
  bool     stationary() const { return stationary_; }
  bool     fixOk()      const { return fix_ok_; }
  float    nextTarget() const { return last_trigger_ + cfg_.dx; }
  float    toNext()     const { float r = nextTarget() - (float)S_; return r > 0 ? r : 0; }
  uint32_t samples()    const { return k_; }
  size_t   buffered()   const { return count_; }
  size_t   capacity()   const { return cap_; }
  float    lastDt()     const { return last_dt_; }
  const Config& config() const { return cfg_; }

 private:
  void computeWindow(float s_star, uint32_t ms, SampleResult* out) {
    const float db = cfg_.db;
    double sum_ph = 0, sum_t = 0, sum_v = 0, sum_v2 = 0;
    uint16_t n = 0, n_ph = 0, n_t = 0;
    float best = 1e30f;
    int32_t blat = 0, blon = 0;

    for (size_t j = 0; j < count_; j++) {
      const Row& r = buf_[(head_ + cap_ - 1 - j) % cap_];  // dari terbaru ke terlama
      float d = fabsf(r.S - s_star);
      if (d > db) continue;                                // W = {i : |S_i - s*| <= db}
      n++;
      sum_v += r.v; sum_v2 += (double)r.v * r.v;
      if (!isnan(r.ph))   { sum_ph += r.ph;  n_ph++; }
      if (!isnan(r.temp)) { sum_t  += r.temp; n_t++; }
      if (d < best) { best = d; blat = r.lat_e7; blon = r.lon_e7; }
    }

    k_++;
    SampleResult s;
    s.k = k_;
    s.s_star = s_star;
    s.S_at = (float)S_;
    s.ms = ms;
    s.lat_e7 = blat; s.lon_e7 = blon;
    s.n = n; s.n_ph = n_ph; s.n_temp = n_t;
    s.ph_mean   = n_ph ? (float)(sum_ph / n_ph) : NAN;
    s.temp_mean = n_t  ? (float)(sum_t  / n_t)  : NAN;
    if (n) {
      double vm = sum_v / n;
      double var = sum_v2 / n - vm * vm;                   // sigma_v^2 = E[v^2] - (E[v])^2
      if (var < 0) var = 0;                                // buang galat pembulatan
      s.v_mean = (float)vm;
      s.v_var  = (float)var;
      s.high   = s.v_var < cfg_.eps_v;                     // flag = HIGH jika sigma_v^2 < eps_v
    } else {
      s.v_mean = NAN; s.v_var = NAN; s.high = false;       // jendela kosong -> LOW
    }
    if (out) *out = s;
  }

  Row*    buf_ = nullptr;
  size_t  cap_ = 0, head_ = 0, count_ = 0;
  Config  cfg_;
  double  S_ = 0.0;
  uint32_t last_ms_ = 0;
  bool    have_last_ = false;
  float   last_dt_ = 0.0f;
  float   last_trigger_ = 0.0f;
  uint32_t k_ = 0;
  uint8_t still_cnt_ = 0;
  bool    stationary_ = false;
  bool    fix_ok_ = false;
  float   v_ = 0.0f;
};

// ---------------------------------------------------------------------
//  Pembuat JSON (tanpa library). NAN ditulis sebagai null.
// ---------------------------------------------------------------------
inline int jsonNum(char* p, size_t n, const char* key, float v, int dec, bool comma = true) {
  if (isnan(v)) return snprintf(p, n, "%s\"%s\":null", comma ? "," : "", key);
  return snprintf(p, n, "%s\"%s\":%.*f", comma ? "," : "", key, dec, (double)v);
}

// Payload per sampel -> topik .../samp
inline int buildSampleJson(char* out, size_t n, const char* device_id, const SampleResult& s) {
  int len = snprintf(out, n,
      "{\"device_id\":\"%s\",\"type\":\"sample\",\"k\":%lu,\"ms\":%lu,"
      "\"lat\":%.7f,\"lon\":%.7f",
      device_id, (unsigned long)s.k, (unsigned long)s.ms,
      s.lat_e7 * 1e-7, s.lon_e7 * 1e-7);
  if (len < 0 || (size_t)len >= n) return -1;
  len += jsonNum(out + len, n - len, "s_star", s.s_star, 1);
  len += jsonNum(out + len, n - len, "S", s.S_at, 1);
  len += jsonNum(out + len, n - len, "ph", s.ph_mean, 3);
  len += jsonNum(out + len, n - len, "temp", s.temp_mean, 3);
  len += jsonNum(out + len, n - len, "v_mean", s.v_mean, 3);
  len += jsonNum(out + len, n - len, "v_var", s.v_var, 6);
  if ((size_t)len >= n) return -1;
  len += snprintf(out + len, n - len, ",\"flag\":\"%s\",\"n\":%u,\"n_ph\":%u,\"n_temp\":%u}",
                  s.high ? "HIGH" : "LOW", s.n, s.n_ph, s.n_temp);
  return ((size_t)len < n) ? len : -1;
}

// Data status berkala (heartbeat) -> topik .../stat
struct StatusInfo {
  uint32_t ms;
  bool     fix;
  uint8_t  sats;
  float    hdop;
  int32_t  lat_e7, lon_e7;
  float    spd;      // kecepatan GPS mentah (m/s)
  float    v;        // kecepatan setelah ZUPT
  bool     still;
  float    S, to_next;
  uint32_t k;
  float    ph, temp; // pembacaan sensor terkini (SEBELUM box filter)
  uint32_t buf;
  int      csq;      // kualitas sinyal SIM7600 (0..31, 99 = tidak diketahui)
  uint16_t q;        // antrean sampel belum terkirim
  uint32_t sent, fail, ack;
};

inline int buildStatusJson(char* out, size_t n, const char* device_id, const StatusInfo& s) {
  int len = snprintf(out, n,
      "{\"device_id\":\"%s\",\"type\":\"status\",\"ms\":%lu,\"fix\":%d,\"sats\":%u,"
      "\"lat\":%.7f,\"lon\":%.7f",
      device_id, (unsigned long)s.ms, s.fix ? 1 : 0, s.sats,
      s.lat_e7 * 1e-7, s.lon_e7 * 1e-7);
  if (len < 0 || (size_t)len >= n) return -1;
  len += jsonNum(out + len, n - len, "hdop", s.hdop, 2);
  len += jsonNum(out + len, n - len, "spd", s.spd, 3);
  len += jsonNum(out + len, n - len, "v", s.v, 3);
  len += jsonNum(out + len, n - len, "S", s.S, 2);
  len += jsonNum(out + len, n - len, "to_next", s.to_next, 2);
  len += jsonNum(out + len, n - len, "ph", s.ph, 3);
  len += jsonNum(out + len, n - len, "temp", s.temp, 3);
  if ((size_t)len >= n) return -1;
  len += snprintf(out + len, n - len,
      ",\"still\":%d,\"k\":%lu,\"buf\":%lu,\"csq\":%d,\"q\":%u,\"sent\":%lu,\"fail\":%lu,\"ack\":%lu}",
      s.still ? 1 : 0, (unsigned long)s.k, (unsigned long)s.buf, s.csq, s.q,
      (unsigned long)s.sent, (unsigned long)s.fail, (unsigned long)s.ack);
  return ((size_t)len < n) ? len : -1;
}

}  // namespace asamp