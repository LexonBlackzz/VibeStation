#include "cd_subq_replacement.h"
#include <filesystem>
#include <fstream>
#include <iterator>
#include <vector>

namespace {
bool read_file(const std::string &path, std::vector<u8> &data) {
  std::ifstream f(std::filesystem::path(path), std::ios::binary);
  if (!f.is_open()) {
    return false;
  }
  data.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
  return true;
}

bool bcd_ok(u8 v) { return (v & 0x0Fu) <= 9u && (v >> 4) <= 9u; }
int from_bcd(u8 v) { return (v >> 4) * 10 + (v & 0x0Fu); }

// Absolute MSF (BCD) -> disc LBA. False if any byte is not BCD.
bool msf_to_lba(const u8 *p, int &lba) {
  if (!bcd_ok(p[0]) || !bcd_ok(p[1]) || !bcd_ok(p[2])) {
    return false;
  }
  lba = (from_bcd(p[0]) * 60 + from_bcd(p[1])) * 75 + from_bcd(p[2]) - 150;
  return true;
}

// CRC-16/CCITT, poly 0x1021, init 0, inverted; over Q bytes 0..9.
u16 q_crc(const u8 *q) {
  u16 crc = 0;
  for (int i = 0; i < 10; ++i) {
    crc ^= static_cast<u16>(q[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000u) ? static_cast<u16>((crc << 1) ^ 0x1021u)
                            : static_cast<u16>(crc << 1);
    }
  }
  return static_cast<u16>(~crc);
}
} // namespace

bool load_sbi(const std::string &path, CdSubqReplacement *out) {
  *out = {};
  std::vector<u8> d;
  if (!read_file(path, d) || d.size() < 4 || d[0] != 'S' || d[1] != 'B' ||
      d[2] != 'I' || d[3] != 0) {
    return false;
  }
  CdSubqReplacement r;
  for (size_t i = 4; i < d.size(); i += 14) {
    int lba = 0;
    if (i + 14 > d.size() || d[i + 3] != 1 || !msf_to_lba(&d[i], lba)) {
      return false;
    }
    r.invalid_lbas.insert(lba);
  }
  *out = std::move(r);
  return true;
}

bool load_lsd(const std::string &path, CdSubqReplacement *out) {
  *out = {};
  std::vector<u8> d;
  if (!read_file(path, d) || d.size() % 15 != 0) {
    return false;
  }
  CdSubqReplacement r;
  for (size_t i = 0; i < d.size(); i += 15) {
    int lba = 0;
    if (!msf_to_lba(&d[i], lba)) {
      return false;
    }
    std::array<u8, 12> q;
    for (size_t k = 0; k < 12; ++k) {
      q[k] = d[i + 3 + k];
    }
    const u16 crc = q_crc(q.data());
    if (q[10] == (crc >> 8) && q[11] == (crc & 0xFFu)) {
      r.overrides[lba] = q;
    } else {
      r.invalid_lbas.insert(lba);
    }
  }
  *out = std::move(r);
  return true;
}

std::string load_subq_replacement_for_disc(const std::string &cue_path,
                                           const std::string &bin_path,
                                           CdSubqReplacement *out) {
  *out = {};
  for (const std::string &base : {cue_path, bin_path}) {
    if (base.empty()) {
      continue;
    }
    std::filesystem::path p(base);
    for (const char *ext : {".sbi", ".lsd"}) {
      p.replace_extension(ext);
      std::error_code ec;
      if (!std::filesystem::is_regular_file(p, ec)) {
        continue;
      }
      const bool ok = (ext[1] == 's') ? load_sbi(p.string(), out)
                                      : load_lsd(p.string(), out);
      if (ok) {
        LOG_INFO("CDROM: LibCrypt subchannel data: %zu sectors from %s",
                 out->invalid_lbas.size() + out->overrides.size(),
                 p.string().c_str());
        return p.string();
      }
      LOG_WARN("CDROM: Ignoring malformed subchannel file: %s", p.string().c_str());
      // Spec: first file that exists wins.
      return "";
    }
  }
  return "";
}
