#pragma once
#include "types.h"
#include <array>
#include <string>
#include <unordered_map>
#include <unordered_set>

// LibCrypt subchannel side data (.sbi / .lsd). LBAs are disc LBAs (absolute
// MSF frames minus 150), matching CdRom::read_lba_.
struct CdSubqReplacement {
  std::unordered_set<int> invalid_lbas;                  // Q CRC invalid
  std::unordered_map<int, std::array<u8, 12>> overrides; // LSD valid-CRC Q
  bool empty() const { return invalid_lbas.empty() && overrides.empty(); }
};

// Return false (and leave *out empty) for a malformed file.
bool load_sbi(const std::string &path, CdSubqReplacement *out);
bool load_lsd(const std::string &path, CdSubqReplacement *out);
// Lookup order: <cue>.sbi/.lsd, then <bin>.sbi/.lsd. Returns the path used or "".
std::string load_subq_replacement_for_disc(const std::string &cue_path,
                                           const std::string &bin_path,
                                           CdSubqReplacement *out);
