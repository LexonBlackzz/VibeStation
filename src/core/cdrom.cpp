#include "cdrom.h"
#include "interrupt.h"
#include "system.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <filesystem>
#include <sstream>
#include <unordered_map>

namespace {
constexpr u8 kHintTypeMask = 0x07u;
constexpr u8 kHintMaskAll = 0x1Fu;
constexpr int kCdIrqAssertDelayCycles = 1536;
constexpr int kCdSectorRedeliveryDelayCycles = 5000;
constexpr int kCdAsyncMinInterruptGapCycles = 1000;
constexpr int kCdAsyncRetryDelayCycles = 500;
constexpr size_t kFifoCapacity = 16u;
constexpr size_t kSectorBufferBacklog = 8u;
constexpr size_t kRawSectorBytesAfterSync = 2340u;
constexpr int kRawSectorHeaderAndDataBytes = 12 + 2048;
constexpr int kRawSectorStreamHeaderBytes = 44;

std::string trim_copy(const std::string &text) {
  const size_t begin = text.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return {};
  }
  const size_t end = text.find_last_not_of(" \t\r\n");
  return text.substr(begin, end - begin + 1u);
}

std::string upper_copy(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  return text;
}

std::string normalize_path_key(std::string path) {
  std::replace(path.begin(), path.end(), '\\', '/');
  return upper_copy(path);
}

u64 file_size_bytes(const std::string &path) {
  std::error_code ec;
  const u64 size = std::filesystem::file_size(std::filesystem::path(path), ec);
  return ec ? 0 : size;
}

bool resolve_track_layout(std::vector<CdTrack> &tracks,
                          const std::string &default_file,
                          bool &single_file, bool &monotonic_abs,
                          std::string &error) {
  if (tracks.empty()) {
    error = "No tracks found in cue";
    return false;
  }

  std::vector<std::string> file_order;
  std::unordered_map<std::string, std::string> file_path;
  std::unordered_map<std::string, int> file_sector_size;
  std::unordered_map<std::string, u64> file_bytes;

  for (CdTrack &track : tracks) {
    if (track.filename.empty()) {
      track.filename = default_file;
    }
    if (track.filename.empty()) {
      error = "Track file path is empty";
      return false;
    }
    if (track.sector_size <= 0) {
      track.sector_size = 2352;
    }

    const std::string key = normalize_path_key(track.filename);
    if (file_path.find(key) == file_path.end()) {
      const u64 bytes = file_size_bytes(track.filename);
      if (bytes == 0) {
        error = "Missing or empty track file: " + track.filename;
        return false;
      }
      file_order.push_back(key);
      file_path[key] = track.filename;
      file_sector_size[key] = track.sector_size;
      file_bytes[key] = bytes;
    }
  }

  std::unordered_map<std::string, int> file_base_abs;
  int next_base_abs = 150;
  for (const std::string &key : file_order) {
    const int sector_size = std::max(1, file_sector_size[key]);
    const int sectors =
        static_cast<int>(file_bytes[key] / static_cast<u64>(sector_size));
    if (sectors <= 0) {
      error = "Track file has no readable sectors: " + file_path[key];
      return false;
    }
    file_base_abs[key] = next_base_abs;
    next_base_abs += sectors;
  }

  single_file = (file_order.size() == 1u);
  monotonic_abs = true;
  int prev_abs = -1;
  for (CdTrack &track : tracks) {
    const std::string key = normalize_path_key(track.filename);
    const int base_abs = file_base_abs[key];
    track.index01_abs_lba = base_abs + std::max(0, track.index01_file_lba);
    track.file_bytes = file_bytes[key];
    track.index01_file_offset =
        static_cast<u64>(std::max(0, track.index01_file_lba)) *
        static_cast<u64>(std::max(1, track.sector_size));
    if (prev_abs > track.index01_abs_lba) {
      monotonic_abs = false;
    }
    prev_abs = track.index01_abs_lba;
  }

  return true;
}

bool starts_with_ci(const std::string &line, const char *prefix) {
  for (size_t i = 0; prefix[i] != '\0'; ++i) {
    if (i >= line.size()) {
      return false;
    }
    const unsigned char a = static_cast<unsigned char>(line[i]);
    const unsigned char b = static_cast<unsigned char>(prefix[i]);
    if (std::tolower(a) != std::tolower(b)) {
      return false;
    }
  }
  return true;
}

std::string parse_file_name(const std::string &line) {
  const size_t q0 = line.find('"');
  if (q0 != std::string::npos) {
    const size_t q1 = line.find('"', q0 + 1u);
    if (q1 != std::string::npos && q1 > q0 + 1u) {
      return line.substr(q0 + 1u, q1 - q0 - 1u);
    }
  }
  std::istringstream iss(line);
  std::string token;
  std::string name;
  iss >> token >> name;
  return name;
}

int parse_msf_text(const std::string &msf) {
  int mm = 0;
  int ss = 0;
  int ff = 0;
  char c0 = '\0';
  char c1 = '\0';
  std::istringstream iss(msf);
  if (!(iss >> mm >> c0 >> ss >> c1 >> ff) || c0 != ':' || c1 != ':') {
    return -1;
  }
  if (mm < 0 || ss < 0 || ff < 0) {
    return -1;
  }
  return mm * 60 * 75 + ss * 75 + ff;
}

bool is_audio_track(const CdTrack *track) {
  return track != nullptr && upper_copy(track->type) == "AUDIO";
}

bool is_mode2_track(const CdTrack *track) {
  if (track == nullptr) {
    return false;
  }
  const std::string type = upper_copy(track->type);
  return starts_with_ci(type, "MODE2/") || type == "CDI/2336";
}

struct SectorLayout {
  bool mode2 = false;
  bool has_subheader = false;
  size_t subheader_offset = 0;
  size_t user_data_offset = 0;
  size_t user_data_size = 0;
};

SectorLayout describe_sector_layout(const std::vector<u8> &raw_sector,
                                    const CdTrack *track) {
  SectorLayout layout{};
  layout.user_data_size = raw_sector.size();

  auto clamp_layout = [&]() {
    if (layout.user_data_offset > raw_sector.size()) {
      layout.user_data_offset = raw_sector.size();
    }
    if (layout.user_data_offset + layout.user_data_size > raw_sector.size()) {
      layout.user_data_size = raw_sector.size() - layout.user_data_offset;
    }
  };

  const bool mode2_track = is_mode2_track(track);
  if (raw_sector.size() >= 2352u) {
    const bool mode2_from_header = raw_sector.size() >= 16u && raw_sector[15] == 0x02u;
    layout.mode2 = mode2_track || mode2_from_header;
    if (layout.mode2) {
      layout.user_data_offset = 24u;
      layout.user_data_size = 0x800u;
      layout.has_subheader = raw_sector.size() >= 24u;
      layout.subheader_offset = 16u;
    } else {
      layout.user_data_offset = 16u;
      layout.user_data_size = 0x800u;
    }
    clamp_layout();
    return layout;
  }

  if (raw_sector.size() >= 2336u && (mode2_track || raw_sector.size() == 2336u)) {
    layout.mode2 = true;
    layout.user_data_offset = 8u;
    layout.user_data_size = 0x800u;
    layout.has_subheader = raw_sector.size() >= 8u;
    layout.subheader_offset = 0u;
    clamp_layout();
    return layout;
  }

  if (raw_sector.size() >= 2048u) {
    layout.mode2 = mode2_track;
    layout.user_data_offset = 0u;
    layout.user_data_size = 0x800u;
    clamp_layout();
    return layout;
  }

  clamp_layout();
  return layout;
}

bool read_sector_subheader(const std::vector<u8> &raw_sector,
                           const SectorLayout &layout, u8 &file, u8 &channel,
                           u8 &submode, u8 &codinginfo) {
  if (!layout.has_subheader || layout.subheader_offset + 4u > raw_sector.size()) {
    return false;
  }
  file = raw_sector[layout.subheader_offset + 0u];
  channel = raw_sector[layout.subheader_offset + 1u];
  submode = raw_sector[layout.subheader_offset + 2u];
  codinginfo = raw_sector[layout.subheader_offset + 3u];
  return true;
}

u8 clip_u8(int value) {
  return static_cast<u8>(std::clamp(value, 0, 255));
}

u8 to_bcd8(u8 value) { return static_cast<u8>(((value / 10) << 4) | (value % 10)); }

s16 sat16(s32 value) {
  if (value < -32768) {
    return -32768;
  }
  if (value > 32767) {
    return 32767;
  }
  return static_cast<s16>(value);
}

u8 irq_to_hint(u8 irq) { return static_cast<u8>(irq & kHintTypeMask); }

u16 read_le16(const std::vector<u8> &data, size_t offset) {
  if (offset + 1u >= data.size()) {
    return 0;
  }
  return static_cast<u16>(static_cast<u16>(data[offset]) |
                          (static_cast<u16>(data[offset + 1u]) << 8));
}

bool looks_like_str_header_at(const std::vector<u8> &raw_sector,
                              size_t user_offset) {
  if (user_offset + 8u > raw_sector.size()) {
    return false;
  }

  // Standard STR stream header starts with 0160h at user-data offset.
  if (read_le16(raw_sector, user_offset + 0u) != 0x0160u) {
    return false;
  }

  // Validate chunk counters to reduce false positives.
  const u16 chunk_no = read_le16(raw_sector, user_offset + 4u);
  const u16 chunks_per_frame = read_le16(raw_sector, user_offset + 6u);
  if (chunks_per_frame == 0u || chunks_per_frame > 1024u) {
    return false;
  }
  if (chunk_no >= chunks_per_frame) {
    return false;
  }
  return true;
}

bool is_probable_str_video_sector(const std::vector<u8> &raw_sector) {
  // Typical user-data offsets:
  // - MODE2/2352 : +24 (12 sync + 4 header + 8 subheader)
  // - MODE2/2336 : +8  (4 subheader + 4 copy)
  // - 2048 dumps  : +0
  static constexpr std::array<size_t, 4> kCandidateOffsets = {24u, 8u, 0u, 16u};
  for (size_t offset : kCandidateOffsets) {
    if (looks_like_str_header_at(raw_sector, offset)) {
      return true;
    }
  }
  return false;
}

// Region of the Sony license text in a sector ('A', 'E', 'I'), 0 if there is none.
// The strings are padded with spaces: "Licensed  by  Sony ... Entertainment  Amer  ica".
char license_region_in(const std::vector<u8> &raw_sector) {
  const std::string_view s(reinterpret_cast<const char *>(raw_sector.data()),
                           raw_sector.size());
  constexpr std::string_view kWord = "Entertainment";
  const size_t at = s.find("Licensed") == std::string_view::npos
                        ? std::string_view::npos
                        : s.find(kWord);
  if (at == std::string_view::npos) {
    return 0;
  }
  size_t i = at + kWord.size();
  while (i < s.size() && s[i] == ' ') {
    ++i;
  }
  if (s.compare(i, 4, "Amer") == 0) {
    return 'A';
  }
  if (s.compare(i, 4, "Euro") == 0) {
    return 'E';
  }
  return s.compare(i, 3, "Inc") == 0 ? 'I' : 0;
}

std::vector<u8> make_error_response(u8 stat, u8 error_code) {
  return {static_cast<u8>(stat | 0x01u), error_code};
}

void lba_to_msf_bcd(int abs_lba, u8 &mm, u8 &ss, u8 &ff) {
  const int lba = std::max(0, abs_lba);
  const int m = lba / (60 * 75);
  const int s = (lba / 75) % 60;
  const int f = lba % 75;
  mm = to_bcd8(clip_u8(m % 100));
  ss = to_bcd8(clip_u8(s));
  ff = to_bcd8(clip_u8(f));
}

constexpr std::array<s32, 4> kXaPosFilter = {0, 60, 115, 98};
constexpr std::array<s32, 4> kXaNegFilter = {0, 0, -52, -55};

int xa_shift_from_header(u8 header) {
  int shift = static_cast<int>(header & 0x0Fu);
  // Reserved values 13..15 behave like 9 on real hardware.
  if (shift > 12) {
    shift = 9;
  }
  return shift;
}

int xa_sign_extend_4(u8 value) {
  int sample = static_cast<int>(value & 0x0Fu);
  if ((sample & 0x08) != 0) {
    sample -= 0x10;
  }
  return sample;
}

int xa_sign_extend_8(u8 value) {
  return static_cast<int>(static_cast<s8>(value));
}

s16 xa_decode_sample(int packed_sample, bool eight_bit, int shift,
                     int filter, s32 &old, s32 &older) {
  const int clamped_filter = std::clamp(filter, 0, 3);
  const s32 f0 = kXaPosFilter[static_cast<size_t>(clamped_filter)];
  const s32 f1 = kXaNegFilter[static_cast<size_t>(clamped_filter)];

  s32 sample = static_cast<s32>(packed_sample) << (eight_bit ? 8 : 12);
  sample >>= shift;
  sample += ((old * f0) + (older * f1) + 32) >> 6;
  sample = std::clamp<s32>(sample, -32768, 32767);

  older = old;
  old = sample;
  return static_cast<s16>(sample);
}
} // namespace

void CdRom::reset() {
  index_reg_ = 0;
  interrupt_enable_ = 0;
  interrupt_flag_ = 0;

  param_fifo_.clear();
  response_fifo_.clear();
  response_index_ = 0;

  data_buffer_.clear();
  queued_sector_buffers_.clear();
  last_sector_payload_.clear();
  last_sector_had_data_ = false;
  last_sector_realtime_stream_ = false;
  last_sector_location_ = {};
  last_sector_location_valid_ = false;
  last_sector_lba_ = -1;
  last_valid_subq_lba_ = -1;
  active_data_lba_ = -1;
  active_data_realtime_stream_ = false;
  active_data_stream_header_consumed_ = false;
  data_index_ = 0;
  data_ready_ = false;
  data_request_ = false;

  state_ = State::Idle;
  pending_seek_ = PendingSeek::None;
  pending_second_ = {};
  pending_async_irq_ = {};
  pending_irqs_.clear();

  seek_mm_ = 0;
  seek_ss_ = 0;
  seek_ff_ = 0;
  read_lba_ = 0;
  stream_generation_ = 0;
  stream_start_lba_ = -1;
  pending_cycles_ = 0;
  read_period_cycles_ = read_period_for_mode();
  command_busy_ = false;
  command_busy_cycles_ = 0;
  last_command_ = 0;
  last_irq_code_ = 0;
  mode_ = 0x20u;
  filter_file_ = 0;
  filter_channel_ = 0;
  host_audio_regs_.fill(0);
  host_audio_apply_ = 0;

  command_counter_ = 0;
  command_hist_.fill(0);
  sector_counter_ = 0;
  saw_read_command_ = false;
  saw_getid_ = false;
  saw_setloc_ = false;
  saw_seekl_ = false;
  saw_readn_or_reads_ = false;
  saw_sector_visible_ = false;
  read_command_count_ = 0;
  irq_int1_count_ = 0;
  irq_int2_count_ = 0;
  irq_int3_count_ = 0;
  irq_int4_count_ = 0;
  irq_int5_count_ = 0;
  read_buffer_stall_count_ = 0;
  response_promotion_count_ = 0;
  status_e0_poll_count_ = 0;
  status_e0_streak_max_ = 0;
  status_e0_streak_current_ = 0;

  seek_target_lba_ = 0;
  seek_target_valid_ = false;
  seek_complete_ = false;
  read_whole_sector_ = true;
  pending_read_start_ = false;
  read_startup_pending_ = false;
  pending_reads_mode_ = false;
  cdda_playing_ = false;
  cdda_cmd_muted_ = false;
  cdda_adp_muted_ = false;
  adpcm_busy_cycles_ = 0;
  irq_line_request_pending_ = false;
  irq_line_delay_cycles_ = 0;
  sector_redelivery_pending_ = false;
  sector_redelivery_delay_cycles_ = 0;
  last_irq_clear_cycle_ = 0;
  last_data_read_cycle_ = 0;

  atv_pending_ = {0x80u, 0x00u, 0x80u, 0x00u};
  atv_active_ = atv_pending_;
  xa_hist1_ = {};
  xa_hist2_ = {};
  xa_stream_valid_ = false;
  xa_stream_file_ = 0;
  xa_stream_channel_ = 0;
  insert_probe_active_ = false;
  insert_probe_delay_cycles_ = 0;
  insert_probe_stage_ = 0;

  motor_on_ = false;
  shell_open_ = false;
  seek_error_ = false;
  id_error_ = false;
}

namespace {

// Track for an image given without a cue sheet. A size that divides by 2048 is a
// cooked data dump (.iso) unless it also divides by 2352 and the file starts with
// the CD sync pattern; anything else is a raw 2352-byte image.
CdTrack make_cueless_track(const std::string &filename) {
  CdTrack track;
  track.number = 1;
  track.type = "MODE2/2352";
  track.filename = filename;
  track.sector_size = 2352;
  track.index01_file_lba = 0;
  track.index01_abs_lba = 150;
  track.index01_file_offset = 0;
  const u64 bytes = file_size_bytes(filename);
  static const u8 kSync[12] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                               0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
  u8 head[12] = {};
  std::ifstream probe(std::filesystem::path(filename), std::ios::binary);
  const bool raw_sync = probe.read(reinterpret_cast<char *>(head), sizeof(head)) &&
                        std::equal(head, head + 12, kSync);
  if (bytes != 0 && bytes % 2048u == 0 && (bytes % 2352u != 0 || !raw_sync)) {
    track.type = "MODE1/2048";
    track.sector_size = 2048;
  }
  return track;
}

} // namespace

bool CdRom::load_bin_cue(const std::string &bin_path,
                         const std::string &cue_path) {
  if (bin_file_.is_open()) {
    bin_file_.close();
  }
  extra_file_.close();
  extra_file_path_.clear();
  tracks_.clear();
  disc_loaded_ = false;
  track_map_valid_ = false;
  resolved_disc_path_.clear();
  subq_ = {};
  bin_size_ = 0;

  std::filesystem::path cue_dir;
  if (!cue_path.empty()) {
    const std::filesystem::path cue_fs(cue_path);
    cue_dir = cue_fs.parent_path();
    if (!parse_cue(cue_path, cue_dir.string())) {
      LOG_ERROR("CDROM: Failed to parse CUE file: %s", cue_path.c_str());
      return false;
    }
  }

  std::filesystem::path bin_fs(bin_path);
  if (bin_fs.empty() && !tracks_.empty() && !tracks_.front().filename.empty()) {
    bin_fs = tracks_.front().filename;
  }
  if (!bin_fs.empty() && !bin_fs.is_absolute() && !cue_dir.empty()) {
    bin_fs = cue_dir / bin_fs;
  }

  if (bin_fs.empty()) {
    LOG_ERROR("CDROM: No BIN image specified");
    return false;
  }

  if (tracks_.empty()) {
    tracks_.push_back(make_cueless_track(bin_fs.string()));
  }

  std::string layout_error;
  bool monotonic = true;
  const std::string default_file =
      !tracks_.front().filename.empty() ? tracks_.front().filename : bin_fs.string();
  bool unused_single_file = true;
  if (!resolve_track_layout(tracks_, default_file, unused_single_file, monotonic,
                            layout_error)) {
    LOG_ERROR("CDROM: Invalid CUE track layout: %s", layout_error.c_str());
    return false;
  }

  const std::filesystem::path primary_fs = tracks_.front().filename.empty()
                                               ? bin_fs
                                               : std::filesystem::path(tracks_.front().filename);
  bin_file_.open(primary_fs, std::ios::binary);
  if (!bin_file_.is_open()) {
    LOG_ERROR("CDROM: Failed opening BIN image: %s", primary_fs.string().c_str());
    return false;
  }
  bin_size_ = file_size_bytes(primary_fs.string());

  resolved_disc_path_ = primary_fs.string();
  disc_loaded_ = true;
  grim_disc_scanned_ = false; // a new disc gets its own file system scan
  track_map_valid_ = monotonic;
  load_subq_replacement_for_disc(cue_path, resolved_disc_path_, &subq_);

  reset();
  notify_disc_inserted();
  LOG_INFO("CDROM: Loaded disc - %zu track(s) from %s", tracks_.size(),
           resolved_disc_path_.c_str());
  if (!track_map_valid_) {
    LOG_WARN("CDROM: Track map is non-monotonic; compatibility may be reduced");
  }
  return true;
}

bool CdRom::swap_disc_image(const std::string &bin_path,
                            const std::string &cue_path) {
  const std::vector<CdTrack> old_tracks = tracks_;
  const std::string old_resolved_disc_path = resolved_disc_path_;
  const bool old_track_map_valid = track_map_valid_;
  const bool old_disc_loaded = disc_loaded_;
  const u64 old_bin_size = bin_size_;

  auto restore_previous_disc = [&]() {
    tracks_ = old_tracks;
    resolved_disc_path_ = old_resolved_disc_path;
    track_map_valid_ = old_track_map_valid;
    disc_loaded_ = old_disc_loaded;
    bin_size_ = old_bin_size;
    if (!old_resolved_disc_path.empty()) {
      bin_file_.clear();
      bin_file_.open(old_resolved_disc_path, std::ios::binary);
    }
  };

  if (bin_file_.is_open()) {
    bin_file_.close();
  }
  extra_file_.close();
  extra_file_path_.clear();

  std::vector<CdTrack> parsed_tracks;
  std::filesystem::path cue_dir;
  std::filesystem::path bin_fs(bin_path);
  tracks_.clear();

  if (!cue_path.empty()) {
    const std::filesystem::path cue_fs(cue_path);
    cue_dir = cue_fs.parent_path();
    if (!parse_cue(cue_path, cue_dir.string())) {
      restore_previous_disc();
      LOG_ERROR("CDROM: Failed to parse CUE file for live insert: %s",
                cue_path.c_str());
      return false;
    }
    parsed_tracks = tracks_;
  }

  if (bin_fs.empty() && !parsed_tracks.empty() &&
      !parsed_tracks.front().filename.empty()) {
    bin_fs = parsed_tracks.front().filename;
  }
  if (!bin_fs.empty() && !bin_fs.is_absolute() && !cue_dir.empty()) {
    bin_fs = cue_dir / bin_fs;
  }
  if (bin_fs.empty()) {
    restore_previous_disc();
    LOG_ERROR("CDROM: No BIN image specified for live insert");
    return false;
  }

  if (parsed_tracks.empty()) {
    parsed_tracks.push_back(make_cueless_track(bin_fs.string()));
  }

  std::string layout_error;
  bool monotonic = true;
  bool unused_single_file = true;
  const std::string default_file = !parsed_tracks.front().filename.empty()
                                       ? parsed_tracks.front().filename
                                       : bin_fs.string();
  if (!resolve_track_layout(parsed_tracks, default_file, unused_single_file, monotonic,
                            layout_error)) {
    restore_previous_disc();
    LOG_ERROR("CDROM: Invalid CUE track layout for live insert: %s",
              layout_error.c_str());
    return false;
  }

  const std::filesystem::path primary_fs =
      parsed_tracks.front().filename.empty()
          ? bin_fs
          : std::filesystem::path(parsed_tracks.front().filename);
  std::ifstream replacement_bin(primary_fs, std::ios::binary);
  if (!replacement_bin.is_open()) {
    restore_previous_disc();
    LOG_ERROR("CDROM: Failed opening BIN image for live insert: %s",
              primary_fs.string().c_str());
    return false;
  }

  tracks_ = std::move(parsed_tracks);
  bin_file_ = std::move(replacement_bin);
  resolved_disc_path_ = primary_fs.string();
  bin_size_ = file_size_bytes(primary_fs.string());
  disc_loaded_ = true;
  grim_disc_scanned_ = false; // a new disc gets its own file system scan
  track_map_valid_ = monotonic;
  load_subq_replacement_for_disc(cue_path, resolved_disc_path_, &subq_);
  last_valid_subq_lba_ = -1;

  // Keep controller configuration (notably IRQ enable) intact for hot-swap,
  // but clear in-flight transfer/decoder state from the previous disc.
  state_ = State::Idle;
  pending_seek_ = PendingSeek::None;
  pending_second_ = {};
  pending_async_irq_ = {};
  pending_irqs_.clear();
  param_fifo_.clear();
  response_fifo_.clear();
  response_index_ = 0;
  data_buffer_.clear();
  queued_sector_buffers_.clear();
  last_sector_payload_.clear();
  last_sector_had_data_ = false;
  last_sector_realtime_stream_ = false;
  last_sector_location_ = {};
  last_sector_location_valid_ = false;
  last_sector_lba_ = -1;
  active_data_realtime_stream_ = false;
  active_data_stream_header_consumed_ = false;
  data_index_ = 0;
  data_ready_ = false;
  data_request_ = false;
  command_busy_ = false;
  command_busy_cycles_ = 0;
  seek_mm_ = 0;
  seek_ss_ = 0;
  seek_ff_ = 0;
  read_lba_ = 0;
  stream_generation_ = 0;
  stream_start_lba_ = -1;
  pending_cycles_ = 0;
  seek_target_lba_ = 0;
  seek_target_valid_ = false;
  seek_complete_ = false;
  pending_read_start_ = false;
  read_startup_pending_ = false;
  pending_reads_mode_ = false;
  cdda_playing_ = false;
  seek_error_ = false;
  id_error_ = false;
  shell_open_ = false;
  motor_on_ = true;
  adpcm_busy_cycles_ = 0;
  xa_hist1_ = {};
  xa_hist2_ = {};
  xa_stream_valid_ = false;
  xa_stream_file_ = 0;
  xa_stream_channel_ = 0;
  interrupt_flag_ = 0;
  refresh_irq_line();
  last_irq_clear_cycle_ = 0;
  last_data_read_cycle_ = 0;

  LOG_INFO("CDROM: Live inserted disc - %zu track(s) from %s", tracks_.size(),
           resolved_disc_path_.c_str());
  if (!track_map_valid_) {
    LOG_WARN("CDROM: Track map is non-monotonic; compatibility may be reduced");
  }
  return true;
}

void CdRom::unload_disc() {
  if (bin_file_.is_open()) {
    bin_file_.close();
  }
  extra_file_.close();
  extra_file_path_.clear();
  tracks_.clear();
  disc_loaded_ = false;
  track_map_valid_ = false;
  resolved_disc_path_.clear();
  subq_ = {};
  last_valid_subq_lba_ = -1;
  bin_size_ = 0;
}

void CdRom::notify_disc_inserted() {
  if (!disc_loaded_) {
    return;
  }
  shell_open_ = false;
  seek_error_ = false;
  id_error_ = false;
  motor_on_ = true;
  // Issue a light-weight probe sequence after hot-insert so BIOS/game-side
  // polling sees the same command cadence as on hardware.
  insert_probe_active_ = true;
  insert_probe_delay_cycles_ = 1;
  insert_probe_stage_ = 0;
}

bool CdRom::parse_cue(const std::string &cue_path, const std::string &bin_dir) {
  std::ifstream cue(cue_path);
  if (!cue.is_open()) {
    return false;
  }

  tracks_.clear();
  std::string current_file;
  CdTrack *current_track = nullptr;
  std::string line;
  while (std::getline(cue, line)) {
    line = trim_copy(line);
    if (line.empty()) {
      continue;
    }

    if (starts_with_ci(line, "FILE")) {
      current_file = parse_file_name(line);
      if (!current_file.empty() && !bin_dir.empty()) {
        std::filesystem::path fp(current_file);
        if (!fp.is_absolute()) {
          fp = std::filesystem::path(bin_dir) / fp;
          current_file = fp.string();
        }
      }
      continue;
    }

    if (starts_with_ci(line, "TRACK")) {
      std::istringstream iss(line);
      std::string token;
      int number = 0;
      std::string type;
      iss >> token >> number >> type;
      if (number <= 0 || type.empty()) {
        current_track = nullptr;
        continue;
      }

      CdTrack track;
      track.number = number;
      track.type = upper_copy(type);
      track.filename = current_file;
      if (track.type == "MODE1/2048" || track.type == "MODE2/2048") {
        track.sector_size = 2048;
      } else if (track.type == "MODE2/2336" || track.type == "CDI/2336") {
        track.sector_size = 2336;
      } else {
        track.sector_size = 2352;
      }
      tracks_.push_back(track);
      current_track = &tracks_.back();
      continue;
    }

    if (current_track == nullptr) {
      continue;
    }

    if (starts_with_ci(line, "PREGAP")) {
      std::istringstream iss(line);
      std::string token;
      std::string msf;
      iss >> token >> msf;
      const int pregap = parse_msf_text(msf);
      if (pregap >= 0) {
        current_track->pregap_sectors = pregap;
      }
      continue;
    }

    if (starts_with_ci(line, "INDEX")) {
      std::istringstream iss(line);
      std::string token;
      int index_num = 0;
      std::string msf;
      iss >> token >> index_num >> msf;
      if (index_num == 1) {
        const int lba = parse_msf_text(msf);
        if (lba >= 0) {
          current_track->index01_file_lba = lba;
        }
      }
      continue;
    }
  }

  return !tracks_.empty();
}

u8 CdRom::stat_byte() const {
  u8 stat = 0;
  if (cdda_playing_) {
    stat |= 0x80u;
  } else if (state_ == State::Seeking) {
    stat |= 0x40u;
  } else if (state_ == State::Reading) {
    stat |= 0x20u;
  }
  if (shell_open_ || !disc_loaded_) {
    stat |= 0x10u;
  }
  if (id_error_) {
    stat |= 0x08u;
  }
  if (seek_error_) {
    stat |= 0x04u;
  }
  if (motor_on_) {
    stat |= 0x02u;
  }
  return stat;
}

constexpr int kInvalidLba = -1000000;

int CdRom::msf_to_lba(u8 mm, u8 ss, u8 ff) const {
  const int m = from_bcd(mm);
  const int s = from_bcd(ss);
  const int f = from_bcd(ff);
  if (m < 0 || s < 0 || s >= 60 || f < 0 || f >= 75) {
    return kInvalidLba;
  }
  return (m * 60 * 75 + s * 75 + f) - 150;
}

int CdRom::read_period_for_mode() const {
  const bool double_speed = (mode_ & 0x80u) != 0;
  return static_cast<int>(psx::CPU_CLOCK_HZ / (double_speed ? 150u : 75u));
}

int CdRom::command_busy_for(u8 cmd) const {
  // These represent the minimum delay between successive commands on real
  // PS1 hardware. Games depend on accurate command busy times to avoid
  // issuing commands before the drive has finished processing the previous one.
  switch (cmd) {
  case 0x01: // GetStat
    return 15000;
  case 0x02: // Setloc
    return 15000;
  case 0x03: // Play
    return 15000;
  case 0x06: // ReadN
    return 15000;
  case 0x09: // Pause
    return 15000;
  case 0x0A: // Init
    return 15000;
  case 0x10: // GetlocL
    return 15000;
  case 0x11: // GetlocP
    return 15000;
  case 0x12: // Setsession
    return 15000;
  case 0x15: // SeekL
  case 0x16: // SeekP
    return 24000;
  case 0x1A: // GetID
    return 56000;
  case 0x1B: // ReadS
    return 15000;
  case 0x1E: // ReadTOC
    return 15000;
  case 0x0E: // Setmode
    return 15000;
  default:
    return 15000;
  }
}

void CdRom::refresh_read_period() {
  read_period_cycles_ = std::max(1, read_period_for_mode());
}

void CdRom::schedule_second_response(int delay_cycles, u8 irq,
                                     std::vector<u8> response) {
  pending_second_.active = true;
  pending_second_.delay = std::max(1, delay_cycles);
  pending_second_.irq = irq;
  pending_second_.response = std::move(response);
}

// Head travel plus settling, ~200 ms at 33.8688 MHz.
constexpr int kSeekCycles = 6774000;

void CdRom::start_read_stream(bool reads_mode) {
  pending_seek_ = PendingSeek::None;
  clear_read_buffers_for_new_stream();
  ++stream_generation_;
  stream_start_lba_ = seek_target_valid_ ? seek_target_lba_ : read_lba_;
  last_sector_location_valid_ = false;
  last_sector_lba_ = -1;
  pending_reads_mode_ = reads_mode;
  read_startup_pending_ = true;
  if (g_log_fmv_diagnostics) {
    static u32 read_start_log_count = 0;
    if (read_start_log_count < 128u) {
      ++read_start_log_count;
      LOG_WARN(
          "CDROM: Read%s start read_lba=%d seek_valid=%u seek_target=%d mode=0x%02X whole=%u",
          reads_mode ? "S" : "N", read_lba_, seek_target_valid_ ? 1u : 0u,
          seek_target_lba_, mode_, read_whole_sector_ ? 1u : 0u);
    }
  }
  if (seek_target_valid_ && seek_target_lba_ != read_lba_) {
    state_ = State::Seeking;
    pending_read_start_ = true;
    // Real PS1 CD-ROM seek + spin-up takes 200-900ms depending on seek
    // distance. Use ~200ms (6,774,000 cycles) for short seeks.
    // Games depend on this delay to set up their sector handlers before
    // the first data IRQ arrives. Delivering sectors too early causes
    // FMV streams to skip frame headers and gameplay data corruption.
    pending_cycles_ = kSeekCycles;
  } else {
    state_ = State::Reading;
    pending_read_start_ = false;
    pending_cycles_ = std::max(1, read_period_cycles_);
  }
  cdda_playing_ = false;
  seek_complete_ = false;
  saw_read_command_ = true;
  saw_readn_or_reads_ = true;
}

const CdTrack *CdRom::track_for_lba(int lba) const {
  if (tracks_.empty()) {
    return nullptr;
  }
  const int abs_lba = lba + 150;
  const CdTrack *track = &tracks_.front();
  for (const CdTrack &candidate : tracks_) {
    if (abs_lba >= candidate.index01_abs_lba) {
      track = &candidate;
    } else {
      break;
    }
  }
  return track;
}

int CdRom::track_end_lba(const CdTrack *track) const {
  if (track == nullptr) {
    return -1;
  }
  auto it = std::find_if(tracks_.begin(), tracks_.end(),
                         [track](const CdTrack &entry) { return &entry == track; });
  if (it == tracks_.end()) {
    return -1;
  }
  const size_t idx = static_cast<size_t>(std::distance(tracks_.begin(), it));
  if (idx + 1u < tracks_.size()) {
    return tracks_[idx + 1u].index01_abs_lba - 151;
  }
  // Runs for every sector read: use the size measured at load, not a host file query.
  const u64 file_bytes = track->filename.empty() ? bin_size_
                         : track->file_bytes != 0 ? track->file_bytes
                                                  : file_size_bytes(track->filename);
  const int sectors =
      static_cast<int>(file_bytes / static_cast<u64>(std::max(1, track->sector_size)));
  const int rel_len = std::max(1, sectors - track->index01_file_lba);
  return (track->index01_abs_lba - 150) + rel_len - 1;
}

bool CdRom::read_raw_sector_for_lba(int psx_lba, std::vector<u8> &raw_sector,
                                    const CdTrack **track_out) {
  raw_sector.clear();
  if (!disc_loaded_) {
    return false;
  }

  const CdTrack *track = track_for_lba(psx_lba);
  if (track_out != nullptr) {
    *track_out = track;
  }
  if (track == nullptr) {
    return false;
  }

  const int sector_size = std::max(1, track->sector_size);
  auto synthesize_sector = [&raw_sector, sector_size]() {
    raw_sector.assign(static_cast<size_t>(sector_size), 0xFFu);
    return true;
  };

  const int rel = psx_lba - (track->index01_abs_lba - 150);
  if (rel < 0) {
    return synthesize_sector();
  }

  const int file_lba = track->index01_file_lba + rel;
  if (file_lba < 0) {
    return synthesize_sector();
  }

  const u64 offset = static_cast<u64>(file_lba) * static_cast<u64>(sector_size);
  const std::string target_path =
      !track->filename.empty() ? track->filename : resolved_disc_path_;
  if (target_path.empty()) {
    return synthesize_sector();
  }

  std::ifstream *stream = nullptr;
  u64 target_size = 0;

  const bool use_primary =
      !resolved_disc_path_.empty() &&
      normalize_path_key(target_path) == normalize_path_key(resolved_disc_path_) &&
      bin_file_.is_open();
  if (use_primary) {
    stream = &bin_file_;
    target_size = bin_size_;
  } else {
    // Other track files (multi-file cues, e.g. one file per CD audio track) stay open:
    // reopening and measuring the file for every sector cost a host file query each.
    if (extra_file_path_ != target_path || !extra_file_.is_open()) {
      extra_file_.close();
      extra_file_.clear();
      extra_file_.open(std::filesystem::path(target_path), std::ios::binary);
      extra_file_path_ = target_path;
    }
    if (!extra_file_.is_open()) {
      extra_file_path_.clear();
      return synthesize_sector();
    }
    stream = &extra_file_;
    target_size = track->filename == target_path && track->file_bytes != 0
                      ? track->file_bytes
                      : file_size_bytes(target_path);
  }

  if (target_size > 0 &&
      offset + static_cast<u64>(sector_size) > target_size) {
    return synthesize_sector();
  }

  raw_sector.resize(static_cast<size_t>(sector_size));
  stream->clear();
  stream->seekg(static_cast<std::streamoff>(offset), std::ios::beg);
  if (!stream->good()) {
    return synthesize_sector();
  }
  stream->read(reinterpret_cast<char *>(raw_sector.data()), sector_size);
  if (stream->gcount() == sector_size) {
    grim_disc_apply(psx_lba, raw_sector, track);
    return true;
  }

  const std::streamsize got = std::max<std::streamsize>(stream->gcount(), 0);
  raw_sector.resize(static_cast<size_t>(sector_size), 0xFFu);
  if (static_cast<size_t>(got) < raw_sector.size()) {
    std::fill(raw_sector.begin() + got, raw_sector.end(), 0xFFu);
  }
  grim_disc_apply(psx_lba, raw_sector, track);
  return true;
}

void CdRom::set_disc_reaper(const GrimDiscReaperConfig &cfg) {
  std::lock_guard<std::mutex> lock(grim_disc_mutex_);
  grim_disc_cfg_ = cfg;
}

std::string CdRom::disc_reaper_boot_name() const {
  std::lock_guard<std::mutex> lock(grim_disc_mutex_);
  return grim_disc_scanned_ ? grim_disc_layout_.boot_name : std::string();
}

// Grim Reaper disc corruption, applied to every sector read from the image (data, XA
// and CD audio all come through read_raw_sector_for_lba). The file system is scanned
// once per disc, the first time corruption is active, to keep it and the boot
// executable intact.
void CdRom::grim_disc_apply(int psx_lba, std::vector<u8> &raw_sector, const CdTrack *track) {
  if (grim_disc_scanning_) {
    return; // the scan itself reads clean sectors
  }
  GrimDiscReaperConfig cfg;
  {
    std::lock_guard<std::mutex> lock(grim_disc_mutex_);
    cfg = grim_disc_cfg_;
  }
  if (!cfg.enabled || (cfg.start_frame > 0 && sys_ != nullptr &&
                       sys_->boot_diag().frame_counter < cfg.start_frame)) {
    return;
  }
  if (!grim_disc_scanned_) {
    grim_disc_scanning_ = true;
    GrimDiscLayout layout = grim_disc_scan([this](int lba, u8 *user) {
      std::vector<u8> raw;
      const CdTrack *t = nullptr;
      if (!read_raw_sector_for_lba(lba, raw, &t) || is_audio_track(t)) {
        return false;
      }
      size_t at = 0;
      if (raw.size() >= 2352u) {
        at = raw[15] == 2 ? 24u : raw[15] == 1 ? 16u : 0u;
        if (at == 0) {
          return false;
        }
      } else if (raw.size() < 2048u) {
        return false;
      }
      std::copy(raw.begin() + static_cast<std::ptrdiff_t>(at),
                raw.begin() + static_cast<std::ptrdiff_t>(at + 2048u), user);
      return true;
    });
    grim_disc_scanning_ = false;
    std::lock_guard<std::mutex> lock(grim_disc_mutex_);
    grim_disc_layout_ = std::move(layout);
    grim_disc_scanned_ = true;
  }
  const size_t hits = grim_disc_corrupt_sector(raw_sector.data(), raw_sector.size(), is_audio_track(track),
                                               psx_lba, cfg, grim_disc_layout_);
  grim_disc_hits_.fetch_add(hits, std::memory_order_relaxed);
}

bool CdRom::cd_audio_muted() const { return cdda_cmd_muted_ || cdda_adp_muted_; }

void CdRom::apply_host_audio_matrix(std::vector<s16> &samples) const {
  if (samples.size() < 2u) {
    return;
  }

  const s32 ll = static_cast<s32>(atv_active_[0]);
  const s32 lr = static_cast<s32>(atv_active_[3]);
  const s32 rl = static_cast<s32>(atv_active_[1]);
  const s32 rr = static_cast<s32>(atv_active_[2]);
  for (size_t i = 0; i + 1u < samples.size(); i += 2u) {
    const s32 l = samples[i + 0u];
    const s32 r = samples[i + 1u];
    const s32 out_l = ((l * ll) + (r * lr)) / 0x80;
    const s32 out_r = ((l * rl) + (r * rr)) / 0x80;
    samples[i + 0u] = sat16(out_l);
    samples[i + 1u] = sat16(out_r);
  }
}

bool CdRom::stream_cdda_sector() {
  std::vector<u8> raw;
  const CdTrack *track = nullptr;
  if (!read_raw_sector_for_lba(read_lba_, raw, &track)) {
    return false;
  }
  if (raw.size() < 2352u || !is_audio_track(track)) {
    return true;
  }

  if (!cd_audio_muted() && sys_ != nullptr) {
    std::vector<s16> samples;
    samples.reserve(raw.size() / 2u);
    for (size_t i = 0; i + 3u < raw.size(); i += 4u) {
      const s16 l = static_cast<s16>(static_cast<u16>(raw[i + 0u]) |
                                     (static_cast<u16>(raw[i + 1u]) << 8));
      const s16 r = static_cast<s16>(static_cast<u16>(raw[i + 2u]) |
                                     (static_cast<u16>(raw[i + 3u]) << 8));
      samples.push_back(l);
      samples.push_back(r);
    }
    apply_host_audio_matrix(samples);
    sys_->push_cd_audio_samples(samples, 44100u);
  }
  return true;
}

void CdRom::maybe_decode_xa_audio(const std::vector<u8> &raw_sector,
                                  const CdTrack *track) {
  if ((mode_ & 0x40u) == 0) {
    return;
  }
  const SectorLayout layout = describe_sector_layout(raw_sector, track);
  if (!layout.mode2) {
    return;
  }
  if (is_probable_str_video_sector(raw_sector)) {
    return;
  }

  u8 file = 0;
  u8 channel = 0;
  u8 submode = 0;
  u8 codinginfo = 0;
  if (!read_sector_subheader(raw_sector, layout, file, channel, submode, codinginfo)) {
    return;
  }
  // Treat sectors tagged as Video as non-audio, even if bit2 is noisy.
  // Some streams carry imperfect submode flags; decoding those as XA can
  // consume video payload and make MDEC appear to stall.
  if ((submode & 0x04u) == 0 || (submode & 0x02u) != 0) {
    return;
  }

  if ((mode_ & 0x08u) != 0 &&
      (file != filter_file_ || channel != filter_channel_)) {
    return;
  }

  const bool stream_changed =
      !xa_stream_valid_ || xa_stream_file_ != file || xa_stream_channel_ != channel;
  if (stream_changed) {
    xa_hist1_ = {};
    xa_hist2_ = {};
  }
  xa_stream_valid_ = true;
  xa_stream_file_ = file;
  xa_stream_channel_ = channel;
  adpcm_busy_cycles_ = std::max(adpcm_busy_cycles_, read_period_cycles_);

  const bool stereo = (codinginfo & 0x03u) == 0x01u;
  const bool sample_rate_18900 = (codinginfo & 0x04u) != 0;
  const u8 bits_per_sample = static_cast<u8>((codinginfo >> 4) & 0x03u);
  const bool eight_bit = (bits_per_sample == 0x01u);
  const bool four_bit = (bits_per_sample == 0x00u);
  const u32 sample_rate = sample_rate_18900 ? 18900u : 37800u;

  if (!four_bit && !eight_bit) {
    static bool warned_bad_bps = false;
    if (!warned_bad_bps && g_log_fmv_diagnostics) {
      LOG_WARN("CDROM: XA unsupported bits-per-sample coding=%u", bits_per_sample);
      warned_bad_bps = true;
    }
    return;
  }

  const size_t decode_base = layout.user_data_offset;
  if (!cd_audio_muted() && sys_ != nullptr &&
      raw_sector.size() >= (decode_base + 18u * 128u)) {
    std::vector<s16> samples;

    if (stereo) {
      const size_t blocks_per_group = four_bit ? 4u : 2u;
      samples.reserve(18u * blocks_per_group * 28u * 2u);

      s32 old_l = xa_hist1_[0];
      s32 older_l = xa_hist2_[0];
      s32 old_r = xa_hist1_[1];
      s32 older_r = xa_hist2_[1];

      for (size_t group = 0; group < 18u; ++group) {
        const size_t base = decode_base + group * 128u;
        for (size_t blk = 0; blk < blocks_per_group; ++blk) {
          if (four_bit) {
            const u8 header_l = raw_sector[base + 4u + blk * 2u + 0u];
            const u8 header_r = raw_sector[base + 4u + blk * 2u + 1u];
            const int shift_l = xa_shift_from_header(header_l);
            const int shift_r = xa_shift_from_header(header_r);
            const int filter_l = static_cast<int>((header_l >> 4) & 0x03u);
            const int filter_r = static_cast<int>((header_r >> 4) & 0x03u);

            for (size_t j = 0; j < 28u; ++j) {
              const u8 packed = raw_sector[base + 16u + blk + j * 4u];
              const int t_l = xa_sign_extend_4(static_cast<u8>(packed & 0x0Fu));
              const int t_r = xa_sign_extend_4(static_cast<u8>((packed >> 4) & 0x0Fu));
              const s16 s_l = xa_decode_sample(t_l, false, shift_l, filter_l,
                                               old_l, older_l);
              const s16 s_r = xa_decode_sample(t_r, false, shift_r, filter_r,
                                               old_r, older_r);
              samples.push_back(s_l);
              samples.push_back(s_r);
            }
          } else {
            const u8 header_l = raw_sector[base + 4u + blk * 2u + 0u];
            const u8 header_r = raw_sector[base + 4u + blk * 2u + 1u];
            const int shift_l = xa_shift_from_header(header_l);
            const int shift_r = xa_shift_from_header(header_r);
            const int filter_l = static_cast<int>((header_l >> 4) & 0x03u);
            const int filter_r = static_cast<int>((header_r >> 4) & 0x03u);

            for (size_t j = 0; j < 28u; ++j) {
              const u32 packed = static_cast<u32>(raw_sector[base + 16u + j * 4u + 0u]) |
                                 (static_cast<u32>(raw_sector[base + 16u + j * 4u + 1u]) << 8) |
                                 (static_cast<u32>(raw_sector[base + 16u + j * 4u + 2u]) << 16) |
                                 (static_cast<u32>(raw_sector[base + 16u + j * 4u + 3u]) << 24);
              const int t_l = xa_sign_extend_8(
                  static_cast<u8>((packed >> (blk * 16u + 0u)) & 0xFFu));
              const int t_r = xa_sign_extend_8(
                  static_cast<u8>((packed >> (blk * 16u + 8u)) & 0xFFu));
              const s16 s_l = xa_decode_sample(t_l, true, shift_l, filter_l,
                                               old_l, older_l);
              const s16 s_r = xa_decode_sample(t_r, true, shift_r, filter_r,
                                               old_r, older_r);
              samples.push_back(s_l);
              samples.push_back(s_r);
            }
          }
        }
      }

      xa_hist1_[0] = sat16(old_l);
      xa_hist2_[0] = sat16(older_l);
      xa_hist1_[1] = sat16(old_r);
      xa_hist2_[1] = sat16(older_r);
    } else {
      // FIX: mono 4-bit uses 4 blocks/group, mono 8-bit uses 4 blocks/group.
      // The original code had `four_bit ? 4u : 4u` (dead ternary). This is
      // actually numerically correct for both cases, but clarified for intent.
      const size_t blocks_per_group = 4u;
      samples.reserve(18u * blocks_per_group * 28u * 2u);

      s32 old = xa_hist1_[0];
      s32 older = xa_hist2_[0];

      for (size_t group = 0; group < 18u; ++group) {
        const size_t base = decode_base + group * 128u;
        for (size_t blk = 0; blk < blocks_per_group; ++blk) {
          if (four_bit) {
            for (size_t nibble = 0; nibble < 2u; ++nibble) {
              const u8 header = raw_sector[base + 4u + blk * 2u + nibble];
              const int shift = xa_shift_from_header(header);
              const int filter = static_cast<int>((header >> 4) & 0x03u);
              for (size_t j = 0; j < 28u; ++j) {
                const u8 packed = raw_sector[base + 16u + blk + j * 4u];
                const int t = xa_sign_extend_4(
                    static_cast<u8>((packed >> (nibble * 4u)) & 0x0Fu));
                const s16 s = xa_decode_sample(t, false, shift, filter, old, older);
                samples.push_back(s);
                samples.push_back(s);
              }
            }
          } else {
            const u8 header = raw_sector[base + 4u + blk];
            const int shift = xa_shift_from_header(header);
            const int filter = static_cast<int>((header >> 4) & 0x03u);
            for (size_t j = 0; j < 28u; ++j) {
              const int t = xa_sign_extend_8(raw_sector[base + 16u + j * 4u + blk]);
              const s16 s = xa_decode_sample(t, true, shift, filter, old, older);
              samples.push_back(s);
              samples.push_back(s);
            }
          }
        }
      }

      xa_hist1_[0] = sat16(old);
      xa_hist2_[0] = sat16(older);
      xa_hist1_[1] = xa_hist1_[0];
      xa_hist2_[1] = xa_hist2_[0];
    }

    sys_->grim_fmv_xa_audio(samples);
    apply_host_audio_matrix(samples);
    sys_->push_cd_audio_samples(samples, sample_rate);
  }
}

bool CdRom::read_sector() {
  std::vector<u8> raw;
  const CdTrack *track = nullptr;
  if (!read_raw_sector_for_lba(read_lba_, raw, &track)) {
    return false;
  }

  if (is_audio_track(track) && (mode_ & 0x01u) == 0) {
    return false;
  }

  const SectorLayout layout = describe_sector_layout(raw, track);
  u8 file = 0;
  u8 channel = 0;
  u8 submode = 0;
  u8 ignored_codinginfo = 0;
  const bool has_subheader =
      read_sector_subheader(raw, layout, file, channel, submode, ignored_codinginfo);
  const bool looks_like_str_video = is_probable_str_video_sector(raw);
  const bool is_video_sector =
      looks_like_str_video || (has_subheader && ((submode & 0x02u) != 0));
  const bool is_audio_sector =
      has_subheader && ((submode & 0x04u) != 0) && !is_video_sector;
  const bool is_realtime_audio_sector =
      layout.mode2 && has_subheader && ((submode & 0x44u) == 0x44u);
  const bool filter_on = (mode_ & 0x08u) != 0;
  const bool filter_match =
      !filter_on || (file == filter_file_ && channel == filter_channel_);

  last_sector_lba_ = read_lba_;
  if (!subq_.invalid_lbas.count(read_lba_)) {
    last_valid_subq_lba_ = read_lba_;
  }
  if (raw.size() >= 20u) {
    for (size_t i = 0; i < last_sector_location_.size(); ++i) {
      last_sector_location_[i] = raw[12u + i];
    }
  } else {
    u8 mm = 0;
    u8 ss = 0;
    u8 ff = 0;
    lba_to_msf_bcd(std::max(0, read_lba_ + 150), mm, ss, ff);
    last_sector_location_ = {
        mm, ss, ff, static_cast<u8>(layout.mode2 ? 0x02u : 0x01u),
        file, channel, submode, ignored_codinginfo};
  }
  last_sector_location_valid_ = true;

  if ((mode_ & 0x40u) != 0 && is_realtime_audio_sector) {
    maybe_decode_xa_audio(raw, track);
    last_sector_payload_.clear();
    last_sector_had_data_ = false;
    last_sector_realtime_stream_ = false;
    return true;
  }

  bool deliver_data = true;
  if (filter_on && is_audio_sector && !filter_match) {
    deliver_data = false;
  }
  if (!deliver_data) {
    last_sector_payload_.clear();
    last_sector_had_data_ = false;
    last_sector_realtime_stream_ = false;
    return true;
  }

  std::vector<u8> payload;
  // ReadN (06h) and ReadS (1Bh) differ in retry policy/timing, not in how the
  // host data FIFO is formatted.
  //
  // Host payload width is selected by Setmode bits:
  // - bit5=1 -> sector header/subheader plus host data
  // - bit5=0 -> user data only (0x800 bytes)
  //
  // Setmode bit4 is the CD-ROM "ignore bit", not a host payload-size selector.
  if (read_whole_sector_) {
    if (raw.size() >= 2352u) {
      if (!layout.mode2) {
        // Raw Mode1 reads expose a Mode2-shaped header area: the 4-byte
        // sector header, an empty 8-byte subheader slot, then 2048 data bytes.
        payload.reserve(kRawSectorHeaderAndDataBytes);
        payload.insert(payload.end(), raw.begin() + 12, raw.begin() + 16);
        payload.insert(payload.end(), 8u, 0);
        payload.insert(payload.end(), raw.begin() + 16, raw.begin() + 16 + 2048);
      } else {
        payload.assign(raw.begin() + 12, raw.begin() + 12 + kRawSectorBytesAfterSync);
      }
    } else if (raw.size() == 2048u) {
      // Cooked sector: synthesized header, empty subheader slot, data, zero tail.
      payload.reserve(kRawSectorBytesAfterSync);
      payload.insert(payload.end(), last_sector_location_.begin(),
                     last_sector_location_.begin() + 4);
      payload.insert(payload.end(), 8u, 0);
      payload.insert(payload.end(), raw.begin(), raw.end());
      payload.resize(kRawSectorBytesAfterSync, 0);
    } else {
      payload = raw;
    }
  } else {
    size_t data_offset = layout.user_data_offset;
    size_t data_size = layout.user_data_size;
    if (data_size == 0u && !raw.empty()) {
      data_offset = 0u;
      data_size = raw.size();
    }
    if (data_offset + data_size > raw.size()) {
      data_size = raw.size() - data_offset;
    }
    payload.assign(raw.begin() + static_cast<ptrdiff_t>(data_offset),
                   raw.begin() + static_cast<ptrdiff_t>(data_offset + data_size));
  }

  last_sector_realtime_stream_ =
      ((mode_ & 0x40u) != 0u) &&
      (looks_like_str_video ||
       (has_subheader && ((submode & 0x40u) != 0u) &&
        ((submode & 0x02u) != 0u)));
  last_sector_payload_ = std::move(payload);
  last_sector_had_data_ = !last_sector_payload_.empty();
  if (g_log_fmv_diagnostics && read_whole_sector_ &&
      last_sector_payload_.size() >= 32u &&
      last_sector_payload_[0] == static_cast<u8>('B')) {
    static u32 sector_header_log_count = 0;
    if (sector_header_log_count < 256u) {
      ++sector_header_log_count;
      const auto word_at = [&](size_t offset) -> u32 {
        return static_cast<u32>(last_sector_payload_[offset]) |
               (static_cast<u32>(last_sector_payload_[offset + 1u]) << 8u) |
               (static_cast<u32>(last_sector_payload_[offset + 2u]) << 16u) |
               (static_cast<u32>(last_sector_payload_[offset + 3u]) << 24u);
      };
      const u32 body0 = last_sector_payload_.size() >= 48u ? word_at(44) : 0u;
      const u32 body1 = last_sector_payload_.size() >= 52u ? word_at(48) : 0u;
      const u32 body2 = last_sector_payload_.size() >= 56u ? word_at(52) : 0u;
      const u32 body3 = last_sector_payload_.size() >= 60u ? word_at(56) : 0u;
      const u32 tail0 = last_sector_payload_.size() >= 2064u ? word_at(2060) : 0u;
      LOG_WARN(
          "CDROM: sector payload lba=%d tag=%c%c w0=0x%08X w3=0x%08X w4=0x%08X "
          "w5=0x%08X w6=0x%08X body0=0x%08X body1=0x%08X body2=0x%08X "
          "body3=0x%08X tail0=0x%08X size=%zu mode=0x%02X queued=%zu",
          read_lba_, static_cast<char>(last_sector_payload_[0]),
          static_cast<char>(last_sector_payload_[1]), word_at(0), word_at(12),
          word_at(16), word_at(20), word_at(24), body0, body1, body2, body3,
          tail0, last_sector_payload_.size(), mode_, pending_irqs_.size());
    }
  }
  return true;
}

void CdRom::activate_data_payload(std::vector<u8> payload, int source_lba,
                                  bool realtime_stream) {
  if (data_ready_ && data_index_ < static_cast<int>(data_buffer_.size())) {
    ++read_buffer_stall_count_;
    if (g_log_fmv_diagnostics) {
      static u32 cdrom_stall_log_count = 0;
      if (cdrom_stall_log_count < 64u) {
        ++cdrom_stall_log_count;
        const size_t old_remaining =
            data_buffer_.size() - static_cast<size_t>(std::max(0, data_index_));
        LOG_WARN(
            "CDROM: replacing unread buffer src_lba=%d read_lba=%d old_index=%d old_size=%zu old_remaining=%zu "
            "new_payload=%zu mode=0x%02X whole=%u",
            source_lba, read_lba_, data_index_, data_buffer_.size(), old_remaining,
            payload.size(), mode_, read_whole_sector_ ? 1u : 0u);
      }
    }
  }
  data_buffer_ = std::move(payload);
  active_data_lba_ = source_lba;
  active_data_realtime_stream_ = realtime_stream;
  data_index_ = 0;
  active_data_stream_header_consumed_ = false;
  data_ready_ = !data_buffer_.empty();
  if (data_ready_) {
    saw_sector_visible_ = true;
  }
}

void CdRom::queue_sector_buffer(std::vector<u8> payload, int source_lba,
                                bool realtime_stream) {
  queued_sector_buffers_.push_back(
      QueuedSectorBuffer{std::move(payload), source_lba, realtime_stream});
  while (queued_sector_buffers_.size() > kSectorBufferBacklog) {
    if (g_log_fmv_diagnostics) {
      static u32 dropped_payload_log_count = 0;
      if (dropped_payload_log_count < 128u) {
        ++dropped_payload_log_count;
        const QueuedSectorBuffer &dropped = queued_sector_buffers_.front();
        LOG_WARN(
            "CDROM: dropping missed sector buffer lba=%d for latest_lba=%d q=%zu active_lba=%d idx=%d size=%zu",
            dropped.data_lba, source_lba, queued_sector_buffers_.size(),
            active_data_lba_, data_index_, data_buffer_.size());
      }
    }
    queued_sector_buffers_.pop_front();
  }
  if (g_log_fmv_diagnostics) {
    static u32 deferred_payload_log_count = 0;
    if (deferred_payload_log_count < 128u) {
      ++deferred_payload_log_count;
      LOG_WARN(
          "CDROM: queued sector buffer lba=%d q=%zu active_lba=%d idx=%d size=%zu",
          source_lba, queued_sector_buffers_.size(), active_data_lba_,
          data_index_, data_buffer_.size());
    }
  }
}

CdRom::QueuedSectorBuffer CdRom::pop_queued_sector_for_data_ready() {
  // A data-ready IRQ describes the sector currently presented by the drive.
  // If the host missed earlier IRQs, delivering the oldest buffered payload
  // after it has programmed DMA for a newer request writes a stale sector to
  // the wrong destination.  Keep the most recent visible sector and discard
  // the superseded backlog instead.
  QueuedSectorBuffer next = std::move(queued_sector_buffers_.back());
  const size_t discarded = queued_sector_buffers_.size() - 1u;
  queued_sector_buffers_.clear();
  if (g_log_fmv_diagnostics && discarded != 0u) {
    static u32 stale_payload_log_count = 0;
    if (stale_payload_log_count < 128u) {
      ++stale_payload_log_count;
      LOG_WARN("CDROM: discarded %zu stale queued sectors; presenting lba=%d",
               discarded, next.data_lba);
    }
  }
  return next;
}

void CdRom::flush_data_pipeline() {
  data_buffer_.clear();
  queued_sector_buffers_.clear();
  active_data_lba_ = -1;
  active_data_realtime_stream_ = false;
  active_data_stream_header_consumed_ = false;
  data_index_ = 0;
  data_ready_ = false;
}

void CdRom::clear_read_buffers_for_new_stream() {
  const bool had_data_state = data_ready_ || data_request_ ||
                              !data_buffer_.empty() ||
                              !queued_sector_buffers_.empty() ||
                              (active_data_lba_ >= 0) ||
                              (pending_async_irq_.active &&
                               pending_async_irq_.irq == 1u) ||
                              std::any_of(pending_irqs_.begin(),
                                          pending_irqs_.end(),
                                          [](const PendingIrq &irq) {
                                            return irq.irq == 1u;
                                          });
  if (g_log_fmv_diagnostics && had_data_state) {
    static u32 clear_read_buffers_log_count = 0;
    if (clear_read_buffers_log_count < 128u) {
      ++clear_read_buffers_log_count;
      LOG_WARN(
          "CDROM: clearing read buffers for new stream active_lba=%d idx=%d size=%zu q=%zu request=%u ready=%u pending_async=%u",
          active_data_lba_, data_index_, data_buffer_.size(),
          queued_sector_buffers_.size(), data_request_ ? 1u : 0u,
          data_ready_ ? 1u : 0u,
          (pending_async_irq_.active && pending_async_irq_.irq == 1u) ? 1u
                                                                      : 0u);
    }
  }

  data_buffer_.clear();
  queued_sector_buffers_.clear();
  active_data_lba_ = -1;
  active_data_realtime_stream_ = false;
  active_data_stream_header_consumed_ = false;
  data_index_ = 0;
  data_ready_ = false;
  data_request_ = false;
  host_audio_regs_[0] = static_cast<u8>(host_audio_regs_[0] & ~0x80u);
  sector_redelivery_pending_ = false;
  sector_redelivery_delay_cycles_ = 0;

  if (pending_async_irq_.active && pending_async_irq_.irq == 1u) {
    pending_async_irq_ = {};
  }
  pending_irqs_.erase(
      std::remove_if(pending_irqs_.begin(), pending_irqs_.end(),
                     [](const PendingIrq &irq) { return irq.irq == 1u; }),
      pending_irqs_.end());
}

bool CdRom::can_discard_unread_sector_tail() const {
  if (!data_ready_) {
    return false;
  }
  
  if (read_whole_sector_ && data_buffer_.size() == kRawSectorBytesAfterSync &&
      data_index_ >= kRawSectorHeaderAndDataBytes) {
    return true;
  }

  return false;
}

bool CdRom::can_replace_unread_logical_xa_sector() const {
  return false;
}

void CdRom::complete_discardable_sector_tail() {
  if (!can_discard_unread_sector_tail()) {
    return;
  }
  if (g_log_fmv_diagnostics) {
    static u32 discard_tail_log_count = 0;
    if (discard_tail_log_count < 128u) {
      ++discard_tail_log_count;
      LOG_WARN(
          "CDROM: discarding unread sector tail lba=%d idx=%d size=%zu remaining=%zu mode=0x%02X q=%zu",
          active_data_lba_, data_index_, data_buffer_.size(),
          data_buffer_.size() - static_cast<size_t>(data_index_), mode_,
          queued_sector_buffers_.size());
    }
  }
  complete_active_data_buffer();
}

void CdRom::maybe_promote_queued_sector(bool cpu_port_access,
                                        bool irq_ack_promotion) {
  if (queued_sector_buffers_.empty()) {
    return;
  }
  complete_discardable_sector_tail();
  if (!irq_ack_promotion && !should_defer_sector_irq_for_unread_buffer()) {
    QueuedSectorBuffer next = pop_queued_sector_for_data_ready();
    if (g_log_fmv_diagnostics) {
      static u32 latest_promote_log_count = 0;
      if (latest_promote_log_count < 128u) {
        ++latest_promote_log_count;
        LOG_WARN(
            "CDROM: promoting queued sector lba=%d remaining=%zu active_lba=%d idx=%d size=%zu",
            next.data_lba, queued_sector_buffers_.size(), active_data_lba_,
            data_index_, data_buffer_.size());
      }
    }
    activate_data_payload(std::move(next.payload), next.data_lba,
                          next.realtime_stream);
    return;
  }
  if (g_log_fmv_diagnostics) {
    static u32 blocked_promote_log_count = 0;
    if (blocked_promote_log_count < 128u) {
      ++blocked_promote_log_count;
      LOG_WARN(
          "CDROM: delaying queued sector promotion cpu=%u ack=%u active_lba=%d old_idx=%d old_size=%zu q=%zu",
          cpu_port_access ? 1u : 0u,
          irq_ack_promotion ? 1u : 0u, active_data_lba_, data_index_,
          data_buffer_.size(), queued_sector_buffers_.size());
    }
  }
}

void CdRom::complete_active_data_buffer() {
  data_request_ = false;
  host_audio_regs_[0] = static_cast<u8>(host_audio_regs_[0] & ~0x80u);
  data_ready_ = false;
  active_data_lba_ = -1;
  active_data_realtime_stream_ = false;
  active_data_stream_header_consumed_ = false;
  data_index_ = 0;
  data_buffer_.clear();
  if (!queued_sector_buffers_.empty()) {
    sector_redelivery_pending_ = true;
    sector_redelivery_delay_cycles_ = kCdSectorRedeliveryDelayCycles;
  } else {
    sector_redelivery_pending_ = false;
    sector_redelivery_delay_cycles_ = 0;
    service_pending_irq();
  }
}

void CdRom::promote_queued_sector_after_drain(bool immediate) {
  if (has_unread_data_buffer() || queued_sector_buffers_.empty()) {
    return;
  }

  sector_redelivery_pending_ = false;
  sector_redelivery_delay_cycles_ = 0;
  QueuedSectorBuffer next = pop_queued_sector_for_data_ready();
  if (g_log_fmv_diagnostics) {
    static u32 queued_drain_promote_log_count = 0;
    if (queued_drain_promote_log_count < 128u) {
      ++queued_drain_promote_log_count;
      LOG_WARN(
          "CDROM: promoting queued sector after drain lba=%d q_remaining=%zu immediate=%u",
          next.data_lba, queued_sector_buffers_.size(), immediate ? 1u : 0u);
    }
  }
  activate_data_payload(std::move(next.payload), next.data_lba,
                        next.realtime_stream);
  if (pending_async_irq_.active && pending_async_irq_.irq == 1u) {
    std::vector<u8> response = std::move(pending_async_irq_.response);
    pending_async_irq_ = {};
    queue_or_deliver_async_irq(1u, std::move(response), true);
  } else {
    service_pending_irq();
  }
}

bool CdRom::has_unread_data_buffer() const {
  if (can_discard_unread_sector_tail()) {
    return false;
  }
  return data_ready_ && data_index_ < static_cast<int>(data_buffer_.size());
}

// The drive never waits for a sector to be read; the next one is announced as
// soon as INT1 has been acknowledged. Here the visible sector is held a little
// longer so that a slow handler can still read it, but not once the host is
// clearly done with it, or the stream would stop for good. (A-Train peeks at
// 32 bytes of the filler sectors in its movie; Barbie Super Sports does the
// same for its music and leaves the data request set.)
bool CdRom::host_finished_with_sector() const {
  if (data_index_ > 0 && !data_request_) {
    return true; // dropping the request empties the data FIFO
  }
  if (sys_ == nullptr) {
    return false;
  }
  const u64 now = static_cast<u64>(sys_->device_cpu_cycle());
  const u64 last_use = std::max(last_irq_clear_cycle_, last_data_read_cycle_);
  const u64 idle = now > last_use ? now - last_use : 0u;
  const u64 period = static_cast<u64>(std::max(1, read_period_cycles_));
  // Requested but untouched: a transfer may be about to start.
  const bool transfer_armed = data_request_ && data_index_ == 0;
  return idle >= (transfer_armed ? period : period / 2u);
}

bool CdRom::should_defer_sector_irq_for_unread_buffer() const {
  if (!has_unread_data_buffer()) {
    return false;
  }
  if (can_replace_unread_logical_xa_sector()) {
    return false;
  }

  const bool stream_header_consumed =
      read_whole_sector_ && (mode_ & 0x40u) != 0u &&
      (active_data_stream_header_consumed_ ||
       data_index_ >= kRawSectorStreamHeaderBytes);
  const bool active_data_irq = (interrupt_flag_ & kHintTypeMask) == 1u;
  if (!active_data_irq &&
      (stream_header_consumed || host_finished_with_sector())) {
    return false;
  }

  // Keep the visible sector stable until the host has had a chance to read
  // the STR header. BFRD clears reset data_index_, so use the persistent
  // header-consumed bit to avoid re-pinning a sector RR4 has already skipped.
  return true;
}

bool CdRom::has_pending_data_ready_irq() const {
  if ((interrupt_flag_ & kHintTypeMask) == 1u) {
    return true;
  }
  if (pending_async_irq_.active && pending_async_irq_.irq == 1u) {
    return true;
  }
  return std::any_of(pending_irqs_.begin(), pending_irqs_.end(),
                     [](const PendingIrq &irq) { return irq.irq == 1u; });
}

void CdRom::select_latest_sector_for_data_ready_irq() {
  if (queued_sector_buffers_.empty()) {
    return;
  }

  complete_discardable_sector_tail();
  if (should_defer_sector_irq_for_unread_buffer()) {
    return;
  }

  QueuedSectorBuffer next = pop_queued_sector_for_data_ready();
  if (g_log_fmv_diagnostics) {
    static u32 sector_select_log_count = 0;
    if (sector_select_log_count < 128u) {
      ++sector_select_log_count;
      LOG_WARN(
          "CDROM: selecting queued sector for INT1 lba=%d remaining=%zu old_lba=%d old_idx=%d old_size=%zu",
          next.data_lba, queued_sector_buffers_.size(), active_data_lba_,
          data_index_, data_buffer_.size());
    }
  }
  activate_data_payload(std::move(next.payload), next.data_lba,
                        next.realtime_stream);
}

void CdRom::fire_irq(u8 irq_num) {
  interrupt_flag_ = static_cast<u8>((interrupt_flag_ & 0xF8u) | irq_to_hint(irq_num));
  last_irq_code_ = irq_num;
  if (irq_num == 1u) {
    ++irq_int1_count_;
  } else if (irq_num == 2u) {
    ++irq_int2_count_;
  } else if (irq_num == 3u) {
    ++irq_int3_count_;
  } else if (irq_num == 4u) {
    ++irq_int4_count_;
  } else if (irq_num == 5u) {
    ++irq_int5_count_;
  }
  refresh_irq_line();
}

void CdRom::queue_or_deliver_async_irq(u8 irq_num, std::vector<u8> response,
                                       bool allow_current_data_ready) {
  if ((interrupt_flag_ & kHintTypeMask) == irq_num) {
    if (pending_async_irq_.active && pending_async_irq_.irq == irq_num) {
      pending_async_irq_ = {};
    }
    if (g_log_fmv_diagnostics && irq_num == 1u) {
      static u32 suppressed_async_data_ready_logs = 0;
      if (suppressed_async_data_ready_logs < 128u) {
        ++suppressed_async_data_ready_logs;
        LOG_WARN(
            "CDROM: suppressing async INT1 because INT1 is already unacknowledged active_lba=%d idx=%d size=%zu sector_q=%zu",
            active_data_lba_, data_index_, data_buffer_.size(),
            queued_sector_buffers_.size());
      }
    }
    return;
  }

  if (pending_async_irq_.active && pending_async_irq_.irq == irq_num) {
    pending_async_irq_.allow_current_data_ready |= allow_current_data_ready;
    return;
  }

  const u64 now =
      sys_ ? static_cast<u64>(sys_->device_cpu_cycle()) : last_irq_clear_cycle_;
  const u64 diff = now - last_irq_clear_cycle_;
  const bool gap_satisfied = diff >= static_cast<u64>(kCdAsyncMinInterruptGapCycles);
  const bool can_deliver_now =
      ((interrupt_flag_ & kHintTypeMask) == 0u) &&
      !command_busy_ && gap_satisfied &&
      !(irq_num == 1u && !allow_current_data_ready &&
        should_defer_sector_irq_for_unread_buffer());

  if (can_deliver_now) {
    if (irq_num == 1u) {
      select_latest_sector_for_data_ready_irq();
    }
    response_fifo_ = std::move(response);
    if (response_fifo_.size() > kFifoCapacity) {
      response_fifo_.resize(kFifoCapacity);
    }
    response_index_ = 0;
    fire_irq(irq_num);
    return;
  }

  pending_async_irq_.active = true;
  pending_async_irq_.allow_current_data_ready = allow_current_data_ready;
  pending_async_irq_.irq = irq_num;
  pending_async_irq_.response = std::move(response);
  pending_async_irq_.delay =
      gap_satisfied ? kCdAsyncRetryDelayCycles : kCdAsyncRetryDelayCycles;
}

void CdRom::deliver_pending_async_irq() {
  if (!pending_async_irq_.active) {
    return;
  }
  if ((interrupt_flag_ & kHintTypeMask) != 0u) {
    return;
  }
  if (command_busy_) {
    return;
  }
  if (pending_async_irq_.irq == 1u &&
      !pending_async_irq_.allow_current_data_ready &&
      should_defer_sector_irq_for_unread_buffer()) {
    pending_async_irq_.delay = kCdAsyncRetryDelayCycles;
    return;
  }
  const u64 now =
      sys_ ? static_cast<u64>(sys_->device_cpu_cycle()) : last_irq_clear_cycle_;
  const u64 diff = now - last_irq_clear_cycle_;
  if (diff < static_cast<u64>(kCdAsyncMinInterruptGapCycles)) {
    pending_async_irq_.delay = kCdAsyncRetryDelayCycles;
    return;
  }

  response_fifo_ = std::move(pending_async_irq_.response);
  if (response_fifo_.size() > kFifoCapacity) {
    response_fifo_.resize(kFifoCapacity);
  }
  response_index_ = 0;
  const u8 irq = pending_async_irq_.irq;
  pending_async_irq_ = {};
  if (irq == 1u) {
    select_latest_sector_for_data_ready_irq();
  }
  fire_irq(irq);
}

void CdRom::enqueue_irq(u8 irq_num, std::vector<u8> response,
                        bool wait_for_command_idle) {
  const bool pending = (interrupt_flag_ & kHintTypeMask) != 0;

  if (pending || (wait_for_command_idle && command_busy_)) {
    pending_irqs_.push_back(PendingIrq{
        irq_num,
        wait_for_command_idle,
        std::move(response),
    });
    return;
  }

  response_fifo_ = std::move(response);
  if (response_fifo_.size() > kFifoCapacity) {
    response_fifo_.resize(kFifoCapacity);
  }
  response_index_ = 0;
  fire_irq(irq_num);
}

void CdRom::enqueue_data_irq(std::vector<u8> payload, int source_lba,
                             bool realtime_stream) {
  complete_discardable_sector_tail();

  const bool pending = (interrupt_flag_ & kHintTypeMask) != 0;
  const bool response_pending =
      response_index_ < static_cast<int>(response_fifo_.size());
  std::vector<u8> response = {stat_byte()};

  if (pending || response_pending || command_busy_) {
    queue_sector_buffer(std::move(payload), source_lba, realtime_stream);
    if (!has_pending_data_ready_irq()) {
      pending_irqs_.push_back(PendingIrq{
          1u,
          false,
          std::move(response),
      });
    }
    if (g_log_fmv_diagnostics) {
      static u32 queue_growth_logs = 0;
      if (queue_growth_logs < 128u) {
        ++queue_growth_logs;
        const size_t remaining =
            (data_ready_ && data_index_ < static_cast<int>(data_buffer_.size()))
                ? (data_buffer_.size() -
                   static_cast<size_t>(std::max(0, data_index_)))
                : 0u;
        LOG_WARN(
            "CDROM: queued data irq src_lba=%d irq_q=%zu sector_q=%zu active_lba=%d idx=%d "
            "size=%zu remaining=%zu pending=%u resp=%u busy=%u if=0x%02X",
            source_lba, pending_irqs_.size(), queued_sector_buffers_.size(),
            active_data_lba_, data_index_,
            data_buffer_.size(), remaining, pending ? 1u : 0u,
            response_pending ? 1u : 0u, command_busy_ ? 1u : 0u,
            static_cast<unsigned>(interrupt_flag_));
      }
    }
    return;
  }

  if (should_defer_sector_irq_for_unread_buffer()) {
    queue_sector_buffer(std::move(payload), source_lba, realtime_stream);
    queue_or_deliver_async_irq(1u, std::move(response));
    return;
  }

  activate_data_payload(std::move(payload), source_lba, realtime_stream);
  queue_or_deliver_async_irq(1u, std::move(response), true);
}

void CdRom::service_pending_irq() {
  if (pending_irqs_.empty()) {
    return;
  }
  if ((interrupt_flag_ & kHintTypeMask) != 0) {
    return;
  }

  PendingIrq &front = pending_irqs_.front();
  if (front.wait_for_command_idle && command_busy_) {
    return;
  }

  const u8 irq = front.irq;
  std::vector<u8> response = std::move(front.response);
  pending_irqs_.pop_front();
  ++response_promotion_count_;
  if (irq == 1u) {
    queue_or_deliver_async_irq(irq, std::move(response));
  } else {
    response_fifo_ = std::move(response);
    if (response_fifo_.size() > kFifoCapacity) {
      response_fifo_.resize(kFifoCapacity);
    }
    response_index_ = 0;
    fire_irq(irq);
  }
}

void CdRom::refresh_irq_line() {
  if (sys_ == nullptr) {
    return;
  }
  irq_line_request_pending_ = false;
  irq_line_delay_cycles_ = 0;
  sys_->irq().set_line_state(
      Interrupt::CDROM,
      (interrupt_enable_ & interrupt_flag_ & kHintMaskAll) != 0u);
}

void CdRom::cmd_getstat() {
  enqueue_irq(3, {stat_byte()});
}

void CdRom::cmd_setloc() {
  saw_setloc_ = true;
  if (param_fifo_.size() != 3u) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x20u));
    return;
  }

  const int target = msf_to_lba(param_fifo_[0], param_fifo_[1], param_fifo_[2]);
  // Addresses before 00:02:00 are the pregap, which a console accepts.
  if (target == kInvalidLba) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x10u));
    return;
  }

  seek_mm_ = param_fifo_[0];
  seek_ss_ = param_fifo_[1];
  seek_ff_ = param_fifo_[2];
  seek_target_lba_ = target;
  seek_target_valid_ = true;
  seek_error_ = false;
  if (g_log_fmv_diagnostics) {
    static u32 setloc_log_count = 0;
    if (setloc_log_count < 128u) {
      ++setloc_log_count;
      LOG_WARN("CDROM: Setloc mmssff=%02X:%02X:%02X target_lba=%d mode=0x%02X",
               static_cast<unsigned>(seek_mm_), static_cast<unsigned>(seek_ss_),
               static_cast<unsigned>(seek_ff_), seek_target_lba_, mode_);
    }
  }
  enqueue_irq(3, {stat_byte()});
}

void CdRom::cmd_play() {
  if (!disc_loaded_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }

  if (!param_fifo_.empty()) {
    const int track_no = from_bcd(param_fifo_[0]);
    if (track_no > 0) {
      auto it = std::find_if(tracks_.begin(), tracks_.end(),
                             [track_no](const CdTrack &track) {
                               return track.number == track_no;
                             });
      if (it != tracks_.end()) {
        read_lba_ = it->index01_abs_lba - 150;
        seek_target_lba_ = read_lba_;
        seek_target_valid_ = true;
      }
    }
  } else if (seek_target_valid_) {
    read_lba_ = seek_target_lba_;
  }

  motor_on_ = true;
  cdda_playing_ = true;
  pending_seek_ = PendingSeek::None;
  state_ = State::Reading;
  pending_cycles_ = std::max(1, read_period_cycles_);
  enqueue_irq(3, {stat_byte()});
}

void CdRom::cmd_readn() {
  if (!disc_loaded_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }

  if (seek_target_valid_) {
    const CdTrack *target_track = track_for_lba(seek_target_lba_);
    if (is_audio_track(target_track) && (mode_ & 0x01u) == 0) {
      enqueue_irq(5, make_error_response(stat_byte(), 0x40u));
      return;
    }
  }

  ++read_command_count_;
  motor_on_ = true;
  const u8 ack_stat = stat_byte();
  enqueue_irq(3, {ack_stat});
  start_read_stream(false);
}

void CdRom::cmd_pause() {
  const u8 first = stat_byte();
  const bool pause_rejected_for_seek =
      (state_ == State::Seeking) ||
      (state_ == State::Reading && read_startup_pending_);

  // Real hardware rejects Pause while a read/seek has only just begun and
  // the first sector has not been processed yet. Games like Silent Hill
  // depend on this retry-until-it-works behavior.
  enqueue_irq(3, {first});
  if (pause_rejected_for_seek) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u), false);
    return;
  }

  cdda_playing_ = false;
  pending_read_start_ = false;
  read_startup_pending_ = false;
  pending_reads_mode_ = false;
  state_ = State::Idle;
  seek_complete_ = true;
  schedule_second_response(25000, 2, {stat_byte()});
}

void CdRom::cmd_init() {
  mode_ = 0x20u;
  filter_file_ = 0;
  filter_channel_ = 0;
  read_whole_sector_ = true;
  motor_on_ = true;
  cdda_playing_ = false;
  cdda_cmd_muted_ = false;
  cdda_adp_muted_ = false;
  seek_error_ = false;
  id_error_ = false;
  pending_read_start_ = false;
  read_startup_pending_ = false;
  pending_reads_mode_ = false;
  state_ = State::Idle;
  pending_seek_ = PendingSeek::None;
  // The last sector header stays readable; GetlocL only fails before the
  // first sector after power-on.
  last_sector_lba_ = -1;
  refresh_read_period();
  enqueue_irq(3, {stat_byte()});
  schedule_second_response(50000, 2, {stat_byte()});
}

void CdRom::cmd_setmode() {
  if (param_fifo_.size() != 1u) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x20u));
    return;
  }

  const u8 old_mode = mode_;
  const u8 new_mode = param_fifo_[0];
  const bool disabling_xa = ((old_mode & 0x40u) != 0u) &&
                            ((new_mode & 0x40u) == 0u);
  // Setmode bit5 selects raw sector reads.
  // Bit4 is the CD-ROM "ignore bit" and does not change host FIFO width.
  read_whole_sector_ = (new_mode & 0x20u) != 0;
  mode_ = new_mode;
  if (disabling_xa &&
      (data_ready_ || !queued_sector_buffers_.empty() ||
       has_pending_data_ready_irq() || pending_async_irq_.irq == 1u)) {
    if (g_log_fmv_diagnostics) {
      static u32 setmode_flush_log_count = 0;
      if (setmode_flush_log_count < 64u) {
        ++setmode_flush_log_count;
        LOG_WARN(
            "CDROM: clearing XA data pipeline on Setmode old=0x%02X new=0x%02X active_lba=%d idx=%d size=%zu q=%zu",
            old_mode, new_mode, active_data_lba_, data_index_,
            data_buffer_.size(), queued_sector_buffers_.size());
      }
    }
    clear_read_buffers_for_new_stream();
  }
  if (g_log_fmv_diagnostics) {
    static u32 setmode_log_count = 0;
    if (setmode_log_count < 64u) {
      ++setmode_log_count;
      LOG_WARN("CDROM: Setmode mode=0x%02X whole=%u xa=%u filter=%u speed=%u",
               mode_, read_whole_sector_ ? 1u : 0u,
               (mode_ & 0x40u) ? 1u : 0u, (mode_ & 0x08u) ? 1u : 0u,
               (mode_ & 0x80u) ? 1u : 0u);
    }
  }
  // id_error_ = (mode_ & 0x10u) != 0;
  refresh_read_period();
  enqueue_irq(3, {stat_byte()});
}

void CdRom::cmd_seek(bool logical) {
  saw_seekl_ = true;
  if (!seek_target_valid_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x10u));
    return;
  }
  motor_on_ = true;
  cdda_playing_ = false;
  pending_read_start_ = false;
  read_startup_pending_ = false;
  last_sector_location_valid_ = false;
  pending_second_ = {}; // an older command's answer would pass for ours
  state_ = State::Seeking;
  // The INT2 follows when the head arrives (finish_seek_command), so a read
  // after it finds the head in place and starts at once.
  pending_seek_ = logical ? PendingSeek::Logical : PendingSeek::Physical;
  pending_cycles_ = seek_target_lba_ == read_lba_
                        ? std::max(1, read_period_cycles_)
                        : kSeekCycles;
  seek_error_ = false;
  enqueue_irq(3, {static_cast<u8>(stat_byte() & ~0x40u)});
}

void CdRom::finish_seek_command() {
  const PendingSeek seek = pending_seek_;
  pending_seek_ = PendingSeek::None;
  if (seek == PendingSeek::None) {
    return;
  }
  // The drive finds its place by reading the target, so GetlocP and, for a
  // data sector, GetlocL report it from now on.
  last_sector_lba_ = read_lba_;
  if (!subq_.invalid_lbas.count(read_lba_)) {
    last_valid_subq_lba_ = read_lba_;
  }
  if (seek == PendingSeek::Logical &&
      !is_audio_track(track_for_lba(read_lba_))) {
    u8 mm = 0;
    u8 ss = 0;
    u8 ff = 0;
    lba_to_msf_bcd(std::max(0, read_lba_ + 150), mm, ss, ff);
    last_sector_location_ = {mm, ss, ff, 0x02u, 0u, 0u, 0u, 0u};
    std::vector<u8> raw;
    if (read_raw_sector_for_lba(read_lba_, raw) && raw.size() >= 20u &&
        raw[12] == mm && raw[13] == ss && raw[14] == ff) {
      std::copy_n(raw.begin() + 12, last_sector_location_.size(),
                  last_sector_location_.begin());
    }
    last_sector_location_valid_ = true;
  }
  enqueue_irq(2, {stat_byte()}, false);
}

void CdRom::cmd_getid() {
  saw_getid_ = true;
  if (shell_open_ || !disc_loaded_) {
    enqueue_irq(5, {0x11u, 0x80u}); // 0x11 = Shell Open (0x10) | Error (0x01)
    return;
  }

  const bool audio_disk = !tracks_.empty() && is_audio_track(&tracks_.front());
  enqueue_irq(3, {stat_byte()});
  if (audio_disk) {
    id_error_ = true;
    schedule_second_response(33868, 5,
                             {static_cast<u8>(stat_byte() | 0x01u), 0x90u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u});
  } else {
    // Modchip: the console's own region for any disc. Stock console: the region
    // of the disc's license text (stand-in for the wobble signal), else unlicensed.
    char region = 'A';
    if (sys_ != nullptr) {
      region = sys_->bios().region() == 'J' ? 'I' : sys_->bios().region();
    }
    if (!g_modchip_enabled) {
      std::vector<u8> raw;
      region = read_raw_sector_for_lba(4, raw) ? license_region_in(raw) : 0;
    }
    if (region == 0) {
      id_error_ = true;
      schedule_second_response(33868, 5,
                               {static_cast<u8>(stat_byte() | 0x01u), 0x80u, 0x20u,
                                0x00u, 0x00u, 0x00u, 0x00u, 0x00u});
      return;
    }
    id_error_ = false;
    schedule_second_response(33868, 2,
                             {stat_byte(), 0x00u, 0x20u, 0x00u,
                              static_cast<u8>('S'), static_cast<u8>('C'),
                              static_cast<u8>('E'), static_cast<u8>(region)});
    if (g_trace_cdrom) {
      LOG_INFO("CDROM: GetID queued region=SCE%c type=0x20", region);
    }
  }
}

void CdRom::cmd_reads() {
  if (!disc_loaded_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }
  ++read_command_count_;
  motor_on_ = true;
  const u8 ack_stat = stat_byte();
  enqueue_irq(3, {ack_stat});
  start_read_stream(true);
}

void CdRom::cmd_test() {
  if (param_fifo_.empty()) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x20u));
    return;
  }

  switch (param_fifo_[0]) {
  case 0x20:
    if (bad_modchip()) {
      enqueue_irq(3, {0x00u, 0x00u, 0x00u, 0x00u}); // no valid version date
    } else {
      enqueue_irq(3, {0x96u, 0x08u, 0x24u, 0xC1u});
    }
    break;
  case 0x21:
    enqueue_irq(3, {0x00u});
    break;
  case 0x04: // Reset SCEx counters
    enqueue_irq(3, {stat_byte()});
    break;
  case 0x05: // Read SCEx counters
    // Sony's anti-modchip routine (e.g. Crash Bash) reads this after playing the
    // disc: a non-zero second byte makes the game show its own "SOFTWARE
    // TERMINATED / CONSOLE MAY HAVE BEEN MODIFIED" screen. A real console
    // reports 0; the Grim Reaper "bad modchip" option reports a fault.
    enqueue_irq(3, {stat_byte(), static_cast<u8>(bad_modchip() ? 0x01u : 0x00u),
                    0x00u});
    break;
  case 0x22:
    if (bad_modchip()) {
      enqueue_irq(3, {'f', 'o', 'r', ' ', 'E', 'u', 'r', 'o', 'p', 'e'});
      break;
    }
    enqueue_irq(3, {static_cast<u8>('f'), static_cast<u8>('o'),
                    static_cast<u8>('r'), static_cast<u8>(' '),
                    static_cast<u8>('U'), static_cast<u8>('/'),
                    static_cast<u8>('C')});
    break;
  default:
    enqueue_irq(5, make_error_response(stat_byte(), 0x10u));
    break;
  }
}

void CdRom::cmd_gettn() {
  if (!disc_loaded_ || tracks_.empty()) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }
  const u8 first = to_bcd(clip_u8(std::clamp(tracks_.front().number, 1, 99)));
  const u8 last = to_bcd(clip_u8(std::clamp(tracks_.back().number, 1, 99)));
  enqueue_irq(3, {stat_byte(), first, last});
}

void CdRom::cmd_gettd() {
  if (!disc_loaded_ || tracks_.empty()) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }
  if (param_fifo_.size() != 1u) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x20u));
    return;
  }

  const int track_no = from_bcd(param_fifo_[0]);
  int abs_lba = 0;
  if (track_no == 0) {
    const CdTrack *last = &tracks_.back();
    abs_lba = track_end_lba(last) + 150 + 1;
  } else {
    auto it =
        std::find_if(tracks_.begin(), tracks_.end(), [track_no](const CdTrack &t) {
          return t.number == track_no;
        });
    if (it == tracks_.end()) {
      enqueue_irq(5, make_error_response(stat_byte(), 0x10u));
      return;
    }
    abs_lba = it->index01_abs_lba;
  }

  u8 mm = 0;
  u8 ss = 0;
  u8 ff = 0;
  lba_to_msf_bcd(abs_lba, mm, ss, ff);
  enqueue_irq(3, {stat_byte(), mm, ss});
}

void CdRom::cmd_stop() {
  const u8 first = stat_byte();
  cdda_playing_ = false;
  state_ = State::Idle;
  pending_seek_ = PendingSeek::None;
  pending_read_start_ = false;
  read_startup_pending_ = false;
  pending_reads_mode_ = false;
  motor_on_ = false;
  data_ready_ = false;
  active_data_stream_header_consumed_ = false;
  data_buffer_.clear();
  data_index_ = 0;
  last_sector_location_valid_ = false;
  last_sector_lba_ = -1;
  enqueue_irq(3, {first});
  schedule_second_response(33868, 2, {stat_byte()});
}

// FIX: cmd_standby had inverted motor_on_ guard. Standby spins the motor up
// from a stopped state; it should error if the motor is ALREADY on, not if
// it is off. The original `if (motor_on_)` caused GT2's boot sequence to
// receive INT5 instead of INT3 whenever Standby was called while the drive
// was already spinning (the normal case), hanging the loader.
void CdRom::cmd_standby() {
  if (!motor_on_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x20u));
    return;
  }
  motor_on_ = true;
  cdda_playing_ = false;
  state_ = State::Idle;
  pending_seek_ = PendingSeek::None;
  enqueue_irq(3, {stat_byte()});
  schedule_second_response(40000, 2, {stat_byte()});
}

void CdRom::cmd_mute() {
  cdda_cmd_muted_ = true;
  enqueue_irq(3, {stat_byte()});
}

void CdRom::cmd_demute() {
  cdda_cmd_muted_ = false;
  enqueue_irq(3, {stat_byte()});
}

void CdRom::cmd_setfilter() {
  if (param_fifo_.size() != 2u) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x20u));
    return;
  }
  filter_file_ = param_fifo_[0];
  filter_channel_ = param_fifo_[1];
  enqueue_irq(3, {stat_byte()});
}

void CdRom::cmd_setsession() {
  if (param_fifo_.size() != 1u) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x20u));
    return;
  }
  const u8 session = param_fifo_[0];
  if (session == 0) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x10u));
    return;
  }
  enqueue_irq(3, {stat_byte()});
  schedule_second_response(33868, 2, {stat_byte()});
}

void CdRom::cmd_getloc_l() {
  if (!disc_loaded_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }
  if (state_ == State::Seeking || !last_sector_location_valid_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }

  enqueue_irq(3, std::vector<u8>(last_sector_location_.begin(),
                                 last_sector_location_.end()));
}

void CdRom::cmd_getloc_p() {
  if (!disc_loaded_) {
    enqueue_irq(5, make_error_response(stat_byte(), 0x80u));
    return;
  }

  int position_lba = last_sector_lba_ >= 0 ? last_sector_lba_ : read_lba_;
  if (!subq_.empty() && last_valid_subq_lba_ >= 0) {
    position_lba = last_valid_subq_lba_;
    const auto ov = subq_.overrides.find(position_lba);
    if (ov != subq_.overrides.end()) {
      const auto &q = ov->second;
      enqueue_irq(3, {q[1], q[2], q[3], q[4], q[5], q[7], q[8], q[9]});
      return;
    }
  }
  const CdTrack *track = track_for_lba(position_lba);
  const int abs_lba = std::max(0, position_lba + 150);
  const int track_start = (track != nullptr) ? track->index01_abs_lba : 150;
  const int rel_lba = std::max(0, abs_lba - track_start);

  u8 mm = 0;
  u8 ss = 0;
  u8 ff = 0;
  u8 amm = 0;
  u8 ass = 0;
  u8 aff = 0;
  lba_to_msf_bcd(rel_lba, mm, ss, ff);
  lba_to_msf_bcd(abs_lba, amm, ass, aff);

  const int track_no = (track != nullptr) ? track->number : 1;
  enqueue_irq(3, {to_bcd(clip_u8(std::clamp(track_no, 1, 99))), 0x01u, mm, ss, ff,
                  amm, ass, aff});
}

void CdRom::cmd_readtoc() {
  motor_on_ = true;
  // ReadTOC handshake is INT3 (command accepted) followed by delayed INT2
  // (command completion).
  enqueue_irq(3, {stat_byte()});
  schedule_second_response(33868, 2, {stat_byte()});
}

void CdRom::execute_internal_command(u8 cmd,
                                     std::initializer_list<u8> params) {
  if (command_busy_ || command_busy_cycles_ > 0) {
    return;
  }
  if ((interrupt_flag_ & kHintTypeMask) != 0) {
    return;
  }
  if (response_index_ < static_cast<int>(response_fifo_.size())) {
    return;
  }

  last_command_ = cmd;
  command_busy_cycles_ = command_busy_for(cmd);
  command_busy_ = command_busy_cycles_ > 0;
  if (const char *trace = std::getenv("VIBESTATION_CD_COMMAND_TRACE");
      trace != nullptr && trace[0] == '1') {
    LOG_WARN(
        "CDCMD_START kind=internal cmd=%02X pc=%08X cpu=%llu busy=%d "
        "flag=%02X en=%02X",
        static_cast<unsigned>(cmd), sys_ ? sys_->cpu().pc() : 0u,
        static_cast<unsigned long long>(
            sys_ ? sys_->device_cpu_cycle() : 0u),
        command_busy_cycles_, static_cast<unsigned>(interrupt_flag_),
        static_cast<unsigned>(interrupt_enable_));
  }
  param_fifo_.assign(params.begin(), params.end());
  execute_command(cmd);
  param_fifo_.clear();
}

void CdRom::execute_command(u8 cmd) {
  switch (cmd) {
  case 0x01:
    cmd_getstat();
    break;
  case 0x02:
    cmd_setloc();
    break;
  case 0x03:
    cmd_play();
    break;
  case 0x04:
  case 0x05:
    enqueue_irq(3, {stat_byte()});
    break;
  case 0x06:
    cmd_readn();
    break;
  case 0x07:
    cmd_standby();
    break;
  case 0x08:
    cmd_stop();
    break;
  case 0x09:
    cmd_pause();
    break;
  case 0x0A:
    cmd_init();
    break;
  case 0x0B:
    cmd_mute();
    break;
  case 0x0C:
    cmd_demute();
    break;
  case 0x0D:
    cmd_setfilter();
    break;
  case 0x0E:
    cmd_setmode();
    break;
  case 0x0F:
    enqueue_irq(3, {stat_byte(), mode_, 0x00u, filter_file_, filter_channel_});
    break;
  case 0x10:
    cmd_getloc_l();
    break;
  case 0x11:
    cmd_getloc_p();
    break;
  case 0x12:
    cmd_setsession();
    break;
  case 0x13:
    cmd_gettn();
    break;
  case 0x14:
    cmd_gettd();
    break;
  case 0x15:
    cmd_seek(true);
    break;
  case 0x16:
    cmd_seek(false);
    break;
  case 0x19:
    cmd_test();
    break;
  case 0x1A:
    cmd_getid();
    break;
  case 0x1B:
    cmd_reads();
    break;
  case 0x1C:
    enqueue_irq(3, {stat_byte()});
    break;
  case 0x1E:
    cmd_readtoc();
    break;
  default:
    enqueue_irq(5, {0x11u, 0x40u});
    break;
  }
}

u8 CdRom::read8(u32 offset) {
  offset &= 0x3u;
  if (g_trace_cdrom) {
    static u64 cdrom_read_counter = 0;
    if (trace_should_log(cdrom_read_counter, g_trace_burst_cdrom,
                         g_trace_stride_cdrom)) {
      LOG_DEBUG("CDROM: read8 off=%u bank=%u", static_cast<unsigned>(offset),
                static_cast<unsigned>(index_reg_));
    }
  }

  switch (offset) {
  case 0: {
    u8 status = static_cast<u8>(index_reg_ & 0x03u);
    if (adpcm_busy_cycles_ > 0) {
      status |= 0x04u;
    }
    if (param_fifo_.empty()) {
      status |= 0x08u;
    }
    if (param_fifo_.size() < kFifoCapacity) {
      status |= 0x10u;
    }
    if (response_index_ < static_cast<int>(response_fifo_.size())) {
      status |= 0x20u;
    }
    if (data_request_) {
      status |= 0x40u;
    }
    if (command_busy_) {
      status |= 0x80u;
    }

    if (status == 0xE0u) {
      ++status_e0_poll_count_;
      ++status_e0_streak_current_;
      status_e0_streak_max_ =
          std::max(status_e0_streak_max_, status_e0_streak_current_);
    } else {
      status_e0_streak_current_ = 0;
    }
    return status;
  }

  case 1:
    if (response_index_ < static_cast<int>(response_fifo_.size())) {
      const u8 value = response_fifo_[response_index_++];
      if (g_log_fmv_diagnostics && mode_ == 0xE0u) {
        static u32 response_read_log_count = 0;
        if (response_read_log_count < 256u) {
          ++response_read_log_count;
          LOG_WARN(
              "CDROM: response read pc=0x%08X val=0x%02X idx=%d size=%zu if=0x%02X ie=0x%02X cyc=%llu",
              sys_ ? sys_->cpu().pc() : 0u, static_cast<unsigned>(value),
              response_index_, response_fifo_.size(),
              static_cast<unsigned>(interrupt_flag_),
              static_cast<unsigned>(interrupt_enable_),
              static_cast<unsigned long long>(sys_ ? sys_->device_cpu_cycle() : 0u));
        }
      }
      if (response_index_ >= static_cast<int>(response_fifo_.size())) {
        response_fifo_.clear();
        response_index_ = 0;
        service_pending_irq();
      }
      return value;
    }
    return 0;

  case 2: {
    if (data_ready_ && data_request_ &&
        data_index_ < static_cast<int>(data_buffer_.size())) {
      const u8 value = data_buffer_[static_cast<size_t>(data_index_)];
      if (g_log_fmv_diagnostics && mode_ == 0xE0u) {
        static u32 e0_fifo_read_logs = 0;
        if (e0_fifo_read_logs < 192u &&
            (data_index_ < 64 || data_index_ + 16 >= static_cast<int>(data_buffer_.size()))) {
          ++e0_fifo_read_logs;
          LOG_INFO(
              "CDROM: E0 fifo read pc=0x%08X idx=%d size=%zu ready=%u req=%u "
              "lba=%d val=0x%02X if=0x%02X ie=0x%02X cyc=%llu",
              sys_ ? sys_->cpu().pc() : 0u, data_index_, data_buffer_.size(),
              data_ready_ ? 1u : 0u, data_request_ ? 1u : 0u, read_lba_,
              static_cast<unsigned>(value),
              static_cast<unsigned>(interrupt_flag_),
              static_cast<unsigned>(interrupt_enable_),
              static_cast<unsigned long long>(sys_ ? sys_->device_cpu_cycle() : 0u));
        }
      }
      ++data_index_;
      last_data_read_cycle_ = sys_ ? static_cast<u64>(sys_->device_cpu_cycle()) : 0u;
      if (read_whole_sector_ && (mode_ & 0x40u) != 0u &&
          data_index_ >= kRawSectorStreamHeaderBytes) {
        active_data_stream_header_consumed_ = true;
      }
      if (data_index_ >= static_cast<int>(data_buffer_.size()) ||
          can_discard_unread_sector_tail()) {
        complete_active_data_buffer();
      }
      return value;
    }
    if (g_log_fmv_diagnostics && mode_ == 0xE0u) {
      static u32 e0_fifo_overread_logs = 0;
      if (e0_fifo_overread_logs < 96u) {
        ++e0_fifo_overread_logs;
        LOG_WARN(
            "CDROM: E0 fifo overread pc=0x%08X idx=%d size=%zu ready=%u req=%u "
            "lba=%d if=0x%02X ie=0x%02X cyc=%llu",
            sys_ ? sys_->cpu().pc() : 0u, data_index_, data_buffer_.size(),
            data_ready_ ? 1u : 0u, data_request_ ? 1u : 0u, read_lba_,
            static_cast<unsigned>(interrupt_flag_),
            static_cast<unsigned>(interrupt_enable_),
            static_cast<unsigned long long>(sys_ ? sys_->device_cpu_cycle() : 0u));
      }
    }
    return 0;
  }

  case 3:
    if (index_reg_ == 0 || index_reg_ == 2) {
      return static_cast<u8>(interrupt_enable_ | 0xE0u);
    }
    return static_cast<u8>(interrupt_flag_ | 0xE0u);
  }

  return 0xFFu;
}

void CdRom::write8(u32 offset, u8 value) {
  // FIX: offset masking was incorrectly commented out. Without this mask,
  // writes with stray high bits in the offset fall through all switch cases
  // silently, losing commands and parameters entirely.
  offset &= 0x3u;
  if (g_trace_cdrom) {
    static u64 cdrom_write_counter = 0;
    if (trace_should_log(cdrom_write_counter, g_trace_burst_cdrom,
                         g_trace_stride_cdrom)) {
      LOG_DEBUG("CDROM: write8 off=%u bank=%u value=%02X",
                static_cast<unsigned>(offset), static_cast<unsigned>(index_reg_),
                value);
    }
  }

  switch (offset) {
  case 0:
    index_reg_ = value & 0x3;
    return;

  case 1:
    switch (index_reg_) {
    case 0:
      last_command_ = value;
      ++command_counter_;
      ++command_hist_[static_cast<size_t>(value)];
      command_busy_cycles_ = command_busy_for(value);
      command_busy_ = command_busy_cycles_ > 0;
      if (const char *trace = std::getenv("VIBESTATION_CD_COMMAND_TRACE");
          trace != nullptr && trace[0] == '1') {
        LOG_WARN(
            "CDCMD_START kind=host cmd=%02X pc=%08X cpu=%llu busy=%d "
            "flag=%02X en=%02X count=%llu",
            static_cast<unsigned>(value), sys_ ? sys_->cpu().pc() : 0u,
            static_cast<unsigned long long>(
                sys_ ? sys_->device_cpu_cycle() : 0u),
            command_busy_cycles_, static_cast<unsigned>(interrupt_flag_),
            static_cast<unsigned>(interrupt_enable_),
            static_cast<unsigned long long>(command_counter_));
      }
      execute_command(value);
      param_fifo_.clear();
      return;
    case 1:
      host_audio_regs_[6] = value;
      return;
    case 2:
      host_audio_regs_[1] = value;
      return;
    case 3:
      atv_pending_[2] = value;
      return;
    default:
      LOG_WARN("CDROM: Write to port 1 index %u = 0x%02X", index_reg_, value);
      return;
    }

  case 2:
    switch (index_reg_) {
    case 0:
      if (param_fifo_.size() < kFifoCapacity) {
        param_fifo_.push_back(value);
      }
      return;
    case 1:
      interrupt_enable_ = static_cast<u8>(value & kHintMaskAll);
      refresh_irq_line();
      return;
    case 2:
      atv_pending_[0] = value;
      return;
    case 3:
      atv_pending_[3] = value;
      return;
    default:
      return;
    }

  case 3:
    switch (index_reg_) {
    case 0:
      host_audio_regs_[0] = value;
      if (g_log_fmv_diagnostics) {
        const bool new_request = (value & 0x80u) != 0;
        if (new_request != data_request_) {
          static u32 bfrd_log_count = 0;
          if (bfrd_log_count < 96u) {
            ++bfrd_log_count;
            const size_t remaining =
                (data_ready_ && data_index_ < static_cast<int>(data_buffer_.size()))
                    ? (data_buffer_.size() -
                       static_cast<size_t>(std::max(0, data_index_)))
                    : 0u;
            LOG_WARN(
                "CDROM: BFRD %u->%u value=0x%02X ready=%u index=%d size=%zu remaining=%zu",
                data_request_ ? 1u : 0u, new_request ? 1u : 0u,
                static_cast<unsigned>(value), data_ready_ ? 1u : 0u,
                data_index_, data_buffer_.size(), remaining);
          }
        }
      }
      data_request_ = (value & 0x80u) != 0;
      if ((value & 0x20u) != 0) {
        host_audio_regs_[7] = 1;
      }
      return;

    case 1: {
      if ((value & 0x40u) != 0) {
        param_fifo_.clear();
      }
      if ((value & 0x20u) != 0) {
        adpcm_busy_cycles_ = 0;
      }
      bool acked_irq = false;
      if ((value & 0x1Fu) != 0) {
        const u8 ack_mask = static_cast<u8>(value & 0x1Fu);
        const u8 old_flag = static_cast<u8>(interrupt_flag_ & kHintMaskAll);
        if (g_log_fmv_diagnostics && mode_ == 0xE0u) {
          static u32 irq_ack_log_count = 0;
          if (irq_ack_log_count < 256u) {
            ++irq_ack_log_count;
            LOG_WARN(
                "CDROM: irq ack pc=0x%08X val=0x%02X ack=0x%02X old_flag=0x%02X if_before=0x%02X ie=0x%02X resp_idx=%d resp_size=%zu cyc=%llu",
                sys_ ? sys_->cpu().pc() : 0u, static_cast<unsigned>(value),
                static_cast<unsigned>(ack_mask), static_cast<unsigned>(old_flag),
                static_cast<unsigned>(interrupt_flag_),
                static_cast<unsigned>(interrupt_enable_), response_index_,
                response_fifo_.size(),
                static_cast<unsigned long long>(sys_ ? sys_->device_cpu_cycle() : 0u));
          }
        }
        if ((old_flag & ack_mask) != 0u) {
          interrupt_flag_ =
              static_cast<u8>(interrupt_flag_ & static_cast<u8>(~ack_mask));
          if (old_flag != 0u && (interrupt_flag_ & kHintMaskAll) == 0u) {
            last_irq_clear_cycle_ =
                sys_ ? static_cast<u64>(sys_->device_cpu_cycle()) : last_irq_clear_cycle_;
          }
          acked_irq = true;
        }
      }
      if ((value & 0x80u) != 0) {
        response_fifo_.clear();
        response_index_ = 0;
      }
      if (acked_irq) {
        maybe_promote_queued_sector(false, true);
      }
      refresh_irq_line();
      service_pending_irq();
      deliver_pending_async_irq();
      return;
    }

    case 2:
      atv_pending_[1] = value;
      return;

    case 3:
      host_audio_apply_ = value;
      cdda_adp_muted_ = (value & 0x01u) != 0;
      if ((value & 0x20u) != 0) {
        atv_active_ = atv_pending_;
      }
      return;
    default:
      return;
    }
  }
}

void CdRom::tick(u32 cycles) {
  const bool profile_detailed = g_profile_detailed_timing;
  std::chrono::high_resolution_clock::time_point t0{};
  if (profile_detailed) {
    t0 = std::chrono::high_resolution_clock::now();
  }

  const int step = static_cast<int>(cycles);

  if (irq_line_request_pending_) {
    irq_line_delay_cycles_ -= step;
    if (irq_line_delay_cycles_ <= 0) {
      irq_line_request_pending_ = false;
      irq_line_delay_cycles_ = 0;
      if ((interrupt_enable_ & interrupt_flag_ & kHintMaskAll) != 0u) {
        sys_->irq().request(Interrupt::CDROM);
      }
    }
  }

  if (sector_redelivery_pending_) {
    sector_redelivery_delay_cycles_ -= step;
    if (sector_redelivery_delay_cycles_ <= 0) {
      promote_queued_sector_after_drain(false);
    }
  }

  if (command_busy_) {
    command_busy_cycles_ -= step;
    if (command_busy_cycles_ <= 0) {
      command_busy_cycles_ = 0;
      command_busy_ = false;
      service_pending_irq();
      deliver_pending_async_irq();
    }
  }

  if (adpcm_busy_cycles_ > 0) {
    adpcm_busy_cycles_ -= step;
    if (adpcm_busy_cycles_ < 0) {
      adpcm_busy_cycles_ = 0;
    }
  }

  if (pending_second_.active) {
    pending_second_.delay -= step;
    if (pending_second_.delay <= 0) {
      pending_second_.active = false;
      enqueue_irq(pending_second_.irq, std::move(pending_second_.response), false);
      pending_second_.response.clear();
    }
  }

  if (pending_async_irq_.active) {
    pending_async_irq_.delay -= step;
    if (pending_async_irq_.delay <= 0) {
      pending_async_irq_.delay = kCdAsyncRetryDelayCycles;
      deliver_pending_async_irq();
    }
  }

  if (insert_probe_active_) {
    insert_probe_delay_cycles_ -= step;
    if (insert_probe_delay_cycles_ <= 0) {
      switch (insert_probe_stage_) {
      case 0:
        execute_internal_command(0x19u, {0x20u});
        break;
      case 1:
        execute_internal_command(0x01u, {});
        break;
      case 2:
        execute_internal_command(0x01u, {});
        break;
      default:
        insert_probe_active_ = false;
        break;
      }

      if (insert_probe_active_) {
        ++insert_probe_stage_;
        insert_probe_delay_cycles_ = 4000;
        if (insert_probe_stage_ > 2) {
          insert_probe_active_ = false;
        }
      }
    }
  }

  // Cycles of this tick left for the read period once a seek finishes: the
  // first sector period starts when the seek ends, not at the tick start.
  int reading_cycles = step;
  if (state_ == State::Seeking) {
    const int seek_left = std::max(pending_cycles_, 0);
    pending_cycles_ -= step;
    if (pending_cycles_ <= 0) {
      read_lba_ = seek_target_valid_ ? seek_target_lba_ : read_lba_;
      seek_complete_ = true;
      if (pending_read_start_) {
        pending_read_start_ = false;
        read_startup_pending_ = false;
        state_ = State::Reading;
        pending_cycles_ = std::max(1, read_period_cycles_);
        reading_cycles = std::max(0, step - seek_left);
      } else {
        state_ = State::Idle;
        finish_seek_command();
      }
    }
  }

  if (state_ == State::Reading) {
    int remaining = reading_cycles;
    while (remaining > 0 && state_ == State::Reading) {
      if (pending_cycles_ > remaining) {
        pending_cycles_ -= remaining;
        break;
      }
      remaining -= std::max(0, pending_cycles_);
      refresh_read_period();
      pending_cycles_ = std::max(1, read_period_cycles_);

      bool ok = cdda_playing_ ? stream_cdda_sector() : read_sector();
      if (!ok) {
        seek_error_ = true;
        state_ = State::Idle;
        cdda_playing_ = false;
        read_startup_pending_ = false;
        enqueue_irq(5, make_error_response(stat_byte(), 0x04u), false);
        break;
      }

      read_startup_pending_ = false;
      ++sector_counter_;
      if (!cdda_playing_) {
        // Only fire INT1 when a real host-data sector landed in the buffer.
        // XA ADPCM sectors are consumed silently by maybe_decode_xa_audio()
        // and leave data_ready_ false. On real hardware those sectors do NOT
        // generate INT1; firing it with an empty buffer corrupts the game's
        // sector count and causes DMA reads to return zeros.
        if (last_sector_had_data_) {
          enqueue_data_irq(std::move(last_sector_payload_), read_lba_,
                           last_sector_realtime_stream_);
          last_sector_had_data_ = false;
          last_sector_realtime_stream_ = false;
          last_sector_payload_.clear();
        }
      } else if ((mode_ & 0x04u) != 0) {
        const int abs_lba = read_lba_ + 150;
        if ((abs_lba % 10) == 0) {
          const CdTrack *track = track_for_lba(read_lba_);
          const int track_start = (track != nullptr) ? track->index01_abs_lba : 150;
          const int rel_lba = std::max(0, abs_lba - track_start);
          u8 rel_m = 0;
          u8 rel_s = 0;
          u8 rel_f = 0;
          u8 abs_m = 0;
          u8 abs_s = 0;
          u8 abs_f = 0;
          lba_to_msf_bcd(rel_lba, rel_m, rel_s, rel_f);
          lba_to_msf_bcd(abs_lba, abs_m, abs_s, abs_f);
          const bool rel = (abs_lba % 32) >= 16;
          const u8 track_no = to_bcd(clip_u8(
              std::clamp((track != nullptr) ? track->number : 1, 1, 99)));
          const u8 ss = rel ? static_cast<u8>(rel_s | 0x80u) : abs_s;
          const u8 mm = rel ? rel_m : abs_m;
          const u8 ff = rel ? rel_f : abs_f;
          enqueue_irq(1, {stat_byte(), track_no, 0x01u, mm, ss, ff, 0x00u, 0x00u},
                      false);
        }
      }

      const CdTrack *track = track_for_lba(read_lba_);
      const int end_lba = track_end_lba(track);
      if (end_lba >= 0 && read_lba_ >= end_lba) {
        if (cdda_playing_) {
          cdda_playing_ = false;
          state_ = State::Idle;
          if ((mode_ & 0x02u) == 0) {
            motor_on_ = false;
          }
          enqueue_irq(4, {stat_byte()}, false);
        } else {
          state_ = State::Idle;
        }
        break;
      }

      ++read_lba_;

      // The drive keeps reading while the CPU services INT1. If the game is a
      // little late clearing an interrupt, subsequent sectors are buffered or
      // missed; the physical disc does not pause until the host catches up.
    }
  }

  service_pending_irq();

  if (profile_detailed && sys_ != nullptr) {
    const auto t1 = std::chrono::high_resolution_clock::now();
    sys_->add_cdrom_time(
        std::chrono::duration<double, std::milli>(t1 - t0).count());
  }
}

u32 CdRom::cycles_until_event() const {
  u32 best = kNoEvent;
  auto consider = [&](int cycles) {
    best = std::min(best, static_cast<u32>(std::max(cycles, 1)));
  };
  if (irq_line_request_pending_) {
    consider(irq_line_delay_cycles_);
  }
  if (sector_redelivery_pending_) {
    consider(sector_redelivery_delay_cycles_);
  }
  if (command_busy_) {
    consider(command_busy_cycles_);
  }
  if (pending_second_.active) {
    consider(pending_second_.delay);
  }
  if (pending_async_irq_.active) {
    consider(pending_async_irq_.delay);
  }
  if (insert_probe_active_) {
    consider(insert_probe_delay_cycles_);
  }
  if (state_ != State::Idle) {
    consider(pending_cycles_);
  }
  // tick() ends by promoting a queued response IRQ as soon as it can be
  // delivered; that is an event even without a running countdown.
  if (!pending_irqs_.empty() &&
      (interrupt_flag_ & kHintTypeMask) == 0 &&
      !(pending_irqs_.front().wait_for_command_idle && command_busy_)) {
    consider(1);
  }
  return best;
}

u32 CdRom::dma_read() {
  if (!data_ready_ || !data_request_ ||
      data_index_ >= static_cast<int>(data_buffer_.size())) {
    return 0;
  }

  u32 value = 0;
  for (int i = 0; i < 4; ++i) {
    u8 byte = 0;
    if (data_index_ < static_cast<int>(data_buffer_.size())) {
      byte = data_buffer_[static_cast<size_t>(data_index_++)];
    }
    value |= static_cast<u32>(byte) << (i * 8u);
  }
  last_data_read_cycle_ = sys_ ? static_cast<u64>(sys_->device_cpu_cycle()) : 0u;

  if (read_whole_sector_ && (mode_ & 0x40u) != 0u &&
      data_index_ >= kRawSectorStreamHeaderBytes) {
    active_data_stream_header_consumed_ = true;
  }

  if (data_index_ >= static_cast<int>(data_buffer_.size()) ||
      can_discard_unread_sector_tail()) {
    complete_active_data_buffer();
    if (g_log_fmv_diagnostics) {
      static u32 dma_drain_log_count = 0;
      if (dma_drain_log_count < 64u) {
        ++dma_drain_log_count;
        LOG_WARN("CDROM: DMA drained buffer size=%zu mode=0x%02X whole=%u",
                 data_buffer_.size(), mode_, read_whole_sector_ ? 1u : 0u);
      }
    }
  }
  return value;
}
