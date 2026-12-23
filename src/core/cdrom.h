#pragma once
#include "cd_subq_replacement.h"
#include "grim_disc.h"
#include "types.h"
#include <array>
#include <atomic>
#include <cstddef>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

// ── CD-ROM Controller ──────────────────────────────────────────────
// State machine for the PS1 CD-ROM drive.
// Handles .bin/.cue disc images.

class System;

// Parsed .cue file track info
struct CdTrack {
  int number = 0;
  std::string type; // "MODE2/2352", "AUDIO", etc.
  std::string filename;
  int sector_size = 2352;
  int pregap_sectors = 0;
  int index01_file_lba = 0; // INDEX 01 position in current file (sectors)
  int index01_abs_lba = 150; // Absolute disc LBA for INDEX 01
  u64 index01_file_offset = 0; // Byte offset of INDEX 01 in current file
  u64 file_bytes = 0; // size of `filename`, measured once at load (0 = unknown)
};

class CdRom {
public:
  void init(System *sys) { sys_ = sys; }
  void reset();
  // Grim Reaper "bad modchip": the controller fails Sony's software checks.
  void set_bad_modchip(bool on) { bad_modchip_.store(on, std::memory_order_release); }
  // Grim Reaper disc corruption (any thread). Sectors are corrupted as they are read.
  void set_disc_reaper(const GrimDiscReaperConfig &cfg);
  // Name of the protected boot executable once the disc was scanned ("" before).
  std::string disc_reaper_boot_name() const;
  u64 disc_reaper_hits() const { return grim_disc_hits_.load(std::memory_order_relaxed); }
  bool bad_modchip() const { return bad_modchip_.load(std::memory_order_acquire); }

  bool load_bin_cue(const std::string &bin_path, const std::string &cue_path);
  bool swap_disc_image(const std::string &bin_path, const std::string &cue_path);
  void unload_disc();
  bool sector_data_ready() const { return data_ready_; }
  bool sector_data_request() const { return data_request_; }
  void notify_disc_inserted();
  bool is_disc_inserted() const { return disc_loaded_; }
  bool track_map_valid() const { return track_map_valid_; }
  const std::string &resolved_disc_path() const { return resolved_disc_path_; }
  u64 command_count() const { return command_counter_; }
  u64 command_count_for(u8 cmd) const {
    return command_hist_[static_cast<size_t>(cmd)];
  }
  u64 sector_count() const { return sector_counter_; }
  u8 last_irq_code() const { return last_irq_code_; }
  int busy_cycles_remaining() const { return command_busy_cycles_; }
  size_t pending_irq_count() const {
    return pending_irqs_.size() + (pending_second_.active ? 1u : 0u);
  }
  size_t response_fifo_size() const {
    if (response_index_ >= static_cast<int>(response_fifo_.size())) {
      return 0;
    }
    return response_fifo_.size() - static_cast<size_t>(response_index_);
  }
  size_t param_fifo_size() const { return param_fifo_.size(); }
  bool saw_read_command() const { return saw_read_command_; }
  bool saw_sector_visible() const { return saw_sector_visible_; }
  u64 read_command_count() const { return read_command_count_; }
  bool saw_getid() const { return saw_getid_; }
  bool saw_setloc() const { return saw_setloc_; }
  bool saw_seekl() const { return saw_seekl_; }
  bool saw_readn_or_reads() const { return saw_readn_or_reads_; }
  u64 irq_int1_count() const { return irq_int1_count_; }
  u64 irq_int2_count() const { return irq_int2_count_; }
  u64 irq_int3_count() const { return irq_int3_count_; }
  u64 irq_int4_count() const { return irq_int4_count_; }
  u64 irq_int5_count() const { return irq_int5_count_; }
  u64 read_buffer_stall_count() const { return read_buffer_stall_count_; }
  u64 response_promotion_count() const { return response_promotion_count_; }
  u64 status_e0_poll_count() const { return status_e0_poll_count_; }
  u64 status_e0_streak_max() const { return status_e0_streak_max_; }

  u8 read8(u32 offset);
  void write8(u32 offset, u8 value);

  void save_state(std::vector<u8>& buf) const;
  void restore_state(const u8*& pos, size_t& remaining);

  void tick(u32 cycles);
  // CPU cycles until the next autonomous state change (IRQ delay expiry,
  // sector arrival, command completion...). tick() called with exactly this
  // many cycles lands on that event; kNoEvent when the drive is quiescent.
  static constexpr u32 kNoEvent = 0xFFFFFFFFu;
  u32 cycles_until_event() const;

  // DMA reads a word from the data buffer
  u32 dma_read();
  bool dma_request() const { return data_ready_ && data_request_; }
  u32 dma_words_available() const {
    if (!data_ready_ ||
        data_index_ >= static_cast<int>(data_buffer_.size())) {
        return 0;
    }
    const size_t remaining_bytes =
        data_buffer_.size() - static_cast<size_t>(data_index_);
    return static_cast<u32>(remaining_bytes / 4u);
}
  int dma_data_index() const { return data_index_; }
  size_t dma_buffer_size() const { return data_buffer_.size(); }
  u8 mode() const { return mode_; }
  bool read_whole_sector() const { return read_whole_sector_; }
  int active_data_lba() const { return active_data_lba_; }
  int current_read_lba() const { return read_lba_; }
  u64 debug_stream_generation() const { return stream_generation_; }
  int debug_stream_start_lba() const { return stream_start_lba_; }
  u8 debug_last_command() const { return last_command_; }
  size_t debug_queued_sector_count() const {
    return queued_sector_buffers_.size();
  }
  u64 debug_last_irq_clear_cycle() const { return last_irq_clear_cycle_; }

private:
  std::atomic<bool> bad_modchip_{false};
  void grim_disc_apply(int psx_lba, std::vector<u8> &raw_sector, const CdTrack *track);
  mutable std::mutex grim_disc_mutex_;
  GrimDiscReaperConfig grim_disc_cfg_ = g_grim_disc_cli;
  GrimDiscLayout grim_disc_layout_;
  bool grim_disc_scanned_ = false;
  bool grim_disc_scanning_ = false;
  std::atomic<u64> grim_disc_hits_{0};
  System *sys_ = nullptr;
  bool disc_loaded_ = false;

  // Disc image
  std::ifstream bin_file_;
  // A track file other than the primary one (multi-file cues), kept open between reads.
  std::ifstream extra_file_;
  std::string extra_file_path_;
  std::vector<CdTrack> tracks_;
  std::string resolved_disc_path_;
  bool track_map_valid_ = false;

  // Registers
  u8 index_reg_ = 0; // Index register (bits 0-1 of status)
  u8 interrupt_enable_ = 0;
  u8 interrupt_flag_ = 0;

  // Command/Response FIFO
  std::vector<u8> param_fifo_;
  std::vector<u8> response_fifo_;
  int response_index_ = 0;

  // Data buffer (one sector = 2048 bytes of data)
  std::vector<u8> data_buffer_;
  int data_index_ = 0;
  bool data_ready_ = false;
  bool data_request_ = false;
  bool motor_on_ = false;
  bool shell_open_ = false;
  bool seek_error_ = false;
  bool id_error_ = false;

  // State
  enum class State {
    Idle,
    Seeking,
    Reading,
  };
  State state_ = State::Idle;

  // Deferred second response for multi-response commands
  struct PendingSecondResponse {
    bool active = false;
    int delay = 0;            // Cycles until delivery
    u8 irq = 0;               // INT number for second response
    std::vector<u8> response; // Response FIFO payload
  };
  PendingSecondResponse pending_second_;
  struct PendingAsyncIrq {
    bool active = false;
    // An INT1 announcing the sector already in the data buffer: that unread
    // buffer must not hold back the very IRQ that tells the host to read it.
    bool allow_current_data_ready = false;
    int delay = 0;
    u8 irq = 0;
    std::vector<u8> response;
  };
  PendingAsyncIrq pending_async_irq_;
  struct PendingIrq {
    u8 irq = 0;
    bool wait_for_command_idle = true;
    std::vector<u8> response;
  };
  struct QueuedSectorBuffer {
    std::vector<u8> payload;
    int data_lba = -1;
    bool realtime_stream = false;
  };
  std::deque<PendingIrq> pending_irqs_;
  std::deque<QueuedSectorBuffer> queued_sector_buffers_;
  std::vector<u8> last_sector_payload_;
  bool last_sector_had_data_ = false;
  bool last_sector_realtime_stream_ = false;
  std::array<u8, 8> last_sector_location_ = {};
  bool last_sector_location_valid_ = false;
  int last_sector_lba_ = -1;
  // LibCrypt (.sbi/.lsd): sectors with an invalid subchannel-Q CRC. GetlocP
  // keeps reporting the last sector with a valid Q. Not serialised (disc
  // metadata, reloaded with the disc); restore_state derives the latch.
  CdSubqReplacement subq_;
  int last_valid_subq_lba_ = -1;
  int active_data_lba_ = -1;
  bool active_data_realtime_stream_ = false;
  bool active_data_stream_header_consumed_ = false;

  // Seek target
  u8 seek_mm_ = 0, seek_ss_ = 0, seek_ff_ = 0;
  int read_lba_ = 0;
  u64 stream_generation_ = 0;
  int stream_start_lba_ = -1;
  int pending_cycles_ = 0;
  int read_period_cycles_ = 0;
  bool command_busy_ = false;
  int command_busy_cycles_ = 0;
  u8 last_command_ = 0;
  u8 last_irq_code_ = 0;
  u8 mode_ = 0;
  u8 filter_file_ = 0;
  u8 filter_channel_ = 0;
  std::array<u8, 8> host_audio_regs_ = {};
  u8 host_audio_apply_ = 0;
  u64 command_counter_ = 0;
  std::array<u64, 256> command_hist_ = {};
  u64 sector_counter_ = 0;
  bool saw_read_command_ = false;
  bool saw_getid_ = false;
  bool saw_setloc_ = false;
  bool saw_seekl_ = false;
  bool saw_readn_or_reads_ = false;
  bool saw_sector_visible_ = false;
  u64 read_command_count_ = 0;
  u64 irq_int1_count_ = 0;
  u64 irq_int2_count_ = 0;
  u64 irq_int3_count_ = 0;
  u64 irq_int4_count_ = 0;
  u64 irq_int5_count_ = 0;
  u64 read_buffer_stall_count_ = 0;
  u64 response_promotion_count_ = 0;
  u64 status_e0_poll_count_ = 0;
  u64 status_e0_streak_max_ = 0;
  u64 status_e0_streak_current_ = 0;
  u64 bin_size_ = 0;
  int seek_target_lba_ = 0;
  bool seek_target_valid_ = false;
  bool seek_complete_ = false;
  // A SeekL/SeekP that still owes its INT2; it comes when the head arrives.
  enum class PendingSeek : u8 { None = 0, Logical = 1, Physical = 2 };
  PendingSeek pending_seek_ = PendingSeek::None;
  bool read_whole_sector_ = false;
  bool pending_read_start_ = false;
  bool read_startup_pending_ = false;
  bool pending_reads_mode_ = false;
  bool cdda_playing_ = false;
  bool cdda_cmd_muted_ = false;
  bool cdda_adp_muted_ = false;
  int adpcm_busy_cycles_ = 0;
  std::array<u8, 4> atv_pending_ = {0x80u, 0x00u, 0x80u, 0x00u};
  std::array<u8, 4> atv_active_ = {0x80u, 0x00u, 0x80u, 0x00u};
  std::array<s16, 2> xa_hist1_ = {};
  std::array<s16, 2> xa_hist2_ = {};
  bool xa_stream_valid_ = false;
  u8 xa_stream_file_ = 0;
  u8 xa_stream_channel_ = 0;
  bool insert_probe_active_ = false;
  int insert_probe_delay_cycles_ = 0;
  int insert_probe_stage_ = 0;
  bool irq_line_request_pending_ = false;
  int irq_line_delay_cycles_ = 0;
  bool sector_redelivery_pending_ = false;
  int sector_redelivery_delay_cycles_ = 0;
  u64 last_irq_clear_cycle_ = 0;
  u64 last_data_read_cycle_ = 0;

  // Status byte
  u8 stat_byte() const;

  // Command handlers
  void execute_command(u8 cmd);
  void cmd_getstat();
  void cmd_setloc();
  void cmd_play();
  void cmd_readn();
  void cmd_pause();
  void cmd_init();
  void cmd_setmode();
  void cmd_seek(bool logical);
  void finish_seek_command();
  void cmd_getid();
  void cmd_reads();
  void cmd_test();
  void cmd_gettn();
  void cmd_gettd();
  void cmd_stop();
  void cmd_standby();
  void cmd_mute();
  void cmd_demute();
  void cmd_setfilter();
  void cmd_setsession();
  void cmd_getloc_l();
  void cmd_getloc_p();
  void cmd_readtoc();
  void execute_internal_command(u8 cmd, std::initializer_list<u8> params);

  // Helpers
  int msf_to_lba(u8 mm, u8 ss, u8 ff) const;
  int read_period_for_mode() const;
  int command_busy_for(u8 cmd) const;
  void refresh_read_period();
  void schedule_second_response(int delay_cycles, u8 irq,
                                std::vector<u8> response);
  void start_read_stream(bool reads_mode);
  bool read_raw_sector_for_lba(int psx_lba, std::vector<u8> &raw_sector,
                               const CdTrack **track_out = nullptr);
  int track_end_lba(const CdTrack *track) const;
  bool stream_cdda_sector();
  bool cd_audio_muted() const;
  void apply_host_audio_matrix(std::vector<s16> &samples) const;
  bool read_sector();
  void maybe_decode_xa_audio(const std::vector<u8> &raw_sector,
                             const CdTrack *track);
  void fire_irq(u8 irq_num);
  void enqueue_irq(u8 irq_num, std::vector<u8> response,
                   bool wait_for_command_idle = true);
  void enqueue_data_irq(std::vector<u8> payload, int source_lba,
                        bool realtime_stream);
  void activate_data_payload(std::vector<u8> payload, int source_lba,
                             bool realtime_stream);
  void queue_sector_buffer(std::vector<u8> payload, int source_lba,
                           bool realtime_stream);
  QueuedSectorBuffer pop_queued_sector_for_data_ready();
  void flush_data_pipeline();
  void clear_read_buffers_for_new_stream();
  bool can_discard_unread_sector_tail() const;
  bool can_replace_unread_logical_xa_sector() const;
  void complete_discardable_sector_tail();
  void maybe_promote_queued_sector(bool cpu_port_access,
                                   bool irq_ack_promotion = false);
  void complete_active_data_buffer();
  void promote_queued_sector_after_drain(bool immediate);
  bool has_unread_data_buffer() const;
  bool host_finished_with_sector() const;
  bool should_defer_sector_irq_for_unread_buffer() const;
  void service_pending_irq();
  void refresh_irq_line();
  void queue_or_deliver_async_irq(u8 irq_num, std::vector<u8> response,
                                  bool allow_current_data_ready = false);
  void deliver_pending_async_irq();
  bool has_pending_data_ready_irq() const;
  void select_latest_sector_for_data_ready_irq();
  const CdTrack *track_for_lba(int lba) const;
  bool parse_cue(const std::string &cue_path, const std::string &bin_dir);

  // BCD conversion
  static u8 to_bcd(u8 val) { return ((val / 10) << 4) | (val % 10); }
  static u8 from_bcd(u8 bcd) { return (bcd >> 4) * 10 + (bcd & 0xF); }
};
