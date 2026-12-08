#pragma once
#include "../core/input_recorder.h"
#include "emu_runner.h"
#include "frame_presentation_worker.h"
#include "grim_pull_state.h"
#include "../integrations/discord_presence.h"
#include "../core/config.h"
#include "../core/gpu_hw_renderer.h"
#include "../core/renderer.h"
#include "../core/system.h"
#include "../core/types.h"
#include "../input/input_manager.h"
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

struct SDL_Window;
union SDL_Event;
struct ImGuiIO;
struct ImVec2;
struct ImGuiContext;
struct HostWindow;
typedef void* SDL_GLContext;

// --open-grim-reaper: skip the launcher intro and open the Grim Reaper page (testing).
extern bool g_cli_open_grim_reaper;

class App {
public:
	void set_input_recorder_config(const InputRecorder::Config& config);
	// With a host window, the app runs inside it (shared with VibeStation 2)
	// instead of creating its own window, GL context and SDL instance.
	bool init(const HostWindow* host = nullptr);
	void run();
	// run() split up, so a host can interleave the two apps:
	// begin_run() once, then frame() until it returns false (quit).
	bool begin_run();
	bool frame();
	// The host switched to or away from this app.
	void on_activated();
	void on_deactivated();
	// True once, after the user confirmed switching to VibeStation 2 and the
	// screen has faded to black.
	bool take_vs2_switch_request();
	// Starts the switch as if the warning had been confirmed (--switch-test).
	void begin_vs2_switch();
	// A PS1 disc chosen in VibeStation 2: boot it here (after a switch back).
	void boot_disc_from_vs2(const std::string& path);
	void shutdown();
	bool launch_disc_from_cli(const std::string& bios_path,
		const std::string& disc_path, bool direct_boot);
	bool launch_bios_only_from_cli(const std::string& bios_path);

private:
	SDL_Window* window_ = nullptr;
	SDL_GLContext gl_context_ = nullptr;
	bool hosted_ = false;
	ImGuiContext* imgui_context_ = nullptr;
	// frame() loop state (formerly locals of run()).
	unsigned long long perf_freq_ = 0;
	double target_frame_sec_ = 1.0 / 60.0;
	// Switching to VibeStation 2: experimental warning, then a fade to black.
	bool vs2_warning_open_ = false;
	float vs2_warning_anim_ = 0.0f;
	float vs2_fade_out_ = -1.0f;   // < 0 idle, else seconds into the fade
	float activation_fade_ = 0.0f; // 1 = black, fades in after a switch back
	bool vs2_switch_requested_ = false;
	void draw_vs2_switch_overlay();
	bool create_own_window();
	bool init_imgui();
	const char* imgui_glsl_version_ = "#version 330";
	bool use_imgui_opengl2_backend_ = false;

	std::unique_ptr<System> system_;
	std::unique_ptr<Renderer> renderer_;
	// OpenGL upscaler (UI thread); null while g_gpu_upscale is 0.
	std::unique_ptr<GpuHwRenderer> hw_renderer_;
	GpuHwStream hw_stream_scratch_;
	std::unique_ptr<InputManager> input_;
	InputRecorder input_recorder_;
	InputRecorder::Config input_recorder_config_{};
	EmuRunner emu_runner_;
	FramePresentationWorker frame_presentation_worker_;
	bool runtime_ready_ = false;
	bool input_movie_cli_pending_ = false;
	char input_movie_record_path_[260] = "manual_replay";
	char input_movie_playback_path_[260] = "manual_replay";
	bool input_movie_stop_at_eof_ = false;
	bool input_movie_loop_ = false;

	// UI State
	bool show_demo_window_ = false;
	bool show_settings_ = false;
	bool definitive_detailed_settings_ = false;
	int definitive_settings_tab_ = 0;

	enum class DefinitiveSettingsTransition {
		Closed,
		Opening,
		Open,
		Closing
	};
	DefinitiveSettingsTransition definitive_settings_transition_ =
		DefinitiveSettingsTransition::Closed;
	float definitive_settings_transition_elapsed_ = 0.0f;
	bool show_about_ = false;
	bool show_debug_cpu_ = false;
	bool show_vram_ = false;
	bool show_perf_ = false;
	bool show_perf_profiler_ = false;
	bool show_logging_ = false;
	bool show_sound_status_ = false;
	bool show_grim_reaper_ = false; // Legacy panel; definitive UI uses the page state below.
	bool definitive_grim_reaper_active_ = false;
	bool definitive_grim_reaper_closing_ = false;
	bool definitive_grim_reaper_advanced_ = false;
	int definitive_grim_reaper_tab_ = 0; // 0 = 2.0 pulls, 1 = classic reapers
	float definitive_grim_reaper_visibility_ = 0.0f;
	int definitive_grim_reaper_style_ = 0;
	bool gameplay_exit_transition_active_ = false;
	bool gameplay_exit_transition_switched_ = false;
	float gameplay_exit_transition_elapsed_ = 0.0f;
	// Toolbar Stop ends the session; Exit keeps it paused behind the launcher,
	// which then offers Resume Emulation (session_suspended_).
	bool gameplay_exit_stops_ = true;
	bool session_suspended_ = false;
	void exit_gameplay_to_launcher(bool stop);
	// Ends the launcher startup sequence at once (a game booted from VS2).
	void skip_definitive_startup();
	std::string pending_vs2_disc_{};
	void boot_pending_vs2_disc();
	bool show_corruption_presets_ = false;
	bool show_bindings_config_ = false;
	bool show_fmv_diagnostics_ = false;
	bool gameplay_toolbar_turbo_active_ = false;
	bool gameplay_toolbar_rewind_active_ = false;
	float gameplay_toolbar_visibility_ = 0.0f;
	float gameplay_toolbar_reveal_hold_ = 0.0f;
	std::string bios_path_;
	std::string rom_directory_;
	std::string game_bin_path_;
	std::string game_cue_path_;
	std::string status_message_ = "Welcome to VibeStation!";
	char log_path_[260] = "vibestation_runtime.log";
	char log_search_[128] = "";
	u64 selected_log_seq_ = 0;
	bool log_auto_scroll_ = true;
	bool has_started_emulation_ = false;
	bool emu_input_focused_ = false;
	u16 last_button_state_ = 0xFFFF;
	bool show_fast_mode_notice_ = false;
	std::array<u32, 5> underrun_notice_buckets_ = {};
	u32 underrun_notice_bucket_index_ = 0;
	u32 underrun_notice_bucket_count_ = 0;
	u32 underrun_notice_bucket_sum_ = 0;
	u32 underrun_notice_last_tick_ms_ = 0;
	u64 underrun_notice_last_events_ = 0;
	float smoothed_audio_buffer_fill_pct_ = -1.0f;
	float smoothed_audio_buffer_available_ms_ = -1.0f;
	float smoothed_audio_queue_kb_ = -1.0f;
	bool slowdown_stutter_hint_active_ = false;
	u32 last_audio_metrics_smooth_tick_ms_ = 0;
	int pending_bind_index_ = -1;

	// Frame timing
	static constexpr int kPerfHistorySamples = 240;
	float game_fps_ = 0.0f;
		float video_fps_ = 0.0f;
	u32 game_frame_count_ = 0;
		u32 video_frame_count_ = 0;
	u32 last_fps_time_ = 0;
	u32 last_vram_update_ms_ = 0;
	u32 last_emulation_speed_sample_ms_ = 0;
	u64 last_emulation_speed_sample_frame_ = 0;
	double measured_emulation_speed_multiplier_ = 0.0;
	double present_ms_ = 0.0;
	double render_ms_ = 0.0;
	double swap_ms_ = 0.0;
	std::array<float, kPerfHistorySamples> perf_cpu_ms_history_ = {};
	std::array<float, kPerfHistorySamples> perf_gpu_ms_history_ = {};
	std::array<float, kPerfHistorySamples> perf_core_ms_history_ = {};
	std::array<u64, kPerfHistorySamples> perf_frame_id_history_ = {};
	std::array<u32, kPerfHistorySamples> perf_gpu_words_history_ = {};
	std::array<u32, kPerfHistorySamples> perf_gpu_draw_commands_history_ = {};
	std::array<std::array<u32, 8>, kPerfHistorySamples>
		perf_gpu_bucket_commands_history_ = {};
	std::array<u32, kPerfHistorySamples> perf_cpu_pc_history_ = {};
	std::array<u32, kPerfHistorySamples> perf_dma2_words_history_ = {};
	std::array<u32, kPerfHistorySamples> perf_dma2_base_history_ = {};
	std::array<u32, kPerfHistorySamples> perf_display_hash_history_ = {};
	int perf_history_write_index_ = 0;
	int perf_history_count_ = 0;
	u64 perf_history_last_frame_id_ = 0;
	bool perf_history_has_last_frame_id_ = false;
	EmuRunner::RuntimeSnapshot runtime_snapshot_{};
	std::vector<u32> latest_frame_rgba_{};
	int latest_frame_width_ = 0;
	int latest_frame_height_ = 0;
	unsigned int vram_debug_texture_ = 0;

	// Configurable performance options
	Config config_;
	bool config_vsync_ = true;
	bool config_low_spec_mode_ = false;
	bool config_direct_disc_boot_ = false;
	int config_turbo_speed_percent_ = 200;
	int config_slowdown_speed_percent_ = 50;
	bool config_spu_diagnostic_mode_ = false;
	bool config_discord_rich_presence_ = false;
	bool config_rewind_enabled_ = false;
	int config_rewind_buffer_seconds_ = 5;
	static constexpr int kMemoryCardSlotCount = 2;
	std::array<int, kMemoryCardSlotCount> config_memory_card_mode_ = { 0, 0 };
	std::array<std::string, kMemoryCardSlotCount> memory_card_target_paths_{};
	bool turbo_hold_active_ = false;
	bool slowdown_hold_active_ = false;
	std::unique_ptr<DiscordPresence> discord_presence_;

	// Grim Reaper (experimental BIOS corruption sandbox)
	int grim_reaper_area_index_ = 0;
	float grim_reaper_random_percent_ = 0.15f;
	char grim_reaper_custom_start_hex_[32] = "18000";
	char grim_reaper_custom_end_hex_[32] = "0";
	u32 grim_reaper_last_mutations_ = 0;
	std::string grim_reaper_last_output_path_;
	bool grim_reaper_mode_active_ = false;
	bool grim_reaper_keep_console_logs_ = false;
	bool grim_reaper_logs_suppressed_ = false;
	u32 grim_reaper_saved_log_mask_ = 0xFFFFFFFFu;
	LogLevel grim_reaper_saved_log_level_ = LogLevel::Info;
	bool grim_batch_intro_enabled_ = false;
	bool grim_batch_charset_enabled_ = false;
	bool grim_batch_end_enabled_ = false;
	float grim_batch_intro_percent_ = 0.02f;
	float grim_batch_charset_percent_ = 89.0f;
	float grim_batch_end_percent_ = 100.0f;
	bool grim_batch_use_custom_seeds_ = false;
	u64 grim_batch_intro_seed_ = 1u;
	u64 grim_batch_charset_seed_ = 1u;
	u64 grim_batch_end_seed_ = 1u;
	bool grim_use_custom_seed_ = false;
	u64 grim_seed_ = 1u;
	u64 grim_last_used_seed_ = 0u;
	// Classic BIOS engine: what each hit byte becomes, and where hits land (0 = random strike).
	GrimByteEngine grim_engine_;
	int grim_every_ = 0;
	bool ram_reaper_enabled_ = false;
	u32 ram_reaper_writes_per_frame_ = 64u;
	float ram_reaper_intensity_percent_ = 35.0f;
	bool ram_reaper_affect_main_ram_ = true;
	bool ram_reaper_affect_vram_ = true;
	bool ram_reaper_affect_spu_ram_ = true;
	u32 ram_reaper_range_start_ = 0u;
	u32 ram_reaper_range_end_ = psx::RAM_SIZE - 1u;
	bool ram_reaper_use_custom_seed_ = false;
	u64 ram_reaper_seed_ = 1u;
	GrimByteEngine ram_reaper_engine_;
	u32 ram_reaper_every_ = 0;        // 0 = random writes; N = every Nth byte
	u32 ram_reaper_burst_frames_ = 0; // 0/1 = every frame; N = one pass every N frames
	u32 ram_reaper_freeze_cells_ = 0; // 0 = off; N = hold the last N hits
	// Disc Reaper (Classic): corrupts game data as the CD drive reads it.
	GrimDiscReaperConfig disc_reaper_;
	bool disc_reaper_enabled_ = false;
	float disc_reaper_start_seconds_ = 0.0f;
	bool disc_reaper_use_custom_seed_ = false;
	// FMV Reaper (Classic): corrupts movies inside the MDEC as they decode.
	GrimFmvReaperConfig fmv_reaper_;
	bool fmv_reaper_use_custom_seed_ = false;
	// Auto-corrupt (Classic BIOS styles): re-corrupt with a new seed on a timer.
	bool grim_auto_enabled_ = false;
	float grim_auto_seconds_ = 15.0f;
	bool grim_auto_armed_ = false;
	int grim_auto_style_ = 0;
	double grim_auto_next_ = 0.0;
	u64 ram_reaper_active_seed_ = 0u;
	u64 ram_reaper_total_mutations_ = 0;
	bool gpu_reaper_enabled_ = false;
	u32 gpu_reaper_writes_per_frame_ = 48u;
	float gpu_reaper_intensity_percent_ = 25.0f;
	bool gpu_reaper_affect_geometry_ = true;
	bool gpu_reaper_affect_texture_state_ = true;
	bool gpu_reaper_affect_display_state_ = false;
	bool gpu_reaper_use_custom_seed_ = false;
	u64 gpu_reaper_seed_ = 1u;
	u64 gpu_reaper_active_seed_ = 0u;
	u64 gpu_reaper_total_mutations_ = 0;
	bool sound_reaper_enabled_ = false;
	bool bad_modchip_enabled_ = false;
	u32 sound_reaper_writes_per_frame_ = 32u;
	float sound_reaper_intensity_percent_ = 20.0f;
	bool sound_reaper_affect_pitch_ = true;
	bool sound_reaper_affect_envelope_ = true;
	bool sound_reaper_affect_reverb_ = true;
	bool sound_reaper_affect_mixer_ = true;
	bool sound_reaper_use_custom_seed_ = false;
	u64 sound_reaper_seed_ = 1u;
	u64 sound_reaper_active_seed_ = 0u;
	u64 sound_reaper_total_mutations_ = 0;
	int sound_ram_voice_index_ = 0;
	bool sound_ram_multi_voice_export_ = false;
	std::array<bool, 24> sound_ram_voice_selected_ = { true };
	char grim_preset_name_[64] = "grim_preset";
	char batch_preset_name_[64] = "grim_batch";
	char ram_preset_name_[64] = "ram_reaper";
	char gpu_preset_name_[64] = "gpu_reaper";
	char sound_preset_name_[64] = "sound_reaper";
	int selected_corruption_preset_index_ = -1;
	bool game_library_dirty_ = true;
	u32 game_library_last_scan_ms_ = 0;
	bool rom_directory_valid_ = false;

	struct GameLibraryEntry {
		std::string title;
		std::string bin_path;
		std::string cue_path;
	};
	std::vector<GameLibraryEntry> game_library_;

	struct CorruptionPresetListEntry {
		std::string file_name;
		std::string display_name;
		std::string preset_type;
		std::filesystem::path path;
	};
	std::vector<CorruptionPresetListEntry> corruption_presets_;

	void process_events(bool& quit);
	bool should_route_keyboard_to_emu(const SDL_Event& event,
		const ImGuiIO& io) const;
	void update();
	void update_hw_upscaler();
	void render_ui();
	void push_performance_history_sample();
	void draw_performance_gpu_dip_diagnostics();
	void draw_performance_overlay(const ImVec2& image_pos, const ImVec2& image_size);

	// UI panels
	void menu_bar();
	void panel_emulator_screen();
	void draw_gameplay_toolbar(const ImVec2& image_pos, const ImVec2& image_size);
	void panel_definitive_home();
	void panel_definitive_settings();
	void open_definitive_settings();
	void close_definitive_settings();
	void panel_definitive_grim_reaper();
	void open_definitive_grim_reaper();
	void close_definitive_grim_reaper();
	void initialize_definitive_ui_fonts();
	void play_ui_cursor_sound();
	void play_ui_open_sound();
	void play_ui_close_sound();
	void release_definitive_ui_assets();
	void panel_settings();
	void panel_about();
	void panel_debug_cpu();
	void draw_input_panel();
    void draw_memory_card_panel();
	void draw_logging_panel();
	void draw_experimental_settings_panel();
	void draw_audio_panel();
	void draw_system_panel();
	void panel_vram();
	void panel_performance();
	void panel_sound_status();
	void panel_grim_reaper();
	void panel_corruption_presets();
	void panel_bindings_config();
	void panel_fmv_diagnostics();
	void draw_sound_status_content();
	void draw_bindings_config_content();
	void draw_fmv_diagnostics_content();
	void draw_spu_diagnostic_mode_controls();
	void update_vram_debug_texture();

	// File dialog helpers
	std::string open_file_dialog(const char* filter, const char* title);
	std::string open_folder_dialog(const char* title);
	bool resolve_disc_paths(const std::string& selected_path, std::string& bin_path,
		std::string& cue_path, std::string& error) const;
	void refresh_game_library();
	bool load_disc_from_ui(const std::string& bin_path, const std::string& cue_path);
	void warm_reset_from_ui();
	bool start_bios_from_ui();
	bool boot_disc_from_ui();
	bool start_configured_input_movie();
	bool start_input_recording_from_ui();
	bool start_input_playback_from_ui();
	InputRecorder::PlaybackEndBehavior input_movie_end_behavior() const;
	bool unload_disc_from_ui();
	bool save_snapshot_png();
	bool reap_and_reboot_bios();
	bool reap_and_reboot_bios_batch();
	std::array<std::string, kMemoryCardSlotCount> resolve_memory_card_paths() const;
	void apply_memory_card_settings(bool save_config);
	bool save_current_grim_preset(bool batch_mode);
	bool save_current_ram_preset();
	bool save_current_gpu_preset();
	bool save_current_sound_preset();
	bool load_corruption_preset(const std::filesystem::path& path);
	void refresh_corruption_preset_list();
	void set_grim_reaper_mode(bool enabled);
	void sync_ram_reaper_config();
	void disable_ram_reaper_mode();
	void sync_gpu_reaper_config();
	void disable_gpu_reaper_mode();
	void sync_sound_reaper_config();
	void disable_sound_reaper_mode();
	// The Classic runtime reapers off and any New Corruption machine released: every
	// path that boots, stops or swaps the BIOS goes back to an ordinary PlayStation.
	void stop_all_corruption();
	void sync_disc_reaper_config();
	void sync_fmv_reaper_config();
	void draw_fmv_reaper_tab();
	void grim_auto_arm(int style);
	void grim_auto_tick();
	void draw_disc_reaper_tab();
	void draw_ram_reaper_tricks();

	// Grim Reaper 2.0 live pulls (src/ui/panels/grim_pull_actions.cpp, panel in
	// src/ui/definitive/definitive_grim_pull.cpp).
	std::unique_ptr<GrimPullState> grim_pull_;
	GrimPullState& grim_pull_state();
	void grim_pull_update();
	void grim_pull_shutdown();
	void grim_pull_release();
	void grim_pull_clean_machine();
	bool grim_pull_paste_code(const std::string& text);
	bool grim_pull_new();
	bool grim_pull_boot(const GrimGenome& genome, u64 pull_number);
	bool grim_pull_start(const GrimGenome& full, const std::vector<char>& on, u64 pull_number);
	bool grim_pull_revive();
	bool grim_pull_boot_entry(u64 pull_number);
	void grim_pull_keep(u64 pull_number, bool keep);
	void grim_pull_start_mapping();
	void grim_pull_save_library();
	void draw_grim_pull_tab();

	// Deferred heavy initialization to avoid large stack allocations on startup.
	bool init_runtime();
	void load_persistent_config();
	void save_persistent_config() const;
	void try_autoload_bios_from_config();
	double current_speed_override() const;
	double current_effective_speed_multiplier() const;
	double current_emulation_slowdown_percent() const;
	void apply_speed_override();
	void sync_discord_presence_config();
	void update_discord_presence();
	std::string current_presence_content_name() const;
};
