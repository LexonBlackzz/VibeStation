# LibCrypt support (.sbi / .lsd subchannel files) — implementation design

Status: design only, not implemented. Written 2026-12-08 so a smaller model can
implement it without redoing the research. Read the whole file before coding.

## 1. Background

LibCrypt is the copy protection on many PAL PS1 games (Spyro: Year of the Dragon
PAL, Medievil, FF8 PAL, ...). A pressed disc has ~16-32 sectors whose
subchannel-Q data (the drive's "where am I" position info) was deliberately
corrupted, including an invalid CRC. The drive rejects a Q block whose CRC is
invalid, so after reading such a sector the drive still reports the position of
the last sector that had a valid Q. The game reads a protected sector, issues
`GetlocP` (CD command 0x11) and checks the reported position:

* original disc -> position is stale (previous sector) -> game is happy;
* copy / plain .bin -> position is exact -> game treats it as a pirate copy
  (Spyro 3 PAL then quietly removes eggs/gems etc.).

Disc images don't carry subchannel data, so emulators load a side file that lists
the corrupted sectors: `.sbi` (most common, from redump.org) or `.lsd`.

VibeStation today: `CdRom::cmd_getloc_p()` (src/core/cdrom.cpp) synthesises the
answer from `last_sector_lba_` and never reads side files, so every LibCrypt game
looks like a copy.

## 2. File formats

Both formats key entries by **absolute** MSF in BCD (absolute LBA = MSF frames,
i.e. disc LBA + 150 for the usual 2 s pregap; use the existing
`lba <-> msf` helpers in cdrom.cpp and be careful with the +150).

### .sbi
* Header: 4 bytes `'S','B','I',0x00`. Anything else -> reject the file.
* Then entries of 14 bytes until EOF:
  * `u8 minute_bcd, second_bcd, frame_bcd` — absolute position;
  * `u8 type` — must be `1` (10 bytes of Q follow); any other value -> reject file;
  * `u8 q[10]` — Q bytes 0..9 (no CRC).
* Every SBI entry means "this sector's Q has an INVALID CRC" (DuckStation
  generates an inverted CRC for them). The q[10] contents do not matter for
  GetlocP because the drive rejects the block.

### .lsd
* No header. Entries of 15 bytes until EOF:
  * `u8 minute_bcd, second_bcd, frame_bcd` — absolute position;
  * `u8 q[12]` — full Q including the 2 CRC bytes (q[10], q[11]).
* Entry with invalid CRC -> same meaning as an SBI entry.
* Entry with valid CRC -> the drive accepts it: GetlocP after this sector
  reports q's own track/index/relative/absolute fields (q[1], q[2], q[3..5],
  q[7..9]).
* CRC: CRC-16/CCITT, poly 0x1021, init 0x0000, not reflected, result inverted
  (xor 0xFFFF), stored big-endian in q[10] (high) and q[11] (low).
  **Unverified** against a real .lsd file; if the owner has one, check that
  normal-looking entries validate. If unsure, treating every LSD entry as
  invalid (like SBI) is an acceptable first version — LibCrypt sectors are the
  invalid ones.

Reject (log a warning, load no data, still load the disc) on: bad header, entry
truncated at EOF, a non-BCD MSF byte, SBI type != 1.

## 3. File lookup

When a disc is loaded or live-swapped, look next to the image for, in order:

1. `<cue basename>.sbi`, `<cue basename>.lsd` (if a cue was given),
2. `<bin basename>.sbi`, `<bin basename>.lsd` (the resolved data file),

same directory as that file, first file that exists wins. `Game.cue` ->
`Game.sbi`. Log `CDROM: LibCrypt subchannel data: N sectors from <path>` on
success. No file -> no replacement data (normal case, no log spam).

## 4. Drive behaviour to implement

New CdRom state (cdrom.h):

```cpp
// LibCrypt: sectors whose subchannel Q has an invalid CRC (from .sbi/.lsd).
std::unordered_set<int> subq_invalid_lbas_;                // disc LBA (no +150)
std::unordered_map<int, std::array<u8, 12>> subq_override_; // LSD valid-CRC entries
int last_valid_subq_lba_ = -1;                              // what GetlocP reports
```

Rules (only active when `subq_invalid_lbas_` or `subq_override_` is non-empty;
with no side file loaded, behaviour must stay **bit-identical** to today —
accuracy rule, the GT2 regression replay and the compare suite must not move):

1. Every place that sets `last_sector_lba_ = read_lba_` for a sector that was
   actually read (`CdRom::read_sector()`; also `stream_cdda_sector()` if it sets
   a position) also does:
   `if (!subq_invalid_lbas_.count(lba)) last_valid_subq_lba_ = lba;`
2. The places that reset `last_sector_lba_ = -1` (new read stream, Setloc/seek,
   Init, Stop/Pause paths) do **not** reset `last_valid_subq_lba_`: the drive's
   Q latch is not cleared by those commands. Reset it to -1 only on disc
   load/swap/unload and `CdRom::reset()`.
3. `cmd_getloc_p()`: when replacement data is loaded, use
   `position_lba = last_valid_subq_lba_ >= 0 ? last_valid_subq_lba_ : <old expression>`.
   If `subq_override_` has that LBA, answer with its bytes
   `{q[1], q[2], q[3], q[4], q[5], q[7], q[8], q[9]}`; otherwise keep the
   existing synthesis. Without replacement data, leave the function as is.
4. `GetlocL` (0x10) is not affected (it returns the data header, not Q).

Not doing (ceiling, add if a game needs it): DuckStation also refreshes the Q
latch at seek completion and while paused; CD-DA "report" (mode bit 2) responses
are not touched.

## 5. Save states

The snapshot format has no version field and changing the CdRom layout breaks
old saves/rewind (see how commit f550fa1 packed a bit into an existing byte
instead). So **do not serialise** the new fields:

* The side-file data is disc metadata: it is reloaded with the disc, not saved.
* `last_valid_subq_lba_`: in `CdRom::restore_state()` (component_serialize.cpp)
  set it to `last_sector_lba_`. Ceiling: a state saved directly after reading a
  protected sector restores the exact position instead of the stale one; the
  next sector read fixes it. Note this in a `ponytail:` comment.

## 6. Where to put the code

* Parser: new `src/core/cd_subq_replacement.h/.cpp` with
  ```cpp
  struct CdSubqReplacement {
    std::unordered_set<int> invalid_lbas;
    std::unordered_map<int, std::array<u8, 12>> overrides;
    bool empty() const;
  };
  // Returns false (and leaves *out empty) for a malformed file.
  bool load_sbi(const std::string& path, CdSubqReplacement* out);
  bool load_lsd(const std::string& path, CdSubqReplacement* out);
  // Tries the lookup order of section 3; returns the path used or "".
  std::string load_subq_replacement_for_disc(const std::string& cue_path,
                                             const std::string& bin_path,
                                             CdSubqReplacement* out);
  ```
  Append the .cpp to the existing source list in CMakeLists.txt (keep order,
  append at the end of the core sources).
* `CdRom::load_bin_cue()` and `CdRom::swap_disc_image()`: after a successful
  load, call the lookup with the cue path and `resolved_disc_path_`; on failure
  paths (restore_previous_disc) keep the previous disc's data. `unload_disc()`
  clears it.
* Keep the CdRom members from section 4 (or a single `CdSubqReplacement`
  member) — whichever is shorter.

## 7. Tests (must exist before calling it done)

Add to `src/platform/scheduler_self_test.cpp` (runs headless without a BIOS via
`VibeStation.exe --scheduler-self-test`; reuse `make_system`, `cd_prepare`,
`cd_send_command`, `tick_clock`, `sync_cd_now`):

1. **Parser tests** (`libcrypt_sbi_parse`): write temp files with
   `std::filesystem::temp_directory_path()`; valid SBI with 2 entries -> 2 LBAs
   at the right values (check the +150 conversion: MSF 00:02:00 is LBA 0);
   bad header, truncated entry, type 2, non-BCD byte -> rejected. One LSD entry
   with a CRC computed by the same formula -> override; with flipped CRC ->
   invalid set.
2. **Drive test** (`libcrypt_getlocp_stale`): create a temp `.bin` of 64 Mode 2
   raw sectors (2352 bytes each, valid sync + header MSF so the existing reader
   accepts it — copy how `make_cueless_track` decides the mode; a file size
   divisible by 2352 but not 2048, or write a .cue with `MODE2/2352`), and a
   `.sbi` next to it marking sector 30. Load with `sys->load_game(bin, cue)`.
   Drive: Setloc (0x02, params = absolute MSF BCD of sector 29 written to
   0x1F801802 with index 0 before the command), ReadN (0x06), tick/sync until
   `cdrom().sector_count()` has grown by 2 (sectors 29 and 30 read; ack IRQs by
   writing 0x1F to 0x1F801803 with index 1 so reads continue), Pause (0x09),
   then GetlocP (0x11) and read the 8 response bytes from 0x1F801801.
   Expect absolute MSF of sector **29**. Same run without the .sbi file ->
   sector **30**. Also check sector 31 read after 30 reports 31.
3. Regression: `--cpu-backend-compare-test` and `--gpu-self-test` still pass,
   `--scheduler-self-test` passes. Optional (owner's machine, long): GT2 replay
   hashes unchanged (no .sbi exists for it, so nothing should move).

Real-game check (owner): a PAL LibCrypt game with the redump `.sbi` next to the
`.cue` should behave like an original; removing the `.sbi` should trigger its
protection (for Spyro 3 PAL the effects appear later in the game).

## 8. Implementation checklist

1. `cd_subq_replacement.{h,cpp}` + CMake + parser tests.
2. CdRom members, load/swap/unload hooks, log line.
3. `read_sector()` / `stream_cdda_sector()` latch update; `cmd_getloc_p()`.
4. `restore_state()` derivation (no layout change).
5. Drive test; run the three headless suites.
6. Line endings: `cdrom.h` and some other CdRom files are mixed CRLF/LF in the
   index; check `git diff --numstat` vs `--ignore-cr-at-eol` before committing
   (see AGENTS.md §8).
7. No Co-Authored-By / "Generated with" lines in the commit message.

## 9. Possible follow-up (not part of this task)

A Grim Reaper toggle "Ignore LibCrypt data" (pretend the .sbi is missing) would
let users see a game's anti-piracy punishments on purpose, like the existing
"Bad modchip" option.
