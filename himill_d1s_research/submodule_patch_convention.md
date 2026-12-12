# D1S submodule patch convention

D1S firmware uses upstream-ish grblHAL submodule commits plus top-level patch files.

## Release model

- Keep parent `STM32F1xx` branch pointing submodules at base commits that GitHub users can fetch.
- Keep D1S-only submodule changes as patch files in this parent repo.
- Squash-merge parent work to the D1S release branch when ready.
- Builders should be able to clone/pull parent repo, initialize submodules, apply patches, then build firmware.

## Apply patches

Run from repo root:

```bash
git submodule update --init --recursive
bin/apply-d1s-submodule-patches
```

The script applies only the cumulative patch files:

- `himill_d1s_research/grbl_d1s_submodule_current.patch`
- `himill_d1s_research/keypad_d1s_submodule_current.patch`
- `himill_d1s_research/sdcard_d1s_submodule_current.patch`

Do **not** blindly apply every `*.patch` in `himill_d1s_research/`. That folder also contains ingredient/research patches used to explain or recreate parts of the cumulative patches.

## Updating patches during development

Local development may use detached submodule commits for convenience. Before release, regenerate cumulative patches from the parent gitlink base to the tested local submodule state:

```bash
git -C grbl diff <parent-grbl-gitlink>..HEAD > himill_d1s_research/grbl_d1s_submodule_current.patch
git -C keypad diff <parent-keypad-gitlink>..HEAD > himill_d1s_research/keypad_d1s_submodule_current.patch
git -C sdcard diff <parent-sdcard-gitlink>..HEAD > himill_d1s_research/sdcard_d1s_submodule_current.patch
```

Then make sure the parent commit tracks:

- board/build changes (`boards/himill_d1s.c`, `platformio.ini`, etc.)
- updated cumulative patch files
- base submodule gitlinks, not private detached submodule commits

## Current v0.16 base intent (grblHAL upstream 2026-10)

- Parent gitlinks stay at fetchable upstream commits (= `origin/master` of
  grblHAL/STM32F1xx as merged on branch `upstream-2026-10`):
  - `grbl` c3a887e, `keypad` c349330, `sdcard` d0fe753
  - `eeprom` 0c278db, `motors` 9229617, `odometer` a752dc6, `plugins` 0e298ef,
    `trinamic` 9b30417 (no D1S patches)
- The sdcard gitlink no longer points at the private local commit 1f7c372
  ("Add external SD ownership reclaim hooks"). Its changes (released-to-external
  gating, reclaim hooks) are folded into `sdcard_d1s_submodule_current.patch`
  together with the job-survives-sender-disconnect / read-error / root-mount
  changes, re-expressed against d0fe753 (`fatfs` -> `device.fs`, refactored
  stream API: `stream_set_file()` / `stream_is_file()`).
  `sdcard_1f7c372_gitlink_base.patch` is kept only as a historical ingredient.
- D1S `$453` MPG gate and related grbl/keypad/sdcard changes live in cumulative patches.
- v0.16 builds with `NGC_EXPRESSIONS_ENABLE=0` (flash); v0.15 is the last
  NGC-capable release. The cumulative patches still carry NGC-era hunks that are
  inert with NGC off (e.g. sdcard macros.c descriptions guard), so re-enabling
  NGC later only needs the build flag plus flash.
- F1 flash strip-down conventions (all in the cumulative patches):
  `NO_ALARM_ERROR_DESCRIPTIONS` (alarm/status prose incl. sdcard),
  `NO_COMMAND_HELP` (core `$HELP` prose; since v0.16 also the sdcard plugin's
  `$F`/`$FM`/`$YUP`... help via `SDCARD_COMMAND_HELP`), `NO_SETTINGS_DESCRIPTIONS`,
  `VFS_NO_MTIME`/`FATFS_NO_MTIME`, and avoiding heavy libc pulls
  (no `*printf` in `onG65MacroError`/fs_stream). The 2026-10 port briefly
  also patched `onNamedSubError` (snprintf) and `mc_arc` (hypotf->sqrtf);
  both were dropped again in v0.16 once NGC was turned off (onNamedSubError
  is compiled out without NGC; the flash is no longer needed).
- Dropped on the 2026-10 port because upstream rewrote the code:
  ngc_flowctrl.c named-sub filename `sprintf`->`strcpy` and sdcard macros.c
  `P<n>.macro` filename `sprintf`->`uitoa` (both now use `vfs_locate_file`
  with heap-sized names).
- The ingredient/research patches in this folder (`grbl_no_*`, `grbl_nvs_*`,
  `sdcard_no_*`, ...) were cut against the pre-2026-10 pins and are not
  maintained; the `*_d1s_submodule_current.patch` files are authoritative.
- Local build machine may keep submodule worktrees already patched/committed; parent release must not depend on those private commits.

## v0.17 base intent (grblHAL upstream 2026-12)

- Parent gitlinks = `origin/master` of grblHAL/STM32F1xx 81e33a8 as merged on
  branch `upstream-2026-12`:
  - `grbl` 0d15751 (build 20261212), `keypad` 9d20a28, `sdcard` 5f26932
  - `odometer` f8128fe, `plugins` 5150d78, `spindle` + `Src/spindle` 0b6b8de
    (new upstream gitlinks, not used by the D1S env), `eeprom` 0c278db,
    `motors` 9229617, `trinamic` 9b30417 (no D1S patches)
- Cumulative patches re-cut against those pins. Core moved
  `gc_state.tool_change/file_run/file_stream` to `gc_state.flags.*`; the
  board file follows.
- Pause-on-SD injects `M0`, not `M1`: upstream M1 now only stops when optional
  stop is enabled.
