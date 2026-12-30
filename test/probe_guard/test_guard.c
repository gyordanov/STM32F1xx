#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define On 1
#define FS_ENABLE 1
#define FS_SDCARD 1
enum { STATE_IDLE = 0, STATE_ALARM = 1, STATE_CYCLE = 8, STATE_HOLD = 16, STATE_JOG = 32, STATE_TOOL_CHANGE = 512 };
enum { Probing_Off, Probing_Active };
enum { Probe_Default, Probe_Toolsetter };
enum { Message_Warning };
typedef uint32_t sys_state_t;
typedef union { uint32_t mask; struct { uint32_t probe_triggered : 1; }; } control_signals_t;
static struct { struct { int enable_protection; } probe; } settings;
static struct { int probing_state; } sys;
static struct { struct { int tool_change; } flags; } gc_state;
static bool spindle, sd_job, pin[2];
static uint32_t ms;
static int alarms;
static const char *msg;
static uint32_t ticks (void) { return ms; }
static bool triggered (int id) { return pin[id]; }
static control_signals_t get_state (void) { return (control_signals_t){0}; }
static void irq (control_signals_t s) { alarms += s.probe_triggered; }
static struct {
    uint32_t (*get_elapsed_ticks)(void);
    struct { bool (*is_triggered)(int); } probe;
    struct { void (*interrupt_callback)(control_signals_t); control_signals_t (*get_state)(void); } control;
    struct { int toolsetter; } driver_cap;
} hal = { ticks, { triggered }, { irq, get_state }, { 1 } };
static bool spindle_is_on (void) { return spindle; }
static bool himill_sd_job_active (void) { return sd_job; }
static void report_message (const char *m, int t) { msg = m; }
#include "guard.inc"

static int failed;
static void run (sys_state_t st) { for (int i = 0; i < 100; i++) { ms++; himill_probe_protection_poll(st); } }
static void start (bool probe) { memset(&d1s_probe_guard, 0, sizeof d1s_probe_guard); memset(&d1s_toolsetter_guard, 0, sizeof d1s_toolsetter_guard);
    settings.probe.enable_protection = 1; sys.probing_state = 0; gc_state.flags.tool_change = 0; spindle = sd_job = false; pin[0] = probe; pin[1] = false; alarms = 0; msg = ""; run(STATE_IDLE); }
static void check (const char *name, bool ok) { printf("%s %s\n", ok ? "ok  " : "FAIL", name); failed += !ok; }

int main (void)
{
    start(true); run(STATE_JOG); spindle = true; run(STATE_CYCLE); spindle = false; run(STATE_CYCLE); run(STATE_IDLE); run(STATE_JOG);
    check("unplugged: spindle on, off, keep moving", !alarms);
    start(false); run(STATE_JOG); pin[0] = true; run(STATE_IDLE); run(STATE_JOG);
    check("unplugged while idle", !alarms);
    start(false); run(STATE_JOG); gc_state.flags.tool_change = 1; run(STATE_CYCLE); pin[0] = true; run(STATE_TOOL_CHANGE); gc_state.flags.tool_change = 0; run(STATE_CYCLE);
    check("unplugged during a tool change", !alarms);
    start(false); run(STATE_JOG); sd_job = true; pin[0] = true; run(STATE_CYCLE); sd_job = false; run(STATE_JOG);
    check("touch during an SD job stays ignored", !alarms);
    start(false); run(STATE_JOG); pin[0] = true; run(STATE_JOG);
    check("3D probe crash while jogging", alarms && strstr(msg, "3D probe"));
    alarms = 0; run(STATE_ALARM); run(STATE_IDLE); run(STATE_JOG);
    check("back off after a crash", !alarms);
    pin[0] = false; run(STATE_JOG); pin[0] = true; run(STATE_CYCLE);
    check("guarded again once clear", alarms);
    start(false); run(STATE_CYCLE); run(STATE_HOLD); pin[0] = true; run(STATE_HOLD); run(STATE_CYCLE);
    check("touch during feed hold alarms on resume", alarms);
    start(false); spindle = true; run(STATE_CYCLE); pin[0] = true; run(STATE_CYCLE); spindle = false; run(STATE_CYCLE);
    check("3D probe ignored with the spindle on", !alarms);
    start(true); spindle = true; run(STATE_CYCLE); pin[1] = true; run(STATE_CYCLE);
    check("toolsetter crash with spindle on, probe unplugged", alarms && strstr(msg, "Toolsetter"));
    start(false); run(STATE_CYCLE); sys.probing_state = Probing_Active; pin[0] = true; run(STATE_CYCLE); sys.probing_state = Probing_Off; run(STATE_CYCLE);
    check("G38 contact, then back off", !alarms);
    start(false); run(STATE_JOG); settings.probe.enable_protection = 0; pin[0] = true; run(STATE_JOG);
    check("protection disabled", !alarms);
    puts(failed ? "FAILED" : "all passed");
    return failed != 0;
}
