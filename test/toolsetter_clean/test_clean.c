#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum { X_AXIS, Y_AXIS, Z_AXIS, A_AXIS, N_AXIS };
#define bit(n) (1 << (n))
#define X_AXIS_BIT bit(X_AXIS)
#define Y_AXIS_BIT bit(Y_AXIS)
#define Z_AXIS_BIT bit(Z_AXIS)
#define On 1
#define min(a, b) ((a) < (b) ? (a) : (b))
#define HIMILL_SETTING_CLEAN_ENABLE 1
enum { Mode_Standard, Mode_Laser };
enum { ToolChange_Normal, ToolChange_SemiAutomatic };
enum { STATE_IDLE, STATE_TOOL_CHANGE };
enum { CoordinateSystem_G30, CoordinateSystem_G59_3 };
enum { DelayMode_Dwell };
typedef int32_t tool_id_t;
typedef struct { tool_id_t tool_id; } tool_data_t;
typedef void (*on_tool_fn)(tool_data_t *);
typedef struct { struct { float values[N_AXIS]; } coord; } coord_system_data_t;
typedef struct { struct { int rapid_motion; } condition; } plan_line_data_t;
typedef struct { int on; } spindle_state_t;
typedef struct { int unused; } spindle_ptrs_t;
typedef struct { spindle_ptrs_t *hal; } spindle_t;

static struct { int32_t tlo_reference[N_AXIS], position[N_AXIS], probe_position[N_AXIS]; float home_position[N_AXIS]; struct { int mask; } tlo_reference_set, homed; } sys;
static struct { struct { float steps_per_mm; } axis[N_AXIS]; struct { int mode; } tool_change; int mode; } settings;
static struct { tool_data_t *tool; struct { float tool_length_offset[N_AXIS]; } modal; } gc_state;
static struct { int flags; } himill_settings;
static bool laser_mode_active;
static on_tool_fn on_tool_changed, on_tool_selected;

static int state, moves, spins, chained, fail_at_move;
static float path[32][N_AXIS], spin_z;
static bool spinning, moved_while_spinning;
static spindle_ptrs_t spindle_hal;
static spindle_t the_spindle = { &spindle_hal };

static int state_get (void) { return state; }
static spindle_t *gc_spindle_get (int n) { return &the_spindle; }
static void plan_data_init (plan_line_data_t *p) { memset(p, 0, sizeof *p); }
static bool protocol_buffer_synchronize (void) { return true; }
static void sync_position (void) {}
static void system_convert_array_steps_to_mpos (float *t, int32_t *s) { for (int i = 0; i < N_AXIS; i++) t[i] = s[i] / settings.axis[i].steps_per_mm; }
static bool settings_read_coord_data (int id, coord_system_data_t *c)
{
    *c = id == CoordinateSystem_G30 ? (coord_system_data_t){{{30, -7, 0, 0}}} : (coord_system_data_t){{{0, -7, -15, 0}}};
    return true;
}
static bool mc_line (float *t, plan_line_data_t *p)
{
    if (fail_at_move && moves + 1 == fail_at_move)
        return false;
    moved_while_spinning |= spinning;
    memcpy(path[moves++], t, sizeof path[0]);
    for (int i = 0; i < N_AXIS; i++)
        sys.position[i] = lroundf(t[i] * settings.axis[i].steps_per_mm);
    return true;
}
static bool spindle_set_state (spindle_ptrs_t *s, spindle_state_t st, float rpm)
{
    if ((spinning = st.on)) { spins++; spin_z = path[moves - 1][Z_AXIS]; }
    return true;
}
static bool delay_sec (float s, int mode) { return true; }

#include "clean.inc"

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", name, __LINE__, #c); failures++; } } while (0)
static void chain (tool_data_t *t) { chained++; }
static tool_data_t t0 = {0}, t1 = {1}, t2 = {2}, probe = {32};
#define TRIGGER_Z -40.0f // machine Z where T1 touches the toolsetter

static void finish_tool_change (tool_data_t *tool, float trigger)
{
    gc_state.tool = tool;
    state = STATE_TOOL_CHANGE;
    sys.probe_position[Z_AXIS] = lroundf(trigger * 400);
    gc_state.modal.tool_length_offset[Z_AXIS] = trigger - sys.tlo_reference[Z_AXIS] / 400.0f;
    himill_tool_changed(tool);
    state = STATE_IDLE;
}

// T1 measured and cutting at X80 Y60 Z-50
static void setup (void)
{
    memset(&sys, 0, sizeof sys); memset(&gc_state, 0, sizeof gc_state); memset(&himill_measured, 0, sizeof himill_measured);
    for (int i = 0; i < N_AXIS; i++) settings.axis[i].steps_per_mm = 400;
    settings.tool_change.mode = ToolChange_SemiAutomatic; settings.mode = Mode_Standard; laser_mode_active = false;
    himill_settings.flags = HIMILL_SETTING_CLEAN_ENABLE;
    sys.homed.mask = 7; sys.tlo_reference_set.mask = Z_AXIS_BIT; sys.tlo_reference[Z_AXIS] = -45 * 400;
    on_tool_selected = on_tool_changed = chain;
    finish_tool_change(&t1, TRIGGER_Z);
    sys.position[X_AXIS] = 80 * 400; sys.position[Y_AXIS] = 60 * 400; sys.position[Z_AXIS] = -50 * 400; sys.position[A_AXIS] = 90 * 400;
    moves = spins = chained = fail_at_move = 0; spinning = moved_while_spinning = false;
}

static void expect_skipped (const char *name, tool_data_t *next)
{
    himill_clean_toolsetter(next);
    CHECK(moves == 0); CHECK(spins == 0); CHECK(chained == 1);
}

int main (void)
{
    const char *name = "clean";
    setup();
    himill_clean_toolsetter(&t2);
    CHECK(spins == 1); CHECK(!spinning); CHECK(!moved_while_spinning); CHECK(chained == 1);
    CHECK(fabsf(spin_z - (TRIGGER_Z + 5)) < 0.01f);
    float prev[N_AXIS] = {80, 60, -50, 90};
    for (int i = 0; i < moves; i++) {
        bool xy = path[i][0] != prev[0] || path[i][1] != prev[1];
        CHECK(!xy || (path[i][2] == 0 && prev[2] == 0)); // sideways only with Z home
        CHECK(path[i][3] == 90);                          // rotary axis never moves
        CHECK(path[i][2] >= TRIGGER_Z + 4.99f || i == 0);
        memcpy(prev, path[i], sizeof prev);
    }
    CHECK(prev[0] == 80 && prev[1] == 60 && prev[2] == 0); // ends above the job

    setup(); himill_settings.flags = 0; expect_skipped("disabled", &t2);
    setup(); expect_skipped("same tool", &t1);
    setup(); finish_tool_change(&probe, TRIGGER_Z); chained = 0; expect_skipped("probe in spindle", &t2);
    setup(); finish_tool_change(&t0, TRIGGER_Z); chained = 0; expect_skipped("no tool", &t2);
    setup(); sys.tlo_reference_set.mask = 0; expect_skipped("no reference", &t2);
    setup(); sys.homed.mask = 3; expect_skipped("not homed", &t2);
    setup(); settings.mode = Mode_Laser; expect_skipped("laser mode", &t2);
    setup(); laser_mode_active = true; expect_skipped("laser output active", &t2);
    setup(); settings.tool_change.mode = ToolChange_Normal; expect_skipped("no auto measure", &t2);
    setup(); gc_state.modal.tool_length_offset[Z_AXIS] = 0; expect_skipped("G49 cleared the offset", &t2);
    setup(); gc_state.tool = &t2; himill_tool_changed(&t2); chained = 0; expect_skipped("M61, not measured", &t1);
    setup(); state = STATE_TOOL_CHANGE; sys.probe_position[Z_AXIS] = -10 * 400; himill_tool_changed(&t1); chained = 0; expect_skipped("offset is not from this probing", &t2);
    setup(); memset(&himill_measured, 0, sizeof himill_measured); expect_skipped("after a restart", &t2);

    name = "abort before the spindle starts";
    for (int n = 1; n <= 3; n++) { setup(); fail_at_move = n; himill_clean_toolsetter(&t2); CHECK(spins == 0); CHECK(moves == n - 1); CHECK(chained == 1); }

    name = "very short tool"; setup(); finish_tool_change(&t1, -2); himill_clean_toolsetter(&t2); CHECK(spin_z == 0);

    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures != 0;
}
