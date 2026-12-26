// Runs grbl/stepper.c and grbl/planner.c on the host: a planned stop, hold or override never counts as running dry,
// a foreground held up in the middle of a motion always does.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "grbl/hal.h"
#include "grbl/protocol.h"
#include "grbl/planner.h"
#include "grbl/stepper.h"
#include "grbl/state_machine.h"
#include "grbl/task.h"

system_t sys;
grbl_hal_t hal;
grbl_t grbl;
settings_t settings;
parser_state_t gc_state;

static uint32_t now_us, period_us, longest_us;
static bool timer_on, interrupt;
static int resets, checks, failed;
static spindle_ptrs_t spindle;
static spindle_param_t spindle_param;

void mc_reset (void) { resets++; }
void system_convert_array_steps_to_mpos (float *position, int32_t *steps) { for(int i = 0; i < N_AXIS; i++) position[i] = steps[i] / settings.axis[i].steps_per_mm; }
bool task_add_immediate (foreground_task_ptr fn, void *data) { (void)fn; (void)data; return true; }
void report_message (const char *msg, message_type_t type) { (void)msg; (void)type; }

sys_state_t state_get (void) { return timer_on ? STATE_CYCLE : STATE_IDLE; }
output_command_t *gc_clear_output_commands (volatile output_command_t *cmd) { (void)cmd; return NULL; }
float gc_get_accel_factor (uint8_t profile) { (void)profile; return 1.0f; }
spindle_t *gc_spindle_get (spindle_num_t num) { (void)num; static spindle_t s; s.hal = &spindle; return &s; }
void report_add_realtime (report_tracking_t report) { (void)report; }
bool task_add_delayed (foreground_task_ptr fn, void *data, uint32_t ms) { (void)fn; (void)data; (void)ms; return true; }
void task_delete (foreground_task_ptr fn, void *data) { (void)fn; (void)data; }
bool task_run_on_startup (foreground_task_ptr fn, void *data) { (void)fn; (void)data; return true; }
void mc_sync_backlash_position (void) {}

static uint32_t ticks (void) { return now_us / 1000; }
static void wake (void) { timer_on = true; period_us = hal.f_step_timer / 500; } // as the driver does
static void idle (bool clear) { (void)clear; timer_on = false; }
static void cycles (uint32_t c) { if(c > 0xFFFFF) c = 0xFFFFF; period_us = c; // capped as the driver does
    if(c > longest_us) longest_us = c; }
static void pulse (stepper_t *st) { (void)st; }
static void enable (axes_signals_t e, bool hold) { (void)e; (void)hold; }
static void irq (void) {}
static void set_bits (volatile uint_fast16_t *value, uint_fast16_t bits) { *value |= bits; }

#define CHECK(c) do { checks++; if(!(c)) { failed++; printf("line %d seed %u: %s\n", __LINE__, seed, #c); } } while(0)

static unsigned seed;
static float rnd (float a, float b) { return a + (b - a) * (float)rand() / (float)RAND_MAX; }

// Lets the step timer run for this long.
static void run (uint32_t us)
{
    uint32_t end = now_us + us;

    while(timer_on && now_us < end) {
        now_us += period_us ? period_us : 1;
        hal.stepper.interrupt_callback();
    }
    if(now_us < end)
        now_us = end;
}

// st_prep_buffer() calls this for every segment of a move with a speed dependent spindle: the step timer may interrupt it there.
float spindle_set_rpm (spindle_ptrs_t *s, float rpm, override_t o)
{
    (void)s; (void)o;
    if(interrupt && rand() % 4 == 0)
        run(rand() % 3000);
    return rpm;
}

static void setup (void)
{
    memset(&sys, 0, sizeof(sys));
    memset(&gc_state, 0, sizeof(gc_state));
    sys.override.feed_rate = sys.override.rapid_rate = 100;
    settings.junction_deviation = 0.01f;
    settings.planner_buffer_blocks = 40;
    for(int i = 0; i < N_AXIS; i++) {
        settings.axis[i].steps_per_mm = 100.0f;
        settings.axis[i].max_rate = 6000.0f;
        settings.axis[i].acceleration = 700.0f * 3600.0f;
#if ENABLE_JERK_ACCELERATION
        settings.axis[i].jerk = 14000.0f * 216000.0f;
#endif
    }
    hal.f_step_timer = 1000000;
    hal.get_elapsed_ticks = ticks;
    hal.stepper.wake_up = wake;
    hal.stepper.go_idle = idle;
    hal.stepper.cycles_per_tick = cycles;
    hal.stepper.pulse_start = pulse;
    hal.stepper.enable = enable;
    hal.irq_enable = hal.irq_disable = irq;
    hal.set_bits_atomic = set_bits;
    hal.stepper.interrupt_callback = stepper_driver_interrupt_handler;
    spindle.param = &spindle_param;
    timer_on = false;
    resets = longest_us = now_us = 0;
    plan_reset();
    st_reset();
    memset(&st_feed_stats, 0, sizeof(st_feed_stats));
}

static coord_data_t target;

static void add (float dist, float feed)
{
    plan_line_data_t pl;
    plan_data_init(&pl);
    pl.feed_rate = feed;
    pl.spindle.hal = &spindle;
    pl.condition.rapid_motion = rand() % 4 == 0;
    pl.condition.is_rpm_rate_adjusted = rand() % 2;
    pl.spindle.state.on = On;
    for(int i = 0; i < 3; i++)
        target.values[i] += rnd(-dist, dist);
    plan_buffer_line(target.values, &pl);
}

static void start (void)
{
    if(!timer_on && plan_get_current_block()) {
        sys.step_control.end_motion = Off;
        st_prep_buffer();
        st_wake_up();
    }
}

int main (int argc, char **argv)
{
    int stalls = 0, seeds = argc > 1 ? atoi(argv[1]) : 2000;

    for(seed = 1; seed <= (unsigned)seeds; seed++) {

        srand(seed);
        setup();
        memset(&target, 0, sizeof(target));

        // Served in time: short and long moves arriving at any moment, the buffer often emptied by a planned stop.
        interrupt = true;
        int moves = 5 + rand() % 40;
        float size = rand() % 2 ? 0.3f : 15.0f;
        int rounds = 0;
        while(moves || timer_on || plan_get_current_block()) {
            if(++rounds > 20000) { CHECK(!"finishes"); break; }
            if(moves && rand() % 3 == 0 && !plan_check_full_buffer()) {
                add(size, rnd(50, 6000));
                moves--;
                if(rand() % 2)
                    run(rand() % 20000); // the motion before it may end now
            }
            if(rand() % 40 == 0)
                plan_feed_override(10 + rand() % 190, rand() % 2 ? 100 : 25);
            start();
            st_prep_buffer();
            run(rand() % 45000);
            if(resets)
                break;
        }
        CHECK(resets == 0 && st_feed_stats.starved == 0);

        interrupt = false;

        // A hold ends at speed 0 with motion left.
        setup();
        memset(&target, 0, sizeof(target));
        add(60, rnd(1000, 6000)); add(60, rnd(1000, 6000));
        start();
        for(int i = rand() % 20; i; i--) { st_prep_buffer(); run(20000); }
        if(timer_on) {
            st_update_plan_block_parameters(false);
            sys.step_control.execute_hold = On;
            for(int i = 0; i < 5000 && timer_on; i++) { st_prep_buffer(); run(20000); }
            CHECK(!timer_on && resets == 0);
        }

        // Held up in the middle of a motion: the motors stop with part of it left.
        setup();
        memset(&target, 0, sizeof(target));
        for(int i = 0; i < 4; i++) add(60, rnd(1000, 6000));
        start();
        for(int i = rand() % 8; i; i--) { st_prep_buffer(); run(20000); }
        run(50000);
        CHECK(resets == 0);
        st_prep_buffer();
        run(400000);
        if(!timer_on && plan_get_current_block()) {
            stalls++;
            CHECK(resets == 1 && st_feed_stats.starved == 1);
            CHECK(st_feed_stats.max_gap_ms >= 60 && st_feed_stats.max_gap_ms <= 402 + longest_us / 1000);
        }
    }
    printf("%d checks, %d failed, %d stalls\n", checks, failed, stalls);
    if(stalls < seeds / 2) { printf("too few stalls to test anything\n"); return 1; }
    return failed != 0;
}
