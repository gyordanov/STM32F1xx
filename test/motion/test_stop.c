/* Runs grbl/stepper.c and grbl/planner.c on the host: moves with limited jerk must come to a stop like the ideal
   curve does, without creeping over the last part. usage: test [scan | trace <mm> <feed> | gcode <file>] */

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

static double now, period;
static bool timer_on;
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


#define F_TIMER 20000000.0

static uint32_t ticks (void) { return (uint32_t)(now * 1000.0); }
static void wake (void) { timer_on = true; period = 1.0 / 500.0; }
static void idle (bool clear) { (void)clear; timer_on = false; }
static void cycles (uint32_t c) { period = (c > 0xFFFFF ? 0xFFFFF : c) / F_TIMER; }
static void pulse (stepper_t *st) { (void)st; }
static void enable (axes_signals_t e, bool hold) { (void)e; (void)hold; }
static void irq (void) {}
static void set_bits (volatile uint_fast16_t *value, uint_fast16_t bits) { *value |= bits; }
float spindle_set_rpm (spindle_ptrs_t *s, float rpm, override_t o) { (void)s; (void)o; return rpm; }

#define CHECK(c) do { checks++; if(!(c)) { if(++failed < 15) printf("line %d: %s  (%s)\n", __LINE__, #c, what); } } while(0)
static char what[120];

static float spmm, accel, jerk;   // mm/s^2, mm/s^3

static void setup (void)
{
    memset(&sys, 0, sizeof(sys));
    memset(&gc_state, 0, sizeof(gc_state));
    sys.override.feed_rate = sys.override.rapid_rate = 100;
    settings.junction_deviation = 0.01f;
    settings.planner_buffer_blocks = 40;
    for(int i = 0; i < N_AXIS; i++) {
        settings.axis[i].steps_per_mm = spmm;
        settings.axis[i].max_rate = 2000.0f;
        settings.axis[i].acceleration = accel * 3600.0f;
        settings.axis[i].jerk = jerk * 216000.0f;
    }
    hal.f_step_timer = (uint32_t)F_TIMER;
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
    resets = 0;
    now = 0.0;
    plan_reset();
    st_reset();
}

static coord_data_t target;

static bool rapid, jog;

static void line (float x, float y, float feed)
{
    plan_line_data_t pl;
    plan_data_init(&pl);
    pl.feed_rate = feed;
    pl.condition.rapid_motion = rapid;
    pl.condition.jog_motion = jog;
    pl.spindle.hal = &spindle;
    target.values[0] += x; target.values[1] += y;
    plan_buffer_line(target.values, &pl);
}

#define MAX_LOG 4000000
static double *t_log; static int n_log;       // time of every step of X

static double go (void)
{
    int32_t last = sys.position[0];
    n_log = 0;
    sys.step_control.end_motion = Off;
    st_prep_buffer();
    st_wake_up();
    while(timer_on && now < 300.0) {
        now += period;
        hal.stepper.interrupt_callback();
        if(sys.position[0] != last && n_log < MAX_LOG) { last = sys.position[0]; t_log[n_log++] = now; }
        st_prep_buffer();
    }
    return now;
}

// Time over the last mm of the move.
static double tail (double mm)
{
    int k = (int)(mm * spmm);
    return k >= n_log ? t_log[n_log - 1] : t_log[n_log - 1] - t_log[n_log - 1 - k];
}

// Rest to rest over d at up to v: symmetrical jerk ramps.
static double ramp_time (double v) { return v >= accel * accel / jerk ? v / accel + accel / jerk : 2.0 * sqrt(v / jerk); }
static double ideal (double d, double v)
{
    if(v * ramp_time(v) > d) {
        double lo = 0.0, hi = v;
        for(int i = 0; i < 60; i++) { double m = 0.5 * (lo + hi); if(m * ramp_time(m) > d) hi = m; else lo = m; }
        v = lo;
    }
    return d / v + ramp_time(v);
}
// The same for the last mm: from rest backwards.
static double ideal_tail (double mm, double d, double v)
{
    double T = 0.5 * ideal(d, v), dt = 1e-5, x = 0, t = 0, vv = 0, a = 0, peak = v;
    (void)T;
    if(v * ramp_time(v) > d) { double lo = 0, hi = v; for(int i = 0; i < 60; i++) { double m = 0.5 * (lo + hi); if(m * ramp_time(m) > d) hi = m; else lo = m; } peak = lo; }
    while(x < mm) {
        if(vv < peak) { double need = a * a / (2 * jerk); a = peak - vv > need ? fmin(a + jerk * dt, accel) : fmax(a - jerk * dt, jerk * dt); vv = fmin(vv + a * dt, peak); }
        x += vv * dt; t += dt;
    }
    return t;
}

// Speed over the last ms before the stop, and the hardest braking over 10 ms, from the times of the steps.
static double speed_at (double t0, double t1)
{
    int n = 0;
    for(int i = n_log - 1; i >= 0 && t_log[i] > t0; i--) if(t_log[i] <= t1) n++;
    return n / spmm / (t1 - t0);
}

// Smoothness from the positions every 10 ms: size of the acceleration and of its change, percentiles.
#define SAMPLE 0.01
static float (*pos_log)[2]; static int n_pos; static double t_pos;
static void sample (void)
{
    while(now >= t_pos) {
        if(n_pos < 3000000) { pos_log[n_pos][0] = sys.position[0] / spmm; pos_log[n_pos++][1] = sys.position[1] / spmm; }
        t_pos += SAMPLE;
    }
}
static int cmp (const void *a, const void *b) { float x = *(float *)a, y = *(float *)b; return x < y ? -1 : x > y; }
static void smoothness (const char *name)
{
    float *a = malloc(n_pos * sizeof(float)), *j = malloc(n_pos * sizeof(float)); double px = 0, py = 0; int n = 0;
    for(int i = 2; i < n_pos; i++) {
        double x = (pos_log[i][0] - 2 * pos_log[i-1][0] + pos_log[i-2][0]) / SAMPLE / SAMPLE, y = (pos_log[i][1] - 2 * pos_log[i-1][1] + pos_log[i-2][1]) / SAMPLE / SAMPLE;
        a[n] = hypot(x, y); j[n++] = hypot(x - px, y - py) / SAMPLE; px = x; py = y;
    }
    qsort(a, n, sizeof(float), cmp); qsort(j, n, sizeof(float), cmp);
#define P(v, p) v[(int)((n - 1) * p)]
    printf("%s: acceleration 90%% %.0f 99%% %.0f 99.9%% %.0f max %.0f mm/s^2; jerk 90%% %.0f 99%% %.0f 99.9%% %.0f max %.0f mm/s^3\n", name,
           P(a, .9), P(a, .99), P(a, .999), a[n-1], P(j, .9), P(j, .99), P(j, .999), j[n-1]);
    free(a); free(j); n_pos = 0; t_pos = 0;
}

// Hardest braking, mm/s^2, between neighbouring 10 ms windows, the standstill after the end included.
static double braking (void)
{
    double end = t_log[n_log - 1], w = 0.01, worst = 0, after = 0;
    for(int k = 0; k < 40 && end - (k + 1) * w > t_log[0]; k++) {
        double v = speed_at(end - (k + 1) * w, end - k * w);
        if((v - after) / w > worst) worst = (v - after) / w;
        after = v;
    }
    return worst;
}

static void trace (float d, float feed)
{
    setup(); memset(&target, 0, sizeof(target));
    line(d, 0, feed);
    double end = go();
    end = t_log[n_log - 1];
    printf("%.3f mm F%.0f: %.3f s, ideal %.3f s; speed per 5 ms before the end:", d, feed, end, ideal(d, feed / 60));
    for(int k = 40; k > 0; k--) printf(" %.1f", speed_at(end - k * 0.005, end - (k - 1) * 0.005));
    printf("\n");
}

// Rapids at 2000 mm/min over distances up to 300 mm, with their acceleration measured from the steps.
static void rapids (float a, bool check)
{
    double sum = 0, sum_ideal = 0, worst = 0, brake = 0, brake_sum = 0; int n = 0;

    spmm = 1600.0f; accel = a; jerk = 10000; rapid = true;
    for(float d = 0.05f; d < 300; d *= 1.06f) {
        setup(); memset(&target, 0, sizeof(target));
        snprintf(what, sizeof(what), "rapid %.3f mm at %.0f", d, a);
        line(d, 0, 100);
        double t = go(), ti = ideal(d, 2000.0 / 60), b = braking();
        if(check) CHECK(b < 1.25 * a);
        n++; sum += t; sum_ideal += ti; brake_sum += b; if(b > brake) brake = b; if(t - ti > worst) worst = t - ti;
        if(check) { CHECK(sys.position[0] == lroundf(d * spmm)); CHECK(t - ti < 0.1 + 0.05 * ti); }
    }
    double t[4]; float ds[4] = { 5, 20, 100, 250 };
    for(int i = 0; i < 4; i++) { setup(); memset(&target, 0, sizeof(target)); line(ds[i], 0, 100); t[i] = go(); }
    printf("rapids at %.0f mm/s^2: %.1f s, ideal with jerk %.1f s, worst +%.2f s, braking hardest %.0f mean %.0f; 5/20/100/250 mm: %.3f %.3f %.3f %.3f s\n",
           a, sum, sum_ideal, worst, brake, brake_sum / n, t[0], t[1], t[2], t[3]);
    rapid = false;
}

// Jogs cancelled at any moment, while still speeding up too: distance and hardest braking after the button is let go.
static void jogs (float feed, bool check)
{
    double far = 0, brake = 0, brake_sum = 0, change = 0, slow = 0; int n = 0;

    spmm = 1600.0f; accel = 500; jerk = 10000; jog = true;
    for(int k = 1; k <= 400; k++) {
        double cancel = k * 0.0025, prev = 0, v1 = 0, a1 = 0, next = 0.01, t_end; int32_t at = 0; bool cancelled = false; double worst = 0;
        setup(); memset(&target, 0, sizeof(target));
        snprintf(what, sizeof(what), "jog F%.0f cancelled at %.4f s", feed, cancel);
        line(300, 0, feed);
        sys.step_control.end_motion = Off;
        st_prep_buffer(); st_wake_up();
        while(timer_on && now < 20) {
            now += period;
            hal.stepper.interrupt_callback();
            if(!cancelled && now >= cancel) {
                cancelled = true; at = sys.position[0];
                st_update_plan_block_parameters(false);
                sys.step_control.execute_hold = On;
            }
            st_prep_buffer();
            while(now >= next) {
                double x = sys.position[0] / spmm, v = (x - prev) / 0.01, a = (v - v1) / 0.01;
                if(cancelled && -a > worst) worst = -a;
                if(cancelled && fabs(a - a1) / 0.01 > change) change = fabs(a - a1) / 0.01;
                prev = x; v1 = v; a1 = a; next += 0.01;
            }
        }
        t_end = now;
        if(v1 / 0.01 > worst) worst = v1 / 0.01;
        double d = (sys.position[0] - at) / spmm;
        n++; brake_sum += worst; if(worst > brake) brake = worst; if(d > far) far = d; if(t_end - cancel > slow) slow = t_end - cancel;
        if(check) { CHECK(!timer_on && cancelled); CHECK(worst < 1.25 * accel); CHECK(t_end - cancel < 0.6); }
    }
    printf("jogs F%.0f cancelled: goes on for up to %.1f mm, %.2f s; braking hardest %.0f mean %.0f mm/s^2, hardest change %.0f mm/s^3\n", feed, far, slow, brake, brake_sum / n, change);
    jog = false;
}

// Paths of many moves, some with a feed hold and a resume or feed overrides on the way. Prints the total time.
static void paths (bool check)
{
    double total = 0, held = 0, slowest = 0; int n = 0, bad = 0;

    spmm = 1600.0f; accel = 500; jerk = 10000;
    for(unsigned seed = 1; seed <= 1500; seed++) {
        srand(seed);
        setup(); memset(&target, 0, sizeof(target));
        int kind = seed % 3, left = 5 + rand() % 60, hold_at = kind == 1 ? rand() % 400 : -1, loops = 0, spare = 1;
        float feed = 200 + rand() % 2800, len = rand() % 2 ? 0.2f : 6.0f, dir = 0, dist = 0;
        double t_last = 0, gap = 0; int32_t px = 0, py = 0;
        snprintf(what, sizeof(what), "path %u", seed);
        sys.step_control.end_motion = Off;
        while((left || timer_on || plan_get_current_block()) && now < 600.0) {
            while(left && !plan_check_full_buffer()) {
                float l = len * (0.1f + (rand() % 100) / 100.0f);
                dir += rand() % 6 ? 0.1f : (rand() % 628) / 100.0f;
                line(l * cosf(dir), l * sinf(dir), feed); dist += l; left--;
            }
            st_prep_buffer();
            if(!timer_on) {
                if(sys.step_control.execute_hold) { // stopped by the hold: resume
                    sys.step_control.flags = 0;
                    st_update_plan_block_parameters(false);
                    plan_cycle_reinitialize();
                    t_last = now; held++;
                    st_prep_buffer();
                }
                if(!plan_get_current_block() && !left && spare-- == 0) break; // the rest may be in the segment buffer
                st_wake_up();
            } else
                spare = 1;
            double until = now + 0.005;
            while(timer_on && now < until) {
                now += period;
                hal.stepper.interrupt_callback();
                if(sys.position[0] != px || sys.position[1] != py) {
                    px = sys.position[0]; py = sys.position[1];
                    if(now - t_last > gap) gap = now - t_last;
                    t_last = now;
                }
            }
            if(++loops == hold_at && timer_on) {
                st_update_plan_block_parameters(false);
                sys.step_control.execute_hold = On;
            }
            if(kind == 2 && loops % 40 == 0)
                plan_feed_override(20 + rand() % 180, 100);
        }
        n++; total += now; if(gap > slowest) slowest = gap; if(gap > 0.1) bad++;
        if(check) {
            CHECK(sys.position[0] == lroundf(target.values[0] * spmm) && sys.position[1] == lroundf(target.values[1] * spmm));
            CHECK(gap < 0.1);
        }
    }
    printf("%d paths, %.0f holds: %.1f s, longest time without a step %.2f s, %d above 0.1 s\n", n, held, total, slowest, bad);
}

// The G0/G1 moves and arcs of a G-code file.
static void gcode (const char *name)
{
    FILE *f = fopen(name, "r"); char l[300]; double pos[3] = {0}, feed = 1000; int mode = 0; static struct { float x, y, f; bool rapid; } m[200000]; int n = 0;
    if(!f) { perror(name); return; }
    while(fgets(l, sizeof(l), f) && n < 199000) {
        double w[26]; bool has[26] = {0};
        for(char *p = l; *p && *p != '(' && *p != ';'; p++) if(*p >= 'A' && *p <= 'Z') {
            char *e; double v = strtod(p + 1, &e); if(e == p + 1) continue;
            if(*p == 'G') { if(v >= 0 && v <= 3 && v == (int)v) mode = (int)v; else if(v == 53 || v == 28 || v == 30) goto next; }
            else { w[*p - 'A'] = v; has[*p - 'A'] = true; }
            p = e - 1;
        }
        if(has[5]) feed = w[5];
        if(!has[23] && !has[24]) continue;
        double x = has[23] ? w[23] : pos[0], y = has[24] ? w[24] : pos[1];
        if(mode >= 2 && (has[8] || has[9])) {
            double cx = pos[0] + (has[8] ? w[8] : 0), cy = pos[1] + (has[9] ? w[9] : 0), r = hypot(pos[0] - cx, pos[1] - cy);
            double a0 = atan2(pos[1] - cy, pos[0] - cx), a1 = atan2(y - cy, x - cx), d = a1 - a0;
            if(mode == 3 && d <= 1e-6) d += 2 * M_PI; if(mode == 2 && d >= -1e-6) d -= 2 * M_PI;
            int k = r > 0.002 ? (int)floor(fabs(0.5 * d * r) / sqrt(0.002 * (2 * r - 0.002))) : 0;
            for(int i = 1; i < k && n < 199000; i++) { m[n].x = cx + r * cos(a0 + d * i / k); m[n].y = cy + r * sin(a0 + d * i / k); m[n].f = feed; m[n++].rapid = false; }
        }
        m[n].x = x; m[n].y = y; m[n].f = feed; m[n++].rapid = mode == 0; pos[0] = x; pos[1] = y;
        next:;
    }
    fclose(f);
    spmm = 1600.0f; accel = getenv("ACCEL") ? atof(getenv("ACCEL")) : 500; jerk = 10000;
    setup(); memset(&target, 0, sizeof(target));
    int i = 0, slow = 0, spare = 1; int32_t px = 0, py = 0; double t_last = 0, gap = 0, crawl = 0;
    sys.step_control.end_motion = Off;
    while((i < n || timer_on || plan_get_current_block()) && now < 20000) {
        while(i < n && !plan_check_full_buffer()) {
            plan_line_data_t pl; plan_data_init(&pl); pl.feed_rate = m[i].f; pl.spindle.hal = &spindle; pl.condition.rapid_motion = m[i].rapid;
            target.values[0] = m[i].x; target.values[1] = m[i].y; i++;
            plan_buffer_line(target.values, &pl);
        }
        st_prep_buffer();
        if(!timer_on) { if(!plan_get_current_block() && spare-- == 0) break; st_wake_up(); } else spare = 1;
        double until = now + 0.005;
        while(timer_on && now < until) {
            now += period; sample(); hal.stepper.interrupt_callback();
            if(sys.position[0] != px || sys.position[1] != py) {
                px = sys.position[0]; py = sys.position[1];
                double g = now - t_last; if(g > gap) gap = g;
                if(g > 0.004) { crawl += g; if(g > 0.05) slow++; } // slower than 0.4 mm/s
                t_last = now;
            }
        }
    }
    printf("%s: %d moves, %.1f s; %.1f s of it slower than 0.4 mm/s; longest step %.2f s, %d above 0.05 s; end %s\n", name, n, now, crawl, gap, slow,
           sys.position[0] == lroundf(target.values[0] * spmm) && sys.position[1] == lroundf(target.values[1] * spmm) ? "exact" : "WRONG");
    smoothness("   path");
}

int main (int argc, char **argv)
{
    static const struct { const char *name; float spmm, accel, jerk; } axes[] = { { "XY", 1600.0f, 500, 10000 }, { "Z", 1600.0f, 250, 5000 } };
    bool scan = argc > 1 && !strcmp(argv[1], "scan");
    t_log = malloc(MAX_LOG * sizeof(double));
    pos_log = malloc(3000000 * sizeof(*pos_log));

    if(argc > 3 && !strcmp(argv[1], "trace")) {
        spmm = 1600.0f; accel = 500; jerk = 10000;
        trace(atof(argv[2]), atof(argv[3]));
        return 0;
    }

    if(argc > 2 && !strcmp(argv[1], "gcode")) {
        gcode(argv[2]);
        return 0;
    }

    paths(!scan);
    rapids(500, !scan);
    jogs(600, !scan); jogs(1000, !scan); jogs(2000, !scan);

    for(unsigned a = 0; a < 2; a++) {
        spmm = axes[a].spmm; accel = axes[a].accel; jerk = axes[a].jerk;
        int n = 0, slow = 0, hard = 0; double brake = 0, brake_sum = 0; int over = 0; double worst = 0, worst_tail = 0, sum = 0, sum_ideal = 0; char w1[80] = "", w2[80] = "";
        for(float feed = 50; feed <= 2000; feed *= 1.13f) for(float d = 0.05f; d < 60; d *= 1.17f) {
            setup(); memset(&target, 0, sizeof(target));
            snprintf(what, sizeof(what), "%s %.3f mm F%.0f", axes[a].name, d, feed);
            line(d, 0, feed);
            double t = go(), ti = ideal(d, feed / 60), tt = tail(fmin(0.1, d)), tti = ideal_tail(fmin(0.1, d), d, feed / 60);
            CHECK(sys.position[0] == lroundf(d * spmm));
            n++; sum += t; sum_ideal += ti;
            if(t - ti > worst) { worst = t - ti; strcpy(w1, what); }
            if(tt - tti > worst_tail) { worst_tail = tt - tti; strcpy(w2, what); }
            if(tt - tti > 0.1) slow++;
            if(tt < 0.5 * tti) hard++;
            { double b = braking(); brake_sum += b; if(b > brake) brake = b; if(b > 1.2 * accel) over++; }
            if(!scan) { CHECK(t - ti < 0.1 + 0.05 * ti); CHECK(tt - tti < 0.1); }
        }
        printf("%-2s %d moves: %.1f s, ideal %.1f s; %d creep >0.1 s, %d stop in half the time; worst move +%.2f s (%s); worst last 0.1 mm +%.2f s (%s)\n",
               axes[a].name, n, sum, sum_ideal, slow, hard, worst, w1, worst_tail, w2);
        if(!scan) { strcpy(what, axes[a].name); CHECK(hard == 0); CHECK(over == 0); }
        printf("   braking: hardest %.0f, mean of the moves %.0f mm/s^2, %d moves above 1.2 x the limit of %.0f\n", brake, brake_sum / n, over, accel);
    }
    if(!scan) { printf("%d checks, %d failed\n", checks, failed); return failed != 0; }
    return 0;
}
