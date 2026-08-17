// infinity_feeder.cpp
//
// Converts the BMCU 370C from a BambuBus-commanded selector into an
// autonomous sequential 4-spool infinity feeder for Marlin / OctoPrint
// printers.  No host protocol is required – the printer sees a
// continuous stream of filament.
//
// Feedback: pull sensor (buffer arm, MC_PULL_pct_f) only — no encoder.
//
// Architecture reference: bmcu_infinity_arch.md

#include "infinity_feeder.h"
#include "Motion_control.h"   // Motion_control_set_PWM, MC_ONLINE_key_phys,
                              // MC_PULL_pct_f, filament_channel_inserted
#include "app_api.h"          // MC_STU_RGB_set / MC_PULL_ONLINE_RGB_set
#include "hal/time_hw.h"
#include "Debug_log.h"

#include <string.h>

// ====================================================================
//  Compile-time tuning parameters
//  Override any of these in platformio.ini with -DXXX=value
// ====================================================================

// ---- PID gains (arm-position control, units: PWM per % arm error) ---
// With the float sensor (MC_PULL_pct_f), a typical retraction deflects
// the arm 3–8% from target.  KP=20 gives 60–160 PWM of reverse, which
// is enough to follow the extruder.
#ifndef INF_PID_KP
#define INF_PID_KP  20.0f
#endif
#ifndef INF_PID_KI
#define INF_PID_KI  1.0f
#endif
#ifndef INF_PID_KD
#define INF_PID_KD  4.0f
#endif

// Baseline PWM added on top of PID output in ACTIVE state.
// Applied in the direction the PID wants (forward or reverse) so the
// motor always has enough torque to overcome friction and spool drag.
#ifndef INF_BASE_PWM
#define INF_BASE_PWM  300
#endif

// Integral anti-windup clamp (PWM units)
#ifndef INF_INTEGRAL_MAX
#define INF_INTEGRAL_MAX  500.0f
#endif

// Motor PWM clamps  (range is ±1000, positive = feed-forward)
#ifndef INF_PWM_MAX_FORWARD
#define INF_PWM_MAX_FORWARD  950
#endif
#ifndef INF_PWM_MAX_REVERSE
#define INF_PWM_MAX_REVERSE  800
#endif

// Fixed PWM used in PRELOAD state while pushing filament to extruder
#ifndef INF_PWM_PRELOAD
#define INF_PWM_PRELOAD  700
#endif

// ---- Test safety limit ---------------------------------------------
// Maximum total ACTIVE-state motor-on time per channel (ms).
// Prevents runaway during bench testing.  At full PWM the motor feeds
// roughly 50–100 mm/s, so 8 s ≈ 400–800 mm of filament.
// Set to 0 to disable the limit (production use).
#ifndef INF_TEST_MAX_ACTIVE_MS
#define INF_TEST_MAX_ACTIVE_MS  8000u
#endif

// How long to stay in PRELOAD before assuming filament reached extruder
// (fallback – arm-based detection fires sooner if possible)
#ifndef INF_PRELOAD_TIMEOUT_MS
#define INF_PRELOAD_TIMEOUT_MS  3000u
#endif

// ---- Pull sensor (buffer arm) parameters ----------------------------
//
// MC_PULL_pct_f[ch] is a 0–100 float where 50 = neutral buffer arm
// position (no force applied in either direction).  Higher values mean
// the arm is deflected toward the "push" extreme; lower values toward
// the "pull" (extruder-tension) extreme.  Polarity is already baked in
// by the calibration, so the sign convention is consistent across all
// four channels.
//
// Target arm position while ACTIVE.  Values above 50 mean the feeder
// actively pre-loads filament, maintaining positive pressure in the
// Bowden tube so the extruder is assisted rather than resisted.
//
//   50 = neutral (reactive only, extruder pulls first)
//   55 = light assist
//   60 = moderate assist (good for long tubes / fast printing)
//   65 = strong assist
//
// Too high → filament buckles at the extruder entrance.
// Tune to your tube length and max print speed.
#ifndef INF_TARGET_OPTICAL_PCT
#define INF_TARGET_OPTICAL_PCT  60.0f
#endif

// Arm deflection (% from 50 neutral) needed to confirm engagement
// during PRELOAD.  When backpressure builds as the tip meets the
// extruder, the arm deflects noticeably.
#ifndef INF_PRELOAD_OPT_ENGAGE_PCT
#define INF_PRELOAD_OPT_ENGAGE_PCT  8.0f
#endif

// How long the arm must stay deflected to confirm engagement (ms)
#ifndef INF_PRELOAD_ENGAGE_MS
#define INF_PRELOAD_ENGAGE_MS  400u
#endif

// Arm deviation from neutral (%) below which the extruder is considered idle.
// If arm stays within this band for INF_SLEEP_IDLE_MS → SLEEP.
#ifndef INF_ARM_IDLE_PCT
#define INF_ARM_IDLE_PCT  3.0f
#endif
#ifndef INF_SLEEP_IDLE_MS
#define INF_SLEEP_IDLE_MS  5000u
#endif

// Arm deflection (%) to wake from SLEEP → ACTIVE
#ifndef INF_ARM_WAKE_PCT
#define INF_ARM_WAKE_PCT  5.0f
#endif

// EMPTY detection: switch open + arm stays near neutral for this long
// despite motor running → filament is gone, nothing to push.
#ifndef INF_EMPTY_ARM_NEUTRAL_MS
#define INF_EMPTY_ARM_NEUTRAL_MS  2000u
#endif

// After switch opens with motor off (SLEEP runout), wait this long
// before declaring EMPTY.
#ifndef INF_SLEEP_RUNOUT_TAIL_MS
#define INF_SLEEP_RUNOUT_TAIL_MS  3000u
#endif

// Direction auto-correction: if arm deflects toward push side (>50+this)
// during PRELOAD, motor is pushing the wrong way.
#ifndef INF_DIR_WRONG_WAY_PCT
#define INF_DIR_WRONG_WAY_PCT  8.0f
#endif

// Set to 1 in platformio.ini (-DINF_MOTOR_DIR_FLIP=1) if all motors run
// backward.  This inverts every motor command before the runtime_dir
// auto-correction is applied, so the auto-correction still works on top.
#ifndef INF_MOTOR_DIR_FLIP
#define INF_MOTOR_DIR_FLIP  0
#endif

// ====================================================================
//  LED colour helpers
// ====================================================================
static inline void led_off(uint8_t ch)
{
    MC_STU_RGB_set(ch, 0x00u, 0x00u, 0x00u);
}

static inline void led_green(uint8_t ch)
{
    MC_STU_RGB_set(ch, 0x00u, 0x20u, 0x00u);
}

static inline void led_red(uint8_t ch)
{
    MC_STU_RGB_set(ch, 0x20u, 0x00u, 0x00u);
}

// Yellow: R+G
static inline void led_yellow(uint8_t ch)
{
    MC_STU_RGB_set(ch, 0x20u, 0x20u, 0x00u);
}

// Blue: just B
static inline void led_blue(uint8_t ch, uint8_t intensity)
{
    MC_STU_RGB_set(ch, 0x00u, 0x00u, intensity);
}

// ====================================================================
//  Internal state
// ====================================================================
static constexpr uint8_t kCH = 4u;

struct ch_ctx_t
{
    ch_state    state;
    uint64_t    state_entry_ms;   // time we entered current state

    // PID integrator / derivative state
    float       pid_integral;
    float       pid_prev_error;
    uint64_t    pid_last_ms;
    int         pid_last_pwm;     // absolute PWM magnitude commanded last tick

    // Idle / SLEEP tracking
    uint64_t    idle_since_ms;    // when arm last entered the idle band
    bool        idle_active;      // true while arm has been near neutral

    // Runout / EMPTY detection
    bool        sw_open;          // set once when switch transitions 1→0
    uint64_t    sw_open_ms;       // timestamp when switch opened
    bool        stall_active;
    uint64_t    stall_start_ms;

    // PRELOAD engagement (arm-deflection-based early exit)
    bool        engage_active;
    uint64_t    engage_start_ms;

    // Runtime direction correction (+1 = stored direction is correct,
    // -1 = stored direction is inverted; detected automatically in PRELOAD).
    int8_t      runtime_dir;

    // Buffer arm position captured at PRELOAD entry, used to detect
    // a stalled motor (arm doesn't move if motor is pushing the wrong way).
    float       preload_arm_start;
};

static ch_ctx_t ctx[kCH];
static uint8_t  active_ch = 0xFFu;   // 0xFF = no active channel (ALL_EMPTY)

// ====================================================================
//  Helpers
// ====================================================================
static inline uint64_t now_ms(void)
{
    return time_ms64();
}

static inline float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float fabsf_local(float x)
{
    return (x < 0.0f) ? -x : x;
}

// Direction for the infinity feeder.
//
// Does NOT use MC_get_motor_dir() (stored BambuBus calibration) because
// that data is inconsistent — some channels were calibrated in a prior
// BambuBus session and others were not, producing a mix of +1 and -1
// that makes identical motors appear to need different directions.
//
// Instead, only two factors determine direction:
//   1. INF_MOTOR_DIR_FLIP — compile-time global: set to 1 if the default
//      direction is backward for your hardware.
//   2. ctx[ch].runtime_dir — auto-detected per-channel correction in PRELOAD.
static inline int apply_inf_dir(uint8_t ch, int pwm_logical)
{
    static constexpr int kFlip = INF_MOTOR_DIR_FLIP ? -1 : 1;
    return pwm_logical * (int)ctx[ch].runtime_dir * kFlip;
}

static inline void stop_motor(uint8_t ch)
{
    Motion_control_set_PWM(ch, 0);
}

// ====================================================================
//  State entry helpers
// ====================================================================
static void enter_standby(uint8_t ch, uint64_t ms)
{
    ctx[ch].state          = ch_state::STANDBY;
    ctx[ch].state_entry_ms = ms;
    stop_motor(ch);
    led_off(ch);
}

static void enter_preload(uint8_t ch, uint64_t ms)
{
    ctx[ch].state          = ch_state::PRELOAD;
    ctx[ch].state_entry_ms = ms;
    ctx[ch].engage_active  = false;
    ctx[ch].engage_start_ms= 0u;
    ctx[ch].stall_active   = false;
    // clear runout flags – fresh spool
    ctx[ch].sw_open        = (MC_ONLINE_key_phys[ch] == 0u);
    // If switch is already open at entry, record the timestamp now so that
    // any time-based EMPTY fallback in ACTIVE doesn't misfire immediately
    // (ms − 0 would be enormous).
    ctx[ch].sw_open_ms     = ctx[ch].sw_open ? ms : 0u;
    ctx[ch].pid_integral   = 0.0f;
    ctx[ch].pid_prev_error = 0.0f;
    ctx[ch].pid_last_ms    = ms;
    ctx[ch].pid_last_pwm   = INF_PWM_PRELOAD;
    ctx[ch].runtime_dir    = 1;   // assume stored direction is correct; PRELOAD will flip if not
    ctx[ch].preload_arm_start = MC_PULL_pct_f[ch];  // snapshot arm for stall detection
    led_yellow(ch);
    Motion_control_set_PWM(ch, apply_inf_dir(ch, INF_PWM_PRELOAD));
}

static void enter_active(uint8_t ch, uint64_t ms)
{
    ctx[ch].state          = ch_state::ACTIVE;
    ctx[ch].state_entry_ms = ms;
    ctx[ch].pid_integral   = 0.0f;
    ctx[ch].pid_prev_error = 0.0f;
    ctx[ch].pid_last_ms    = ms;
    ctx[ch].pid_last_pwm   = INF_BASE_PWM;
    ctx[ch].idle_active    = false;
    ctx[ch].idle_since_ms  = 0u;
    ctx[ch].stall_active   = false;
    led_green(ch);
}

static void enter_sleep(uint8_t ch, uint64_t ms)
{
    ctx[ch].state          = ch_state::SLEEP;
    ctx[ch].state_entry_ms = ms;
    stop_motor(ch);
    // blue breathing is updated in the run loop
}

static void enter_empty(uint8_t ch, uint64_t ms)
{
    ctx[ch].state          = ch_state::EMPTY;
    ctx[ch].state_entry_ms = ms;
    stop_motor(ch);
    led_red(ch);
}

static void enter_error(uint8_t ch, uint64_t ms)
{
    ctx[ch].state          = ch_state::ERROR;
    ctx[ch].state_entry_ms = ms;
    stop_motor(ch);
    // red flash handled in run loop
}

// ====================================================================
//  Sequencer
// ====================================================================

// Activate a channel: from STANDBY → PRELOAD and update active_ch.
static void sequencer_activate(uint8_t ch)
{
    active_ch = ch;
    enter_preload(ch, now_ms());
}

// Called when active_ch goes EMPTY. Find and activate the next loaded
// channel in round-robin order.
static void sequencer_advance(void)
{
    uint8_t start = (active_ch < kCH) ? active_ch : 0u;

    for (uint8_t i = 1u; i <= kCH; i++)
    {
        uint8_t next = (start + i) % kCH;

        if (ctx[next].state != ch_state::STANDBY) continue;
        if (!filament_channel_inserted[next])       continue;
        if (MC_ONLINE_key_phys[next] == 0u)          continue;

        sequencer_activate(next);
        return;
    }

    // All channels exhausted
    active_ch = 0xFFu;
    // (Caller may wire a GPIO runout pin here)
}

// ====================================================================
//  PID ACTIVE tick  –  arm-position control
//
//  Single sensor input: MC_PULL_pct_f[ch] (0–100 float, 50 = neutral).
//
//  Error = target − actual.  Positive error means the extruder is
//  pulling the arm below target → motor needs to push harder.
//  The integrator accumulates only positive errors so that idle
//  periods don't wind down and kill the base PWM.
// ====================================================================
static void active_tick(uint8_t ch, uint64_t ms)
{
    const float dt_s = (float)(ms - ctx[ch].pid_last_ms) * 0.001f;
    ctx[ch].pid_last_ms = ms;

    // --- Arm position PID (P+I+D) ---
    const float arm_error = INF_TARGET_OPTICAL_PCT - MC_PULL_pct_f[ch];

    // Clamp integral symmetrically so the integrator can assist both
    // forward feeding (positive error) and retraction (negative error).
    float intg = ctx[ch].pid_integral + arm_error * dt_s;
    intg = clampf(intg, -INF_INTEGRAL_MAX, INF_INTEGRAL_MAX);
    ctx[ch].pid_integral = intg;

    float deriv = 0.0f;
    if (dt_s > 0.0005f)
        deriv = (arm_error - ctx[ch].pid_prev_error) / dt_s;
    ctx[ch].pid_prev_error = arm_error;

    float pid_out = INF_PID_KP  * arm_error
                  + INF_PID_KI  * intg
                  + INF_PID_KD  * deriv;

    float raw;
    if (pid_out >= 0.0f)
    {
        // Forward: add base PWM for spool drag compensation
        raw = (float)INF_BASE_PWM + pid_out;
    }
    else
    {
        // Reverse: apply base PWM in reverse direction so the motor
        // has enough torque to overcome friction and actually move.
        raw = -(float)INF_BASE_PWM + pid_out;
    }

    int pwm = (int)clampf(raw, -(float)INF_PWM_MAX_REVERSE, (float)INF_PWM_MAX_FORWARD);
    ctx[ch].pid_last_pwm = pwm;

    // Throttled debug: print every ~500 ms for the active channel only
    {
        static uint64_t dbg_last_ms = 0u;
        if (ch == active_ch && (ms - dbg_last_ms) >= 500u)
        {
            dbg_last_ms = ms;
            // Format: "INF ch=X arm=XX.X err=XX.X pwm=XXXX hw=XXXX\n"
            static char dbg[80];
            int arm_i = (int)(MC_PULL_pct_f[ch] * 10.0f);
            int err_i = (int)(arm_error * 10.0f);
            int hw_pwm = apply_inf_dir(ch, pwm);
            int len = 0;
            dbg[len++] = 'I'; dbg[len++] = 'N'; dbg[len++] = 'F';
            dbg[len++] = ' '; dbg[len++] = 'a'; dbg[len++] = '=';
            if (arm_i < 0) { dbg[len++] = '-'; arm_i = -arm_i; }
            dbg[len++] = '0' + (arm_i / 1000) % 10;
            dbg[len++] = '0' + (arm_i / 100) % 10;
            dbg[len++] = '0' + (arm_i / 10) % 10;
            dbg[len++] = '.';
            dbg[len++] = '0' + arm_i % 10;
            dbg[len++] = ' '; dbg[len++] = 'e'; dbg[len++] = '=';
            if (err_i < 0) { dbg[len++] = '-'; err_i = -err_i; }
            dbg[len++] = '0' + (err_i / 100) % 10;
            dbg[len++] = '0' + (err_i / 10) % 10;
            dbg[len++] = '.';
            dbg[len++] = '0' + err_i % 10;
            dbg[len++] = ' '; dbg[len++] = 'p'; dbg[len++] = '=';
            if (pwm < 0) { dbg[len++] = '-'; }
            int ap = (pwm < 0) ? -pwm : pwm;
            dbg[len++] = '0' + (ap / 1000) % 10;
            dbg[len++] = '0' + (ap / 100) % 10;
            dbg[len++] = '0' + (ap / 10) % 10;
            dbg[len++] = '0' + ap % 10;
            dbg[len++] = ' '; dbg[len++] = 'h'; dbg[len++] = '=';
            if (hw_pwm < 0) { dbg[len++] = '-'; }
            int ah = (hw_pwm < 0) ? -hw_pwm : hw_pwm;
            dbg[len++] = '0' + (ah / 1000) % 10;
            dbg[len++] = '0' + (ah / 100) % 10;
            dbg[len++] = '0' + (ah / 10) % 10;
            dbg[len++] = '0' + ah % 10;
            dbg[len++] = '\n';
            dbg[len] = '\0';
            Debug_log_write(dbg);
        }
    }

    Motion_control_set_PWM(ch, apply_inf_dir(ch, pwm));
}

// ====================================================================
//  Per-channel state machine tick
// ====================================================================
static void channel_tick(uint8_t ch, uint64_t ms)
{
    ch_ctx_t &c  = ctx[ch];
    ch_state  st = c.state;

    // Track switch opening (filament tail left the spool).
    // Only meaningful once the channel is PRELOAD/ACTIVE/SLEEP.
    if (st == ch_state::PRELOAD || st == ch_state::ACTIVE || st == ch_state::SLEEP)
    {
        if (!c.sw_open && (MC_ONLINE_key_phys[ch] == 0u))
        {
            c.sw_open    = true;
            c.sw_open_ms = ms;
        }
    }

    switch (st)
    {
    // ------------------------------------------------------------------
    case ch_state::STANDBY:
        // Nothing to do – sequencer activates us when it's our turn.
        break;

    // ------------------------------------------------------------------
    case ch_state::PRELOAD:
    {
        const uint64_t preload_elapsed = ms - c.state_entry_ms;

        // --- Direction auto-correction (runs BEFORE engagement check) ---
        //
        // If the arm deflects toward the "push" side (above 50 + threshold)
        // after the motor has been running for 300 ms, the motor is pushing
        // the wrong way — filament is buckling instead of feeding.
        const float arm_pct = MC_PULL_pct_f[ch];
        if (c.runtime_dir == 1 && preload_elapsed >= 300u)
        {
            if (arm_pct > (50.0f + INF_DIR_WRONG_WAY_PCT))
            {
                c.runtime_dir = -1;
                c.engage_active = false;
                Motion_control_set_PWM(ch, apply_inf_dir(ch, INF_PWM_PRELOAD));
            }
        }

        // --- Engagement: arm deflection from neutral indicates the
        //     extruder has grabbed the filament and is pulling it.
        //
        //     Wait at least 500 ms before checking engagement so the
        //     direction auto-correction has time to fire first.
        const float arm_dev = (arm_pct > 50.0f) ? (arm_pct - 50.0f)
                                                 : (50.0f - arm_pct);
        bool engage_signal = (preload_elapsed >= 500u)
                          && (arm_dev >= INF_PRELOAD_OPT_ENGAGE_PCT);

        if (engage_signal)
        {
            if (!c.engage_active)
            {
                c.engage_active   = true;
                c.engage_start_ms = ms;
            }
            else if ((ms - c.engage_start_ms) >= INF_PRELOAD_ENGAGE_MS)
            {
                enter_active(ch, ms);
                break;
            }
        }
        else
        {
            c.engage_active = false;
        }

        // Timeout fallback
        if (preload_elapsed >= INF_PRELOAD_TIMEOUT_MS)
        {
            enter_active(ch, ms);
            break;
        }

        // If switch opened during PRELOAD, keep pushing – tail still in tube.
        // LED: yellow pulse (toggle every 300 ms)
        bool blink_on = (((ms / 300u) & 1u) == 0u);
        if (blink_on) led_yellow(ch); else led_off(ch);
        break;
    }

    // ------------------------------------------------------------------
    case ch_state::ACTIVE:
    {
        // Test safety: stop after INF_TEST_MAX_ACTIVE_MS to avoid
        // feeding meters of filament during bench testing.
#if INF_TEST_MAX_ACTIVE_MS > 0
        if ((ms - c.state_entry_ms) >= INF_TEST_MAX_ACTIVE_MS)
        {
            enter_sleep(ch, ms);
            break;
        }
#endif

        active_tick(ch, ms);

        const float arm_pct = MC_PULL_pct_f[ch];
        const float arm_dev = fabsf_local(arm_pct - 50.0f);

        // SLEEP detection: arm near neutral for long enough → extruder idle
        if (arm_dev < INF_ARM_IDLE_PCT)
        {
            if (!c.idle_active)
            {
                c.idle_active   = true;
                c.idle_since_ms = ms;
            }
            else if ((ms - c.idle_since_ms) >= INF_SLEEP_IDLE_MS)
            {
                // Only sleep if we haven't lost the filament switch
                if (!c.sw_open)
                {
                    enter_sleep(ch, ms);
                    break;
                }
                // Switch already open: keep pushing to flush the tail.
            }
        }
        else
        {
            c.idle_active  = false;
            c.idle_since_ms = 0u;
        }

        // EMPTY detection: switch open + arm stays near neutral despite
        // motor running → filament is gone, nothing left to push.
        if (c.sw_open)
        {
            bool arm_neutral = (arm_dev < INF_ARM_IDLE_PCT);

            if (arm_neutral)
            {
                if (!c.stall_active)
                {
                    c.stall_active   = true;
                    c.stall_start_ms = ms;
                }
                else if ((ms - c.stall_start_ms) >= INF_EMPTY_ARM_NEUTRAL_MS)
                {
                    enter_empty(ch, ms);
                    if (ch == active_ch) sequencer_advance();
                    break;
                }
            }
            else
            {
                c.stall_active = false;
            }
        }

        // Diagnostic LED: green = forward, red = reverse, brightness ~ PWM
        {
            int p = c.pid_last_pwm;
            if (p > 0)
            {
                uint8_t g = (uint8_t)((p > 800) ? 0x30 : (p * 0x30 / 800));
                if (g < 0x04) g = 0x04;  // dim green = low forward
                MC_STU_RGB_set(ch, 0x00, g, 0x00);
            }
            else if (p < 0)
            {
                int ap = -p;
                uint8_t r = (uint8_t)((ap > 400) ? 0x30 : (ap * 0x30 / 400));
                if (r < 0x04) r = 0x04;  // dim red = low reverse
                MC_STU_RGB_set(ch, r, 0x00, 0x00);
            }
            else
            {
                MC_STU_RGB_set(ch, 0x02, 0x02, 0x00);  // dim yellow = zero
            }
        }
        break;
    }

    // ------------------------------------------------------------------
    case ch_state::SLEEP:
    {
        // Blue breathing: smooth sine-approximation via triangle wave
        uint32_t phase = (uint32_t)(ms % 2000u);  // 2-second period
        uint8_t  brightness;
        if (phase < 1000u)
            brightness = (uint8_t)(phase * 0x20u / 1000u);
        else
            brightness = (uint8_t)((2000u - phase) * 0x20u / 1000u);
        led_blue(ch, brightness);

        const float arm_pct = MC_PULL_pct_f[ch];
        const float arm_dev = fabsf_local(arm_pct - 50.0f);

        // Wake: extruder started pulling again (arm deflects)
        if (arm_dev > INF_ARM_WAKE_PCT)
        {
            enter_active(ch, ms);
            break;
        }

        // If switch opened while sleeping, go back to ACTIVE to flush the tail
        if (c.sw_open)
        {
            // Check if tail has had enough time to clear naturally
            if ((ms - c.sw_open_ms) >= INF_SLEEP_RUNOUT_TAIL_MS)
            {
                enter_empty(ch, ms);
                if (ch == active_ch) sequencer_advance();
            }
            else
            {
                // Wake up and push the remaining tail through
                enter_active(ch, ms);
            }
            break;
        }
        break;
    }

    // ------------------------------------------------------------------
    case ch_state::EMPTY:
        led_red(ch);
        // If new filament is inserted, reset to STANDBY so the sequencer
        // can pick this channel up again on the next advance.
        if (MC_ONLINE_key_phys[ch] != 0u)
            enter_standby(ch, ms);
        break;

    // ------------------------------------------------------------------
    case ch_state::ERROR:
    {
        // Red flash at 5 Hz
        bool flash_on = (((ms / 100u) & 1u) == 0u);
        if (flash_on) led_red(ch); else led_off(ch);

        // Auto-recover after 10 s: back to STANDBY
        if ((ms - c.state_entry_ms) >= 10000u)
            enter_standby(ch, ms);
        break;
    }

    default:
        break;
    }
}

// ====================================================================
//  Public API
// ====================================================================

void infinity_feeder_init(void)
{
    const uint64_t ms = now_ms();

    // Initialise all channels to STANDBY
    for (uint8_t ch = 0u; ch < kCH; ch++)
    {
        memset(&ctx[ch], 0, sizeof(ch_ctx_t));
        ctx[ch].state          = ch_state::STANDBY;
        ctx[ch].state_entry_ms = ms;

        // Snapshot current switch state so we know which spools are loaded
        ctx[ch].sw_open = (MC_ONLINE_key_phys[ch] == 0u);

        stop_motor(ch);
        led_off(ch);
    }

    active_ch = 0xFFu;

    // Find the first loaded channel and activate it.
    // Uses MC_ONLINE_key_phys (physical switch only, no gesture override)
    // so boot-time ADC settling can't cause false activation.
    for (uint8_t ch = 0u; ch < kCH; ch++)
    {
        if (filament_channel_inserted[ch] && MC_ONLINE_key_phys[ch] != 0u)
        {
            sequencer_activate(ch);
            return;
        }
    }
}

void infinity_feeder_run(void)
{
    const uint64_t ms = now_ms();

    for (uint8_t ch = 0u; ch < kCH; ch++)
    {
        // Only run the state machine for channels with sub-boards connected
        if (!filament_channel_inserted[ch])
        {
            if (ctx[ch].state != ch_state::STANDBY)
                enter_standby(ch, ms);
            continue;
        }

        channel_tick(ch, ms);
    }

    // If no channel is active (all exhausted or none yet started), keep
    // trying to find a ready one – handles filament reloaded after all-empty.
    if (active_ch == 0xFFu)
        sequencer_advance();
}
