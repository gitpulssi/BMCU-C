#pragma once
#include <stdint.h>
#include <stdbool.h>

// Per-channel state for the infinity feeder state machine.
// Transitions follow the diagram in bmcu_infinity_arch.md.
enum class ch_state : uint8_t
{
    STANDBY = 0,   // No filament at switch, waiting for sequencer to activate
    PRELOAD,       // Pushing filament through Bowden tube toward extruder
    ACTIVE,        // PID force-feedback loop running, feeding the printer
    SLEEP,         // Extruder idle (>5 s), motor off, watching for movement
    EMPTY,         // Spool consumed, sequencer has been signalled
    ERROR          // Stall / jam / runaway – motor off, LED flashing red
};

// Initialise all channel contexts and activate the first loaded spool.
// Call once after Motion_control_init() and MC_PULL_calibration_boot().
void infinity_feeder_init(void);

// Main loop tick – call as fast as possible from the while(1) loop.
void infinity_feeder_run(void);
