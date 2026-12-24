#pragma once

// The commands of the main board's first power-on, in its own build alone (`pio run -e main-board-bench`): they switch
// the 6 V on and crash the robot on request, for anyone on its network. POST /api/bench?do=<command>, sent by
// simulation/main_board_bench.py.

#if BENCH_COMMANDS

#include <communication/webserver.h>

namespace bench {

// Control task, every tick: raises and ends the timed 6 V, and hangs on command.
void controlTick();

// Power task, every step: scans the sensor bus on command, on the core that opened it.
void powerStep();

void registerRoutes(WebServer &server);

} // namespace bench

#endif
