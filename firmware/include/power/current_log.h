#pragma once

#include <communication/webserver.h>
#include <power/current_record.h>

// The measuring build's way to its record of the servos' currents (`pio run -e main-board-measure`, current_record.h).
// POST /api/currents?do=read|clear, sent by simulation/main_board_currents.py.

#if CURRENT_LOG

namespace current_log {

inline CurrentRecord record;

// Before the servos can get power. Without the memory the record counts every entry as lost.
void begin();

void registerRoutes(WebServer &server);

} // namespace current_log

#endif
