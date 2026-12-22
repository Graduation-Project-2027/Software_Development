// State shared between main.cpp and the console.
#pragma once

#include "bxcan.h"
#include "node_logic.h"

namespace app {

extern node::WheelGate wheels;
extern bxcan::Result canResult;   // last bxcan::begin() result
extern const char *resetCause;

}  // namespace app
