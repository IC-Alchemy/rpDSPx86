// rpdspx86.h — Arduino library discovery shim
//
// This file exists solely so arduino-cli's library resolver can detect the
// rpdspx86 library. It is NOT intended to be included by user code.
// Include the namespaced headers directly, e.g.:
//   #include <rpdspx86/oscillator.h>
//   #include <rpdspx86/filter.h>
//
// The resolver only scans the src/ root for headers; placing a file here
// causes the library to be detected and src/ to be added to the include path,
// which then makes the nested <rpdspx86/...> headers resolvable.

#pragma once
#include "rpdspx86/analog_adsr.h"
#include "rpdspx86/algorithm.h"
#include "rpdspx86/analysis.h"
#include "rpdspx86/bbd_delay.h"
#include "rpdspx86/config.h"
#include "rpdspx86/control_surface.h"
#include "rpdspx86/dark_reverb.h"
#include "rpdspx86/delay_line.h"
#include "rpdspx86/DSPFunctions.h"
#include "rpdspx86/dynamics.h"
#include "rpdspx86/effects.h"
#include "rpdspx86/envelope.h"
#include "rpdspx86/filter.h"
#include "rpdspx86/frequency_shifter.h"
#include "rpdspx86/gate_pattern.h"
#include "rpdspx86/hardware_interpolator.h"
#include "rpdspx86/hypersaw.h"
#include "rpdspx86/interpolation.h"
#include "rpdspx86/joystick_recorder.h"
#include "rpdspx86/knob_bank.h"
#include "rpdspx86/ladder.h"
#include "rpdspx86/oscillator.h"
#include "rpdspx86/parameter_smoother.h"
#include "rpdspx86/parameter_track.h"
#include "rpdspx86/perf_meter.h"
#include "rpdspx86/pickup_knob.h"
#include "rpdspx86/realtime.h"
#include "rpdspx86/rhythm_sequencer.h"
#include "rpdspx86/scale_table.h"
#include "rpdspx86/tape_delay.h"
#include "rpdspx86/voice.h"
#include "rpdspx86/waveguide.h"
#include "rpdspx86/world.h"
