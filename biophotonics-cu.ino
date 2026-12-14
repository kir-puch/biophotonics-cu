// =====================================================================
//  BFB 9000 - main sketch file
//
//  All code lives in the .h tabs and is pulled in below, IN THIS ORDER.
//  Each file can only use things from files included above it.
//  (Plain #includes instead of extra .ino tabs: the IDE's automatic
//  function-declaration step mis-handled the multi-.ino version.)
//
//    config.h   all adjustable parameters, pins, layout
//    shared.h   data shared between the cores, display objects, colours
//    dsp.h      filters, rolling median, heart-rate tracker
//    ppg.h      MAX30102 (PPG) processing
//    ecg.h      AD8232 (ECG) processing
//    status.h   UI state and status logic
//    gui.h      all drawing
//    input.h    rotary page switch
//    core0.h    setup() / loop(): processing + UI
//    core1.h    setup1() / loop1(): sensor sampling
// =====================================================================

#include <Wire.h>
#include "MAX30105.h"
#include <Arduino_GFX_Library.h>
#include <pico/util/queue.h>
#include <hardware/gpio.h>
#include <array>
#include <algorithm>

#include "config.h"
#include "shared.h"
#include "dsp.h"
#include "ppg.h"
#include "ecg.h"
#include "status.h"
#include "gui.h"
#include "input.h"
#include "core0.h"
#include "core1.h"
