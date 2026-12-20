// =====================================================================
//  BFB 9000 - main sketch file
//
//  All code lives in the .h tabs and is pulled in below, IN THIS ORDER.
//  Each file can only use things from files included above it.
//  (Plain #includes instead of extra .ino tabs: the IDE's automatic
//  function-declaration step mis-handled the multi-.ino version.)
//
//    config.h   all adjustable parameters, pins, layout
//    settings.h values changeable on the CONFIG page (encoder)
//    shared.h   data shared between the cores, display objects, colours
//    dsp.h      filters, rolling median, heart-rate tracker
//    ppg.h      MAX30102 (PPG) processing
//    ecg.h      AD8232 (ECG) processing
//    combined.h ECG + PPG mode: pulse transit time
//    status.h   UI state and status logic
//    gui.h      all drawing
//    input.h    sensor switch, page buttons, encoder, buzzer
//    core0.h    setup() / loop(): processing + UI
//    core1.h    setup1() / loop1(): sensors, ADC and I2C (MAX30102, MCP23017)
// =====================================================================

#include <Wire.h>
#include "MAX30105.h"
#include <Arduino_GFX_Library.h>
#include <pico/util/queue.h>
#include <hardware/gpio.h>
#include <array>
#include <algorithm>

#include "config.h"
#include "settings.h"
#include "shared.h"
#include "dsp.h"
#include "ppg.h"
#include "ecg.h"
#include "combined.h"
#include "status.h"
#include "gui.h"
#include "input.h"
#include "core0.h"
#include "core1.h"
