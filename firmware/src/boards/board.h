// Selects the board pin map. PlatformIO envs define one OW_BOARD_* macro; host builds
// (sim, tests) default to the classic ESP32 devkit.
#pragma once

#if defined(OW_BOARD_XIAO_ESP32S3)
#include "board_xiao_esp32s3.h"
#else
#include "board_esp32_devkit.h"
#endif
