// Text command line. Used on the USB console (bench) and through MAVLink SERIAL_CONTROL
// (QGroundControl "MAVLink Console"). Commands that change the vehicle state are posted to the
// CommandRouter; the result is reported asynchronously through the log.
#pragma once

// Output sink for one command's reply lines.
typedef void (*CliOut)(void *ctx, const char *line);

void cli_execute(const char *line, CliOut out, void *ctx);
