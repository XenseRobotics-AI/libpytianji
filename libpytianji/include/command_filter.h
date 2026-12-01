#pragma once

/* Pre-send filter ABI. Angles are radians, velocities rad/s, period seconds.
 * All arrays use controller order (left J1..J7 followed by right J1..J7).
 * The filter runs synchronously on the sole I/O worker. It must not call
 * Python, retain step pointers, or throw across this boundary. */
#define TIANJI_COMMAND_FILTER_CAPSULE "libpytianji.command_filter.v1"
enum TianjiFilterDecision { TIANJI_SEND, TIANJI_HOLD, TIANJI_FILTER_ERROR };
struct TianjiCommandStep {
  double previous[14], candidate[14], lower[14], upper[14], max_velocity[14];
  double period;
  int initial; /* Seed check: only previous and candidate (both measured) are meaningful. */
};
struct TianjiFilteredStep {
  double accepted[14];
  int detail_index;    /* Optional application diagnostics, opaque to transport. */
  double detail_value;
  char error[192];
};
struct TianjiCommandFilter {
  void *context;
  enum TianjiFilterDecision (*evaluate)(void *, const struct TianjiCommandStep *,
                                        struct TianjiFilteredStep *);
};
