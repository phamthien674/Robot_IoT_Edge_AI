#pragma once
// true: send raw samples plus edge result for verification and training capture.
// false: send features + edge result only (no raw waveform / server comparison).
constexpr bool EDGE_SEND_RAW = true;
