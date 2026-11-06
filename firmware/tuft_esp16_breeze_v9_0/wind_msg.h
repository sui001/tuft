// Tuft v9.0 wind link message, shared by all three tufts.
// In its own file so the Arduino prototype pass can see it.
#pragma once
#include <stdint.h>

// what no.1 says the wind is doing: the state its current step ends on
struct __attribute__((packed)) WindMsg {
  uint8_t  magic, proto, type, from;
  uint32_t seq;          // step number, counts up on the leader
  uint32_t elapsedMs;    // how far into that step the leader already is
  float    seconds;      // the step's length on the leader
  float    ampGoal;      // degrees, before the follower's ampScale
  float    levelGoal;
  uint8_t  kind, layer, setting, pinned;
  char     cmd;          // WIND_COMMAND: the serial key to act on
  char     name[20];
};
