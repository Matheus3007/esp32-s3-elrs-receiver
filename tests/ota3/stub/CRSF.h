#pragma once
#include "targets.h"
#include "crsf_protocol.h"
struct CRSF { static struct ls_t { uint8_t uplink_TX_Power; } LinkStatistics; static void updateUplinkPower(uint8_t p) { LinkStatistics.uplink_TX_Power = p; } };
