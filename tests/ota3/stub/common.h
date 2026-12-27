#pragma once
#include "targets.h"
#define OTA_VERSION_ID 3
extern uint8_t UID[6];
struct mod_t { uint8_t FHSShopInterval; };
extern mod_t *ExpressLRS_currAirRate_Modparams;
