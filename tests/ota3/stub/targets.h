#pragma once
#include <stdint.h>
#include <stddef.h>
#define ICACHE_RAM_ATTR
#define constrain(a,l,h) ((a)<(l)?(l):(a)>(h)?(h):(a))
