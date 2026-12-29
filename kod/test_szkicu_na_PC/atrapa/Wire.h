#pragma once
#include <cstdint>
class TwoWire { public: uint32_t zegar = 100000; void begin() {} void end() {} void setClock(uint32_t z) { zegar = z; } };
extern TwoWire Wire, Wire1;
