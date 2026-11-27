#ifndef PACKET_LOGIC_H
#define PACKET_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

bool Packet_Decode(const uint8_t *raw, uint8_t len, RadioPacket_t *out);

#endif
