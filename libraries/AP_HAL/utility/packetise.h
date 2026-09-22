#pragma once
#include "RingBuffer.h"
#include <GCS_MAVLink/GCS_config.h>

#ifndef AP_MAVLINK_PACKETISE_ENABLED
#define AP_MAVLINK_PACKETISE_ENABLED HAL_GCS_ENABLED
#endif

/*
  return the number of bytes to send for a packetised connection, out
  of the first n bytes of writebuf. MAVLink packets are never split.
  With multiple false this is exactly one MAVLink packet; with multiple
  true it is as many whole MAVLink packets as fit in n, which is still
  aligned on packet boundaries but needs far fewer datagrams.
*/
uint16_t mavlink_packetise(ByteBuffer &writebuf, uint16_t n, bool multiple=false);

