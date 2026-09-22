/*
  support for sending UDP packets on MAVLink packet boundaries.
 */

#include "packetise.h"

#if AP_MAVLINK_PACKETISE_ENABLED
#include <GCS_MAVLink/GCS_MAVLink.h>

/*
  length of the MAVLink packet starting at ofs, if all of it is within
  the n bytes from ofs, otherwise 0. The byte at ofs must be a MAVLink
  start byte.
 */
static uint16_t mavlink_packet_length(ByteBuffer &writebuf, uint16_t ofs, uint16_t n)
{
    const int16_t b = writebuf.peek(ofs);

    // cope with both MAVLink1 and MAVLink2 packets
    uint8_t min_length = (b == MAVLINK_STX_MAVLINK1)?8:12;

    if (n < min_length) {
        // we need to wait for more data to arrive
        return 0;
    }

    // the length of the packet is the 2nd byte
    const int16_t len = writebuf.peek(ofs+1);
    if (b == MAVLINK_STX) {
        // This is Mavlink2. Check for signed packet with extra 13 bytes
        const int16_t incompat_flags = writebuf.peek(ofs+2);
        if (incompat_flags & MAVLINK_IFLAG_SIGNED) {
            min_length += MAVLINK_SIGNATURE_BLOCK_LEN;
        }
    }

    if (n < len+min_length) {
        // we don't have a full packet yet
        return 0;
    }
    return len+min_length;
}

/*
  return the number of bytes to send for a packetised connection
 */
uint16_t mavlink_packetise(ByteBuffer &writebuf, uint16_t n, bool multiple)
{
    int16_t b = writebuf.peek(0);
    if (b != MAVLINK_STX_MAVLINK1 && b != MAVLINK_STX) {
        /*
          we have a non-mavlink packet at the start of the
          buffer. Look ahead for a MAVLink start byte, up to 256 bytes
          ahead
         */
        uint16_t limit = n>256?256:n;
        uint16_t i;
        for (i=0; i<limit; i++) {
            b = writebuf.peek(i);
            if (b == MAVLINK_STX_MAVLINK1 || b == MAVLINK_STX) {
                n = i;
                break;
            }
        }
        // if we didn't find a MAVLink marker then limit the send size to 256
        if (i == limit) {
            n = limit;
        }
        return n;
    }

    // this looks like a MAVLink packet - write on packet boundaries
    uint16_t total = mavlink_packet_length(writebuf, 0, n);
    if (total == 0 || !multiple) {
        // incomplete, or send just 1 packet at a time
        return total;
    }

    // add following packets while they are whole and fit. Stop at
    // anything that is not a MAVLink packet; the next call deals with it
    while (total < n) {
        b = writebuf.peek(total);
        if (b != MAVLINK_STX_MAVLINK1 && b != MAVLINK_STX) {
            break;
        }
        const uint16_t len = mavlink_packet_length(writebuf, total, n - total);
        if (len == 0) {
            break;
        }
        total += len;
    }
    return total;
}

#endif // AP_MAVLINK_PACKETISE_ENABLED
