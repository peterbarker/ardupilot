#include <AP_gtest.h>
#include <AP_HAL/HAL.h>
#include <AP_HAL/utility/packetise.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_MAVLINK_PACKETISE_ENABLED

/*
  mavlink_packetise() only looks at the start byte, the payload length
  and (for MAVLink2) the signing flag, so frames can be built by hand
  with arbitrary contents.
 */
static const uint8_t STX_V1 = 0xFE;
static const uint8_t STX_V2 = 0xFD;
static const uint8_t IFLAG_SIGNED = 0x01;

// append a MAVLink1 frame with a payload of plen bytes; returns its length
static uint16_t add_v1(ByteBuffer &buf, uint8_t plen)
{
    uint8_t frame[8 + 255] {};
    frame[0] = STX_V1;
    frame[1] = plen;
    const uint16_t len = 8 + plen;
    buf.write(frame, len);
    return len;
}

// append a MAVLink2 frame with a payload of plen bytes; returns its length
static uint16_t add_v2(ByteBuffer &buf, uint8_t plen, bool signed_frame=false)
{
    uint8_t frame[12 + 255 + 13] {};
    frame[0] = STX_V2;
    frame[1] = plen;
    frame[2] = signed_frame ? IFLAG_SIGNED : 0;
    const uint16_t len = 12 + plen + (signed_frame ? 13 : 0);
    buf.write(frame, len);
    return len;
}

// by default exactly one packet is returned, as before
TEST(Packetise, SinglePacketByDefault)
{
    ByteBuffer buf(1024);
    const uint16_t a = add_v2(buf, 9);
    add_v2(buf, 28);
    EXPECT_EQ(mavlink_packetise(buf, buf.available()), a);
}

// with multiple, all whole packets are returned
TEST(Packetise, MultipleWholePackets)
{
    ByteBuffer buf(1024);
    uint16_t total = add_v2(buf, 9);
    total += add_v2(buf, 28);
    total += add_v2(buf, 20);
    EXPECT_EQ(mavlink_packetise(buf, buf.available(), true), total);
}

// a packet that does not fit in n is left for the next call, not split
TEST(Packetise, NeverSplitsAPacket)
{
    ByteBuffer buf(1024);
    const uint16_t a = add_v2(buf, 9);
    const uint16_t b = add_v2(buf, 28);
    add_v2(buf, 20);
    EXPECT_EQ(mavlink_packetise(buf, a + b + 5, true), a + b);
    EXPECT_EQ(mavlink_packetise(buf, a + b - 1, true), a);
}

// an incomplete trailing packet, still being written, is left behind
TEST(Packetise, StopsAtIncompletePacket)
{
    ByteBuffer buf(1024);
    const uint16_t a = add_v2(buf, 9);
    uint8_t partial[5] { STX_V2, 28, 0, 0, 0 };
    buf.write(partial, sizeof(partial));
    EXPECT_EQ(mavlink_packetise(buf, buf.available(), true), a);
}

// nothing is returned until the first packet is complete
TEST(Packetise, IncompleteFirstPacket)
{
    ByteBuffer buf(1024);
    uint8_t partial[10] { STX_V2, 28 };
    buf.write(partial, sizeof(partial));
    EXPECT_EQ(mavlink_packetise(buf, buf.available()), 0);
    EXPECT_EQ(mavlink_packetise(buf, buf.available(), true), 0);
}

// MAVLink1, MAVLink2 and signed MAVLink2 lengths are all worked out
TEST(Packetise, MixedVersionsAndSigning)
{
    ByteBuffer buf(1024);
    uint16_t total = add_v1(buf, 9);
    total += add_v2(buf, 28, true);
    total += add_v2(buf, 9);
    EXPECT_EQ(mavlink_packetise(buf, buf.available(), true), total);
}

// non-MAVLink bytes after packets are not swallowed into the datagram
TEST(Packetise, StopsBeforeNonMAVLink)
{
    ByteBuffer buf(1024);
    const uint16_t a = add_v2(buf, 9);
    uint8_t junk[4] { 'j', 'u', 'n', 'k' };
    buf.write(junk, sizeof(junk));
    add_v2(buf, 9);
    EXPECT_EQ(mavlink_packetise(buf, buf.available(), true), a);
}

// leading non-MAVLink bytes are sent up to the next start byte, as before
TEST(Packetise, LeadingNonMAVLink)
{
    ByteBuffer buf(1024);
    uint8_t junk[4] { 'j', 'u', 'n', 'k' };
    buf.write(junk, sizeof(junk));
    add_v2(buf, 9);
    EXPECT_EQ(mavlink_packetise(buf, buf.available()), sizeof(junk));
    EXPECT_EQ(mavlink_packetise(buf, buf.available(), true), sizeof(junk));
}

#endif // AP_MAVLINK_PACKETISE_ENABLED

AP_GTEST_MAIN()
