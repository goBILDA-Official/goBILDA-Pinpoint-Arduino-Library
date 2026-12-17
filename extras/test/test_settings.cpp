// Tests that each setting writes the right value to the right register
#include <Arduino.h>
#include "goBILDA_Pinpoint.h"
#include "test.h"

using goBILDA::EncoderDirection;
using goBILDA::EncoderResolution;

static constexpr uint8_t DEVICE_CONTROL = 4;

// Checks that exactly one register was written since the last check, then clears the recorded traffic
static void checkOneWrite(uint8_t reg)
{
    CHECK(Wire.writes.size() == 1);
    CHECK(!Wire.writes.empty() && Wire.writes[0].reg == reg);
    CHECK(!Wire.writes.empty() && Wire.writes[0].data.size() == 4);
    Wire.clearTraffic();
}

int main()
{
    Wire.reset(3);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    Wire.clearTraffic();

    pinpoint.setOffsets(-84.5f, 168.25f);
    CHECK(Wire.writes.size() == 2);
    CHECK_NEAR(Wire.getFloat(15), -84.5);
    CHECK_NEAR(Wire.getFloat(16), 168.25);
    CHECK_NEAR(pinpoint.getOffsetX(), -84.5);
    CHECK_NEAR(pinpoint.getOffsetY(), 168.25);
    Wire.clearTraffic();

    pinpoint.setEncoderResolution(EncoderResolution::goBILDA_4_BAR_POD);
    CHECK_NEAR(Wire.getFloat(14), 19.89436789);
    checkOneWrite(14);
    pinpoint.setEncoderResolution(EncoderResolution::goBILDA_SWINGARM_POD);
    CHECK_NEAR(Wire.getFloat(14), 13.26291192);
    checkOneWrite(14);
    pinpoint.setEncoderResolution(12.5f);
    CHECK_NEAR(Wire.getFloat(14), 12.5);
    checkOneWrite(14);

    // X forward is bit 5, X backward is bit 4, Y forward is bit 3, Y backward is bit 2
    pinpoint.setEncoderDirections(EncoderDirection::Forward, EncoderDirection::Forward);
    CHECK(Wire.getUint(DEVICE_CONTROL) == 0b101000);
    checkOneWrite(DEVICE_CONTROL);
    pinpoint.setEncoderDirections(EncoderDirection::Forward, EncoderDirection::Backward);
    CHECK(Wire.getUint(DEVICE_CONTROL) == 0b100100);
    checkOneWrite(DEVICE_CONTROL);
    pinpoint.setEncoderDirections(EncoderDirection::Backward, EncoderDirection::Forward);
    CHECK(Wire.getUint(DEVICE_CONTROL) == 0b011000);
    checkOneWrite(DEVICE_CONTROL);
    pinpoint.setEncoderDirections(EncoderDirection::Backward, EncoderDirection::Backward);
    CHECK(Wire.getUint(DEVICE_CONTROL) == 0b010100);
    checkOneWrite(DEVICE_CONTROL);

    pinpoint.recalibrateIMU();
    CHECK(Wire.getUint(DEVICE_CONTROL) == 0b01);
    checkOneWrite(DEVICE_CONTROL);
    pinpoint.resetPositionAndIMU();
    CHECK(Wire.getUint(DEVICE_CONTROL) == 0b10);
    checkOneWrite(DEVICE_CONTROL);

    pinpoint.setYawScalar(1.01f);
    CHECK_NEAR(Wire.getFloat(17), 1.01);
    checkOneWrite(17);
    pinpoint.setPosX(100.5f);
    CHECK_NEAR(Wire.getFloat(8), 100.5);
    checkOneWrite(8);
    pinpoint.setPosY(-200.5f);
    CHECK_NEAR(Wire.getFloat(9), -200.5);
    checkOneWrite(9);
    pinpoint.setHeading(1.5f);      // Radians
    CHECK_NEAR(Wire.getFloat(10), 1.5);
    checkOneWrite(10);
    Wire.clearTraffic();
    pinpoint.setPosition({1.5f, -2.5f, 90.0f});     // Degrees
    CHECK(Wire.writes.size() == 3);
    CHECK_NEAR(Wire.getFloat(8), 1.5);
    CHECK_NEAR(Wire.getFloat(9), -2.5);
    CHECK_NEAR(Wire.getFloat(10), 90.0 * DEG_TO_RAD);

    return report();
}
