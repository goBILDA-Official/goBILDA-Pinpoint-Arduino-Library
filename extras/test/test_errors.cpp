// Tests that good data is accepted, and that bad or missing data is reported
#include <Arduino.h>
#include "goBILDA_Pinpoint.h"
#include "test.h"

using goBILDA::PinpointError;

static void goodDataIsAccepted(uint32_t firmware)
{
    Wire.reset(firmware);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    CHECK(pinpoint.getLastError() == PinpointError::None);
    CHECK(pinpoint.getDeviceID() == 2);
    CHECK(pinpoint.getDeviceVersion() == firmware);

    Wire.setFloat(8, -1234.5f);
    CHECK_NEAR(pinpoint.getPositionXInMM(), -1234.5);
    CHECK(pinpoint.getLastError() == PinpointError::None);

    // Values that use all 4 bytes, these would break if bytes were shifted as a 16 bit int
    Wire.setUint(6, uint32_t(-123456789));
    CHECK(pinpoint.getEncoderX() == -123456789);
    Wire.setUint(7, 2000000000);
    CHECK(pinpoint.getEncoderY() == 2000000000);

    Wire.setUint(5, 500);
    CHECK_NEAR(pinpoint.getFrequency(), 2000);
    Wire.setUint(5, 0);
    CHECK_NEAR(pinpoint.getFrequency(), 0);     // Must not divide by 0
}

static void corruptedDataFailsCRC()
{
    Wire.reset(3);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    Wire.setFloat(8, 100);
    Wire.corrupted = {8};
    CHECK_NEAR(pinpoint.getPositionXInMM(), 0);
    CHECK(pinpoint.getLastError() == PinpointError::CRC_Failed);

    // The next good reading clears the error
    Wire.corrupted.clear();
    CHECK_NEAR(pinpoint.getPositionXInMM(), 100);
    CHECK(pinpoint.getLastError() == PinpointError::None);
}

// A failed read must still be reported when the reads after it succeed
static void errorsAreKeptAcrossSeveralReads()
{
    Wire.reset(3);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    for(uint8_t reg : {8, 9, 10, 19, 20, 21, 22})
        Wire.setFloat(reg, 1);

    for(uint8_t reg : {8, 9, 10}){
        Wire.corrupted = {reg};
        const goBILDA::Pose2D position = pinpoint.getPosition();
        CHECK(pinpoint.getLastError() == PinpointError::CRC_Failed);

        // Only the value that failed is 0
        CHECK_NEAR(position.x, reg == 8 ? 0 : 1);
        CHECK_NEAR(position.y, reg == 9 ? 0 : 1);
        CHECK_NEAR(position.heading, reg == 10 ? 0 : RAD_TO_DEG);

        // Using saved values does not read anything, so the error does not change
        pinpoint.getPosition(true);
        CHECK(pinpoint.getLastError() == PinpointError::CRC_Failed);

        Wire.corrupted.clear();
        pinpoint.getPosition();
        CHECK(pinpoint.getLastError() == PinpointError::None);
    }

    for(uint8_t reg : {19, 20, 21, 22}){
        Wire.corrupted = {reg};
        const goBILDA::Quaternion quaternion = pinpoint.getQuaternion();
        CHECK(pinpoint.getLastError() == PinpointError::CRC_Failed);
        CHECK_NEAR(quaternion.w, reg == 19 ? 0 : 1);
        CHECK_NEAR(quaternion.x, reg == 20 ? 0 : 1);
        CHECK_NEAR(quaternion.y, reg == 21 ? 0 : 1);
        CHECK_NEAR(quaternion.z, reg == 22 ? 0 : 1);

        Wire.corrupted.clear();
        pinpoint.getQuaternion();
        CHECK(pinpoint.getLastError() == PinpointError::None);
    }
}

// When reads fail in different ways, the first error is the one that is reported
static void firstErrorIsReported()
{
    Wire.reset(3);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();

    Wire.corrupted = {8};
    Wire.noReply = {9, 10};
    pinpoint.getPositionYInMM();
    CHECK(pinpoint.getLastError() == PinpointError::I2C_Error);     // The later reads do fail differently
    pinpoint.getPosition();
    CHECK(pinpoint.getLastError() == PinpointError::CRC_Failed);

    Wire.corrupted = {19};
    Wire.noReply = {20, 21, 22};
    pinpoint.getQuaternionX();
    CHECK(pinpoint.getLastError() == PinpointError::I2C_Error);
    pinpoint.getQuaternion();
    CHECK(pinpoint.getLastError() == PinpointError::CRC_Failed);
}

static void missingDataIsAnI2CError(uint32_t firmware)
{
    Wire.reset(firmware);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    Wire.setFloat(8, 100);

    Wire.maxReplyBytes = 3;     // Reply is cut short
    CHECK_NEAR(pinpoint.getPositionXInMM(), 0);
    CHECK(pinpoint.getLastError() == PinpointError::I2C_Error);

    Wire.maxReplyBytes = 255;
    Wire.connected = false;     // No reply at all
    CHECK_NEAR(pinpoint.getPositionXInMM(), 0);
    CHECK(pinpoint.getLastError() == PinpointError::I2C_Error);
}

static void disconnectedAtStartup()
{
    Wire.reset(3);
    Wire.connected = false;
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    CHECK(pinpoint.getLastError() == PinpointError::I2C_Error);

    // Calling begin() again after the device is connected recovers
    Wire.connected = true;
    pinpoint.begin();
    CHECK(pinpoint.getLastError() == PinpointError::None);
    Wire.setFloat(23, 5);
    CHECK_NEAR(pinpoint.getPitch(), 5);
}

// Without the CRC there is no way to know if the data is good, so it must not be used
static void missingCRCIsAnI2CError()
{
    Wire.reset(3);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    Wire.setFloat(8, 100);

    Wire.maxReplyBytes = 4;     // All of the data, but no CRC
    CHECK_NEAR(pinpoint.getPositionXInMM(), 0);
    CHECK(pinpoint.getLastError() == PinpointError::I2C_Error);

    Wire.maxReplyBytes = 8;
    pinpoint.setBulkReadScope({goBILDA::PinpointRegisters::PositionX, goBILDA::PinpointRegisters::PositionY});
    const goBILDA::BulkReadData data = pinpoint.bulkRead();
    CHECK(data.Error == PinpointError::I2C_Error);
    CHECK_NEAR(data.Position.x, 0);

    // Older firmware does not send a CRC, so this is a complete reply
    Wire.reset(2);
    Wire.setFloat(8, 100);
    Wire.maxReplyBytes = 4;
    goBILDA::Pinpoint oldPinpoint;
    oldPinpoint.begin();
    CHECK_NEAR(oldPinpoint.getPositionXInMM(), 100);
    CHECK(oldPinpoint.getLastError() == PinpointError::None);
}

static void newRegistersAreNotReadOnOldFirmware()
{
    Wire.reset(2);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    for(uint8_t reg = 19; reg <= 24; reg++)
        Wire.setFloat(reg, 5);
    Wire.clearTraffic();
    CHECK_NEAR(pinpoint.getPitch(), 0);
    CHECK_NEAR(pinpoint.getRoll(), 0);
    CHECK_NEAR(pinpoint.getQuaternion().w, 0);
    CHECK(Wire.reads.empty());
}

int main()
{
    for(uint32_t firmware : {2, 3}){
        goodDataIsAccepted(firmware);
        missingDataIsAnI2CError(firmware);
    }
    corruptedDataFailsCRC();
    errorsAreKeptAcrossSeveralReads();
    firstErrorIsReported();
    disconnectedAtStartup();
    newRegistersAreNotReadOnOldFirmware();
    missingCRCIsAnI2CError();
    return report();
}
