// Tests bulk reads: every value lands in the right field, and large reads are split to fit the I2C buffer
#include <Arduino.h>
#include <vector>
#include "goBILDA_Pinpoint.h"
#include "test.h"

using goBILDA::PinpointError;
using Reg = goBILDA::PinpointRegisters;

// Gives every register a different value
static void fillRegisters()
{
    Wire.setUint(5, 1005);
    Wire.setUint(6, uint32_t(-1006));
    Wire.setUint(7, 1007);
    for(uint8_t reg = 8; reg <= 24; reg++)
        if(reg != TwoWire::BULK_READ)
            Wire.setFloat(reg, reg + 0.5f);
}

static void checkDefaultValues(const goBILDA::BulkReadData &data)
{
    CHECK(data.Error == PinpointError::None);
    CHECK(data.LoopTime == 1005);
    CHECK(data.EncoderX == -1006);
    CHECK(data.EncoderY == 1007);
    CHECK_NEAR(data.Position.x, 8.5);
    CHECK_NEAR(data.Position.y, 9.5);
    CHECK_NEAR(data.Position.heading, 10.5 * RAD_TO_DEG);   // Degrees, like getPosition()
    CHECK_NEAR(data.VelocityX, 11.5);
    CHECK_NEAR(data.VelocityY, 12.5);
    CHECK_NEAR(data.VelocityH, 13.5);
}

// Checks that the registers were read with one bulk read, then individual reads for whatever did not fit
static void checkReads(size_t bulkRegisters, size_t individualReads, size_t crcBytes)
{
    CHECK(Wire.reads.size() == 1 + individualReads);
    CHECK(Wire.reads[0].reg == TwoWire::BULK_READ);
    CHECK(Wire.reads[0].bytes == bulkRegisters * 4 + crcBytes);
    for(size_t i = 1; i < Wire.reads.size(); i++)
        CHECK(Wire.reads[i].reg != TwoWire::BULK_READ);
}

static void defaultScope()
{
    for(uint32_t firmware : {2, 3}){
        Wire.reset(firmware);
        fillRegisters();
        goBILDA::Pinpoint pinpoint;
        pinpoint.begin();
        Wire.clearTraffic();
        checkDefaultValues(pinpoint.bulkRead());
#if defined(__AVR__)
        // 32 bytes hold 8 registers, or 7 registers and a CRC
        if(firmware < 3)
            checkReads(8, 2, 0);
        else
            checkReads(7, 3, 1);
#else
        checkReads(10, 0, firmware < 3 ? 0 : 1);
#endif
    }
}

static void everyRegister()
{
    Wire.reset(3);
    fillRegisters();
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    pinpoint.setBulkReadScope({
        Reg::DeviceID, Reg::DeviceVersion, Reg::DeviceStatus, Reg::LoopTime, Reg::EncoderValueX, Reg::EncoderValueY,
        Reg::PositionX, Reg::PositionY, Reg::Heading, Reg::VelocityX, Reg::VelocityY, Reg::VelocityH, Reg::MmPerTick,
        Reg::PodOffsetX, Reg::PodOffsetY, Reg::YawScalar, Reg::QuaternionW, Reg::QuaternionX, Reg::QuaternionY,
        Reg::QuaternionZ, Reg::Pitch, Reg::Roll});
    Wire.clearTraffic();
    const goBILDA::BulkReadData data = pinpoint.bulkRead();
#if defined(__AVR__)
    checkReads(7, 15, 1);
#elif defined(ARDUINO_ARCH_NRF52)
    checkReads(15, 7, 1);       // 64 bytes hold 15 registers and a CRC
#else
    checkReads(22, 0, 1);
#endif
    checkDefaultValues(data);
    CHECK(data.DeviceId == 2);
    CHECK(data.DeviceVersion == 3);
    CHECK_NEAR(data.MmPerTick, 14.5);
    CHECK_NEAR(data.OffsetX, 15.5);
    CHECK_NEAR(data.OffsetY, 16.5);
    CHECK_NEAR(data.YawScalar, 17.5);
    CHECK_NEAR(data.quaternion.w, 19.5);
    CHECK_NEAR(data.quaternion.x, 20.5);
    CHECK_NEAR(data.quaternion.y, 21.5);
    CHECK_NEAR(data.quaternion.z, 22.5);
    CHECK_NEAR(data.Pitch, 23.5);
    CHECK_NEAR(data.Roll, 24.5);

    // Passing true returns the bulk read value without using I2C
    Wire.clearTraffic();
    CHECK_NEAR(pinpoint.getPositionXInMM(true), 8.5);
    CHECK_NEAR(pinpoint.getRoll(true), 24.5);
    CHECK(pinpoint.getEncoderX(true) == -1006);
    CHECK(Wire.reads.empty());
}

static void customScope()
{
    Wire.reset(3);
    fillRegisters();
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    Wire.clearTraffic();
    pinpoint.setBulkReadScope({Reg::PositionY, Reg::PositionX, Reg::PositionY});    // Duplicate is ignored
    CHECK(Wire.writes.size() == 1);
    CHECK(Wire.writes[0].reg == TwoWire::SET_BULK_READ);
    CHECK((Wire.writes[0].data == std::vector<uint8_t>{9, 8}));

    goBILDA::BulkReadData data = pinpoint.bulkRead();
    checkReads(2, 0, 1);
    CHECK(data.Error == PinpointError::None);
    CHECK_NEAR(data.Position.x, 8.5);
    CHECK_NEAR(data.Position.y, 9.5);
    CHECK_NEAR(data.VelocityX, 0);      // Not in the scope

    // The std::vector version does the same thing
    pinpoint.setBulkReadScope(std::vector<Reg>{Reg::VelocityX});
    data = pinpoint.bulkRead();
    CHECK_NEAR(data.VelocityX, 11.5);
    CHECK_NEAR(data.Position.x, 0);

    pinpoint.resetBulkRead();
    checkDefaultValues(pinpoint.bulkRead());
}

static void oldFirmwareIgnoresCustomScope()
{
    Wire.reset(2);
    fillRegisters();
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    Wire.clearTraffic();
    pinpoint.setBulkReadScope({Reg::PositionX});
    CHECK(Wire.writes.empty());
    checkDefaultValues(pinpoint.bulkRead());
}

static void errorsAreReported()
{
    Wire.reset(3);
    fillRegisters();
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();

    Wire.corrupted = {TwoWire::BULK_READ};
    goBILDA::BulkReadData data = pinpoint.bulkRead();
    CHECK(data.Error == PinpointError::CRC_Failed);
    CHECK_NEAR(data.Position.x, 0);

#if defined(__AVR__)
    // VelocityX is the first register that does not fit, so it is read individually
    Wire.corrupted = {11};
    CHECK(pinpoint.bulkRead().Error == PinpointError::CRC_Failed);
#endif

    Wire.corrupted.clear();
    Wire.connected = false;
    CHECK(pinpoint.bulkRead().Error == PinpointError::I2C_Error);
}

int main()
{
    defaultScope();
    everyRegister();
    customScope();
    oldFirmwareIgnoresCustomScope();
    errorsAreReported();
    return report();
}
