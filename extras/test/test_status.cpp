// Tests that the device status register is decoded correctly
#include <Arduino.h>
#include "goBILDA_Pinpoint.h"
#include "test.h"

// Status bits, from the Pinpoint firmware
static constexpr uint32_t NOT_READY       = 0;
static constexpr uint32_t READY           = 1 << 0;
static constexpr uint32_t CALIBRATING     = 1 << 1;
static constexpr uint32_t X_POD_MISSING   = 1 << 2;
static constexpr uint32_t Y_POD_MISSING   = 1 << 3;
static constexpr uint32_t IMU_RUNAWAY     = 1 << 4;

static void checkStatus(const goBILDA::PinpointStatus &status, uint32_t bits)
{
    const int before = failedChecks;
    CHECK(status.ready            == (bits == READY));      // Only ready if nothing else is wrong
    CHECK(status.calibrating      == ((bits & CALIBRATING) != 0));
    CHECK(status.xPodDetected     == ((bits & X_POD_MISSING) == 0));
    CHECK(status.yPodDetected     == ((bits & Y_POD_MISSING) == 0));
    CHECK(status.FAULT_ImuRunaway == ((bits & IMU_RUNAWAY) != 0));
    CHECK(!status.FAULT_badWriteCRC);
    CHECK(!status.FAULT_badRead);
    if(failedChecks != before)
        std::printf("  ^ status bits: 0x%02x\n", unsigned(bits));
}

static void everyCombination()
{
    Wire.reset(3);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    for(uint32_t bits = NOT_READY; bits < 32; bits++){
        Wire.setUint(3, bits);
        checkStatus(pinpoint.getDeviceStatus(), bits);

        const goBILDA::BulkReadData data = pinpoint.bulkRead();
        checkStatus(data.DeviceStatus, bits);
        checkStatus(pinpoint.getDeviceStatus(true), bits);
    }
}

static void checkBadRead(const goBILDA::PinpointStatus &status)
{
    CHECK(status.FAULT_badRead);
    CHECK(!status.ready);
    CHECK(!status.calibrating);
    CHECK(!status.xPodDetected);
    CHECK(!status.yPodDetected);
    CHECK(!status.FAULT_ImuRunaway);
}

// If the status cannot be read, the Pinpoint must not look like it is working
static void failedRead()
{
    Wire.reset(3);
    Wire.setUint(3, READY);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();

    Wire.corrupted = {3};
    checkBadRead(pinpoint.getDeviceStatus());
    checkBadRead(pinpoint.getDeviceStatus(true));

    Wire.corrupted.clear();
    Wire.connected = false;
    checkBadRead(pinpoint.getDeviceStatus());
    CHECK(!pinpoint.bulkRead().DeviceStatus.ready);

    Wire.connected = true;
    checkStatus(pinpoint.getDeviceStatus(), READY);
}

int main()
{
    everyCombination();
    failedRead();
    return report();
}
