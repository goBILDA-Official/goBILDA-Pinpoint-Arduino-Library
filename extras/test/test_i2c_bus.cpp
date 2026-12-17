// Tests that begin() selects which I2C bus is used, without affecting the other bus
#include <Arduino.h>
#include "goBILDA_Pinpoint.h"
#include "test.h"

static void defaultBusIsWire()
{
    Wire.reset(3);
    Wire1.reset(3);
    Wire.setFloat(8, 100);
    Wire1.setFloat(8, 200);

    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();
    CHECK_NEAR(pinpoint.getPositionXInMM(), 100);
    CHECK(Wire1.reads.empty());
}

static void secondBus()
{
    Wire.reset(3);
    Wire1.reset(3);
    Wire.setFloat(8, 100);
    Wire1.setFloat(8, 200);

    goBILDA::Pinpoint pinpoint;
    pinpoint.begin(Wire1);
    CHECK_NEAR(pinpoint.getPositionXInMM(), 200);
    pinpoint.setPosY(50);
    CHECK_NEAR(Wire1.getFloat(9), 50);

    // Wire must be untouched
    CHECK(Wire.reads.empty());
    CHECK(Wire.writes.empty());
    CHECK_NEAR(Wire.getFloat(8), 100);
}

static void onePinpointOnEachBus()
{
    Wire.reset(3);
    Wire1.reset(3);
    Wire.setFloat(8, 100);
    Wire1.setFloat(8, 200);

    goBILDA::Pinpoint first, second;
    first.begin(Wire);
    second.begin(Wire1);
    CHECK_NEAR(first.getPositionXInMM(), 100);
    CHECK_NEAR(second.getPositionXInMM(), 200);
    CHECK_NEAR(first.getPositionXInMM(), 100);
}

int main()
{
    defaultBusIsWire();
    secondBus();
    onePinpointOnEachBus();
    return report();
}
