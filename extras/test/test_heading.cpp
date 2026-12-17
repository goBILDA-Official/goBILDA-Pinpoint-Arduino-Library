// Tests that getNormalizedHeading() wraps the heading to [-180, 180) degrees
#include <Arduino.h>
#include "goBILDA_Pinpoint.h"
#include "test.h"

int main()
{
    Wire.reset(2);
    goBILDA::Pinpoint pinpoint;
    pinpoint.begin();

    const float cases[][2] = {  // heading in degrees, expected normalized degrees
        {0, 0}, {10, 10}, {-10, -10}, {170, 170}, {190, -170}, {-190, 170}, {370, 10}, {-370, -10}};
    for(auto &c : cases){
        Wire.setFloat(10, c[0] * DEG_TO_RAD);
        CHECK_NEAR(pinpoint.getNormalizedHeading(), c[1]);
    }
    return report();
}
