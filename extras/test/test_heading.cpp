// Tests that getNormalizedHeading() wraps the heading to [-180, 180) degrees, and that every Pose2D uses degrees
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

    // A position that was read can be passed back to setPosition() without changing the heading
    for(float degrees : {0.0f, 90.0f, -135.0f, 450.0f}){
        Wire.setFloat(10, degrees * DEG_TO_RAD);
        const goBILDA::Pose2D position = pinpoint.getPosition();
        CHECK_NEAR(position.heading, degrees);
        const goBILDA::Pose2D bulkPosition = pinpoint.bulkRead().Position;
        CHECK_NEAR(bulkPosition.heading, degrees);

        // Reusing the bulk read value must not convert it twice
        CHECK_NEAR(pinpoint.getPosition(true).heading, degrees);
        CHECK_NEAR(pinpoint.getUnNormalizedHeading(true), degrees);

        for(const goBILDA::Pose2D &pose : {position, bulkPosition}){
            pinpoint.setPosition(pose);
            CHECK_NEAR(pinpoint.getPosition().heading, degrees);
        }
    }
    return report();
}
