/*
  goBILDA Pinpoint - Bulk Read Example
  ------------------------------------
  This example demonstrates how to read several values from the goBILDA Pinpoint
  Odometry Computer at once using a bulk read.

  Reading values one at a time needs a separate I2C request for each value. A bulk read
  fetches them together, which is faster and keeps your robot's control loop quick.

  Choosing which values are included requires Pinpoint firmware version 3 or newer.
  Older firmware ignores setBulkReadScope() and always returns a default set of values,
  which includes everything used in this example.

  Hardware connections:
    - Pinpoint I2C -> Your 3.3V microcontrollers I2C
    - Pinpoint X   -> X-Encoder
    - Pinpoint Y   -> Y-Encoder

  This sketch prints the data to the Serial Monitor every 100 milliseconds
  in the following format:

    "X: 0.123, Y: 1.234, H: 2.345, VX: 10.500, VY: 0.250, VH: 1.500, Hz: 1500.0"

  Where:
    X  = X-axis position in millimeters
    Y  = Y-axis position in millimeters
    H  = Heading angle in degrees
    VX = X-axis velocity in millimeters per second
    VY = Y-axis velocity in millimeters per second
    VH = Heading velocity in degrees per second
    Hz = How many times per second the Pinpoint updates its position
*/

#include <goBILDA_Pinpoint.h>

goBILDA::Pinpoint pinpoint;

void setup() {
  Serial.begin(115200);
  pinpoint.begin();
  pinpoint.setEncoderDirections(goBILDA::EncoderDirection::Forward, goBILDA::EncoderDirection::Forward);  // Set X and Y encoder directions
  pinpoint.setEncoderResolution(goBILDA::EncoderResolution::goBILDA_4_BAR_POD);                           // Set the encoder resolution

  // Choose which values bulkRead() fetches. Only ask for what you need, fewer values are faster to read.
  // On AVR boards (Uno, Mega...) up to 7 values fit in a single transfer, any extras are read one at a time.
  pinpoint.setBulkReadScope({
    goBILDA::PinpointRegisters::PositionX,
    goBILDA::PinpointRegisters::PositionY,
    goBILDA::PinpointRegisters::Heading,
    goBILDA::PinpointRegisters::VelocityX,
    goBILDA::PinpointRegisters::VelocityY,
    goBILDA::PinpointRegisters::VelocityH,
    goBILDA::PinpointRegisters::LoopTime
  });
}

void loop() {
  // Wait 100 milliseconds between updates
  delay(100);

  // Fetch every value in the bulk read scope
  goBILDA::BulkReadData data = pinpoint.bulkRead();

  // Always check for errors before using the data
  if (data.Error == goBILDA::PinpointError::I2C_Error) {
    Serial.println("I2C error, check the wiring to the Pinpoint");
    return;
  }
  if (data.Error == goBILDA::PinpointError::CRC_Failed) {
    Serial.println("The data was corrupted, skipping this reading");
    return;
  }

  // Passing true to a get function returns the value from the last bulkRead()
  // instead of requesting it from the Pinpoint again
  goBILDA::Pose2D position = pinpoint.getPosition(true);

  Serial.print("X: ");
  Serial.print(position.x, 3);

  Serial.print(", Y: ");
  Serial.print(position.y, 3);

  Serial.print(", H: ");
  Serial.print(position.heading, 3);

  // Values can also be used directly from the struct returned by bulkRead().
  // Values that are not in the bulk read scope are left at 0.
  Serial.print(", VX: ");
  Serial.print(data.VelocityX, 3);

  Serial.print(", VY: ");
  Serial.print(data.VelocityY, 3);

  Serial.print(", VH: ");
  Serial.print(data.VelocityH * RAD_TO_DEG, 3);  // The Pinpoint reports heading velocity in radians per second

  Serial.print(", Hz: ");
  Serial.println(pinpoint.getFrequency(true), 1);  // Calculated from LoopTime
}
