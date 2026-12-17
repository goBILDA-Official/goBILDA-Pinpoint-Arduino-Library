#include "CRC8.h"
#include <Arduino.h>
#include "goBILDA_Pinpoint.h"
#include <string.h>

// Largest number of bytes that can be read in a single I2C transaction.
// The AVR Wire library has a fixed 32 byte buffer and silently truncates longer reads.
#if defined(__AVR__)
static constexpr uint8_t MAX_I2C_READ_BYTES = 32;
// The nRF52 Wire library has a fixed 64 byte buffer and writes past the end of it on longer reads.
#elif defined(ARDUINO_ARCH_NRF52)
static constexpr uint8_t MAX_I2C_READ_BYTES = 64;
#else
static constexpr uint8_t MAX_I2C_READ_BYTES = 255;
#endif

// Each read replaces _lastError, so functions that do several reads use this to keep the first error
static goBILDA::PinpointError firstError(goBILDA::PinpointError first, goBILDA::PinpointError second)
{
    return first != goBILDA::PinpointError::None ? first : second;
}

void goBILDA::Pinpoint::begin(TwoWire &wire)
{
    i2c = &wire;
    i2c->begin();

    if(getDeviceID() == PINPOINT_DEVICE_ID)
    {
        uint32_t version = getDeviceVersion();
        if(version >= 3)
            hasUpdatedFirmware = true;
    }

    // The device's default scope may be too large to read in one transaction
    if(hasUpdatedFirmware && registersInBulkRead() < bulkReadScopeSize)
        writeBulkReadScope();
}

goBILDA::PinpointError goBILDA::Pinpoint::getLastError() const
{
    return _lastError;
}

uint32_t goBILDA::Pinpoint::getDeviceID(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastDeviceId = readUint(Register::DEVICE_ID);
    }
    return _lastDeviceId;
}

uint32_t goBILDA::Pinpoint::getDeviceVersion(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastDeviceVersion = readUint(Register::DEVICE_VERSION);
    }
    return _lastDeviceVersion;
}

float goBILDA::Pinpoint::getYawScalar(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastYawScalar = readFloat(Register::YAW_SCALAR);
    }
    return _lastYawScalar;
}

goBILDA::PinpointStatus goBILDA::Pinpoint::getDeviceStatus(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastDeviceStatus = readUint(Register::DEVICE_STATUS);
        if(_lastError != PinpointError::None)
            _lastDeviceStatus = PinpointStatus::BAD_READ;
    }
    return PinpointStatus::GetStatus(_lastDeviceStatus);
}

uint32_t goBILDA::Pinpoint::getLoopTime(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastLoopTime = readUint(Register::LOOP_TIME);
    }

    return _lastLoopTime;
}

float goBILDA::Pinpoint::getFrequency(bool useBulkReadValue)
{
    uint32_t loopTime = getLoopTime(useBulkReadValue);
    if(loopTime == 0)
        return 0;
    return 1000000.0 / loopTime;
}

int32_t goBILDA::Pinpoint::getEncoderX(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastEncoderX = readInt(Register::X_ENCODER_VALUE);
    }
    return _lastEncoderX;
}

int32_t goBILDA::Pinpoint::getEncoderY(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastEncoderY = readInt(Register::Y_ENCODER_VALUE);
    }
    return _lastEncoderY;
}

float goBILDA::Pinpoint::getPositionXInMM(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastPositionX = readFloat(Register::X_POSITION);
    }
    return _lastPositionX;
}

float goBILDA::Pinpoint::getPositionYInMM(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastPositionY = readFloat(Register::Y_POSITION);
    }
    return _lastPositionY;
}

float goBILDA::Pinpoint::getNormalizedHeading(bool useBulkReadValue) // AngleUnit
{
    if(!useBulkReadValue){
        _lastHeading = readFloat(Register::H_ORIENTATION);
    }

    // Wrap to [-180, 180) degrees, keeping the sign of the heading.
    float heading = fmod(_lastHeading * RAD_TO_DEG + 180.0, 360.0);
    if (heading < 0)
        heading += 360.0f;
    return heading - 180.0f;
}

float goBILDA::Pinpoint::getUnNormalizedHeading(bool useBulkReadValue)     // UnnormalizedAngleUnit unnormalizedAngleUnit
{
    if(!useBulkReadValue){
        _lastHeading = readFloat(Register::H_ORIENTATION);
    }
    
    return _lastHeading * RAD_TO_DEG;
}

float goBILDA::Pinpoint::getVelocityX(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastVelocityX = readFloat(Register::X_VELOCITY);
    }
    return _lastVelocityX;
}

float goBILDA::Pinpoint::getVelocityY(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastVelocityY = readFloat(Register::Y_VELOCITY);
    }
    return _lastVelocityY;
}

float goBILDA::Pinpoint::getVelocityHeading(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastVelocityH = readFloat(Register::H_VELOCITY);
    }
    return _lastVelocityH;
}

float goBILDA::Pinpoint::getMmPerTick(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastMmPerTick = readFloat(Register::MM_PER_TICK);
    }
    return _lastMmPerTick;
}

float goBILDA::Pinpoint::getOffsetX(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastOffsetX = readFloat(Register::X_POD_OFFSET);
    }
    return _lastOffsetX;
}

float goBILDA::Pinpoint::getOffsetY(bool useBulkReadValue)
{
    if(!useBulkReadValue){
        _lastOffsetY = readFloat(Register::Y_POD_OFFSET);
    }
    return _lastOffsetY;
}

float goBILDA::Pinpoint::getPitch(bool useBulkReadValue)
{
    if(!firmwareIsAbleToRead(Register::PITCH))
        return 0.0;

    if(!useBulkReadValue){
        _lastPitch = readFloat(Register::PITCH);
    }
    return _lastPitch;
}

float goBILDA::Pinpoint::getRoll(bool useBulkReadValue)
{
    if(!firmwareIsAbleToRead(Register::ROLL))
        return 0.0;

    if(!useBulkReadValue){
        _lastRoll = readFloat(Register::ROLL);
    }
    return _lastRoll;
}

float goBILDA::Pinpoint::getQuaternionW(bool useBulkReadValue)
{
    if(!firmwareIsAbleToRead(Register::QUATERNION_W))
        return 0.0;

    if(!useBulkReadValue){
        _lastQuaternionW = readFloat(Register::QUATERNION_W);
    }
    return _lastQuaternionW;
}

float goBILDA::Pinpoint::getQuaternionX(bool useBulkReadValue)
{
    if(!firmwareIsAbleToRead(Register::QUATERNION_X))
        return 0.0;

    if(!useBulkReadValue){
        _lastQuaternionX = readFloat(Register::QUATERNION_X);
    }
    return _lastQuaternionX;
}

float goBILDA::Pinpoint::getQuaternionY(bool useBulkReadValue)
{
    if(!firmwareIsAbleToRead(Register::QUATERNION_Y))
        return 0.0;

    if(!useBulkReadValue){
        _lastQuaternionY = readFloat(Register::QUATERNION_Y);
    }
    return _lastQuaternionY;
}

float goBILDA::Pinpoint::getQuaternionZ(bool useBulkReadValue)
{
    if(!firmwareIsAbleToRead(Register::QUATERNION_Z))
        return 0.0;

    if(!useBulkReadValue){
        _lastQuaternionZ = readFloat(Register::QUATERNION_Z);
    }
    return _lastQuaternionZ;
}

goBILDA::Pose2D goBILDA::Pinpoint::getPosition(bool useBulkReadValue)     // Pose2D
{
    float posX = getPositionXInMM(useBulkReadValue);
    PinpointError error = _lastError;
    float posY = getPositionYInMM(useBulkReadValue);
    error = firstError(error, _lastError);
    float head = getUnNormalizedHeading(useBulkReadValue);
    _lastError = firstError(error, _lastError);

    return goBILDA::Pose2D{posX, posY, head};
}

goBILDA::Quaternion goBILDA::Pinpoint::getQuaternion(bool useBulkReadValue)   // Quaternion
{
    float w = getQuaternionW(useBulkReadValue);
    PinpointError error = _lastError;
    float x = getQuaternionX(useBulkReadValue);
    error = firstError(error, _lastError);
    float y = getQuaternionY(useBulkReadValue);
    error = firstError(error, _lastError);
    float z = getQuaternionZ(useBulkReadValue);
    _lastError = firstError(error, _lastError);

    return goBILDA::Quaternion{w, x, y, z};
}

goBILDA::BulkReadData goBILDA::Pinpoint::bulkRead(void)
{
    uint8_t data[MAX_BULK_READ_REGISTERS * BYTES_PER_REGISTER];
    const uint8_t bulkCount = registersInBulkRead();

    // Bulk read as many registers as fit in one transaction, then read the rest individually.
    // PinpointRegisters and Register share the same register addresses.
    getData(Register::BULK_READ, data, bulkCount * BYTES_PER_REGISTER);
    for(uint8_t i = bulkCount; i < bulkReadScopeSize && _lastError == PinpointError::None; i++)
        getData(static_cast<Register>(bulkReadScope[i]), &data[i * BYTES_PER_REGISTER], BYTES_PER_REGISTER);

    BulkReadData brData;
    brData.Error = getLastError();

    if(brData.Error != PinpointError::None)
        return brData;

    for(uint8_t i = 0; i < bulkReadScopeSize; i++)
        saveData(bulkReadScope[i], &data[i * BYTES_PER_REGISTER], brData);

    return brData;
}

void goBILDA::Pinpoint::resetBulkRead(void)
{
    static constexpr PinpointRegisters defaultScope[DEFAULT_BULK_READ_REGISTERS] = {
        PinpointRegisters::DeviceStatus,
        PinpointRegisters::LoopTime,
        PinpointRegisters::EncoderValueX,
        PinpointRegisters::EncoderValueY,
        PinpointRegisters::PositionX,
        PinpointRegisters::PositionY,
        PinpointRegisters::Heading,
        PinpointRegisters::VelocityX,
        PinpointRegisters::VelocityY,
        PinpointRegisters::VelocityH
    };

    const uint8_t newBulkReadScope = static_cast<uint8_t>(Register::BULK_READ);
    writeData(Register::SET_BULK_READ, &newBulkReadScope, 1);

    memcpy(bulkReadScope, defaultScope, sizeof(defaultScope));
    bulkReadScopeSize = DEFAULT_BULK_READ_REGISTERS;

    if(hasUpdatedFirmware && registersInBulkRead() < bulkReadScopeSize)
        writeBulkReadScope();
}

void goBILDA::Pinpoint::setBulkReadScope(const PinpointRegisters *registers, size_t count)
{
    if(!hasUpdatedFirmware)
        return;
    
    uint32_t reg_bm = 0;    // Remove all duplicates
    bulkReadScopeSize = 0;
    for(size_t i = 0; i < count && bulkReadScopeSize < MAX_BULK_READ_REGISTERS; i++){
        uint32_t curr_reg = static_cast<uint32_t>(1) << static_cast<uint8_t>(registers[i]);
        if(!(reg_bm & curr_reg)){
            reg_bm |= curr_reg;
            bulkReadScope[bulkReadScopeSize] = registers[i];
            bulkReadScopeSize++;
        }
    }

    writeBulkReadScope();
}

void goBILDA::Pinpoint::recalibrateIMU(void) const
{
    uint32_t bit_mask = 1 << 0;
    writeUint(Register::DEVICE_CONTROL, bit_mask);
}

void goBILDA::Pinpoint::resetPositionAndIMU(void) const
{
    uint32_t bit_mask = 1 << 1;
    writeUint(Register::DEVICE_CONTROL, bit_mask);
}

void goBILDA::Pinpoint::setOffsets(float x, float y)
{
    writeFloat(Register::X_POD_OFFSET, x);
    writeFloat(Register::Y_POD_OFFSET, y);
}

void goBILDA::Pinpoint::setEncoderDirections(EncoderDirection x, EncoderDirection y)
{
    constexpr uint32_t X_FORWARD_BM  = 1 << 5;
    constexpr uint32_t X_BACKWARD_BM = 1 << 4;
    constexpr uint32_t Y_FORWARD_BM  = 1 << 3;
    constexpr uint32_t Y_BACKWARD_BM = 1 << 2;

    uint32_t control_reg_val = 0;
    control_reg_val |= (x == EncoderDirection::Forward ? X_FORWARD_BM : X_BACKWARD_BM);
    control_reg_val |= (y == EncoderDirection::Forward ? Y_FORWARD_BM : Y_BACKWARD_BM);

    writeUint(Register::DEVICE_CONTROL, control_reg_val);
}

void goBILDA::Pinpoint::setEncoderResolution(EncoderResolution resolution)
{
    if(resolution == EncoderResolution::goBILDA_4_BAR_POD)
        writeFloat(Register::MM_PER_TICK, 19.89436789f);
    else if(resolution == EncoderResolution::goBILDA_SWINGARM_POD)
        writeFloat(Register::MM_PER_TICK, 13.26291192f);
}

void goBILDA::Pinpoint::setEncoderResolution(float ticks_per_mm)
{
    writeFloat(Register::MM_PER_TICK, ticks_per_mm);
}

void goBILDA::Pinpoint::setYawScalar(float yawScalar)
{
    writeFloat(Register::YAW_SCALAR, yawScalar);
}

void goBILDA::Pinpoint::setPosition(Pose2D pos)
{
    setPosX(pos.x);
    setPosY(pos.y);
    setHeading(pos.heading * DEG_TO_RAD);
}

void goBILDA::Pinpoint::setPosX(float positionInMM)
{
    writeFloat(Register::X_POSITION, positionInMM);
}

void goBILDA::Pinpoint::setPosY(float positionInMM)
{
    writeFloat(Register::Y_POSITION, positionInMM);
}

void goBILDA::Pinpoint::setHeading(float angleInRadians)
{
    writeFloat(Register::H_ORIENTATION, angleInRadians);
}

// #region Private Member Functions
void goBILDA::Pinpoint::getData(Register reg, uint8_t *data, uint8_t count)
{
    _lastError = PinpointError::None;

    i2c->beginTransmission(i2c_address);
    i2c->write(static_cast<uint8_t>(reg));
    i2c->endTransmission(true);

    uint8_t bytes_to_request = count + (hasUpdatedFirmware ? 1 : 0);
    uint8_t bytes_to_read = i2c->requestFrom(i2c_address, bytes_to_request, static_cast<uint8_t>(true));
    if(bytes_to_read < bytes_to_request){   // Includes a missing CRC
        _lastError = PinpointError::I2C_Error;
        memset(data, 0, count);
        return;
    }

    for(uint8_t i = 0; i < count; i++)
        data[i] = i2c->read();
    
    if(hasUpdatedFirmware){
        uint8_t crc = i2c->read();
        if(CRC8_ComputeFast(data, count) != crc){
            _lastError = PinpointError::CRC_Failed;
            memset(data, 0, count);
        }
    }
}

void goBILDA::Pinpoint::writeData(Register reg, const uint8_t *data, uint8_t count) const
{
    i2c->beginTransmission(i2c_address);
    i2c->write(static_cast<uint8_t>(reg));
    i2c->write(data, count);
    i2c->endTransmission(true);
}

void goBILDA::Pinpoint::saveData(PinpointRegisters reg, const uint8_t *data, BulkReadData &bulk_data)
{
    switch(reg){
    case PinpointRegisters::EncoderValueX:
        _lastEncoderX = bulk_data.EncoderX = convertBytesToInt(data);
    break;
    case PinpointRegisters::EncoderValueY:
        _lastEncoderY = bulk_data.EncoderY = convertBytesToInt(data);
    break;
    case PinpointRegisters::DeviceVersion:
        _lastDeviceVersion = bulk_data.DeviceVersion = convertBytesToUint(data);
    break;
    case PinpointRegisters::DeviceStatus:
        _lastDeviceStatus = convertBytesToUint(data);
        bulk_data.DeviceStatus = PinpointStatus::GetStatus(_lastDeviceStatus);
    break;
    case PinpointRegisters::Heading:
        _lastHeading = convertBytesToFloat(data);       // Radians
        bulk_data.Position.heading = _lastHeading * RAD_TO_DEG;
    break;
    case PinpointRegisters::QuaternionW:
        _lastQuaternionW = bulk_data.quaternion.w = convertBytesToFloat(data);
    break;
    case PinpointRegisters::QuaternionX:
        _lastQuaternionX = bulk_data.quaternion.x = convertBytesToFloat(data);
    break;
    case PinpointRegisters::QuaternionY:
        _lastQuaternionY = bulk_data.quaternion.y = convertBytesToFloat(data);
    break;
    case PinpointRegisters::QuaternionZ:
        _lastQuaternionZ = bulk_data.quaternion.z = convertBytesToFloat(data);
    break;
    case PinpointRegisters::PodOffsetX:
        _lastOffsetX = bulk_data.OffsetX = convertBytesToFloat(data);
    break;
    case PinpointRegisters::PodOffsetY:
        _lastOffsetY = bulk_data.OffsetY = convertBytesToFloat(data);
    break;
    case PinpointRegisters::MmPerTick:
        _lastMmPerTick = bulk_data.MmPerTick = convertBytesToFloat(data);
    break;
    case PinpointRegisters::YawScalar:
        _lastYawScalar = bulk_data.YawScalar = convertBytesToFloat(data);
    break;
    case PinpointRegisters::PositionX:
        _lastPositionX = bulk_data.Position.x = convertBytesToFloat(data);
    break;
    case PinpointRegisters::PositionY:
        _lastPositionY = bulk_data.Position.y = convertBytesToFloat(data);
    break;
    case PinpointRegisters::VelocityX:
        _lastVelocityX = bulk_data.VelocityX = convertBytesToFloat(data);
    break;
    case PinpointRegisters::VelocityY:
        _lastVelocityY = bulk_data.VelocityY = convertBytesToFloat(data);
    break;
    case PinpointRegisters::VelocityH:
        _lastVelocityH = bulk_data.VelocityH = convertBytesToFloat(data);
    break;
    case PinpointRegisters::DeviceID:
        _lastDeviceId = bulk_data.DeviceId = convertBytesToUint(data);
    break;
    case PinpointRegisters::LoopTime:
        _lastLoopTime = bulk_data.LoopTime = convertBytesToUint(data);
    break;
    case PinpointRegisters::Pitch:
        _lastPitch = bulk_data.Pitch = convertBytesToFloat(data);
    break;
    case PinpointRegisters::Roll:
        _lastRoll = bulk_data.Roll = convertBytesToFloat(data);
    break;
    }
}

// Number of registers, from the start of bulkReadScope, that fit in a single I2C read
uint8_t goBILDA::Pinpoint::registersInBulkRead(void) const
{
    const uint8_t maxRegisters = (MAX_I2C_READ_BYTES - (hasUpdatedFirmware ? 1 : 0)) / BYTES_PER_REGISTER;
    return bulkReadScopeSize < maxRegisters ? bulkReadScopeSize : maxRegisters;
}

// Only sends the registers that fit in a single I2C read. The CRC follows the last register
// in the device's scope, so a larger scope would push the CRC past the end of the read.
void goBILDA::Pinpoint::writeBulkReadScope(void) const
{
    uint8_t data[MAX_BULK_READ_REGISTERS];
    const uint8_t count = registersInBulkRead();
    for(uint8_t i = 0; i < count; i++)
        data[i] = static_cast<uint8_t>(bulkReadScope[i]);
    writeData(Register::SET_BULK_READ, data, count);
}

int32_t goBILDA::Pinpoint::readInt(Register reg)
{
    uint8_t data[BYTES_PER_REGISTER];
    getData(reg, data, sizeof(data));
    return convertBytesToInt(data);
}

uint32_t goBILDA::Pinpoint::readUint(Register reg)
{
    uint8_t data[BYTES_PER_REGISTER];
    getData(reg, data, sizeof(data));
    return convertBytesToUint(data);
}

float goBILDA::Pinpoint::readFloat(Register reg)
{
    uint8_t data[BYTES_PER_REGISTER];
    getData(reg, data, sizeof(data));
    return convertBytesToFloat(data);
}

void goBILDA::Pinpoint::writeUint(Register reg, uint32_t value) const
{
    const uint8_t data[BYTES_PER_REGISTER] = {
        static_cast<uint8_t>(value >>  0),
        static_cast<uint8_t>(value >>  8),
        static_cast<uint8_t>(value >> 16),
        static_cast<uint8_t>(value >> 24)
    };
    writeData(reg, data, sizeof(data));
}

void goBILDA::Pinpoint::writeFloat(Register reg, float value) const
{
    uint8_t data[BYTES_PER_REGISTER];
    memcpy(data, &value, sizeof(data));
    writeData(reg, data, sizeof(data));
}

int32_t goBILDA::Pinpoint::convertBytesToInt(const uint8_t *data)
{
    return static_cast<int32_t>(convertBytesToUint(data));
}

uint32_t goBILDA::Pinpoint::convertBytesToUint(const uint8_t *data)
{
    // Cast before shifting, int is only 16 bits wide on AVR
    uint32_t returnVal = 0;
    returnVal |= static_cast<uint32_t>(data[3]) << 24;
    returnVal |= static_cast<uint32_t>(data[2]) << 16;
    returnVal |= static_cast<uint32_t>(data[1]) <<  8;
    returnVal |= static_cast<uint32_t>(data[0]) <<  0;
    return returnVal;
}

float goBILDA::Pinpoint::convertBytesToFloat(const uint8_t *data)
{
    float returnVal;
    memcpy(&returnVal, data, sizeof(returnVal));
    return returnVal;
}

bool goBILDA::Pinpoint::firmwareIsAbleToRead(Register reg) const
{
    switch(reg){
    case Register::DEVICE_ID:
    case Register::DEVICE_VERSION:
    case Register::DEVICE_STATUS:
    case Register::LOOP_TIME:
    case Register::X_ENCODER_VALUE:
    case Register::Y_ENCODER_VALUE:
    case Register::X_POSITION:
    case Register::Y_POSITION:
    case Register::H_ORIENTATION:
    case Register::X_VELOCITY:
    case Register::Y_VELOCITY:
    case Register::H_VELOCITY:
    case Register::MM_PER_TICK:
    case Register::X_POD_OFFSET:
    case Register::Y_POD_OFFSET:
    case Register::YAW_SCALAR:
        return true;

    default:
    case Register::QUATERNION_W:
    case Register::QUATERNION_X:
    case Register::QUATERNION_Y:
    case Register::QUATERNION_Z:
    case Register::PITCH:
    case Register::ROLL:
        return hasUpdatedFirmware;
    }
}
// #endregion Private Member Functions