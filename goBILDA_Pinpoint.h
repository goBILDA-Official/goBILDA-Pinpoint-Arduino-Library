#include <Wire.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__has_include)
  #if __has_include(<vector>)
    #include <vector>
    #define GOBILDA_PINPOINT_HAS_VECTOR
  #endif
#endif

namespace goBILDA{
    enum class PinpointError {
        None,
        CRC_Failed,
        I2C_Error,
    };

    enum class EncoderResolution{
        goBILDA_SWINGARM_POD,
        goBILDA_4_BAR_POD
    };

    enum class EncoderDirection{
        Forward,
        Backward
    };

    enum class PinpointRegisters : uint8_t{
        DeviceID      = 1,
        DeviceVersion = 2,
        DeviceStatus  = 3,
        LoopTime      = 5,
        EncoderValueX = 6,
        EncoderValueY = 7,
        PositionX     = 8,
        PositionY     = 9,
        Heading       = 10,
        VelocityX     = 11,
        VelocityY     = 12,
        VelocityH     = 13,
        MmPerTick     = 14,
        PodOffsetX    = 15,
        PodOffsetY    = 16,
        YawScalar     = 17,
        QuaternionW   = 19,
        QuaternionX   = 20,
        QuaternionY   = 21,
        QuaternionZ   = 22,
        Pitch         = 23,
        Roll          = 24
    };

    struct PinpointStatus{
        bool ready;             // Working normally: not starting up, not calibrating, and no faults
        bool calibrating;       // The IMU is calibrating, keep the robot still
        bool xPodDetected;
        bool yPodDetected;
        bool FAULT_ImuRunaway;
        bool FAULT_badWriteCRC; // Not reported by the Pinpoint, always false
        bool FAULT_badRead;     // The status could not be read, so every other value is false

        // Not sent by the Pinpoint. The library uses this in place of the status when it could not be read.
        static constexpr uint32_t BAD_READ = static_cast<uint32_t>(1) << 31;

        static PinpointStatus GetStatus(uint32_t device_status)
        {
            PinpointStatus status = {};
            if(device_status & BAD_READ){
                status.FAULT_badRead = true;
                return status;
            }

            const bool deviceReady  = device_status & (1 << 0);
            status.calibrating      = device_status & (1 << 1);
            status.xPodDetected     = !(device_status & (1 << 2));
            status.yPodDetected     = !(device_status & (1 << 3));
            status.FAULT_ImuRunaway = device_status & (1 << 4);
            status.ready = deviceReady && !status.calibrating && status.xPodDetected && status.yPodDetected && !status.FAULT_ImuRunaway;

            return status;
        }
    };

    struct Quaternion{
        float w;
        float x;
        float y;
        float z;
    };

    struct Pose2D{
        float x;        // Millimeters
        float y;        // Millimeters
        float heading;  // Degrees
    };

    struct BulkReadData{
        PinpointError Error = PinpointError::None;
        uint32_t DeviceId = 0;
        uint32_t DeviceVersion = 0;
        uint32_t LoopTime = 0;
        int32_t EncoderX  = 0;
        int32_t EncoderY  = 0;
        float YawScalar   = 0.0;
        float VelocityX   = 0.0;
        float VelocityY   = 0.0;
        float VelocityH   = 0.0;
        float OffsetX     = 0.0;
        float OffsetY     = 0.0;
        float Pitch       = 0.0;
        float Roll        = 0.0;
        float MmPerTick   = 0.0;
        Pose2D Position   = {0};
        Quaternion quaternion = {0};
        PinpointStatus DeviceStatus = {0};
    };

    class Pinpoint{
        public:
        void begin(TwoWire &wire = Wire);

        /// @brief Returns the error from the most recent function that read from the Pinpoint.
        /// @note Functions that read several values, like getPosition(), report the first error. Values that failed to read are 0.
        PinpointError getLastError() const;


        PinpointStatus getDeviceStatus(bool useBulkReadValue = false);
        uint32_t getDeviceID(bool useBulkReadValue = false);
        uint32_t getDeviceVersion(bool useBulkReadValue = false);
        uint32_t getLoopTime(bool useBulkReadValue = false);

        int32_t getEncoderX(bool useBulkReadValue = false);
        int32_t getEncoderY(bool useBulkReadValue = false);
        
        float getYawScalar(bool useBulkReadValue = false);
        float getFrequency(bool useBulkReadValue = false);
        float getPositionXInMM(bool useBulkReadValue = false);
        float getPositionYInMM(bool useBulkReadValue = false);
        float getNormalizedHeading(bool useBulkReadValue = false); // AngleUnit
        float getUnNormalizedHeading(bool useBulkReadValue = false);     // UnnormalizedAngleUnit unnormalizedAngleUnit
        float getVelocityX(bool useBulkReadValue = false);
        float getVelocityY(bool useBulkReadValue = false);
        float getVelocityHeading(bool useBulkReadValue = false);
        float getMmPerTick(bool useBulkReadValue = false);
        float getOffsetX(bool useBulkReadValue = false);
        float getOffsetY(bool useBulkReadValue = false);
        float getPitch(bool useBulkReadValue = false);
        float getRoll(bool useBulkReadValue = false);

        float getQuaternionW(bool useBulkReadValue = false);
        float getQuaternionX(bool useBulkReadValue = false);
        float getQuaternionY(bool useBulkReadValue = false);
        float getQuaternionZ(bool useBulkReadValue = false);

        goBILDA::Pose2D getPosition(bool useBulkReadValue = false);
        goBILDA::Quaternion getQuaternion(bool useBulkReadValue = false);

        BulkReadData bulkRead(void);
        void resetBulkRead(void);

        /// @brief Selects which registers bulkRead() returns. Duplicates are ignored.
        /// @param registers Pointer to an array of registers.
        /// @param count Number of registers in the array.
        /// @note Does nothing if the device firmware is older than version 3.
        void setBulkReadScope(const PinpointRegisters *registers, size_t count);

        /// @brief Overload for arrays and brace lists, e.g. setBulkReadScope({PinpointRegisters::PositionX, PinpointRegisters::PositionY});
        template<size_t N>
        void setBulkReadScope(const PinpointRegisters (&registers)[N])
        {
            setBulkReadScope(registers, N);
        }
        
    #ifdef GOBILDA_PINPOINT_HAS_VECTOR
        /// @brief Overload for std::vector, only on boards whose toolchain provides it.
        void setBulkReadScope(const std::vector<PinpointRegisters> &registers)
        {
            setBulkReadScope(registers.data(), registers.size());
        }
    #endif

        void recalibrateIMU(void) const;
        void resetPositionAndIMU(void) const;
        void setOffsets(float x, float y);
        void setEncoderDirections(EncoderDirection xForward, EncoderDirection yForward);
        void setEncoderResolution(EncoderResolution resolution);
        void setEncoderResolution(float ticks_per_mm);
        void setYawScalar(float yawScalar);
        /// @brief Sets the current position, in millimeters and degrees like getPosition().
        /// @note setHeading() uses radians.
        void setPosition(Pose2D pos);
        void setPosX(float positionInMM);
        void setPosY(float positionInMM);
        void setHeading(float angleInRadians);


    private:
        static constexpr uint8_t PINPOINT_DEVICE_ID = 2;
        static constexpr uint8_t i2c_address = 0x31;

        bool hasUpdatedFirmware = false;
        TwoWire *i2c = &Wire;

        enum class Register : uint8_t {
            DEVICE_ID       = 1,
            DEVICE_VERSION  = 2,
            DEVICE_STATUS   = 3,
            DEVICE_CONTROL  = 4,
            LOOP_TIME       = 5,
            X_ENCODER_VALUE = 6,
            Y_ENCODER_VALUE = 7,
            X_POSITION      = 8,
            Y_POSITION      = 9,
            H_ORIENTATION   = 10,
            X_VELOCITY      = 11,
            Y_VELOCITY      = 12,
            H_VELOCITY      = 13,
            MM_PER_TICK     = 14,
            X_POD_OFFSET    = 15,
            Y_POD_OFFSET    = 16,
            YAW_SCALAR      = 17,
            BULK_READ       = 18,
            QUATERNION_W    = 19,
            QUATERNION_X    = 20,
            QUATERNION_Y    = 21,
            QUATERNION_Z    = 22,
            PITCH           = 23,
            ROLL            = 24,
            SET_BULK_READ   = 25
        };

        static constexpr uint8_t BYTES_PER_REGISTER = 4;
        static constexpr uint8_t MAX_BULK_READ_REGISTERS = 22;  // Number of entries in PinpointRegisters
        static constexpr uint8_t DEFAULT_BULK_READ_REGISTERS = 10;

        uint8_t bulkReadScopeSize = DEFAULT_BULK_READ_REGISTERS;
        PinpointRegisters bulkReadScope[MAX_BULK_READ_REGISTERS] = {
            PinpointRegisters::DeviceStatus ,
            PinpointRegisters::LoopTime     ,
            PinpointRegisters::EncoderValueX,
            PinpointRegisters::EncoderValueY,
            PinpointRegisters::PositionX    ,
            PinpointRegisters::PositionY    ,
            PinpointRegisters::Heading      ,
            PinpointRegisters::VelocityX    ,
            PinpointRegisters::VelocityY    ,
            PinpointRegisters::VelocityH
        };

        PinpointError _lastError = PinpointError::None;
        uint32_t _lastDeviceId   = 0;
        uint32_t _lastDeviceStatus = 0;
        uint32_t _lastDeviceVersion = 0;
        uint32_t _lastLoopTime = 0;
        int32_t _lastEncoderX  = 0;
        int32_t _lastEncoderY  = 0;
        float _lastYawScalar   = 0.0;
        float _lastPositionX   = 0.0;
        float _lastPositionY   = 0.0;
        float _lastHeading     = 0.0;
        float _lastVelocityX   = 0.0;
        float _lastVelocityY   = 0.0;
        float _lastVelocityH   = 0.0;
        float _lastOffsetX     = 0.0;
        float _lastOffsetY     = 0.0;
        float _lastPitch       = 0.0;
        float _lastRoll        = 0.0;
        float _lastMmPerTick   = 0.0;
        float _lastQuaternionW = 0.0;
        float _lastQuaternionX = 0.0;
        float _lastQuaternionY = 0.0;
        float _lastQuaternionZ = 0.0;

        void getData(Register reg, uint8_t *data, uint8_t count);
        void writeData(Register reg, const uint8_t *data, uint8_t count) const;
        void saveData(PinpointRegisters reg, const uint8_t *data, BulkReadData &bulk_data);

        uint8_t registersInBulkRead(void) const;
        void writeBulkReadScope(void) const;

        int32_t readInt(Register reg);
        uint32_t readUint(Register reg);
        float readFloat(Register reg);
        void writeUint(Register reg, uint32_t value) const;
        void writeFloat(Register reg, float value) const;

        static int32_t convertBytesToInt(const uint8_t *data);
        static uint32_t convertBytesToUint(const uint8_t *data);
        static float convertBytesToFloat(const uint8_t *data);

        bool firmwareIsAbleToRead(Register reg) const;
  };
}