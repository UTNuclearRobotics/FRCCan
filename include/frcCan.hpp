/**
 * @file frcCan.hpp
 * @brief FRC CAN protocol utilities and dispatcher.
 *
 * Implements the WPILib 29-bit CAN identifier format for use with
 * FlexCAN_T4 on Teensy 4.x hardware.
 *
 * The library provides:
 *  - CAN identifier encoding/decoding
 *  - Payload packing/unpacking helpers
 *  - Device protocol registration
 *  - Automatic message dispatch
 *  - Broadcast and universal heartbeat support
 *
 * The protocol implementation follows the WPILib CAN specification.
 */
#ifndef canBus_HPP
#define canBus_HPP
#include <vector>
#include <cstring>
#include <Arduino.h>
#include <FlexCAN_T4.h>
#if DEBUG
  #define ASSERT(expr) \
    if (!(expr)) { \
      Serial.printf("\n[ASSERT FAILED] (%s:%d): %s\n", __FILE__, __LINE__, #expr); \
      while (1) { \
        /* Blink an LED or just hang here safely */ \
      } \
    }
#else
  #define ASSERT(expr)
#endif

namespace FRCCan {
    /**
     * @brief Constants
     */
    static constexpr uint8_t kMaxApiClasses = 64;
    static constexpr uint8_t kMaxApiIndexes = 16;
    inline constexpr uint32_t UNIVERSAL_HEARTBEAT_ID = 0x01011840;
    /**
    * @brief Device types available for FRCCan
    */
    enum class DeviceType : uint8_t{
        BROADCAST=0,
        ROBOT_CONTROLLER,
        MOTOR_CONTROLLER,
        RELAY_CONTROLLER,
        GYRO_SENSOR,
        ACCELEROMETER,
        DISTANCE_SENSOR,
        ENCODER,
        POWER_DISTRIBUTION_MODULE,
        PNEUMATICS_CONTROLLER,
        MISCELLANEOUS,
        IO_BREAKOUT,
        SERVO_CONTROLLER,
        COLOR_SENSOR,
        RESERVED,
        FIRMWARE_UPDATE
    };
    /**
    * @brief Manufacturers available for FRCCan
    */
    enum class Manufacturer : uint8_t{
        BROADCAST=0,
        NI,
        LUMINARY_MICRO,
        DEKA,
        CTRE,
        REV_ROBOTICS,
        GRAPPLE,
        MINDSENSORS,
        TEAM_USE,
        KAUAI_LABS,
        COPPERFORGE,
        PLAYING_WITH_FUSION,
        STUDICA,
        THE_THRIFTY_BOT,
        REDUX_ROBOTICS,
        ANDYMARK,
        VIVID_HOSTING,
        VERTOS_ROBOTICS,
        SWYFT_ROBOTICS,
        LUMYN_LABS,
        BRUSHLAND_LABS
    };
    
    /**
    * @brief Possible broadcast message signals
    */
    enum class BroadcastMsg : uint8_t{
        disable = 0,        ///< Disable outputs.
        systemHalt = 1,
        systemReset = 2,    ///< Reset all devices.
        deviceAssign = 3,
        deviceQuery = 4,
        heartbeat = 5,      ///< Deprecated heartbeat.
        sync = 6,
        update = 7,
        firmwareVersion = 8,
        enumerate = 10,
        systemResume = 11
    };
    enum class MsgHandlerType : bool{
        RX,
        TX
    };
    /**
     * @brief Decoded representation of an FRC 29-bit CAN identifier.
     */
    struct MsgID {
        DeviceType deviceType;
        Manufacturer manufacturer;
        uint8_t apiClass;
        uint8_t apiIndex;
        uint8_t deviceID;
    };

    /**
     * @brief Function type that executes object updates or encodes data into CAN_message_t payloads.
     * @param id        decoded MsgID struct of the outgoing or incoming message
     * @param msg       address of the original received CAN message
     * @param context   struct of user-defined type. Should correspond to info that device needed to construct payload
     */
    using MsgHandler = void (*)(MsgID id, CAN_message_t& msg, const void* context);

    /// Pack a CAN payload into a 64-bit integer.
    template <typename T>
    static T unpack(const uint8_t* b, int offset = 0);
    /// Unpack a 64-bit integer into a CAN payload.
    template <typename T>
    uint8_t* pack(T payload, int offset = 0);
    
    MsgID decodeMsgID(uint32_t id);
    uint32_t encodeMsgID(MsgID frameID);

    /**
     * @brief Printing functions
     */
    /// Print a decoded CAN identifier.
    void msgIDPrint(MsgID id);
    /// Print a raw payload.
    void payloadPrint(const uint8_t* payload, uint8_t len);
    
    /**
     * User-facing protocol input structure
     * User must input a DeviceProtocol to the CanManager - a list of functions that will be executed upon a given apiClass and apiIndex
     */
    /// @brief One single message handler
    struct APIEntry {
        uint8_t apiClass;
        uint8_t apiIndex;
        MsgHandlerType direction;
        MsgHandler fn = nullptr;
    };
    /// @brief Collection of handlers implemented by one device type
    struct DeviceProtocol {
        DeviceType deviceType;
        Manufacturer manufacturer;
        const APIEntry* list;
        size_t count;
    };

    // -----------------------------------------------------------------------------
    // Internal implementation
    // -----------------------------------------------------------------------------
    /**
     * @brief Internal lookup table. User can ignore
     * APIEntry objects referenced by a DispatchTable must outlive the CanManager that registers them.
     */
    struct DispatchTable {
        DeviceType deviceType;
        Manufacturer manufacturer;
        const APIEntry* table[kMaxApiClasses][kMaxApiIndexes]{};

        void add(const APIEntry& item) {
            ASSERT(item.apiClass < kMaxApiClasses);
            ASSERT(item.apiIndex < kMaxApiIndexes);
            table[item.apiClass][item.apiIndex] = &item;
        }

        void initialize(const DeviceProtocol& prot) {
            memset(table, 0, sizeof(table));
            deviceType = prot.deviceType;
            manufacturer = prot.manufacturer;
            for (size_t i = 0; i < prot.count; ++i)
                add(prot.list[i]);
        }

        const APIEntry* lookup(uint8_t apiClass, uint8_t apiIndex) const {
            ASSERT(apiClass < kMaxApiClasses);
            ASSERT(apiIndex < kMaxApiIndexes);
            return table[apiClass][apiIndex];
        }

    };

    /**
     * @class CanManager
     * @brief A class that holds access to the canbus and a table of device protocols to send and receive messages
     * This class provides methods to abstract away the decoding and encoding of messages according to FRC CAN WPIlib specs
     * 
     **/
    class CanManager {
        private:
            FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16>& _can;
            std::vector<DispatchTable> tables;
            const APIEntry* apiLookup(MsgID id);

        public:
            explicit CanManager(FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16>& canBus) : _can(canBus) {}
            ~CanManager() = default;

            /**
             * @brief Add a device protocol to the can manager so it knows how to handle messages from said device
             * @param prot Collection of handlers implemented by one device type. Should have longer lifespan than CANManager
             */
            void registerDeviceProtocol(const DeviceProtocol& prot);

            /**
             * @brief Add multiple device protocols to the can managers at once
             * @param protocols List of addresses of DeviceProtocols. Should have longer lifespan than CANManager
             * @param count     Should be the size of the list of DeviceProtocol addresses
             */
            void registerBundle(const DeviceProtocol* protocols, size_t count);

            /**
             * @brief Upon message reception, executes relevant API function from device protocols to decode
             * @param id      Arbitration ID of CAN message to easily pick API function
             * @param msg     Address of the CAN message
             */
            bool receive(MsgID id, CAN_message_t &msg);
            
            /**
             * @brief Callback function executed when messages have been received in Teensy mailbox. Use when setting up FlexCan object
             */
            void canSniff(const CAN_message_t &msg);

            /**
             * @brief Constructs message payload and writes to CAN bus
             * @param id      Uses ID to look up API function that will construct the proper payload
             * @param context User-defined struct of inputs that will be encoded into payload
             */
            bool send(MsgID id, const void* context);

            /**
             * @brief Constructs FRC-defined broadcast messages received by all devices on CANbus. Some signals are deprecated on certain devices
             * Don't rely on broadcastMsgs to send signals such as heartbeat
             * @param id      Uses ID to look up API function that will construct the proper payload
             * @param context User-defined struct of inputs that will be encoded into payload
             */
            bool broadcastMsg(BroadcastMsg signal);

            /**
             * @brief Heartbeat timing logic that acts as NI RoboRIO robot controller sending to FRC CAN-universe devices.
             * @param enabled
             */
            bool universalHeartbeat(bool enabled);

    };
}
#endif