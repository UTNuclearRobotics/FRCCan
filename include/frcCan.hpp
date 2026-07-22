/*//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
 * This library defines the FRC CAN protocol as specified by WPILib (https://docs.wpilib.org/en/stable/docs/software/can-devices/can-addressing.html)
 * for use with the FlexCan_T4.h library for CAN control on the Teensy 4.1 board. The following structures are defined:
 *      enum class DeviceType           (for use in MsgID)
 *      enum class Manufacturer         (for use in MsgID)
 *      MAX_CLASSES                     (defines max number of API classes)
 *      MAX_INDEXES                     (defines max number of API indexes)
 *      void (Handler*)(MsgID id, CAN_message_t& msg, const void* context)
 *      struct MsgID
 *      struct Frame
 *      enum class BroadcastMsg         (options for broadcast msg signals)
 *      enum class HandlerType          (whether the handler function decodes or encodes)
 *      inline constexpr uint32_t UNIVERSAL_HEARTBEAT_ID
 *      
 *      void msgIDPrint(MsgID id);
 *      void payloadPrint(uint8_t* payload, size_t len);
 *      MsgID decodeMsgID(uint32_t id);
 *      uint32_t encodeMsgID(MsgID frameID);
 *      uint64_t unloadMsg(const CAN_message_t &msg);
 *      void loadMsg(uint64_t payload, CAN_message_t &msg);
 * 
 *      static void msgIDDecode(const CAN_message_t &msg);
 *      static void msgIDEncode(const CAN_message_t &msg);
 *      struct APIEntry                 (structure of a device protocol spec)
 *      struct DeviceProtocol           (def of device protocol)
 * 
 *      CanManager(FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16>& canBus) : _can(canBus), tables{} {}
 *      ~CanManager() = default;
 *      void registerDeviceProtocol(const DeviceProtocol& prot);
 *      void registerBundle(const DeviceProtocol* protocols, size_t count);
 *      const APIEntry* apiLookup(MsgID id);
 *      bool receive(MsgID id, CAN_message_t &msg);
 *      void canSniff(const CAN_message_t &msg);
 *      bool send(MsgID id, const void* context);
 *      bool broadcastMsg(BroadcastMsg signal);
 *      bool universalHeartbeat(bool enabled);
 * 
 * Can eventually template this library for use with other CAN libraries for other devices.
 * Each device on the CAN bus needs to have a DeviceProtocol ready to add to the CAN manager
 * 
 *//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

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

    /* WPILib/FRC 29-bit CAN ID structure that prefixes all 8-byte data frames.
    * Meant to be an abstracted structure of the signal received below
    */
    /*  typedef struct [[gnu::packed]] FrcMsgID{
            uint32_t deviceType : 5; // [28-24]  motor controller, sensor, etc.
            uint32_t manufacturer : 8; // [23-16] ThriftyBot, REV, CTRE, etc.
            uint32_t apiClass : 6; // [15-10] manufacturer-defined api classes
            uint32_t apiIndex : 4; // [9-6] manufacturer-defined api indexes within classes
            uint32_t deviceID : 6; // [5-0] identity of the device that has been saved to the device and is used to call on specific device on CANbus(ex: CAN ID 6)
        } FrcMsgID_t; */

    struct MsgID {
        DeviceType deviceType;    // 0-31
        Manufacturer manufacturer;  // 0-255
        uint8_t apiClass;      // 0-63
        uint8_t apiIndex;      // 0-15
        uint8_t deviceID;      // 0-63
    };
    static constexpr uint8_t MAX_CLASSES = 64;
    static constexpr uint8_t MAX_INDEXES = 16;
    using Handler = void (*)(MsgID id, CAN_message_t& msg, const void* context); // function type that executes object updates or encodes data
    /*
    * Broadcast message types:
    * messages sent to all nodes by setting the device type and manufacturer fields to 0. Payload size is also 0
    */
    enum class BroadcastMsg : uint8_t{
        disable = 0,        //  Instantly commands all devices on the bus to transition into a safe, non-functional, or un-powered output state.
        systemHalt = 1,     // Pauses execution or stops all motor movements globally, typically freezing operations immediately without fully cutting device power.
        systemReset = 2,    // Forces a full software or hardware reboot on every connected node simultaneously.
        deviceAssign = 3,   // Dynamically assigns unique node IDs or configurations to newly discovered devices during network setup.
        deviceQuery = 4,    // Polls the bus to ask all connected devices to report their current status, presence, or ID tracking.
        heartbeat = 5,      // A regular, timed signal sent to keep devices alive; if missed, nodes automatically enter a safe disabled state.
        sync = 6,           // Synchronizes internal clocks, sensors, or scheduled operations across multiple devices to ensure they execute simultaneously.
        update = 7,         // Signals nodes to apply a new configuration or prepare to receive a data packet update.
        firmwareVersion = 8, // Commands every device to broadcast its current firmware version back to the master controller.
        enumerate = 10,     // Initiates a discovery scan where all nodes on the bus must announce themselves to map out the network topology.
        systemResume = 11   // Re-enables operations and un-freezes devices that were previously paused by a systemHalt command.
    };
    enum class HandlerType : bool{
        RX,
        TX
    };
    

    /* Universal CAN heartbeat that any device on bus can listen/react to, sent every 20ms, 8B packet
    * The heartbeat has a full CAN ID of 0x01011840 (which is the NI Manufacturer ID, RobotController type, Device ID 0 and API ID 0x061
    * The heartbeat encodes the robot state and mode into the signal below
    struct [[gnu::packed]] RobotState {
    uint64_t matchTimeSeconds : 8; [63-56]
    uint64_t matchNumber : 10; [55-46]
    uint64_t replayNumber : 6; [45-40]
    uint64_t redAlliance : 1; [39]
    uint64_t enabled : 1; [38]
    uint64_t autonomous : 1; [37]
    uint64_t testMode : 1; [36]             The only two bits that matter are testMode and systemWatchdog. 3rd party main controller can only send
    uint64_t systemWatchdog : 1; [35]       commands to SparkFlex when testMode enabled. Other bits don't affect motor behavior.
    uint64_t tournamentType : 3; [34-32]
    uint64_t timeOfDay_yr : 6; [31-26]
    uint64_t timeOfDay_month : 4; [25-22]
    uint64_t timeOfDay_day : 5; [21-17]
    uint64_t timeOfDay_sec : 6; [16-11]
    uint64_t timeOfDay_min : 6; [10-5]
    uint64_t timeOfDay_hr : 5; [4-0]
    };  */
    inline constexpr uint32_t UNIVERSAL_HEARTBEAT_ID = 0x01011840;

    void msgIDPrint(MsgID id);
    void payloadPrint(const uint8_t* payload, uint8_t len);

    
    MsgID decodeMsgID(uint32_t id);
    uint32_t encodeMsgID(MsgID frameID);

    uint64_t unloadMsg(const CAN_message_t &msg);
    void loadMsg(uint64_t payload, CAN_message_t &msg);


    /* User-facing Protocol decoders and lists*/
    struct APIEntry {
        uint8_t apiClass; // 0-63
        uint8_t apiIndex; // 0-15
        HandlerType direction;
        Handler fn = nullptr;
    };
    struct DeviceProtocol {
        DeviceType deviceType; // 0-63
        Manufacturer manufacturer; // 0-15
        const APIEntry* list;
        size_t count;
    };
    
    /* Implementation-facing */
    struct DispatchTable {
        DeviceType deviceType; // 0-15
        Manufacturer manufacturer; // 0-20
        const APIEntry* table[MAX_CLASSES][MAX_INDEXES]{}; // POINTERS TO ORIGINAL APIENTRIES ARE STORED. DEVICEPROTOCOL MUST HAVE LONGER LIFE THAN CANMANAGER

        void add(const APIEntry& item) {
            ASSERT(item.apiClass < MAX_CLASSES);
            ASSERT(item.apiIndex < MAX_INDEXES);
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
            ASSERT(apiClass < MAX_CLASSES);
            ASSERT(apiIndex < MAX_INDEXES);
            return table[apiClass][apiIndex];
        }

    };
    
    class CanManager {
        private:
            FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16>& _can;
            std::vector<DispatchTable> tables;
            const APIEntry* apiLookup(MsgID id);

        public:
            CanManager(FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16>& canBus) : _can(canBus), tables{} {}
            ~CanManager() = default;
            /* Take in a list of lists*/
            void registerDeviceProtocol(const DeviceProtocol& prot);
            void registerBundle(const DeviceProtocol* protocols, size_t count);

            bool receive(MsgID id, CAN_message_t &msg);
            
            void canSniff(const CAN_message_t &msg);

            bool send(MsgID id, const void* context);
            bool broadcastMsg(BroadcastMsg signal);
            bool universalHeartbeat(bool enabled);

            
    };
}
#endif