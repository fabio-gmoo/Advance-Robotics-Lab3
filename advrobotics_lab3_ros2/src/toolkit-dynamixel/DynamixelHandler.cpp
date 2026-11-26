#include "DynamixelHandler.h"

#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

namespace
{
constexpr int MAX_COMMUNICATION_ATTEMPTS = 3;
constexpr int RETRY_DELAY_MS = 10;
constexpr int TORQUE_ENABLE_DELAY_MS = 50;

//constexpr uint16_t ADDR_XL320_PRESENT_VOLTAGE     = 45;
//constexpr uint16_t ADDR_XL320_PRESENT_TEMPERATURE = 46;
constexpr uint16_t ADDR_XL320_HARDWARE_ERROR      = 50;
constexpr uint16_t ADDR_XL320_TORQUE_LIMIT        = 35;

/*
 * Set this to true to read the Goal Position register after every write.
 *
 * true:
 *   More robust, but doubles the number of transactions.
 *
 * false:
 *   Faster, and write2ByteTxRx() still checks the servo status packet.
 */
constexpr bool VERIFY_GOAL_POSITION = true;
}

// -----------------------------------------------------------------------------
// Constructor / destructor
// -----------------------------------------------------------------------------

DynamixelHandler::DynamixelHandler()
    : m_sDeviceName(""),
      m_fProtocolVersion(0.0F),
      m_i32BaudRate(0),
      m_pPacketHandler(nullptr),
      m_pPortHandler(nullptr),
      m_bIsDeviceNameSet(false),
      m_bIsProtocolVersionSet(false),
      m_bIsPortOpened(false),
      m_bIsBaudRateSet(false),
      m_ui8DxlError(0),
      m_i32DxlCommunicationResult(COMM_TX_FAIL)
{
}

DynamixelHandler::~DynamixelHandler()
{
    if (m_pPortHandler != nullptr && m_bIsPortOpened)
    {
        m_pPortHandler->closePort();
        m_bIsPortOpened = false;
    }

    /*
     * PacketHandler and PortHandler ownership depends on the Dynamixel SDK
     * version and factory implementation.
     *
     * Do not delete them here unless your SDK documentation explicitly says
     * that the caller owns the returned objects.
     */
}

bool DynamixelHandler::diagnoseMotor(uint8_t id)
{
    if (m_pPacketHandler == nullptr ||
        m_pPortHandler == nullptr ||
        !m_bIsPortOpened)
    {
        std::cerr << "[ERROR] Communication interface is not ready.\n";
        return false;
    }

    uint8_t dxlError = 0;
    uint8_t hardwareError = 0;
    uint8_t voltageRaw = 0;
    uint8_t temperature = 0;
    uint16_t torqueLimit = 0;

    auto readByte = [&](uint16_t address, uint8_t& value) -> bool
    {
        dxlError = 0;

        const int result = m_pPacketHandler->read1ByteTxRx(
            m_pPortHandler,
            id,
            address,
            &value,
            &dxlError);

        if (result != COMM_SUCCESS)
        {
            std::cerr
                << "[ERROR] Motor " << static_cast<int>(id)
                << ", address " << address << ": "
                << m_pPacketHandler->getTxRxResult(result)
                << '\n';

            return false;
        }

        /*
         * The alert bit may still be present while reading the register
         * that explains the alarm. Do not abort solely because dxlError
         * is nonzero.
         */
        return true;
    };

    auto readWord = [&](uint16_t address, uint16_t& value) -> bool
    {
        dxlError = 0;

        const int result = m_pPacketHandler->read2ByteTxRx(
            m_pPortHandler,
            id,
            address,
            &value,
            &dxlError);

        if (result != COMM_SUCCESS)
        {
            std::cerr
                << "[ERROR] Motor " << static_cast<int>(id)
                << ", address " << address << ": "
                << m_pPacketHandler->getTxRxResult(result)
                << '\n';

            return false;
        }

        return true;
    };

    bool success = true;

    success &= readByte(
        ADDR_XL320_HARDWARE_ERROR,
        hardwareError);

    success &= readByte(
        ADDR_XL320_PRESENT_VOLTAGE,
        voltageRaw);

    success &= readByte(
        ADDR_XL320_PRESENT_TEMPERATURE,
        temperature);

    success &= readWord(
        ADDR_XL320_TORQUE_LIMIT,
        torqueLimit);

    std::cerr
        << "[DIAGNOSTIC] Motor ID "
        << static_cast<int>(id)
        << "\n  Hardware error: 0x"
        << std::hex << static_cast<int>(hardwareError)
        << std::dec
        << "\n  Voltage: "
        << static_cast<double>(voltageRaw) * 0.1
	<< "\n  Temperature: "
        << static_cast<int>(temperature)
        << " deg C"
        << "\n  Torque limit: "
        << torqueLimit
        << "/1023"
        << '\n';

    /*
     * XL-320 error interpretation:
     *
     * Check the exact bit values on your firmware using Dynamixel Wizard.
     * Common XL-320 conditions are voltage, temperature and overload.
     */
    if (hardwareError != 0)
    {
        std::cerr
            << "[ERROR] Motor "
            << static_cast<int>(id)
            << " has an active hardware alarm."
            << '\n';
    }

    if (torqueLimit == 0)
    {
        std::cerr
            << "[ERROR] Motor "
            << static_cast<int>(id)
            << " has Torque Limit = 0. "
            << "It cannot produce motion."
            << '\n';
    }

    return success && hardwareError == 0;
}

// -----------------------------------------------------------------------------
// Port configuration
// -----------------------------------------------------------------------------

bool DynamixelHandler::openPort()
{
    if (m_pPortHandler == nullptr)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::openPort) "
            << "PortHandler is null."
            << std::endl;

        m_bIsPortOpened = false;
        return false;
    }

    if (!m_bIsDeviceNameSet)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::openPort) "
            << "The device name is not set."
            << std::endl;

        m_bIsPortOpened = false;
        return false;
    }

    if (m_bIsPortOpened)
    {
        std::cout
            << "[WARNING] (DynamixelHandler::openPort) "
            << "The port is already open."
            << std::endl;

        return true;
    }

    if (!m_pPortHandler->openPort())
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::openPort) "
            << "Failed to open port " << m_sDeviceName << "."
            << std::endl;

        m_bIsPortOpened = false;
        return false;
    }

    m_bIsPortOpened = true;

    std::cout
        << "[INFO] (DynamixelHandler::openPort) "
        << "Port " << m_sDeviceName << " opened successfully."
        << std::endl;

    return true;
}

void DynamixelHandler::closePort()
{
    if (m_pPortHandler == nullptr)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::closePort) "
            << "PortHandler is null."
            << std::endl;

        m_bIsPortOpened = false;
        return;
    }

    if (!m_bIsPortOpened)
    {
        std::cout
            << "[WARNING] (DynamixelHandler::closePort) "
            << "The port is already closed."
            << std::endl;

        return;
    }

    m_pPortHandler->closePort();
    m_bIsPortOpened = false;

    std::cout
        << "[INFO] (DynamixelHandler::closePort) "
        << "Port closed successfully."
        << std::endl;
}

bool DynamixelHandler::setBaudRate(int i32BaudRate)
{
    if (m_pPortHandler == nullptr)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setBaudRate) "
            << "PortHandler is null."
            << std::endl;

        m_bIsBaudRateSet = false;
        return false;
    }

    if (!m_bIsPortOpened)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setBaudRate) "
            << "The port must be opened before setting the baud rate."
            << std::endl;

        m_bIsBaudRateSet = false;
        return false;
    }

    if (i32BaudRate <= 0)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setBaudRate) "
            << "Invalid baud rate: " << i32BaudRate << "."
            << std::endl;

        m_bIsBaudRateSet = false;
        return false;
    }

    m_i32BaudRate = i32BaudRate;
    m_bIsBaudRateSet = m_pPortHandler->setBaudRate(m_i32BaudRate);

    if (m_bIsBaudRateSet)
    {
        std::cout
            << "[INFO] (DynamixelHandler::setBaudRate) "
            << "Baud rate set to " << m_i32BaudRate << "."
            << std::endl;
    }
    else
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setBaudRate) "
            << "Failed to set baud rate to " << m_i32BaudRate << "."
            << std::endl;
    }

    return m_bIsBaudRateSet;
}

void DynamixelHandler::setDeviceName(std::string sDeviceName)
{
    if (m_bIsPortOpened)
    {
        closePort();
    }

    m_sDeviceName = std::move(sDeviceName);
    m_bIsDeviceNameSet = !m_sDeviceName.empty();

    if (!m_bIsDeviceNameSet)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setDeviceName) "
            << "The device name cannot be empty."
            << std::endl;

        m_pPortHandler = nullptr;
        return;
    }

    /*
     * Do not manually delete the old handler unless ownership is clearly
     * documented for your Dynamixel SDK version.
     */
    m_pPortHandler =
        dynamixel::PortHandler::getPortHandler(m_sDeviceName.c_str());

    if (m_pPortHandler == nullptr)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setDeviceName) "
            << "Failed to create PortHandler for "
            << m_sDeviceName << "."
            << std::endl;

        m_bIsDeviceNameSet = false;
    }
}

void DynamixelHandler::setProtocolVersion(float fProtocolVersion)
{
    if (fProtocolVersion <= 0.0F)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setProtocolVersion) "
            << "Invalid protocol version: "
            << fProtocolVersion << "."
            << std::endl;

        m_bIsProtocolVersionSet = false;
        m_pPacketHandler = nullptr;
        return;
    }

    m_fProtocolVersion = fProtocolVersion;

    /*
     * Do not manually delete the old handler unless ownership is clearly
     * documented for your Dynamixel SDK version.
     */
    m_pPacketHandler =
        dynamixel::PacketHandler::getPacketHandler(m_fProtocolVersion);

    m_bIsProtocolVersionSet = (m_pPacketHandler != nullptr);

    if (!m_bIsProtocolVersionSet)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::setProtocolVersion) "
            << "Failed to create PacketHandler for protocol "
            << m_fProtocolVersion << "."
            << std::endl;
    }
}

// -----------------------------------------------------------------------------
// Position reading
// -----------------------------------------------------------------------------

bool DynamixelHandler::readCurrentJointPosition(
    std::vector<uint16_t>& vCurrentJointPosition)
{
    if (m_pPacketHandler == nullptr ||
        m_pPortHandler == nullptr ||
        !m_bIsPortOpened)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::readCurrentJointPosition) "
            << "Communication interface is not ready."
            << std::endl;

        return false;
    }

    vCurrentJointPosition.clear();
    vCurrentJointPosition.reserve(NB_JOINTS);

    bool allReadsSuccessful = true;

    for (unsigned int joint = 0; joint < NB_JOINTS; ++joint)
    {
        const uint8_t id = static_cast<uint8_t>(joint + 1);

        uint16_t presentPosition = 0;
        uint8_t dxlError = 0;

        const int communicationResult =
            m_pPacketHandler->read2ByteTxRx(
                m_pPortHandler,
                id,
                ADDR_XL320_PRESENT_POSITION,
                &presentPosition,
                &dxlError);

        if (communicationResult != COMM_SUCCESS)
        {
            std::cerr
                << "[ERROR] Failed to read position from motor ID "
                << static_cast<int>(id)
                << ": "
                << m_pPacketHandler->getTxRxResult(communicationResult)
                << std::endl;

            allReadsSuccessful = false;
            vCurrentJointPosition.push_back(0);
            continue;
        }

        if (dxlError != 0)
        {
            std::cerr
                << "[ERROR] Motor ID "
                << static_cast<int>(id)
                << " returned an error while reading position: "
                << m_pPacketHandler->getRxPacketError(dxlError)
                << std::endl;
		
		diagnoseMotor(id);
		
            allReadsSuccessful = false;
            vCurrentJointPosition.push_back(0);
            continue;
        }

        vCurrentJointPosition.push_back(presentPosition);
    }

    return allReadsSuccessful;
}

// -----------------------------------------------------------------------------
// Load reading
// -----------------------------------------------------------------------------

bool DynamixelHandler::readCurrentJointTorque(
    std::vector<uint16_t>& vCurrentJointTorque)
{
    if (m_pPacketHandler == nullptr ||
        m_pPortHandler == nullptr ||
        !m_bIsPortOpened)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::readCurrentJointTorque) "
            << "Communication interface is not ready."
            << std::endl;

        return false;
    }

    vCurrentJointTorque.clear();
    vCurrentJointTorque.reserve(NB_JOINTS);

    bool allReadsSuccessful = true;

    for (unsigned int joint = 0; joint < NB_JOINTS; ++joint)
    {
        const uint8_t id = static_cast<uint8_t>(joint + 1);

        uint16_t presentLoad = 0;
        uint8_t dxlError = 0;

        const int communicationResult =
            m_pPacketHandler->read2ByteTxRx(
                m_pPortHandler,
                id,
                ADDR_XL320_PRESENT_LOAD,
                &presentLoad,
                &dxlError);

        if (communicationResult != COMM_SUCCESS)
        {
            std::cerr
                << "[ERROR] Failed to read load from motor ID "
                << static_cast<int>(id)
                << ": "
                << m_pPacketHandler->getTxRxResult(communicationResult)
                << std::endl;

            allReadsSuccessful = false;
            vCurrentJointTorque.push_back(0);
            continue;
        }

        if (dxlError != 0)
        {
            std::cerr
                << "[ERROR] Motor ID "
                << static_cast<int>(id)
                << " returned an error while reading load: "
                << m_pPacketHandler->getRxPacketError(dxlError)
                << std::endl;

            allReadsSuccessful = false;
            vCurrentJointTorque.push_back(0);
            continue;
        }

        vCurrentJointTorque.push_back(presentLoad);
    }

    return allReadsSuccessful;
}

// -----------------------------------------------------------------------------
// Goal-position writing
// -----------------------------------------------------------------------------

bool DynamixelHandler::sendTargetJointPosition(
    std::vector<uint16_t>& vTargetJointPosition)
{
    if (m_pPacketHandler == nullptr ||
        m_pPortHandler == nullptr ||
        !m_bIsPortOpened)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::sendTargetJointPosition) "
            << "Communication interface is not ready."
            << std::endl;

        return false;
    }

    if (vTargetJointPosition.size() != NB_JOINTS)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::sendTargetJointPosition) "
            << "Incorrect command-vector size: "
            << vTargetJointPosition.size()
            << " instead of "
            << NB_JOINTS
            << "."
            << std::endl;

        return false;
    }

    bool allCommandsSuccessful = true;

    for (unsigned int joint = 0; joint < NB_JOINTS; ++joint)
    {
	    std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const uint8_t id = static_cast<uint8_t>(joint + 1);
        const uint16_t targetPosition = vTargetJointPosition[joint];

        bool motorCommandSuccessful = false;

        for (int attempt = 1;
             attempt <= MAX_COMMUNICATION_ATTEMPTS;
             ++attempt)
        {
            uint8_t dxlError = 0;

            const int communicationResult =
                m_pPacketHandler->write2ByteTxRx(
                    m_pPortHandler,
                    id,
                    ADDR_XL320_GOAL_POSITION,
                    targetPosition,
                    &dxlError);

            if (communicationResult != COMM_SUCCESS)
            {
                std::cerr
                    << "[WARNING] Goal-position write failed for motor ID "
                    << static_cast<int>(id)
                    << " on attempt "
                    << attempt
                    << "/"
                    << MAX_COMMUNICATION_ATTEMPTS
                    << ": "
                    << m_pPacketHandler->getTxRxResult(
                           communicationResult)
                    << std::endl;
            }
            else if (dxlError != 0)
            {
                std::cerr
                    << "[WARNING] Motor ID "
                    << static_cast<int>(id)
                    << " returned an error on attempt "
                    << attempt
                    << "/"
                    << MAX_COMMUNICATION_ATTEMPTS
                    << ": "
                    << m_pPacketHandler->getRxPacketError(dxlError)
                    << std::endl;
            }
            else if (!VERIFY_GOAL_POSITION)
            {
                motorCommandSuccessful = true;
                break;
            }
            else
            {
                uint16_t storedGoalPosition = 0;
                uint8_t readError = 0;

                const int readResult =
                    m_pPacketHandler->read2ByteTxRx(
                        m_pPortHandler,
                        id,
                        ADDR_XL320_GOAL_POSITION,
                        &storedGoalPosition,
                        &readError);

                if (readResult != COMM_SUCCESS)
                {
                    std::cerr
                        << "[WARNING] Goal-position verification failed "
                        << "for motor ID "
                        << static_cast<int>(id)
                        << " on attempt "
                        << attempt
                        << ": "
                        << m_pPacketHandler->getTxRxResult(readResult)
                        << std::endl;
                }
                else if (readError != 0)
                {
                    std::cerr
                        << "[WARNING] Motor ID "
                        << static_cast<int>(id)
                        << " returned an error during verification: "
                        << m_pPacketHandler->getRxPacketError(readError)
                        << std::endl;
                }
                else if (storedGoalPosition != targetPosition)
                {
                    std::cerr
                        << "[WARNING] Goal-position verification mismatch "
                        << "for motor ID "
                        << static_cast<int>(id)
                        << ". Requested: "
                        << targetPosition
                        << ", stored: "
                        << storedGoalPosition
                        << "."
                        << std::endl;
                }
                else
                {
                    motorCommandSuccessful = true;
                    break;
                }
            }

            if (attempt < MAX_COMMUNICATION_ATTEMPTS)
            {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(RETRY_DELAY_MS));
            }
        }

        if (!motorCommandSuccessful)
        {
            std::cerr
                << "[ERROR] Unable to command motor ID "
                << static_cast<int>(id)
                << " after "
                << MAX_COMMUNICATION_ATTEMPTS
                << " attempts."
                << std::endl;

            allCommandsSuccessful = false;
        }
    }

    return allCommandsSuccessful;
}

// -----------------------------------------------------------------------------
// Torque enable
// -----------------------------------------------------------------------------

bool DynamixelHandler::enableTorque(bool bEnableTorque)
{
    if (m_pPacketHandler == nullptr ||
        m_pPortHandler == nullptr ||
        !m_bIsPortOpened)
    {
        std::cerr
            << "[ERROR] (DynamixelHandler::enableTorque) "
            << "Communication interface is not ready."
            << std::endl;

        return false;
    }

    bool allCommandsSuccessful = true;

    for (unsigned int joint = 0; joint < NB_JOINTS; ++joint)
    {
        const uint8_t id = static_cast<uint8_t>(joint + 1);
        bool motorCommandSuccessful = false;

        for (int attempt = 1;
             attempt <= MAX_COMMUNICATION_ATTEMPTS;
             ++attempt)
        {
            uint8_t dxlError = 0;

            const int communicationResult =
                m_pPacketHandler->write1ByteTxRx(
                    m_pPortHandler,
                    id,
                    ADDR_XL320_TORQUE_ENABLE,
                    bEnableTorque ? 1 : 0,
                    &dxlError);

            if (communicationResult != COMM_SUCCESS)
            {
                std::cerr
                    << "[WARNING] Torque command failed for motor ID "
                    << static_cast<int>(id)
                    << " on attempt "
                    << attempt
                    << "/"
                    << MAX_COMMUNICATION_ATTEMPTS
                    << ": "
                    << m_pPacketHandler->getTxRxResult(
                           communicationResult)
                    << std::endl;
            }
            else if (dxlError != 0)
            {
                std::cerr
                    << "[WARNING] Motor ID "
                    << static_cast<int>(id)
                    << " returned a torque-command error: "
                    << m_pPacketHandler->getRxPacketError(dxlError)
                    << std::endl;
            }
            else
            {
                motorCommandSuccessful = true;
                break;
            }

            if (attempt < MAX_COMMUNICATION_ATTEMPTS)
            {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(RETRY_DELAY_MS));
            }
        }

        if (!motorCommandSuccessful)
        {
            std::cerr
                << "[ERROR] Unable to "
                << (bEnableTorque ? "enable" : "disable")
                << " torque for motor ID "
                << static_cast<int>(id)
                << "."
                << std::endl;

            allCommandsSuccessful = false;
        }
    }

    /*
     * Allow the servo control loops to become ready before the first
     * position command.
     */
    if (bEnableTorque && allCommandsSuccessful)
    {
        std::this_thread::sleep_for(
            std::chrono::milliseconds(TORQUE_ENABLE_DELAY_MS));
    }

    return allCommandsSuccessful;
}