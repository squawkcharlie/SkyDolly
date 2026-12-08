/**
 * Sky Dolly - The Black Sheep for Your Flight Recordings
 *
 * MIT License - see LICENSE
 */
#ifndef SIMCONNECTPOSITIONAIGROUND_H
#define SIMCONNECTPOSITIONAIGROUND_H

#include <windows.h>
#include <SimConnect.h>

#include <Model/SimVar.h>
#include <Model/PositionData.h>
#include <Model/AttitudeData.h>

/*!
 * Position of an AI (formation) aircraft while it is on the ground: only the horizontal
 * position and heading are set. Altitude, pitch and bank are left to the flight simulator,
 * so that the aircraft rests on its own landing gear (AI models in MSFS 2024 do not
 * necessarily have the same gear height as the recorded aircraft).
 *
 * Implementation note: this struct needs to be packed.
 */
#pragma pack(push, 1)
struct SimConnectPositionAiGround
{
    double latitude {0.0};
    double longitude {0.0};
    double trueHeading {0.0};
    double velocityBodyX {0.0};
    double velocityBodyY {0.0};
    double velocityBodyZ {0.0};

    SimConnectPositionAiGround(const PositionData &positionData, const AttitudeData &attitudeData) noexcept
        : latitude {positionData.latitude},
          longitude {positionData.longitude},
          trueHeading {attitudeData.trueHeading},
          velocityBodyX {attitudeData.velocityBodyX},
          velocityBodyY {attitudeData.velocityBodyY},
          velocityBodyZ {attitudeData.velocityBodyZ}
    {}

    static inline void addToDataDefinition(HANDLE simConnectHandle, ::SIMCONNECT_DATA_DEFINITION_ID dataDefinitionId) noexcept
    {
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, SimVar::Latitude, "Degrees", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, SimVar::Longitude, "Degrees", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, SimVar::TrueHeading, "Degrees", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, SimVar::VelocityBodyX, "Feet per Second", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, SimVar::VelocityBodyY, "Feet per Second", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, SimVar::VelocityBodyZ, "Feet per Second", ::SIMCONNECT_DATATYPE_FLOAT64);
    }
};
#pragma pack(pop)

#endif // SIMCONNECTPOSITIONAIGROUND_H
