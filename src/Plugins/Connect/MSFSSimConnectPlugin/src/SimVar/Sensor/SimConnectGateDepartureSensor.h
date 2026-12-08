/**
 * Sky Dolly - The Black Sheep for Your Flight Recordings
 *
 * MIT License - see LICENSE
 */
#ifndef SIMCONNECTGATEDEPARTURESENSOR_H
#define SIMCONNECTGATEDEPARTURESENSOR_H

#include <cstdint>

#include <windows.h>
#include <SimConnect.h>

/*!
 * Observes the user aircraft while idle, in order to detect when it starts moving away
 * from its parking position (pushback or taxi out). Used for "auto-record on gate departure".
 *
 * Implementation note: this struct needs to be packed.
 */
#pragma pack(push, 1)
struct SimConnectGateDepartureSensor
{
    // Degrees
    double latitude {0.0};
    double longitude {0.0};
    // Knots
    double groundVelocity {0.0};
    std::int32_t simOnGround {0};
    // 0 = straight, 1 = left, 2 = right, 3 = no pushback
    std::int32_t pushbackState {3};

    static constexpr std::int32_t NoPushback {3};

    static inline void addToDataDefinition(HANDLE simConnectHandle, ::SIMCONNECT_DATA_DEFINITION_ID dataDefinitionId) noexcept
    {
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, "PLANE LATITUDE", "Degrees", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, "PLANE LONGITUDE", "Degrees", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, "GROUND VELOCITY", "Knots", ::SIMCONNECT_DATATYPE_FLOAT64);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, "SIM ON GROUND", "Bool", ::SIMCONNECT_DATATYPE_INT32);
        ::SimConnect_AddToDataDefinition(simConnectHandle, dataDefinitionId, "PUSHBACK STATE", "Enum", ::SIMCONNECT_DATATYPE_INT32);
    }
};
#pragma pack(pop)

#endif // SIMCONNECTGATEDEPARTURESENSOR_H
