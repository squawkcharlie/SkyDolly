/**
 * Sky Dolly - The Black Sheep for your Flight Recordings
 *
 * Copyright (c) 2020 - 2025 Oliver Knoll
 *
 * MIT License
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of this
 * software and associated documentation files (the "Software"), to deal in the Software
 * without restriction, including without limitation the rights to use, copy, modify, merge,
 * publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons
 * to whom the Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all copies or
 * substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED *AS IS*, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
 * INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR
 * PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE
 * FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
 * OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */
#include <algorithm>
#include <unordered_map>
#include <cmath>
#include <memory>

#include <cstdint>
    
#include <windows.h>
#include <SimConnect.h>

#include <QTimer>
#include <QElapsedTimer>
#include <QApplication>
#include <QWidget>
#include <QDateTime>
#ifdef DEBUG
#include <QDebug>
#endif

#include <tsl/ordered_map.h>

#include <Kernel/Const.h>
#include <Kernel/SampleRate.h>
#include <Kernel/Enum.h>
#include <Kernel/File.h>
#include <Kernel/Settings.h>
#include <Model/Flight.h>
#include <Model/Aircraft.h>
#include <Model/AircraftInfo.h>
#include <Model/Position.h>
#include <Model/PositionData.h>
#include <Model/Attitude.h>
#include <Model/AttitudeData.h>
#include <Model/Engine.h>
#include <Model/EngineData.h>
#include <Model/PrimaryFlightControl.h>
#include <Model/PrimaryFlightControlData.h>
#include <Model/SecondaryFlightControl.h>
#include <Model/SecondaryFlightControlData.h>
#include <Model/AircraftHandle.h>
#include <Model/AircraftHandleData.h>
#include <Model/Light.h>
#include <Model/LightData.h>
#include <Model/FlightPlan.h>
#include <Model/Waypoint.h>
#include <Model/InitialPosition.h>
#include <PluginManager/Connect/Connect.h>
#include <PluginManager/Connect/FlightSimulatorShortcuts.h>
#include "SimVar/SimulationVariables.h"
#include "SimVar/SimConnectType.h"
#include "SimVar/Sensor/SimConnectGateDepartureSensor.h"
#include "SimVar/PositionAndAttitude/SimConnectPositionAiGround.h"
#include "Event/SimConnectEvent.h"
#include "Event/EventStateHandler.h"
#include "Event/InputEvent.h"
#include "Event/SimulationRate.h"
#include "Event/SimulationTime.h"
#include "Event/EventWidget.h"
#include "SimConnectAi.h"
#include "MSFSSimConnectSettings.h"
#include "MSFSSimConnectOptionWidget.h"
#include "MSFSSimConnectPlugin.h"

namespace
{
    constexpr const char *ConnectionName {"SkyConnect"};
    constexpr DWORD UserAirplaneRadiusMeters {0};
    // Initial keyboard shortcut / action repeat interval [milliseconds]
    constexpr int InitialRepeatActionInterval {256};

    // "Pause_EX1" system event flags
    constexpr DWORD PauseStateFlagPause {0x1};
    constexpr DWORD PauseStateFlagPauseWithSound {0x2};
    // Pause notifications received shortly after Sky Dolly itself (un-)paused
    // the simulator or started a replay are echoes and ignored [milliseconds]
    constexpr qint64 PauseEchoIgnoreMSec {1000};

    // Gate departure detection (auto-record)
    // The aircraft must be parked (on ground, below this speed) for at least ...
    constexpr double ParkedMaxGroundSpeedKnots {0.5};
    // ... this many consecutive sensor samples (1 sample per second) to arm the trigger
    constexpr int ParkedSamplesToArm {5};
    // Recording starts once the aircraft moves faster than this (or a pushback is active)
    constexpr double DepartureGroundSpeedKnots {1.0};

    // Ground altitude correction: fraction of the measured error corrected per frame (damping),
    // maximum correction [feet] and decay factor per frame once airborne
    constexpr double AltitudeCorrectionGain {0.25};
    constexpr double MaxAltitudeCorrectionFeet {30.0};
    constexpr double AltitudeCorrectionDecay {0.9};

    // A single failed SimConnect call (e.g. MSFS busy) must not stop the replay or recording:
    // only stop after this many consecutive failed frames (about 3 seconds at 60 FPS)
    constexpr int MaxConsecutiveSendFailures {180};

    // Auto-record safety: Sky Dolly must have been idle (connected, not replaying or recording,
    // no seek) for at least this long before the trigger can be armed [milliseconds]
    constexpr qint64 AutoRecordIdleBeforeArmMSec {10000};
    // Consecutive "moving" samples (1 per second) required to start recording
    constexpr int MovingSamplesToTrigger {2};
    // The aircraft must have actually moved at least this far from where it was parked [meters]
    constexpr double MinDepartureDistanceMeters {3.0};
    // A larger jump between two samples (1 second) is a teleport (seek, slew, location change) [meters]
    constexpr double TeleportDistanceMeters {100.0};

    inline double distanceMeters(double lat1, double lon1, double lat2, double lon2) noexcept
    {
        constexpr double EarthRadius {6371000.0};
        constexpr double DegToRad {3.14159265358979323846 / 180.0};
        const double x = (lon2 - lon1) * DegToRad * std::cos((lat1 + lat2) * 0.5 * DegToRad);
        const double y = (lat2 - lat1) * DegToRad;
        return std::sqrt(x * x + y * y) * EarthRadius;
    }
}

struct SkyConnectPrivate
{
    SkyConnectPrivate() noexcept
    {
        currentZuluDateTime.setTimeZone(QTimeZone::UTC);
    }

    MSFSSimConnectSettings pluginSettings;

    HANDLE simConnectHandle {nullptr};

    QTimer repeatActionTimer;
    QElapsedTimer repeatActionElapsedTimer;
    FlightSimulatorShortcuts::Action activeAction {FlightSimulatorShortcuts::Action::None};

    std::unique_ptr<EventStateHandler> eventStateHandler {std::make_unique<EventStateHandler>()};
    std::unique_ptr<SimulationRate> simulationRate {std::make_unique<SimulationRate>()};
    std::unique_ptr<SimConnectAi> simConnectAi {nullptr};
    std::unique_ptr<EventWidget> eventWidget {std::make_unique<EventWidget>()};
    std::unique_ptr<InputEvent> inputEvent {std::make_unique<InputEvent>()};
    ::SIMCONNECT_PERIOD currentRequestPeriod {::SIMCONNECT_PERIOD_NEVER};
    ::SIMCONNECT_PERIOD currentSensorPeriod {::SIMCONNECT_PERIOD_NEVER};
    QDateTime currentLocalDateTime;
    QDateTime currentZuluDateTime;
    // Insert order is order of flight plan
    tsl::ordered_map<QString, Waypoint> flightPlan;    
    bool pendingWaypointTime {false};
    bool subscribedToSimulatedFrameEvent {false};
    // ASRA - Active Sending Runway Alignment
    double currentAltitudeAboveGroundMinusCenterGravity {0.0};
    // Ground altitude correction ("ASRA"): offset added to the recorded altitude [feet]
    double currentAltitudeOffset {0.0};
    // A new height measurement has been received since the last correction step
    bool hasNewAltitudeMeasurement {false};
    bool altitudeAboveGroundSensorEnabled {false};

    // Frame coalescing: when several "frame" events are queued they are combined into one
    // single update, with an up-to-date timestamp (smoother replay, less SimConnect traffic)
    bool pendingFrame {false};

    // Pause handling
    int lastSimulatorPaused {-1};
    QElapsedTimer pauseEchoTimer;

    // Gate departure (auto-record)
    ::SIMCONNECT_PERIOD currentGateDepartureSensorPeriod {::SIMCONNECT_PERIOD_NEVER};
    int parkedSamples {0};
    bool gateDepartureArmed {false};
    int movingSamples {0};
    QElapsedTimer idleTimer;
    double parkedLatitude {0.0};
    double parkedLongitude {0.0};
    double lastLatitude {0.0};
    double lastLongitude {0.0};
    bool hasLastSensorPosition {false};

    // Replay / recording robustness
    int consecutiveSendFailures {0};

    // AI (formation) aircraft: true while placed on their own landing gear (altitude and
    // attitude released), keyed by simulation object ID
    std::unordered_map<std::int64_t, bool> aiGroundMode;
};

// PUBLIC

MSFSSimConnectPlugin::MSFSSimConnectPlugin(QObject *parent) noexcept
    : AbstractSkyConnect {parent},
      d {std::make_unique<SkyConnectPrivate>()}
{
    frenchConnection();
    // Auto-record needs an active connection to observe the aircraft: connect right away
    // (once the plugin settings have been restored); failed attempts are retried periodically
    QTimer::singleShot(2000, this, [this]() {
        if (d->pluginSettings.isAutoRecordOnGateDepartureEnabled() && !isConnectedWithSim()) {
            tryConnectAndSetup();
        }
    });
}

MSFSSimConnectPlugin::~MSFSSimConnectPlugin() noexcept
{
    if (d->simConnectHandle != nullptr) {
        d->eventStateHandler->freezeAircraft(::SIMCONNECT_OBJECT_ID_USER, false);
        d->eventStateHandler->resumePausedSimulation();
    }
    closeConnection();
}

bool MSFSSimConnectPlugin::setUserAircraftPositionAndAttitude(const PositionData &positionData, const AttitudeData &attitudeData) noexcept
{
    SimConnectPositionAndAttitudeUser simConnectPositionAndAttitudeUser {positionData, attitudeData};
    const HRESULT result = ::SimConnect_SetDataOnSimObject(
        d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::PositionAndAttitudeUser),
        ::SIMCONNECT_OBJECT_ID_USER, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
        sizeof(SimConnectPositionAndAttitudeUser), &simConnectPositionAndAttitudeUser
    );
    return result == S_OK;
}

// PROTECTED

ConnectPluginBaseSettings &MSFSSimConnectPlugin::getPluginSettings() const noexcept
{
    return d->pluginSettings;
}

std::optional<std::unique_ptr<OptionWidgetIntf>> MSFSSimConnectPlugin::createExtendedOptionWidget() const noexcept
{
    return std::make_unique<MSFSSimConnectOptionWidget>(d->pluginSettings);
}

bool MSFSSimConnectPlugin::onSetupFlightSimulatorShortcuts() noexcept
{
    bool ok {false};
    if (d->simConnectHandle != nullptr) {
        const auto shortcuts = d->pluginSettings.getFlightSimulatorShortcuts();
        ok = d->inputEvent->setup(d->simConnectHandle, shortcuts);
    }
    return ok;
}

bool MSFSSimConnectPlugin::onInitialPositionSetup(const InitialPosition &initialPosition) noexcept
{
    SIMCONNECT_DATA_INITPOSITION initialSimConnectPosition = SimConnectPositionAndAttitudeAll::toInitialPosition(initialPosition);
    HRESULT result = ::SimConnect_SetDataOnSimObject(
        d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::InitialPosition),
        ::SIMCONNECT_OBJECT_ID_USER, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
        sizeof(::SIMCONNECT_DATA_INITPOSITION), &initialSimConnectPosition
    );
    return result == S_OK;
}

bool MSFSSimConnectPlugin::onFreezeUserAircraft(bool enable) const noexcept
{
    return d->eventStateHandler->freezeAircraft(::SIMCONNECT_OBJECT_ID_USER, enable);
}

bool MSFSSimConnectPlugin::onSimulationEvent(SimulationEvent event, float arg1) const noexcept
{
    HRESULT result {S_OK};

    switch (event) {
    case SimulationEvent::EngineStart:
        result = ::SimConnect_TransmitClientEvent(d->simConnectHandle,
                                                  ::SIMCONNECT_OBJECT_ID_USER,
                                                  Enum::underly(SimConnectEvent::Event::EngineAutoStart), 0,
                                                  ::SIMCONNECT_GROUP_PRIORITY_HIGHEST, ::SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY);
        break;
    case SimulationEvent::EngineStop:
        result = ::SimConnect_TransmitClientEvent(d->simConnectHandle,
                                                  ::SIMCONNECT_OBJECT_ID_USER,
                                                  Enum::underly(SimConnectEvent::Event::EngineAutoShutdown), 0,
                                                  ::SIMCONNECT_GROUP_PRIORITY_HIGHEST, ::SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY);
        break;
    case SimulationEvent::SimulationRate:
        result = d->simulationRate->sendSimulationRate(d->simConnectHandle, arg1) ? S_OK : S_FALSE;
        break;
    case SimulationEvent::None:
        // Nothing to do
        break;
    }
    return result == S_OK;
}

bool MSFSSimConnectPlugin::onStartFlightRecording() noexcept
{
    updateRecordingFrequency();

    // Initialise flight plan
    d->flightPlan.clear();

    // Get aircraft information
    HRESULT result = ::SimConnect_RequestDataOnSimObjectType(d->simConnectHandle,
                                                             Enum::underly(SimConnectType::DataRequest::AircraftInfo),
                                                             Enum::underly(SimConnectType::DataDefinition::AircraftInfo),
                                                             ::UserAirplaneRadiusMeters, SIMCONNECT_SIMOBJECT_TYPE_USER);
    // Get flight information
    if (result == S_OK) {
        result = ::SimConnect_RequestDataOnSimObjectType(d->simConnectHandle,
                                                         Enum::underly(SimConnectType::DataRequest::FlightInfo),
                                                         Enum::underly(SimConnectType::DataDefinition::FlightInfo),
                                                         ::UserAirplaneRadiusMeters, SIMCONNECT_SIMOBJECT_TYPE_USER);
    }
    return result == S_OK;
}

bool MSFSSimConnectPlugin::onStartAircraftRecording() noexcept
{
    updateRecordingFrequency();

    // Get aircraft information
    HRESULT result = ::SimConnect_RequestDataOnSimObjectType(d->simConnectHandle,
                                                             Enum::underly(SimConnectType::DataRequest::AircraftInfo),
                                                             Enum::underly(SimConnectType::DataDefinition::AircraftInfo),
                                                             ::UserAirplaneRadiusMeters, SIMCONNECT_SIMOBJECT_TYPE_USER);
    // Get flight information in case that this is the first recorded aircraft (formation recording)
    const auto &flight = getCurrentFlight();
    const bool hasRecording = flight.hasRecording();
    if (!hasRecording && result == S_OK) {
        result = ::SimConnect_RequestDataOnSimObjectType(d->simConnectHandle,
                                                         Enum::underly(SimConnectType::DataRequest::FlightInfo),
                                                         Enum::underly(SimConnectType::DataDefinition::FlightInfo),
                                                         ::UserAirplaneRadiusMeters, SIMCONNECT_SIMOBJECT_TYPE_USER);
    }
    bool ok = result == S_OK;

    // For formation flights (count > 1) send AI aircraft positions every visual frame
    if (ok && flight.count() > 1 && !d->subscribedToSimulatedFrameEvent) {
        result = ::SimConnect_SubscribeToSystemEvent(d->simConnectHandle, Enum::underly(SimConnectEvent::Event::Frame), "Frame");
        if (result == S_OK) {
            d->subscribedToSimulatedFrameEvent = true;
        }
        ok = result == S_OK;
    }
    return ok;
}

void MSFSSimConnectPlugin::onRecordingPaused(Initiator initiator, bool enable) noexcept
{
    updateRecordingFrequency();
    switch (initiator) {
    case Initiator::App:
        d->pauseEchoTimer.start();
        d->eventStateHandler->pauseSimulation(enable);
        break;
    case Initiator::FlightSimulator:
        break;
    }
}

void MSFSSimConnectPlugin::onStopRecording() noexcept
{
    // Stop receiving "frame" events
    if (d->subscribedToSimulatedFrameEvent) {
        ::SimConnect_UnsubscribeFromSystemEvent(d->simConnectHandle, Enum::underly(SimConnectEvent::Event::Frame));
        d->subscribedToSimulatedFrameEvent = false;
    }

    // Stop receiving aircraft position
    updateRequestPeriod(::SIMCONNECT_PERIOD_NEVER);

    d->eventStateHandler->resumePausedSimulation();

    // Update flight plan
    auto &flight = getCurrentFlight();
    const auto &aircraft = flight.getUserAircraft();
    auto &flightPlan = aircraft.getFlightPlan();
    for (const auto &it : d->flightPlan) {
        flight.addWaypoint(it.second);
    }

    // Update timestamp and simulation time of last waypoint
    auto waypointCount = static_cast<int>(flightPlan.count());
    if (waypointCount > 1) {
        Waypoint waypoint = flightPlan[waypointCount - 1];
        waypoint.localTime = d->currentLocalDateTime;
        waypoint.zuluTime = d->currentZuluDateTime;
        waypoint.timestamp = getCurrentTimestamp();
        flight.updateWaypoint(waypointCount - 1, waypoint);
    } else if (waypointCount == 0 && aircraft.getPosition().count() > 0) {
        Waypoint departureWaypoint;
        const PositionData &firstPosition = aircraft.getPosition().getFirst();
        departureWaypoint.identifier = Waypoint::CustomDepartureIdentifier;
        departureWaypoint.latitude = static_cast<float>(firstPosition.latitude);
        departureWaypoint.longitude = static_cast<float>(firstPosition.longitude);
        departureWaypoint.altitude = static_cast<float>(firstPosition.altitude);
        departureWaypoint.localTime = flight.getFlightCondition().getStartLocalDateTime();
        departureWaypoint.zuluTime = flight.getFlightCondition().getStartZuluDateTime();
        departureWaypoint.timestamp = 0;
        flight.addWaypoint(departureWaypoint);

        Waypoint arrivalWaypoint;
        const PositionData &lastPosition = aircraft.getPosition().getLast();
        arrivalWaypoint.identifier = Waypoint::CustomArrivalIdentifier;
        arrivalWaypoint.latitude = static_cast<float>(lastPosition.latitude);
        arrivalWaypoint.longitude = static_cast<float>(lastPosition.longitude);
        arrivalWaypoint.altitude = static_cast<float>(lastPosition.altitude);
        arrivalWaypoint.localTime = d->currentLocalDateTime;
        arrivalWaypoint.zuluTime = d->currentZuluDateTime;
        arrivalWaypoint.timestamp = std::max(getCurrentTimestamp(), departureWaypoint.timestamp + 1);
        flight.addWaypoint(arrivalWaypoint);
    }

    // Update end simulation time of flight conditions
    auto condition = flight.getFlightCondition();
    condition.setEndLocalDateTime(d->currentLocalDateTime);
    condition.setEndZuluDateTime(d->currentZuluDateTime);
    flight.setFlightCondition(condition);
}

bool MSFSSimConnectPlugin::onStartReplay(std::int64_t currentTimestamp) noexcept
{
    d->consecutiveSendFailures = 0;
    // Re-evaluate the ground mode (and freeze state) of every AI aircraft
    d->aiGroundMode.clear();
    updateReplaySensorFrequency();
    HRESULT result {S_OK};
    // Send aircraft position every visual frame
    if (!d->subscribedToSimulatedFrameEvent) {
        result = ::SimConnect_SubscribeToSystemEvent(d->simConnectHandle, Enum::underly(SimConnectEvent::Event::Frame), "Frame");
        if (result == S_OK) {
            d->subscribedToSimulatedFrameEvent = true;
        }
    }
    resetEventStates(ResetReason::StartReplay);
    d->pendingFrame = false;
    d->pauseEchoTimer.start();
    d->currentAltitudeOffset = 0.0;
    d->hasNewAltitudeMeasurement = false;
    return result == S_OK;
}

void MSFSSimConnectPlugin::onReplayPaused([[maybe_unused]] Initiator initiator, bool enable) noexcept
{
    updateReplaySensorFrequency();
    if (enable) {
        if (d->subscribedToSimulatedFrameEvent) {
            ::SimConnect_UnsubscribeFromSystemEvent(d->simConnectHandle, Enum::underly(SimConnectEvent::Event::Frame));
            d->subscribedToSimulatedFrameEvent = false;
        }
    } else {
        if (!d->subscribedToSimulatedFrameEvent) {
            HRESULT result = ::SimConnect_SubscribeToSystemEvent(d->simConnectHandle, Enum::underly(SimConnectEvent::Event::Frame), "Frame");
            if (result == S_OK) {
                d->subscribedToSimulatedFrameEvent = true;
            }
        }
        resetEventStates(ResetReason::StartReplay);
    }
}

void MSFSSimConnectPlugin::onStopReplay() noexcept
{
    updateReplaySensorFrequency();
    d->currentAltitudeOffset = 0.0;
    d->hasNewAltitudeMeasurement = false;
    d->altitudeAboveGroundSensorEnabled = false;
    if (d->subscribedToSimulatedFrameEvent) {
        ::SimConnect_UnsubscribeFromSystemEvent(d->simConnectHandle, Enum::underly(SimConnectEvent::Event::Frame));
        d->subscribedToSimulatedFrameEvent = false;
    }
}

void MSFSSimConnectPlugin::onSeek([[maybe_unused]] std::int64_t currentTimestamp, [[maybe_unused]] SeekMode seekMode) noexcept
{
    resetEventStates(ResetReason::Seek);
    d->currentAltitudeOffset = 0.0;
    d->hasNewAltitudeMeasurement = false;
    // A seek moves (teleports) the aircraft: never treat that as a gate departure
    resetGateDeparture();
};

bool MSFSSimConnectPlugin::sendAircraftData(std::int64_t currentTimestamp, TimeVariableData::Access access, AircraftSelection aircraftSelection) noexcept
{
    const auto &flight = getCurrentFlight();
    // In case of "fly with formation" always send all formation aircraft (as AI aircraft): we simply do this
    // by setting the userAircraftId to an invalid ID, so no aircraft in the Flight is considered the "user aircraft"
    // (which is really being controlled by the user as an "additional aircraft", next to the formation)
    const std::int64_t userAircraftId = getReplayMode() != ReplayMode::FlyWithFormation ?  flight.getUserAircraft().getId() : Const::InvalidId;
    bool ok {true};
    for (const auto &aircraft : flight) {

        // Replay AI aircraft - if any - during recording (if all aircraft are selected for replay)
        const bool isUserAircraft = aircraft.getId() == userAircraftId;
        if (isUserAircraft && getReplayMode() == ReplayMode::UserAircraftManualControl) {
            // The user aircraft (of the formation) is manually flown
            continue;
        }

        if (!isUserAircraft && aircraftSelection == AircraftSelection::UserAircraft) {
            // Only the user aircraft is to be sent
            continue;
        }

        // When recording (a formation flight) we send the already recorded aircraft, except the
        // user aircraft (which is currently being recorded)
        if (isConnectedWithSim() && (getState() != Connect::State::Recording || !isUserAircraft)) {
            const std::int64_t objectId = isUserAircraft ? ::SIMCONNECT_OBJECT_ID_USER : d->simConnectAi->getSimulatedObjectByAircraftId(aircraft.getId());
            if (objectId != SimConnectAi::InvalidObjectId) {

                ok = true;
                const auto positionData = aircraft.getPosition().interpolate(currentTimestamp, access);
                const auto attitudeData = aircraft.getAttitude().interpolate(currentTimestamp, access);
                if (!positionData.isNull()) {
                    SimConnectPositionAndAttitudeAll simConnnectPositionAndAttitudeAll {positionData, attitudeData};
                    if (isUserAircraft) {
                        SimConnectPositionAndAttitudeUser simConnectPositionAndAttitudeUser {simConnnectPositionAndAttitudeAll.user()};
                        if (d->pluginSettings.isGroundAltitudeCorrectionEnabled()) {
                            d->altitudeAboveGroundSensorEnabled = attitudeData.onGround;
                            if (attitudeData.onGround) {
                                if (d->hasNewAltitudeMeasurement) {
                                    // One damped correction step per sent frame (the measurement reflects the
                                    // last sent position), bounded to a sane range
                                    d->currentAltitudeOffset -= ::AltitudeCorrectionGain * d->currentAltitudeAboveGroundMinusCenterGravity;
                                    d->currentAltitudeOffset = std::clamp(d->currentAltitudeOffset, -::MaxAltitudeCorrectionFeet, ::MaxAltitudeCorrectionFeet);
                                    d->hasNewAltitudeMeasurement = false;
                                }
                            } else {
                                // Airborne: smoothly fade out any correction
                                d->currentAltitudeOffset *= ::AltitudeCorrectionDecay;
                                d->hasNewAltitudeMeasurement = false;
                            }
                            simConnectPositionAndAttitudeUser.positionCommon.altitude += d->currentAltitudeOffset;
                        } else {
                            // Replay the recorded altitude exactly as recorded
                            d->altitudeAboveGroundSensorEnabled = false;
                            d->currentAltitudeOffset = 0.0;
                        }

                        const HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::PositionAndAttitudeUser),
                                                                            objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                            sizeof(SimConnectPositionAndAttitudeUser), &simConnectPositionAndAttitudeUser);
                        ok = res == S_OK;
                    } else {
                        // On the ground the AI aircraft rests on its own landing gear: its gear height
                        // may differ from the recorded aircraft, which otherwise makes it float above
                        // the ground and "hop" whenever the simulator's ground contact kicks in
                        const bool groundMode = attitudeData.onGround && d->pluginSettings.isAiGroundPlacementEnabled();
                        const auto it = d->aiGroundMode.find(objectId);
                        if (it == d->aiGroundMode.end() || it->second != groundMode) {
                            d->eventStateHandler->freezeAltitudeAndAttitude(static_cast<::SIMCONNECT_OBJECT_ID>(objectId), !groundMode);
                            d->aiGroundMode[objectId] = groundMode;
                        }
                        HRESULT res {S_OK};
                        if (groundMode) {
                            SimConnectPositionAiGround simConnectPositionAiGround {positionData, attitudeData};
                            res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::PositionAiGround),
                                                                  objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                  sizeof(SimConnectPositionAiGround), &simConnectPositionAiGround);
                        } else {
                            SimConnectPositionAndAttitudeAi simConnectPositionAndAttitudeAi {simConnnectPositionAndAttitudeAll.ai()};
                            res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::PositionAndAttitudeAi),
                                                                  objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                  sizeof(SimConnectPositionAndAttitudeAi), &simConnectPositionAndAttitudeAi);
                        }
                        ok = res == S_OK;
                    }
                }

                // Engine
                if (ok) {
                    const auto engineData = aircraft.getEngine().interpolate(currentTimestamp, access);
                    if (!engineData.isNull()) {
                        SimConnectEngineAll simConnectEngineAll {engineData};
                        if (isUserAircraft) {
                            SimConnectEngineUser engineUser {simConnectEngineAll.user()};
                            const HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::EngineUser),
                                                                                objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                                sizeof(SimConnectEngineUser), &engineUser);
                            ok = res == S_OK;
                            if (ok) {
                                ok = d->eventStateHandler->sendEngine(simConnectEngineAll, access);
                            }
                        } else {
                            SimConnectEngineAi engineAi {simConnectEngineAll.ai()};
                            const HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::EngineAi),
                                                                                objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                                sizeof(SimConnectEngineAi), &engineAi);
                            ok = res == S_OK;
                        }
                    }
                }

                // Primary flight controls
                if (ok) {
                    const auto primaryFlightControlData = aircraft.getPrimaryFlightControl().interpolate(currentTimestamp, access);
                    if (!primaryFlightControlData.isNull()) {
                        SimConnectPrimaryFlightControlAll simConnectPrimaryFlightControlAll {primaryFlightControlData};
                        if (isUserAircraft) {
                            ok = d->eventStateHandler->sendPrimaryFlightControl(simConnectPrimaryFlightControlAll.event);
                        } else {
                            SimConnectPrimaryFlightControlAi simConnectPrimaryFlightControlAi {simConnectPrimaryFlightControlAll.ai()};
                            HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::PrimaryFlightControlAi),
                                                                          objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                          sizeof(SimConnectPrimaryFlightControlAi), &simConnectPrimaryFlightControlAi);
                            ok = res == S_OK;
                        }
                    }
                }

                // Secondary flight controls
                if (ok) {
                    const auto secondaryFlightControlData = aircraft.getSecondaryFlightControl().interpolate(currentTimestamp, access);
                    if (!secondaryFlightControlData.isNull()) {
                        SimConnectSecondaryFlightControlAll simConnectSecondaryFlightControlAll {secondaryFlightControlData};
                        if (isUserAircraft) {
                            ok = d->eventStateHandler->sendSecondaryFlightControl(simConnectSecondaryFlightControlAll.event, access);
                        } else {
                            SimConnectSecondaryFlightControlAi simConnectSecondaryFlightControlAi {simConnectSecondaryFlightControlAll.ai()};
                            const HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::SecondaryFlightControlAi),
                                                                                objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                                sizeof(SimConnectSecondaryFlightControlAi), &simConnectSecondaryFlightControlAi);
                            ok = res == S_OK;
                        }
                    }
                }

                // Aircraft handles & brakes
                if (ok) {
                    const auto aircraftHandleData = aircraft.getAircraftHandle().interpolate(currentTimestamp, access);
                    if (!aircraftHandleData.isNull()) {
                        SimConnectAircraftHandleAll simConnectAircraftHandleAll {aircraftHandleData};
                        if (isUserAircraft) {
                            SimConnectAircraftHandleUser simConnectAircraftHandleUser {simConnectAircraftHandleAll.user()};
                            const HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::AircraftHandleUser),
                                                                                objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                                sizeof(SimConnectAircraftHandleUser), &simConnectAircraftHandleUser);
                            ok = res == S_OK;
                            if (ok) {
                                ok = d->eventStateHandler->sendAircraftHandle(simConnectAircraftHandleAll);
                            }
                        } else {
                            SimConnectAircraftHandleAi simConnectAircraftHandleAi {simConnectAircraftHandleAll.ai()};
                            const HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::AircraftHandleAi),
                                                                                objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                                sizeof(SimConnectAircraftHandleAi), &simConnectAircraftHandleAi);
                            ok = res == S_OK;
                        }
                    }
                }

                // Lights
                if (ok) {
                    const auto lightData = aircraft.getLight().interpolate(currentTimestamp, access);
                    if (!lightData.isNull()) {
                        SimConnectLightAll simConnectLightAll {lightData};
                        if (isUserAircraft) {
                            ok = d->eventStateHandler->sendLight(simConnectLightAll.event);
                        } else {
                            SimConnectLightAi simConnectLightAi {simConnectLightAll.ai()};
                            const HRESULT res = ::SimConnect_SetDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::LightAi),
                                                                                objectId, ::SIMCONNECT_DATA_SET_FLAG_DEFAULT, 0,
                                                                                sizeof(SimConnectLightAi), &simConnectLightAi);
                            ok = res == S_OK;
                        }
                    }
                }

            } // User aircraft or valid simulation object ID

        } // User aircraft not sent during recording

    } // All aircraft

    // Start the elapsed timer after sending the first sample data, but
    // only when not recording (the first received sample will start the timer then)
    if (!isElapsedTimerRunning() && !TimeVariableData::isSeek(access) && getState() != Connect::State::Recording) {
        startElapsedTimer();
    }
    return ok;
}

bool MSFSSimConnectPlugin::isConnectedWithSim() const noexcept
{
    return d->simConnectHandle != nullptr;
}

bool MSFSSimConnectPlugin::connectWithSim() noexcept
{
    const auto hWnd = reinterpret_cast<HWND>(d->eventWidget->winId());
    const DWORD userEvent = EventWidget::SimConnectUserMessage;
    const DWORD configurationIndex = getConfigurationIndex();
    const HRESULT result = ::SimConnect_Open(&(d->simConnectHandle), ::ConnectionName, hWnd, userEvent, nullptr, configurationIndex);
    if (result == S_OK) {
        d->eventStateHandler->setSimConnectHandle(d->simConnectHandle);
        d->simConnectAi = std::make_unique<SimConnectAi>(d->simConnectHandle);
        setupRequestData();
    }
#ifdef DEBUG
    qDebug() << "MSFSSimConnectPlugin::connectWithSim: CONNECT with SIM, configuration index:" << configurationIndex << "handle:" << d->simConnectHandle << "success:" << (result == S_OK);
#endif
    const bool ok = result == S_OK;
    if (ok) {
        createAiObjects();
        // Defer until the connection state has been updated
        QTimer::singleShot(0, this, &MSFSSimConnectPlugin::updateGateDepartureMonitoring);
    }
    return ok;
}

void MSFSSimConnectPlugin::onDisconnectFromSim() noexcept
{
    closeConnection();
}

void MSFSSimConnectPlugin::onAddAiObject(const Aircraft &aircraft) noexcept
{
    // Check if initialised (only when connected with MSFS)
    if (d->simConnectAi != nullptr) {
        d->simConnectAi->addObject(aircraft, getCurrentTimestamp());
    }
}

void MSFSSimConnectPlugin::onRemoveAiObject(std::int64_t aircraftId) noexcept
{
    if (d->simConnectAi != nullptr) {
        d->simConnectAi->removeByAircraftId(aircraftId);
    }
    d->aiGroundMode.clear();
}

void MSFSSimConnectPlugin::onRemoveAllAiObjects() noexcept
{
    if (d->simConnectAi != nullptr) {
        d->simConnectAi->removeAllObjects();
    }
    d->aiGroundMode.clear();
}

bool MSFSSimConnectPlugin::onRequestLocation() noexcept
{
    const HRESULT result = ::SimConnect_RequestDataOnSimObject(d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::Location),
                                                               Enum::underly(SimConnectType::DataDefinition::Location),
                                                               ::SIMCONNECT_OBJECT_ID_USER, ::SIMCONNECT_PERIOD_ONCE, ::SIMCONNECT_DATA_REQUEST_FLAG_DEFAULT);
    return result == S_OK;
}

bool MSFSSimConnectPlugin::onRequestSimulationRate() noexcept
{
    return d->simulationRate->requestSimulationRate(d->simConnectHandle);
}

bool MSFSSimConnectPlugin::onRequestTimeZoneInfo() noexcept
{
    return SimulationTime::requestTimeZoneInfo(d->simConnectHandle);
}

bool MSFSSimConnectPlugin::onSendZuluDateTime(int year, int day, int hour, int minute) const noexcept
{
    return SimulationTime::sendZuluDateTime(d->simConnectHandle, year, day, hour, minute);
}

// PRIVATE

void MSFSSimConnectPlugin::frenchConnection() noexcept
{
    connect(d->eventWidget.get(), &EventWidget::simConnectEvent,
            this, &MSFSSimConnectPlugin::processSimConnectEvent);
    connect(&d->pluginSettings, &ConnectPluginBaseSettings::changed,
            this, &MSFSSimConnectPlugin::onPluginSettingsChanged);
    connect(&d->repeatActionTimer, &QTimer::timeout,
            this, &MSFSSimConnectPlugin::emitActiveAction);
    connect(this, &SkyConnectIntf::stateChanged,
            this, &MSFSSimConnectPlugin::updateGateDepartureMonitoring);
    connect(&d->pluginSettings, &ConnectPluginBaseSettings::changed,
            this, &MSFSSimConnectPlugin::updateGateDepartureMonitoring);
    // Loading or clearing a flight may relocate the aircraft: disarm auto-record
    connect(&getCurrentFlight(), &Flight::flightRestored,
            this, [this]() { resetGateDeparture(); });
    connect(&getCurrentFlight(), &Flight::cleared,
            this, [this]() { resetGateDeparture(); });
}

bool MSFSSimConnectPlugin::reconnectWithSim() noexcept
{
    bool ok {false};
    if (closeConnection()) {
        ok = connectWithSim();
    }
    return ok;
}

bool MSFSSimConnectPlugin::closeConnection() noexcept
{
    HRESULT result {S_OK};
    if (d->simConnectAi != nullptr) {
        d->simConnectAi = nullptr;
    }

    d->currentGateDepartureSensorPeriod = ::SIMCONNECT_PERIOD_NEVER;
    d->aiGroundMode.clear();
    d->consecutiveSendFailures = 0;
    d->currentRequestPeriod = ::SIMCONNECT_PERIOD_NEVER;
    d->currentSensorPeriod = ::SIMCONNECT_PERIOD_NEVER;
    d->subscribedToSimulatedFrameEvent = false;
    d->pendingFrame = false;
    d->lastSimulatorPaused = -1;
    d->gateDepartureArmed = false;
    d->parkedSamples = 0;
    if (d->simConnectHandle != nullptr) {
        d->inputEvent->clear(d->simConnectHandle);
        result = ::SimConnect_Close(d->simConnectHandle);
        d->simConnectHandle = nullptr;
    }
    return result == S_OK;
}

void MSFSSimConnectPlugin::setupRequestData() noexcept
{
    // Request data
    SimConnectFlightInfo::addToDataDefinition(d->simConnectHandle);
    SimConnectAircraftInfo::addToDataDefinition(d->simConnectHandle);
    SimConnectPositionAndAttitudeUser::addToDataDefinition(d->simConnectHandle);
    SimConnectPositionAndAttitudeAi::addToDataDefinition(d->simConnectHandle);
    SimConnectPositionAiGround::addToDataDefinition(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::PositionAiGround));
    SimConnectPositionAll::addToDataDefinition(d->simConnectHandle);
    SimConnectAttitudeAll::addToDataDefinition(d->simConnectHandle);
    SimConnectEngineUser::addToDataDefinition(d->simConnectHandle);
    SimConnectEngineAi::addToDataDefinition(d->simConnectHandle);
    SimConnectEngineAll::addToDataDefinition(d->simConnectHandle);
    SimConnectPrimaryFlightControlAi::addToDataDefinition(d->simConnectHandle);
    SimConnectPrimaryFlightControlAll::addToDataDefinition(d->simConnectHandle);
    SimConnectSecondaryFlightControlAi::addToDataDefinition(d->simConnectHandle);
    SimConnectSecondaryFlightControlAll::addToDataDefinition(d->simConnectHandle);
    SimConnectAircraftHandleUser::addToDataDefinition(d->simConnectHandle);
    SimConnectAircraftHandleAi::addToDataDefinition(d->simConnectHandle);
    SimConnectAircraftHandleAll::addToDataDefinition(d->simConnectHandle);
    SimConnectLightAi::addToDataDefinition(d->simConnectHandle);
    SimConnectLightAll::addToDataDefinition(d->simConnectHandle);
    SimConnectFlightPlan::addToDataDefinition(d->simConnectHandle);
    SimConnectSimulationTime::addToDataDefinition(d->simConnectHandle);
    SimConnectTimeZoneInfo::addToDataDefinition(d->simConnectHandle);
    SimConnectLocation::addToDataDefinition(d->simConnectHandle);
    // Simulation variables
    SimConnectVariables::addToDataDefinition(d->simConnectHandle);
    // Sensors
    SimConnectReplaySensor::addToDataDefinition(d->simConnectHandle);
    SimConnectGateDepartureSensor::addToDataDefinition(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::GateDepartureSensor));

    ::SimConnect_AddToDataDefinition(d->simConnectHandle, Enum::underly(SimConnectType::DataDefinition::InitialPosition), "Initial Position", nullptr, ::SIMCONNECT_DATATYPE_INITPOSITION);

    d->eventStateHandler->setupSystemEvents();
    d->eventStateHandler->setupClientEvents();
}

void MSFSSimConnectPlugin::replay() noexcept
{
    const std::int64_t currentTimestamp = getCurrentTimestamp();
    if (currentTimestamp <= getCurrentFlight().getTotalDurationMSec()) {
        if (sendAircraftData(currentTimestamp, TimeVariableData::Access::Linear, AircraftSelection::All)) {
            d->consecutiveSendFailures = 0;
        } else {
            // A single failed send (e.g. MSFS momentarily busy) must not stop the replay;
            // only stop when the connection is really gone
            ++d->consecutiveSendFailures;
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::replay: sending aircraft data FAILED, consecutive failures:" << d->consecutiveSendFailures;
#endif
            if (d->simConnectHandle == nullptr || d->consecutiveSendFailures >= ::MaxConsecutiveSendFailures) {
                d->consecutiveSendFailures = 0;
                stopReplay();
            }
        }
    } else {
        // At end of replay
        onEndReached();
    }
}

void MSFSSimConnectPlugin::updateRecordingFrequency() noexcept
{
    const auto requestPeriod = getState() == Connect::State::Recording ? ::SIMCONNECT_PERIOD_SIM_FRAME : ::SIMCONNECT_PERIOD_NEVER;
    updateRequestPeriod(requestPeriod);
}

void MSFSSimConnectPlugin::updateRequestPeriod(::SIMCONNECT_PERIOD period) noexcept
{
    if (d->currentRequestPeriod != period) {
        // We sample the position data only at 1 Hz, in order to "smoothen" the curve
        // The flight plan and simulation time is also updated only every second
        ::SIMCONNECT_PERIOD oneSecondPeriod = period != ::SIMCONNECT_PERIOD_NEVER ? ::SIMCONNECT_PERIOD_SECOND : ::SIMCONNECT_PERIOD_NEVER;
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::PositionAll),
            Enum::underly(SimConnectType::DataDefinition::PositionAll),
            ::SIMCONNECT_OBJECT_ID_USER, oneSecondPeriod, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::AttitudeAll),
            Enum::underly(SimConnectType::DataDefinition::AttitudeAll),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::EngineAll),
            Enum::underly(SimConnectType::DataDefinition::EngineAll),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::PrimaryFlightControlAll),
            Enum::underly(SimConnectType::DataDefinition::PrimaryFlightControlAll),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::SecondaryFlightControlAll),
            Enum::underly(SimConnectType::DataDefinition::SecondaryFlightControlAll),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::AircraftHandleAll),
            Enum::underly(SimConnectType::DataDefinition::AircraftHandleAll),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::LightAll),
            Enum::underly(SimConnectType::DataDefinition::LightAll),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::FlightPlan),
            Enum::underly(SimConnectType::DataDefinition::FlightPlan),
            ::SIMCONNECT_OBJECT_ID_USER, oneSecondPeriod, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::SimulationTime),
            Enum::underly(SimConnectType::DataDefinition::SimulationTime),
            ::SIMCONNECT_OBJECT_ID_USER, oneSecondPeriod, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        d->currentRequestPeriod = period;
    }
}

void MSFSSimConnectPlugin::updateReplaySensorFrequency() noexcept
{
    const auto sensorPeriod = getState() == Connect::State::Replay && d->pluginSettings.isGroundAltitudeCorrectionEnabled()
                              ? ::SIMCONNECT_PERIOD_SIM_FRAME : ::SIMCONNECT_PERIOD_NEVER;
    updateReplaySensorPeriod(sensorPeriod);
}

void MSFSSimConnectPlugin::updateReplaySensorPeriod(::SIMCONNECT_PERIOD period) noexcept
{
    if (d->currentSensorPeriod != period) {
        ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::ReplaySensor),
            Enum::underly(SimConnectType::DataDefinition::ReplaySensor),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_CHANGED
        );
        d->currentSensorPeriod = period;
    }
}

void MSFSSimConnectPlugin::resetEventStates(ResetReason reason) noexcept
{
    d->eventStateHandler->reset();
    switch (reason)
    {
    case ResetReason::StartReplay:
        d->simulationRate->reset();
        break;
    case ResetReason::Seek:
        // Do not reset (pending) simulation rate requests, as the simulation rate does
        // not change when seeking
        break;
    default:
        d->simulationRate->reset();
        break;
    }
}

DWORD MSFSSimConnectPlugin::getConfigurationIndex() const noexcept
{
    DWORD configurationIndex {0};
    if (File::hasSimConnectConfiguration()) {
        switch (d->pluginSettings.getConnectionType()) {
        case MSFSSimConnectSettings::ConnectionType::Pipe:
            configurationIndex = 0;
            break;
        case MSFSSimConnectSettings::ConnectionType::IPv4:
            configurationIndex = 1;
            break;
        case MSFSSimConnectSettings::ConnectionType::IPv6:
            configurationIndex = 2;
            break;
        default:
            configurationIndex = 0;
            break;
        }
    } else {
        // No SimConnect.cfg in application directory -> enforce local connection
        configurationIndex = ::SIMCONNECT_OPEN_CONFIGINDEX_LOCAL;
    }
    return configurationIndex;
}

void CALLBACK MSFSSimConnectPlugin::dispatch(::SIMCONNECT_RECV *receivedData, [[maybe_unused]] DWORD cbData, void *context) noexcept
{
    const auto skyConnect = static_cast<MSFSSimConnectPlugin *>(context);
    auto &flight = skyConnect->getCurrentFlight();
    Aircraft &userAircraft = flight.getUserAircraft();
    ::SIMCONNECT_RECV_SIMOBJECT_DATA *objectData {nullptr};

    bool dataStored {false};
    switch (receivedData->dwID) {
    case ::SIMCONNECT_RECV_ID_EVENT:
    {
        const ::SIMCONNECT_RECV_EVENT *evt = static_cast<::SIMCONNECT_RECV_EVENT *>(receivedData);
        switch (static_cast<SimConnectEvent::Event>(evt->uEventID)) {
        case SimConnectEvent::Event::SimStart:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: SIMSTART event";
#endif
            break;

        case SimConnectEvent::Event::Pause:
        {
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: PAUSE_EX1 event:" << evt->dwData;
#endif
            // MSFS 2024 sends frequent "pause" notifications (active pause, internal "sim pause"
            // while menus / cameras / loading are active): only a *full* pause is relevant
            const bool paused = (evt->dwData & (::PauseStateFlagPause | ::PauseStateFlagPauseWithSound)) != 0;
            const int previous = skyConnect->d->lastSimulatorPaused;
            skyConnect->d->lastSimulatorPaused = paused ? 1 : 0;
            if (previous == skyConnect->d->lastSimulatorPaused) {
                // No actual change
                break;
            }
            if (!skyConnect->d->pluginSettings.isFollowSimulatorPauseEnabled()) {
                break;
            }
            if (skyConnect->d->pauseEchoTimer.isValid() && skyConnect->d->pauseEchoTimer.elapsed() < ::PauseEchoIgnoreMSec) {
                // Echo of our own pause request (or of starting the replay)
                break;
            }
            // We ignore the first "unpause" event (which is always
            // sent by MSFS after the initial connect), as we explicitly pause the replay after having
            // loaded a flight: we simply do this by assuming that no "unpause" would normally be sent
            // at the very beginning (timestamp 0) of the replay
            if (paused || skyConnect->getCurrentTimestamp() > 0) {
                skyConnect->setPaused(Initiator::FlightSimulator, paused);
            }
            break;
        }

        case SimConnectEvent::Event::Crashed:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CRASHED event";
#endif
            switch (skyConnect->getState()) {
            case Connect::State::Recording:
                skyConnect->stopRecording();
                break;
            case Connect::State::Replay:
                skyConnect->stopReplay();
                break;
            default:
                break;
            }
            break;

        case SimConnectEvent::Event::CustomRecord:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomRecord event";
#endif
            emit skyConnect->actionActivated(FlightSimulatorShortcuts::Action::Record);
            break;

        case SimConnectEvent::Event::CustomReplay:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomReplay event";
#endif
            emit skyConnect->actionActivated(FlightSimulatorShortcuts::Action::Replay);
            break;

        case SimConnectEvent::Event::CustomPause:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomPause event";
#endif
            emit skyConnect->actionActivated(FlightSimulatorShortcuts::Action::Pause);
            break;

        case SimConnectEvent::Event::CustomStop:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomStop event";
#endif
            emit skyConnect->actionActivated(FlightSimulatorShortcuts::Action::Stop);
            break;

        case SimConnectEvent::Event::CustomBackwardDown:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomBackward DOWN event";
#endif
            skyConnect->d->activeAction = FlightSimulatorShortcuts::Action::Backward;
            skyConnect->d->repeatActionTimer.setInterval(::InitialRepeatActionInterval);
            skyConnect->d->repeatActionTimer.start();
            skyConnect->d->repeatActionElapsedTimer.start();
            break;

        case SimConnectEvent::Event::CustomBackwardUp:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomBackward UP event";
#endif
            skyConnect->d->repeatActionTimer.stop();
            skyConnect->d->repeatActionElapsedTimer.invalidate();
            skyConnect->d->activeAction = FlightSimulatorShortcuts::Action::None;
            break;

        case SimConnectEvent::Event::CustomForwardDown:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomForward DOWN event";
#endif
            skyConnect->d->activeAction = FlightSimulatorShortcuts::Action::Forward;
            skyConnect->d->repeatActionTimer.setInterval(::InitialRepeatActionInterval);
            skyConnect->d->repeatActionTimer.start();
            skyConnect->d->repeatActionElapsedTimer.start();
            break;

        case SimConnectEvent::Event::CustomForwardUp:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomForward UP event";
#endif
            skyConnect->d->repeatActionTimer.stop();
            skyConnect->d->repeatActionElapsedTimer.invalidate();
            skyConnect->d->activeAction = FlightSimulatorShortcuts::Action::None;
            break;
            
        case SimConnectEvent::Event::CustomBegin:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomBegin event";
#endif
            emit skyConnect->actionActivated(FlightSimulatorShortcuts::Action::Begin);
            break;

        case SimConnectEvent::Event::CustomEnd:
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EVENT: CustomEnd event";
#endif
            emit skyConnect->actionActivated(FlightSimulatorShortcuts::Action::End);
            break;

        default:
            break;
        }
        break;
    }

    case ::SIMCONNECT_RECV_ID_SIMOBJECT_DATA_BYTYPE:
    {
        objectData = static_cast<::SIMCONNECT_RECV_SIMOBJECT_DATA_BYTYPE *>(receivedData);
        switch (static_cast<SimConnectType::DataRequest>(objectData->dwRequestID)) {
        case SimConnectType::DataRequest::FlightInfo:
        {
            auto simConnectFlightInfo = reinterpret_cast<const SimConnectFlightInfo *>(&objectData->dwData);
            FlightCondition flightCondition = simConnectFlightInfo->toFlightCondition();
            flight.setFlightCondition(flightCondition);
            if (SUCCEEDED(StringCbLengthA(&(simConnectFlightInfo->atcFlightNumber[0]), sizeof(simConnectFlightInfo->atcFlightNumber), nullptr))) {
                flight.setFlightNumber(QString::fromLatin1((simConnectFlightInfo->atcFlightNumber)));
            }
            break;
        }
        case SimConnectType::DataRequest::AircraftInfo:
        {
            auto simConnectAircraftInfo = reinterpret_cast<const SimConnectAircraftInfo *>(&objectData->dwData);
            AircraftInfo aircraftInfo = simConnectAircraftInfo->toAircraftInfo();
            userAircraft.setAircraftInfo(aircraftInfo);
            emit flight.aircraftInfoChanged(userAircraft);

            break;
        }
        default:
            break;
        }
        break;
    }

    case ::SIMCONNECT_RECV_ID_SIMOBJECT_DATA:
    {
        objectData = static_cast<::SIMCONNECT_RECV_SIMOBJECT_DATA *>(receivedData);

        switch (static_cast<SimConnectType::DataRequest>(objectData->dwRequestID)) {
        case SimConnectType::DataRequest::PositionAll:
        {
            if (skyConnect->isRecording()) {
                auto simConnectPositionAll = reinterpret_cast<const SimConnectPositionAll *>(&objectData->dwData);
                PositionData positionData = simConnectPositionAll->toPositionData();
                positionData.timestamp = skyConnect->getCurrentTimestamp();
                userAircraft.getPosition().upsertLast(positionData);
                dataStored = true;
            }
            break;
        }
        case SimConnectType::DataRequest::AttitudeAll:
        {
            if (skyConnect->isRecording()) {
                auto simConnectAttitudeAll = reinterpret_cast<const SimConnectAttitudeAll *>(&objectData->dwData);
                AttitudeData attitudeData = simConnectAttitudeAll->toAttitudeData();
                attitudeData.timestamp = skyConnect->getCurrentTimestamp();
                userAircraft.getAttitude().upsertLast(attitudeData);
                dataStored = true;
            }
            break;
        }
        case SimConnectType::DataRequest::EngineAll:
        {
            if (skyConnect->isRecording()) {
                auto simConnectEngineAll = reinterpret_cast<const SimConnectEngineAll *>(&objectData->dwData);
                EngineData engineData = simConnectEngineAll->toEngineData();
                engineData.timestamp = skyConnect->getCurrentTimestamp();
                userAircraft.getEngine().upsertLast(engineData);
                dataStored = true;
            }
            break;
        }
        case SimConnectType::DataRequest::PrimaryFlightControlAll:
        {
            if (skyConnect->isRecording()) {
                auto simConnectPrimaryFlightControlAll = reinterpret_cast<const SimConnectPrimaryFlightControlAll *>(&objectData->dwData);
                PrimaryFlightControlData primaryFlightControlData = simConnectPrimaryFlightControlAll->toPrimaryFlightControlData();
                primaryFlightControlData.timestamp = skyConnect->getCurrentTimestamp();
                userAircraft.getPrimaryFlightControl().upsertLast(primaryFlightControlData);
                dataStored = true;
            }
            break;
        }
        case SimConnectType::DataRequest::SecondaryFlightControlAll:
        {
            if (skyConnect->isRecording()) {
                auto simConnectSecondaryFlightControlAll = reinterpret_cast<const SimConnectSecondaryFlightControlAll *>(&objectData->dwData);
                SecondaryFlightControlData secondaryFlightControlData = simConnectSecondaryFlightControlAll->toSecondaryFlightControlData();
                secondaryFlightControlData.timestamp = skyConnect->getCurrentTimestamp();
                userAircraft.getSecondaryFlightControl().upsertLast(secondaryFlightControlData);
                dataStored = true;
            }
            break;
        }
        case SimConnectType::DataRequest::AircraftHandleAll:
        {
            if (skyConnect->isRecording()) {
                auto simConnectAircraftHandleAll = reinterpret_cast<const SimConnectAircraftHandleAll *>(&objectData->dwData);
                AircraftHandleData aircraftHandleData = simConnectAircraftHandleAll->toAircraftHandleData();
                aircraftHandleData.timestamp = skyConnect->getCurrentTimestamp();
                userAircraft.getAircraftHandle().upsertLast(aircraftHandleData);
                dataStored = true;
            }
            break;
        }
        case SimConnectType::DataRequest::LightAll:
        {
            if (skyConnect->isRecording()) {
                auto simConnectLightAll = reinterpret_cast<const SimConnectLightAll *>(&objectData->dwData);
                LightData lightData = simConnectLightAll->toLightData();
                lightData.timestamp = skyConnect->getCurrentTimestamp();
                userAircraft.getLight().upsertLast(lightData);
                dataStored = true;
            }
            break;
        }
        case SimConnectType::DataRequest::FlightPlan:
        {
            if (skyConnect->isRecording()) {
                auto simConnectFlightPlan = reinterpret_cast<const SimConnectFlightPlan *>(&objectData->dwData);
                Waypoint waypoint = simConnectFlightPlan->toPreviousWaypoint();
                if (waypoint.isValid()) {
                    if (skyConnect->d->currentLocalDateTime.isValid()) {
                        waypoint.localTime = skyConnect->d->currentLocalDateTime;
                        waypoint.zuluTime = skyConnect->d->currentZuluDateTime;
                    } else {
                        // No simulation time received yet: set flag for pending update
                        skyConnect->d->pendingWaypointTime = true;
                    }
                    const std::int64_t currentTimeStamp = skyConnect->getCurrentTimestamp();
                    waypoint.timestamp = currentTimeStamp;
                    skyConnect->d->flightPlan[waypoint.identifier] = waypoint;
                    waypoint = simConnectFlightPlan->toNextWaypoint();
                    if (waypoint.isValid()) {
                        waypoint.timestamp = currentTimeStamp + 1;
                        skyConnect->d->flightPlan[waypoint.identifier] = waypoint;
                    }
                }
            }
            break;
        }
        case SimConnectType::DataRequest::SimulationTime:
        {
            if (skyConnect->isRecording()) {
                const auto simConnectSimulationTime = reinterpret_cast<const SimConnectSimulationTime *>(&objectData->dwData);
                skyConnect->d->currentLocalDateTime = simConnectSimulationTime->toLocalDateTime();
                skyConnect->d->currentZuluDateTime = simConnectSimulationTime->toZuluDateTime();
                if (skyConnect->d->pendingWaypointTime) {
                    for (auto it = skyConnect->d->flightPlan.begin(); it != skyConnect->d->flightPlan.end(); ++it)
                    {
                        it.value().localTime = skyConnect->d->currentLocalDateTime;
                        it.value().zuluTime = skyConnect->d->currentLocalDateTime;
                        skyConnect->d->pendingWaypointTime = false;
                    }
                }
            }
            break;
        }
        case SimConnectType::DataRequest::Location:
        {
            const auto simConnectLocation = reinterpret_cast<const SimConnectLocation *>(&objectData->dwData);
            emit skyConnect->locationReceived(simConnectLocation->toLocation());
            break;
        }
        case SimConnectType::DataRequest::TimeZoneInfo:
        {
            const auto simConnectTimeZoneInfo = reinterpret_cast<const SimConnectTimeZoneInfo *>(&objectData->dwData);
#ifdef DEBUG
            qDebug() << "Received time zone info, offset:" << simConnectTimeZoneInfo->timeZoneOffset;
#endif
            const auto timeZoneInfo = simConnectTimeZoneInfo->toTimeZoneInfo();
            emit skyConnect->timeZoneInfoReceived(timeZoneInfo);
            break;
        }
        case SimConnectType::DataRequest::FlapsHandleIndex:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto flapsHandleIndex = reinterpret_cast<const SimConnectVariables::FlapsHandleIndex *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setCurrentFlapsHandleIndex(flapsHandleIndex->value);
            }
            break;
        }
        case SimConnectType::DataRequest::NavigationLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto navigationLight = reinterpret_cast<const SimConnectVariables::NavigationLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setNavigationLight(navigationLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::BeaconLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto beaconLight = reinterpret_cast<const SimConnectVariables::BeaconLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setBeaconLight(beaconLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::LandingLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto landingLight = reinterpret_cast<const SimConnectVariables::LandingLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setLandingLight(landingLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::TaxiLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto taxiLight = reinterpret_cast<const SimConnectVariables::TaxiLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setTaxiLight(taxiLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::StrobeLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto strobeLight = reinterpret_cast<const SimConnectVariables::StrobeLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setStrobeLight(strobeLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::PanelLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto panelLight = reinterpret_cast<const SimConnectVariables::PanelLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setPanelLight(panelLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::RecognitionLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto recognitionLight = reinterpret_cast<const SimConnectVariables::RecognitionLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setRecognitionLight(recognitionLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::WingLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto wingLight = reinterpret_cast<const SimConnectVariables::WingLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setWingLight(wingLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::LogoLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto logoLight = reinterpret_cast<const SimConnectVariables::LogoLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setLogoLight(logoLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::CabinLight:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto cabinLight = reinterpret_cast<const SimConnectVariables::CabinLight *>(&objectData->dwData);
                skyConnect->d->eventStateHandler->setCabinLight(cabinLight->value);
            }
            break;
        }
        case SimConnectType::DataRequest::SimulationRate:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto simulationRate = reinterpret_cast<const SimConnectVariables::SimulationRate *>(&objectData->dwData);
                skyConnect->d->simulationRate->setCurrentSimulationRate(skyConnect->d->simConnectHandle, simulationRate->value);
                emit skyConnect->simulationRateReceived(simulationRate->value);
            }
            break;
        }
        case SimConnectType::DataRequest::GateDepartureSensor:
        {
            const auto sensor = reinterpret_cast<const SimConnectGateDepartureSensor *>(&objectData->dwData);
            skyConnect->processGateDepartureSensor(sensor->latitude, sensor->longitude, sensor->groundVelocity, sensor->simOnGround != 0,
                                                   sensor->pushbackState != SimConnectGateDepartureSensor::NoPushback);
            break;
        }
        case SimConnectType::DataRequest::ReplaySensor:
        {
            if (!skyConnect->isInRecordingState()) {
                const auto replaySensor = reinterpret_cast<const SimConnectReplaySensor *>(&objectData->dwData);
                if (skyConnect->d->altitudeAboveGroundSensorEnabled) {
                    // Only remember the latest measurement: the correction itself is applied once
                    // per sent frame (see sendAircraftData)
                    skyConnect->d->currentAltitudeAboveGroundMinusCenterGravity = replaySensor->altitudeSensor.planeAltitudeAboveGroundMinusCenterGravity;
                    skyConnect->d->hasNewAltitudeMeasurement = true;
                }
            }
            break;
        }
        default:
            break;
        }
        break;
    }

    case ::SIMCONNECT_RECV_ID_EVENT_FRAME:
    {
        // Processed once all pending messages have been dispatched (see processSimConnectEvent)
        skyConnect->d->pendingFrame = true;
        break;
    }

    case ::SIMCONNECT_RECV_ID_ASSIGNED_OBJECT_ID:
    {
        const auto objectData = static_cast<SIMCONNECT_RECV_ASSIGNED_OBJECT_ID *>(receivedData);
        std::int64_t simulationObjectId = objectData->dwObjectID;
        if (skyConnect->d->simConnectAi->registerObjectId(objectData->dwRequestID, simulationObjectId)) {
            ::SimConnect_AIReleaseControl(skyConnect->d->simConnectHandle, simulationObjectId, Enum::underly(SimConnectType::DataRequest::AiReleaseControl));
            skyConnect->d->eventStateHandler->freezeAircraft(objectData->dwObjectID, true);
        } else {
            // No pending request (request has already been removed), so destroy the
            // just generated AI object again
            skyConnect->d->simConnectAi->removeByObjectId(objectData->dwObjectID);
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_ASSIGNED_OBJECT_ID: orphaned AI object response for original request:" <<  objectData->dwRequestID
                     << "DESTROYING AI Object again:" << objectData->dwObjectID;
#endif
        }
        break;
    }

    case ::SIMCONNECT_RECV_ID_QUIT:
#ifdef DEBUG
        qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_QUIT";
#endif
        // Disconnect...
        skyConnect->disconnect();
        // ... and try to reconnect again
        skyConnect->tryConnectAndSetup();
        break;

    case ::SIMCONNECT_RECV_ID_OPEN:
#ifdef DEBUG
        qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_OPEN";
#endif
        break;

    case ::SIMCONNECT_RECV_ID_EXCEPTION:
#ifdef DEBUG
    {
        const auto exception = static_cast<SIMCONNECT_RECV_EXCEPTION *>(receivedData);
        qDebug() << "MSFSSimConnectPlugin::dispatch: SIMCONNECT_RECV_ID_EXCEPTION: A server exception" << exception->dwException
                 << "happened: sender ID:" << exception->dwSendID
                 << "index:" << exception->dwIndex
                 << "data:" << cbData;
    }
#endif
        break;
    case ::SIMCONNECT_RECV_ID_NULL:
#ifdef DEBUG
        qDebug() << "MSFSSimConnectPlugin::dispatch: IMCONNECT_RECV_ID_NULL";
#endif
        break;

    default:
        break;
    }

    if (dataStored) {
        if (!skyConnect->isElapsedTimerRunning()) {
            // Start the elapsed timer with the arrival of the first sample data
            skyConnect->setCurrentTimestamp(0);
            skyConnect->resetElapsedTime(true);
        }
    }
}

// PRIVATE SLOTS

void MSFSSimConnectPlugin::processSimConnectEvent() noexcept
{
    if (d->simConnectHandle == nullptr) {
        return;
    }
    updateCurrentTimestamp();
    // Process system events
    ::SimConnect_CallDispatch(d->simConnectHandle, MSFSSimConnectPlugin::dispatch, this);
    if (d->pendingFrame) {
        d->pendingFrame = false;
        sendFrameData();
    }
}

void MSFSSimConnectPlugin::sendFrameData() noexcept
{
    const Connect::State state = getState();
    if (state == Connect::State::Replay) {
        // Use the most recent timestamp for this frame (and not the one taken before
        // dispatching possibly many queued messages): avoids jitter
        updateCurrentTimestamp();
        replay();
    } else if (state == Connect::State::Recording) {
        const std::int64_t currentTimeStamp = getCurrentTimestamp();
        if (sendAircraftData(currentTimeStamp, TimeVariableData::Access::Linear, AircraftSelection::All)) {
            d->consecutiveSendFailures = 0;
        } else {
            // Sending the formation aircraft failed: keep recording unless the connection is gone
            ++d->consecutiveSendFailures;
            if (d->simConnectHandle == nullptr || d->consecutiveSendFailures >= ::MaxConsecutiveSendFailures) {
                d->consecutiveSendFailures = 0;
                stopRecording();
            }
        }
    }
}

void MSFSSimConnectPlugin::updateGateDepartureMonitoring() noexcept
{
    // Any state change (replay, recording, connection) or setting change disarms auto-record:
    // the aircraft first needs to be seen parked again, after a period of inactivity
    resetGateDeparture();
    if (d->simConnectHandle == nullptr) {
        return;
    }
    // Only observe the aircraft while connected and idle (not recording, not replaying)
    const bool monitor = d->pluginSettings.isAutoRecordOnGateDepartureEnabled() && getState() == Connect::State::Connected;
    const auto period = monitor ? ::SIMCONNECT_PERIOD_SECOND : ::SIMCONNECT_PERIOD_NEVER;
    if (d->currentGateDepartureSensorPeriod != period) {
        const HRESULT result = ::SimConnect_RequestDataOnSimObject(
            d->simConnectHandle, Enum::underly(SimConnectType::DataRequest::GateDepartureSensor),
            Enum::underly(SimConnectType::DataDefinition::GateDepartureSensor),
            ::SIMCONNECT_OBJECT_ID_USER, period, ::SIMCONNECT_DATA_REQUEST_FLAG_DEFAULT
        );
        if (result == S_OK) {
            d->currentGateDepartureSensorPeriod = period;
        }
#ifdef DEBUG
        qDebug() << "MSFSSimConnectPlugin::updateGateDepartureMonitoring: monitoring:" << monitor;
#endif
    }
}

void MSFSSimConnectPlugin::resetGateDeparture() noexcept
{
    d->gateDepartureArmed = false;
    d->parkedSamples = 0;
    d->movingSamples = 0;
    d->hasLastSensorPosition = false;
    d->idleTimer.start();
}

void MSFSSimConnectPlugin::processGateDepartureSensor(double latitude, double longitude, double groundVelocity, bool onGround, bool pushbackActive) noexcept
{
    if (!d->pluginSettings.isAutoRecordOnGateDepartureEnabled() || getState() != Connect::State::Connected) {
        return;
    }
    // Teleport detection (seek, slew, location change, replay start/stop): disarm
    if (d->hasLastSensorPosition &&
        ::distanceMeters(d->lastLatitude, d->lastLongitude, latitude, longitude) > ::TeleportDistanceMeters) {
        resetGateDeparture();
    }
    d->lastLatitude = latitude;
    d->lastLongitude = longitude;
    d->hasLastSensorPosition = true;

    if (!onGround) {
        // In flight (e.g. started in the air): never auto-record, wait until parked
        d->gateDepartureArmed = false;
        d->parkedSamples = 0;
        d->movingSamples = 0;
        return;
    }
    const bool moving = groundVelocity >= ::DepartureGroundSpeedKnots || pushbackActive;
    if (!d->gateDepartureArmed) {
        if (groundVelocity < ::ParkedMaxGroundSpeedKnots && !pushbackActive) {
            ++d->parkedSamples;
            const bool idleLongEnough = d->idleTimer.isValid() && d->idleTimer.elapsed() >= ::AutoRecordIdleBeforeArmMSec;
            if (d->parkedSamples >= ::ParkedSamplesToArm && idleLongEnough) {
                d->gateDepartureArmed = true;
                d->movingSamples = 0;
                d->parkedLatitude = latitude;
                d->parkedLongitude = longitude;
#ifdef DEBUG
                qDebug() << "MSFSSimConnectPlugin::processGateDepartureSensor: aircraft parked, auto-record ARMED";
#endif
            }
        } else {
            d->parkedSamples = 0;
        }
    } else if (moving) {
        ++d->movingSamples;
        const double movedMeters = ::distanceMeters(d->parkedLatitude, d->parkedLongitude, latitude, longitude);
        if (d->movingSamples >= ::MovingSamplesToTrigger && movedMeters >= ::MinDepartureDistanceMeters) {
            resetGateDeparture();
#ifdef DEBUG
            qDebug() << "MSFSSimConnectPlugin::processGateDepartureSensor: gate departure detected, START recording, speed:" << groundVelocity
                     << "pushback:" << pushbackActive << "moved [m]:" << movedMeters;
#endif
            // Goes through the main window, exactly like the "record" shortcut
            emit actionActivated(FlightSimulatorShortcuts::Action::Record);
        }
    } else {
        // Stopped again (e.g. a short nudge): keep armed, but require sustained movement
        d->movingSamples = 0;
    }
}

void MSFSSimConnectPlugin::emitActiveAction() noexcept
{
    auto elapsed = d->repeatActionElapsedTimer.elapsed();
    if (elapsed < 5 * 1000) {
        d->repeatActionTimer.setInterval(::InitialRepeatActionInterval >> 1);
    } else if (elapsed < 10 * 1000) {
        d->repeatActionTimer.setInterval(::InitialRepeatActionInterval >> 2);
    } else if (elapsed < 15 * 1000) {
        d->repeatActionTimer.setInterval(::InitialRepeatActionInterval >> 3);
    } else if (elapsed < 20 * 1000) {
        d->repeatActionTimer.setInterval(::InitialRepeatActionInterval >> 4);
    }
    emit actionActivated(d->activeAction);
}
