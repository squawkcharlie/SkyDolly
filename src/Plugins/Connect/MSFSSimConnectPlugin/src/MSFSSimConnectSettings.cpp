/**
 * Sky Dolly - The Black Sheep for Your Flight Recordings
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
#include <memory>

#include <QString>
#ifdef DEBUG
#include <QDebug>
#endif

#include <Kernel/Enum.h>
#include <Kernel/File.h>
#include <Kernel/Settings.h>
#include <PluginManager/Connect/ConnectPluginBaseSettings.h>
#include "MSFSSimConnectSettings.h"

namespace
{
    // Keys
    constexpr const char *ConnectionTypeKey {"ConnectionType"};
    constexpr const char *AutoRecordOnGateDepartureKey {"AutoRecordOnGateDeparture"};
    constexpr const char *FollowSimulatorPauseKey {"FollowSimulatorPause"};
    constexpr const char *GroundAltitudeCorrectionKey {"GroundAltitudeCorrection"};
    constexpr const char *AiGroundPlacementKey {"AiGroundPlacement"};

    // Defaults
    constexpr auto DefaultConnectionType {MSFSSimConnectSettings::ConnectionType::Pipe};
    constexpr bool DefaultAutoRecordOnGateDeparture {false};
    constexpr bool DefaultFollowSimulatorPause {true};
    constexpr bool DefaultGroundAltitudeCorrection {false};
    constexpr bool DefaultAiGroundPlacement {true};
}

struct MSFSSimConnectSettingsPrivate
{
    MSFSSimConnectSettingsPrivate()
        : connectionType {File::hasSimConnectConfiguration() ? ::DefaultConnectionType : MSFSSimConnectSettings::ConnectionType::Pipe}
    {}

    MSFSSimConnectSettings::ConnectionType connectionType;
    bool autoRecordOnGateDeparture {::DefaultAutoRecordOnGateDeparture};
    bool followSimulatorPause {::DefaultFollowSimulatorPause};
    bool groundAltitudeCorrection {::DefaultGroundAltitudeCorrection};
    bool aiGroundPlacement {::DefaultAiGroundPlacement};
};

// PUBLIC

MSFSSimConnectSettings::MSFSSimConnectSettings() noexcept
    : ConnectPluginBaseSettings(),
    d {std::make_unique<MSFSSimConnectSettingsPrivate>()}
{}

MSFSSimConnectSettings::~MSFSSimConnectSettings()
{
#ifdef DEBUG
    qDebug() << "MSFSSimConnectSettings::~MSFSSimConnectSettings: DELETED";
#endif
}

MSFSSimConnectSettings::ConnectionType MSFSSimConnectSettings::getConnectionType() const noexcept
{
    return d->connectionType;
}

void MSFSSimConnectSettings::setConnectionType(ConnectionType connectionType) noexcept
{
    if (d->connectionType != connectionType) {
        d->connectionType = connectionType;
        emit changed(Connect::Mode::Reconnect);
    }
}

bool MSFSSimConnectSettings::isAutoRecordOnGateDepartureEnabled() const noexcept
{
    return d->autoRecordOnGateDeparture;
}

void MSFSSimConnectSettings::setAutoRecordOnGateDepartureEnabled(bool enable) noexcept
{
    if (d->autoRecordOnGateDeparture != enable) {
        d->autoRecordOnGateDeparture = enable;
        // Make sure that we are connected, as we need to monitor the aircraft
        emit changed(Connect::Mode::SetupOnly);
    }
}

bool MSFSSimConnectSettings::isFollowSimulatorPauseEnabled() const noexcept
{
    return d->followSimulatorPause;
}

void MSFSSimConnectSettings::setFollowSimulatorPauseEnabled(bool enable) noexcept
{
    if (d->followSimulatorPause != enable) {
        d->followSimulatorPause = enable;
        emit changed(Connect::Mode::SetupOnly);
    }
}

bool MSFSSimConnectSettings::isGroundAltitudeCorrectionEnabled() const noexcept
{
    return d->groundAltitudeCorrection;
}

void MSFSSimConnectSettings::setGroundAltitudeCorrectionEnabled(bool enable) noexcept
{
    if (d->groundAltitudeCorrection != enable) {
        d->groundAltitudeCorrection = enable;
        emit changed(Connect::Mode::SetupOnly);
    }
}

bool MSFSSimConnectSettings::isAiGroundPlacementEnabled() const noexcept
{
    return d->aiGroundPlacement;
}

void MSFSSimConnectSettings::setAiGroundPlacementEnabled(bool enable) noexcept
{
    if (d->aiGroundPlacement != enable) {
        d->aiGroundPlacement = enable;
        emit changed(Connect::Mode::SetupOnly);
    }
}

// PROTECTED

void MSFSSimConnectSettings::addSettingsExtn(Settings::KeyValues &keyValues) const noexcept
{
    Settings::KeyValue keyValue;

    keyValue.first = QString::fromLatin1(::ConnectionTypeKey);
    keyValue.second = Enum::underly(d->connectionType);
    keyValues.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::AutoRecordOnGateDepartureKey);
    keyValue.second = d->autoRecordOnGateDeparture;
    keyValues.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::FollowSimulatorPauseKey);
    keyValue.second = d->followSimulatorPause;
    keyValues.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::GroundAltitudeCorrectionKey);
    keyValue.second = d->groundAltitudeCorrection;
    keyValues.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::AiGroundPlacementKey);
    keyValue.second = d->aiGroundPlacement;
    keyValues.push_back(keyValue);
}

void MSFSSimConnectSettings::addKeysWithDefaultsExtn(Settings::KeysWithDefaults &keysWithDefaults) const noexcept
{
    Settings::KeyValue keyValue;

    keyValue.first = QString::fromLatin1(::ConnectionTypeKey);
    keyValue.second = Enum::underly(::DefaultConnectionType);
    keysWithDefaults.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::AutoRecordOnGateDepartureKey);
    keyValue.second = ::DefaultAutoRecordOnGateDeparture;
    keysWithDefaults.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::FollowSimulatorPauseKey);
    keyValue.second = ::DefaultFollowSimulatorPause;
    keysWithDefaults.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::GroundAltitudeCorrectionKey);
    keyValue.second = ::DefaultGroundAltitudeCorrection;
    keysWithDefaults.push_back(keyValue);

    keyValue.first = QString::fromLatin1(::AiGroundPlacementKey);
    keyValue.second = ::DefaultAiGroundPlacement;
    keysWithDefaults.push_back(keyValue);
}

void MSFSSimConnectSettings::restoreSettingsExtn(const Settings::ValuesByKey &valuesByKey) noexcept
{
    bool ok {true};
    auto enumValue = valuesByKey.at(QString::fromLatin1(::ConnectionTypeKey)).toInt(&ok);
    d->connectionType = ok && Enum::contains<ConnectionType>(enumValue) ? static_cast<ConnectionType>(enumValue) : ::DefaultConnectionType;
    d->autoRecordOnGateDeparture = valuesByKey.at(QString::fromLatin1(::AutoRecordOnGateDepartureKey)).toBool();
    d->followSimulatorPause = valuesByKey.at(QString::fromLatin1(::FollowSimulatorPauseKey)).toBool();
    d->groundAltitudeCorrection = valuesByKey.at(QString::fromLatin1(::GroundAltitudeCorrectionKey)).toBool();
    d->aiGroundPlacement = valuesByKey.at(QString::fromLatin1(::AiGroundPlacementKey)).toBool();
}

void MSFSSimConnectSettings::restoreDefaultsExtn() noexcept
{
    d->connectionType = ::DefaultConnectionType;
    d->autoRecordOnGateDeparture = ::DefaultAutoRecordOnGateDeparture;
    d->followSimulatorPause = ::DefaultFollowSimulatorPause;
    d->groundAltitudeCorrection = ::DefaultGroundAltitudeCorrection;
    d->aiGroundPlacement = ::DefaultAiGroundPlacement;
}
