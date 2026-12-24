// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolver.hpp>
#include <aliceVision/cameraInit/serial/SerialOrigin.hpp>

#include <iterator>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <string>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief How images without serial number are grouped.
 */
enum class EGroupCameraFallback
{
    GLOBAL,
    FOLDER,
    IMAGE
};

inline std::string EGroupCameraFallback_enumToString(EGroupCameraFallback strategy)
{
    switch (strategy)
    {
        case EGroupCameraFallback::GLOBAL:
            return "global";
        case EGroupCameraFallback::FOLDER:
            return "folder";
        case EGroupCameraFallback::IMAGE:
            return "image";
    }
    throw std::out_of_range("Invalid GroupCameraFallback type Enum: " + std::to_string(int(strategy)));
}

inline EGroupCameraFallback EGroupCameraFallback_stringToEnum(const std::string& strategy)
{
    if (strategy == "global")
        return EGroupCameraFallback::GLOBAL;
    if (strategy == "folder")
        return EGroupCameraFallback::FOLDER;
    if (strategy == "image")
        return EGroupCameraFallback::IMAGE;
    throw std::out_of_range("Invalid GroupCameraFallback type string " + strategy);
}

inline std::ostream& operator<<(std::ostream& os, EGroupCameraFallback s) { return os << EGroupCameraFallback_enumToString(s); }

inline std::istream& operator>>(std::istream& in, EGroupCameraFallback& s)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    s = EGroupCameraFallback_stringToEnum(token);
    return in;
}

using SerialSource = Source<std::string, ESerialOrigin>;
using SerialResolver = Resolver<std::string, ESerialOrigin>;

/// Serial number from the body and lens serial numbers of the metadata.
class SerialBodyLens : public SerialSource
{
  public:
    std::optional<Resolved<std::string, ESerialOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SerialBodyLens"; }
};

/// Fallback serial number: grouping strategy, make / model and rig ids. Always answers.
class SerialFallback : public SerialSource
{
  public:
    explicit SerialFallback(EGroupCameraFallback strategy)
      : _strategy(strategy)
    {}
    std::optional<Resolved<std::string, ESerialOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SerialFallback"; }

  private:
    EGroupCameraFallback _strategy;
};

}  // namespace cameraInit
}  // namespace aliceVision
