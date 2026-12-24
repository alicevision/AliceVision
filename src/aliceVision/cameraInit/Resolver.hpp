// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolved.hpp>
#include <aliceVision/sfmData/View.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief A source of a value T, which depends on the values Args (already resolved).
 * A source only reads the view and its arguments.
 */
template<class T, class Origin, class... Args>
class Source
{
  public:
    virtual ~Source() = default;

    /// @return the value, or nullopt when this source cannot answer
    virtual std::optional<Resolved<T, Origin>> provide(const sfmData::View& view, const Args&... args) const = 0;

    virtual std::string name() const = 0;
};

/**
 * @brief Ordered list of sources of T: the first one that answers wins.
 */
template<class T, class Origin, class... Args>
class Resolver
{
  public:
    void add(std::unique_ptr<Source<T, Origin, Args...>> source) { _sources.push_back(std::move(source)); }

    std::optional<Resolved<T, Origin>> resolve(const sfmData::View& view, const Args&... args) const
    {
        for (const auto& source : _sources)
        {
            if (auto result = source->provide(view, args...))
            {
                return result;
            }
        }
        return std::nullopt;
    }

    std::vector<std::string> sourceNames() const
    {
        std::vector<std::string> names;
        names.reserve(_sources.size());
        for (const auto& source : _sources)
        {
            names.push_back(source->name());
        }
        return names;
    }

  private:
    std::vector<std::unique_ptr<Source<T, Origin, Args...>>> _sources;
};

}  // namespace cameraInit
}  // namespace aliceVision
