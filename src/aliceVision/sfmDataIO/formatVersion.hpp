// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/sfmDataIO/sfmDataIO.hpp>
#include <aliceVision/version.hpp>

#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace aliceVision {
namespace sfmDataIO {

/**
 * @brief Version of the file layout written by this library, the only one the readers know.
 */
inline Version currentFormatVersion()
{
    return Version(ALICEVISION_SFMDATAIO_VERSION_MAJOR, ALICEVISION_SFMDATAIO_VERSION_MINOR, ALICEVISION_SFMDATAIO_VERSION_REVISION);
}

/**
 * @brief Conversion of a record from the layout preceding a version to the layout of this version.
 *
 * A migration describes the layout of its own target version, not the current one: once released, it must not be edited.
 */
template<class Record>
class IMigration
{
  public:
    virtual ~IMigration() = default;

    /**
     * @brief Version whose layout is produced by this migration
     */
    virtual Version target() const = 0;

    /**
     * @brief Convert a record to the layout of the target version
     * @param[in,out] record The record, with the layout preceding the target version
     */
    virtual void apply(Record& record) const = 0;
};

/**
 * @brief Ordered list of migrations upgrading a record to the current layout, one version at a time.
 *
 * Versions which do not require any conversion have no migration.
 */
template<class Record>
class MigrationChain
{
  public:
    /**
     * @brief Append a migration, which must be more recent than the previous ones
     * @throw std::logic_error if the migrations are not ordered, or if this one is more recent than the library
     */
    template<class Migration>
    MigrationChain& add()
    {
        auto migration = std::make_unique<const Migration>();

        if (!_migrations.empty() && !(_migrations.back()->target() < migration->target()))
        {
            throw std::logic_error("Format migrations must be sorted by strictly increasing version");
        }

        if (currentFormatVersion() < migration->target())
        {
            throw std::logic_error("Format migration is more recent than the library format version");
        }

        _migrations.push_back(std::move(migration));
        return *this;
    }

    /**
     * @brief Run every migration more recent than the version of the record
     * @param[in] from The version of the file the record comes from
     * @param[in,out] record The record to upgrade
     */
    void apply(const Version& from, Record& record) const
    {
        for (const auto& migration : _migrations)
        {
            if (from < migration->target())
            {
                migration->apply(record);
            }
        }
    }

  private:
    std::vector<std::unique_ptr<const IMigration<Record>>> _migrations;
};

}  // namespace sfmDataIO
}  // namespace aliceVision
