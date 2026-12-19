// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/sensorDB/Datasheet.hpp>

#include <vector>
#include <string>

namespace aliceVision {
namespace sensorDB {

/**
 * @brief Parse the given sensor database
 * @param[in] databaseFilePath The file path of the given database
 * @param[out] databaseStructure The database in memory
 * @return True if ok
 */
bool parseDatabase(const std::string& databaseFilePath, std::vector<Datasheet>& databaseStructure);

/**
 * @brief Get information for the given camera brand / model
 *
 * Names are compared in lower case, without punctuation and spaces, and brands match on a common prefix.
 * A datasheet with the same model name is preferred (the brand may be written in front of the model).
 * Otherwise, a model name ending with the other one is accepted if the common part starts a word:
 * "DMC-TZ70" matches "Panasonic Lumix DMC-TZ70", but "X-T200" does not match "Fujifilm FinePix T200".
 *
 * @param[in] brand The camera brand
 * @param[in] model The camera model
 * @param[in] databaseStructure The database in memory
 * @param[out] datasheetContent The corresponding datasheet
 * @return True if ok
 */
bool getInfo(const std::string& brand, const std::string& model, const std::vector<Datasheet>& databaseStructure, Datasheet& datasheetContent);

}  // namespace sensorDB
}  // namespace aliceVision
