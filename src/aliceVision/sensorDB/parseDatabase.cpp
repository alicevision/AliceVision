// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "parseDatabase.hpp"
#include <aliceVision/sensorDB/Datasheet.hpp>
#include <aliceVision/utils/filesIO.hpp>

#include <boost/algorithm/string.hpp>

#include <vector>
#include <string>
#include <iostream>
#include <filesystem>
#include <algorithm>
#include <cctype>
#include <fstream>

namespace fs = std::filesystem;

namespace aliceVision {
namespace sensorDB {

bool parseDatabase(const std::string& databaseFilePath, std::vector<Datasheet>& databaseStructure)
{
    std::ifstream fileIn(databaseFilePath);
    if (!fileIn || !utils::exists(databaseFilePath) || !fs::is_regular_file(databaseFilePath))
        return false;

    std::string line;
    while (fileIn.good())
    {
        getline(fileIn, line);
        if (!line.empty())
        {
            if (line[0] != '#')
            {
                std::vector<std::string> values;
                boost::split(values, line, boost::is_any_of(";"));

                if (values.size() >= 4)
                {
                    const std::string brand = values[0];
                    const std::string model = values[1];
                    const double sensorWidth = std::stod(values[2]);
                    databaseStructure.emplace_back(brand, model, sensorWidth);
                }
            }
        }
    }
    return true;
}

namespace {

bool isWordChar(unsigned char c) { return !std::ispunct(c) && !std::isspace(c); }

/// Lower case, without punctuation and spaces (same normalization as Datasheet::operator==).
std::string normalize(const std::string& str)
{
    std::string out = boost::algorithm::to_lower_copy(str);
    out.erase(std::remove_if(out.begin(), out.end(), [](unsigned char c) { return !isWordChar(c); }), out.end());
    return out;
}

bool sameBrand(const std::string& normBrandA, const std::string& normBrandB)
{
    return normBrandA == normBrandB || boost::algorithm::starts_with(normBrandA, normBrandB) ||
           boost::algorithm::starts_with(normBrandB, normBrandA);
}

/// True if the normalized character at index @p cut of @p str starts a word of @p str.
/// "Panasonic Lumix DMC-TZ70" cut at "dmctz70": starts a word.
/// "Fujifilm FinePix T200" cut at "xt200": inside "FinePix".
bool startsWord(const std::string& str, std::size_t cut)
{
    std::size_t pos = 0;
    bool inWord = false;
    for (const unsigned char c : str)
    {
        const bool wordChar = isWordChar(c);
        if (wordChar && !inWord && pos == cut)
            return true;
        inWord = wordChar;
        if (wordChar)
            ++pos;
    }
    return pos == cut;
}

}  // namespace

bool getInfo(const std::string& brand, const std::string& model, const std::vector<Datasheet>& databaseStructure, Datasheet& datasheetContent)
{
    const std::string normBrand = normalize(brand);
    const std::string normModel = normalize(model);

    // 1st pass: same model name, the brand being optional in front of the model
    // (EXIF "Canon EOS 5D" or "EOS 5D" both match "Canon;Canon EOS 5D").
    for (const Datasheet& datasheet : databaseStructure)
    {
        const std::string dbBrand = normalize(datasheet._brand);
        if (!sameBrand(dbBrand, normBrand))
            continue;
        const std::string dbModel = normalize(datasheet._model);
        if (dbModel == normModel || dbModel == dbBrand + normModel || dbModel == normBrand + normModel || normModel == dbBrand + dbModel ||
            normModel == normBrand + dbModel)
        {
            datasheetContent = datasheet;
            return true;
        }
    }

    // 2nd pass: one model name ends with the other, starting on a word
    // (EXIF "DMC-TZ70" matches "Panasonic Lumix DMC-TZ70", but EXIF "X-T200" does not match "Fujifilm FinePix T200").
    if (normModel.empty())
        return false;
    for (const Datasheet& datasheet : databaseStructure)
    {
        if (!sameBrand(normalize(datasheet._brand), normBrand))
            continue;
        const std::string dbModel = normalize(datasheet._model);
        if (dbModel.empty())
            continue;
        if ((boost::algorithm::ends_with(dbModel, normModel) && startsWord(datasheet._model, dbModel.size() - normModel.size())) ||
            (boost::algorithm::ends_with(normModel, dbModel) && startsWord(model, normModel.size() - dbModel.size())))
        {
            datasheetContent = datasheet;
            return true;
        }
    }

    return false;
}

}  // namespace sensorDB
}  // namespace aliceVision
