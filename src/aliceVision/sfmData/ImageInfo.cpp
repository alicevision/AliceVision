// This file is part of the AliceVision project.
// Copyright (c) 2023 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "ImageInfo.hpp"

#include <aliceVision/system/Logger.hpp>
#include <boost/algorithm/string.hpp>
#include <aliceVision/numeric/gps.hpp>

namespace aliceVision {
namespace sfmData {

double ImageInfo::getEv() const { return std::log2(1.0 / getCameraExposureSetting().getExposure()); }

std::map<std::string, std::string>::const_iterator ImageInfo::findMetadataIterator(const std::string& name) const
{
    auto it = _metadata.find(name);
    if (it != _metadata.end())
        return it;
    std::string nameLower = name;
    boost::algorithm::to_lower(nameLower);
    for (auto mIt = _metadata.begin(); mIt != _metadata.end(); ++mIt)
    {
        std::string key = mIt->first;
        boost::algorithm::to_lower(key);
        if (key.size() > name.size())
        {
            auto delimiterIt = key.find_last_of("/:");
            if (delimiterIt != std::string::npos)
                key = key.substr(delimiterIt + 1);
        }
        if (key == nameLower)
        {
            return mIt;
        }
    }
    return _metadata.end();
}

bool ImageInfo::hasMetadata(const std::vector<std::string>& names) const
{
    return std::any_of(names.cbegin(), names.cend(), [this](const std::string& name) { return (findMetadataIterator(name) != _metadata.end()); });
}

bool ImageInfo::hasDigitMetadata(const std::vector<std::string>& names, bool isPositive) const
{
    bool hasDigitMetadata = false;
    double value = -1.0;

    for (const std::string& name : names)
    {
        const auto it = findMetadataIterator(name);

        if (it == _metadata.end() || it->second.empty())
        {
            continue;
        }

        try
        {
            value = std::stod(it->second);
            hasDigitMetadata = true;
            break;
        }
        catch (std::exception&)
        {
            value = -1.0;
        }
    }
    return hasDigitMetadata && (!isPositive || (value > 0));
}

const std::string& ImageInfo::getMetadata(const std::vector<std::string>& names) const
{
    static const std::string emptyString;
    for (const std::string& name : names)
    {
        const auto it = findMetadataIterator(name);
        if (it != _metadata.end())
            return it->second;
    }
    return emptyString;
}

double ImageInfo::readRealNumber(const std::string& str) const
{
    try
    {
        std::smatch m;
        std::regex pattern_frac("([0-9]+)\\/([0-9]+)");

        if (!std::regex_search(str, m, pattern_frac))
        {
            return std::stod(str);
        }

        const int num = std::stoi(m[1].str());
        const int denum = std::stoi(m[2].str());

        if (denum != 0)
            return double(num) / double(denum);
        else
            return 0.0;
    }
    catch (std::exception&)
    {
        return -1.0;
    }
}

double ImageInfo::getDoubleMetadata(const std::vector<std::string>& names) const
{
    const std::string value = getMetadata(names);
    if (value.empty())
        return -1.0;
    return readRealNumber(value);
}

bool ImageInfo::getDoubleMetadata(const std::vector<std::string>& names, double& val) const
{
    const std::string value = getMetadata(names);
    if (value.empty())
        return false;
    val = readRealNumber(value);
    return true;
}

int ImageInfo::getIntMetadata(const std::vector<std::string>& names) const
{
    const std::string value = getMetadata(names);
    if (value.empty())
        return -1;
    try
    {
        return std::stoi(value);
    }
    catch (std::exception&)
    {
        return -1;
    }
}

bool ImageInfo::hasGpsMetadata() const
{
    const auto tags = GPSExifTags::all();
    return std::all_of(tags.cbegin(), tags.cend(), [this](const std::string& t) { return hasMetadata({t}); });
}

Vec3 ImageInfo::getGpsPositionFromMetadata() const
{
    const auto gps = getGpsPositionWGS84FromMetadata();
    return WGS84ToCartesian(gps);
}

void ImageInfo::getGpsPositionWGS84FromMetadata(double& lat, double& lon, double& alt) const
{
    const auto& meta = getMetadata();
    const auto gpsLat = meta.at(GPSExifTags::latitude());
    const auto gpsLatRef = meta.at(GPSExifTags::latitudeRef());
    lat = parseGPSFromString(gpsLat, gpsLatRef);

    const auto gpsLon = meta.at(GPSExifTags::longitude());
    const auto gpsLonRef = meta.at(GPSExifTags::longitudeRef());
    lon = parseGPSFromString(gpsLon, gpsLonRef);

    const auto gpsAlt = meta.at(GPSExifTags::altitude());
    const auto gpsAltRef = meta.at(GPSExifTags::altitudeRef());
    alt = parseAltitudeFromString(gpsAlt, gpsAltRef);
}

Vec3 ImageInfo::getGpsPositionWGS84FromMetadata() const
{
    double lat{0};
    double lon{0};
    double alt{0};
    getGpsPositionWGS84FromMetadata(lat, lon, alt);

    return {lat, lon, alt};
}

double ImageInfo::getMetadataFocalLengthIn35mm() const
{
    double focalIn35mm = getDoubleMetadata({"Exif:FocalLengthIn35mmFilm", "FocalLengthIn35mmFilm"});
    if (focalIn35mm == -1)
    {
        // Sony metadata: the 35mm focal length equivalent is provided in meters.
        const double sonyFocal = getDoubleMetadata({"LensZoom35mmStillCameraEquivalent"});
        if (sonyFocal != -1)
        {
            focalIn35mm = sonyFocal * 1000;
        }
    }
    return focalIn35mm;
}

double ImageInfo::getMetadataFocalLength() const
{
    double focalLength = getDoubleMetadata({"Exif:FocalLength", "focalLength", "focal length", "lens_focal_length", "focal_length", "camera_focal"});

    if (focalLength == -1)
    {
        // Sony metadata: the focal length is provided in meters
        focalLength = getDoubleMetadata({"LensZoomActualFocalLength"});
        if (focalLength != -1)
        {
            ALICEVISION_LOG_DEBUG("Used Sony metadata 'LensZoomActualFocalLength'. The retrieved focal length ("
                                    << focalLength << ") is in meters and will be multiplied by 1000.");
            focalLength *= 1000;
        }
    }

    // 32767 = (2^15 - 1) - Maximum of a signed short: means there is no available focal length
    // 4294967295 = (2^32 - 1) - Maximum of a signed integer: means there is no available focal length
    //   -> might be truncated and/or rounded up to 4.29497e+06
    else if (focalLength == USHRT_MAX || focalLength == SHRT_MAX || focalLength == UINT_MAX || focalLength == INT_MAX || focalLength == 4294970)
    {
        focalLength = -1;
    }

    // For DJI drones, the focal length may be expressed as a list (e.g. [50000,1000])
    std::string focalLengthList = getMetadata({"focal_length"});
    std::string focalLengthStr = "";
    std::string focalLengthDividerStr = "";

    if (!focalLengthList.empty() && focalLengthList.find("[") == 0 && focalLengthList.find("]") == focalLengthList.size() - 1)
    {
        ALICEVISION_LOG_DEBUG("Used DJI drones metadata 'focal_length'. The retrieved focal length ("
                                << focalLengthList << ") will have its first term divided by its second term.");
        std::size_t delimiterPosition = focalLengthList.find(",");
        if (delimiterPosition != std::string::npos)
        {
            focalLengthStr = focalLengthList.substr(1, delimiterPosition - 1);
            focalLengthDividerStr = focalLengthList.substr(delimiterPosition + 1, focalLengthList.size() - delimiterPosition - 2);
        }

        // Focal length is provided in µm, hence the required division
        double uf = 0.0;
        bool valid = true;

        try
        {
            uf = std::stod(focalLengthStr) / std::stod(focalLengthDividerStr);
        }
        catch(const std::exception& e)
        {
            valid = false;
        }
        
        if (valid) 
        {
            focalLength = uf;
        }
    }

    // Might be available and more precise (especially if the focal length was initially retrieved from a string)
    double nominalFocalLength = getDoubleMetadata({"AxialNominalFocalLength", "axialNominalFocalLength"});
    if (nominalFocalLength != -1)
    {
        ALICEVISION_LOG_DEBUG("Used ARRI metadata 'AxialNominalFocalLength'. The retrieved focal length ("
                                << nominalFocalLength << ") will need to be converted from mm or µm.");
        // For ARRI camera, the axial nominal focal length might either be available as mm or µm.
        // We assume that if the result is larger than 9999, then the unit cannot be mm
        if (nominalFocalLength > 9999)
        {
            nominalFocalLength /= 1000;
        }
        focalLength = nominalFocalLength;
    }

    return focalLength;
}

}  // namespace sfmData
}  // namespace aliceVision
