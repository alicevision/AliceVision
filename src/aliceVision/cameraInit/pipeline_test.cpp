// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/PipelineFactory.hpp>
#include <aliceVision/camera/IntrinsicScaleOffsetDisto.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>

#define BOOST_TEST_MODULE cameraInitPipeline

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

const std::vector<sensorDB::Datasheet> db = {sensorDB::Datasheet("Canon", "Canon EOS 5D", 35.8)};

sfmData::View makeView(std::size_t w, std::size_t h)
{
    sfmData::View v;
    v.getImage().setImagePath("/a/b/img.jpg");
    v.getImage().setWidth(w);
    v.getImage().setHeight(h);
    return v;
}

double fx(const IntrinsicResult& r)
{
    const auto sc = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(r.intrinsic);
    BOOST_REQUIRE(sc);
    return sc->getScale().x();
}

bool contains(const std::vector<std::string>& lines, const std::string& s)
{
    for (const auto& l : lines)
    {
        if (l.find(s) != std::string::npos)
            return true;
    }
    return false;
}

/// Options set as KeyframeSelector::createIntrinsic does (focal length and sensor width <= 0: not provided).
Options keyframeOptions(double focalMm, double sensorWidth)
{
    Options o;
    o.providedFocalMm = focalMm;
    o.providedSensorWidth = sensorWidth;
    o.providedInitMode = sensorWidth > 0 ? camera::EInitMode::ESTIMATED : camera::EInitMode::UNKNOWN;
    return o;
}

/// A real single-profile LCP file (Adobe Camera Raw database, Leica SUMMICRON-R 35 mm f2, perspective model).
const char* const leicaLcp = R"lcp(<x:xmpmeta xmlns:x="adobe:ns:meta/" x:xmptk="Adobe XMP Core 5.5-c002 1.148022, 2012/07/15-18:06:45 (debug)">
 <rdf:RDF xmlns:rdf="http://www.w3.org/1999/02/22-rdf-syntax-ns#">
  <rdf:Description rdf:about=""
    xmlns:photoshop="http://ns.adobe.com/photoshop/1.0/"
    xmlns:stCamera="http://ns.adobe.com/photoshop/1.0/camera-profile">
   <photoshop:CameraProfiles>
    <rdf:Seq>
     <rdf:li>
      <rdf:Description
       stCamera:Author="Leica Camera AG"
       stCamera:Make="Leica Camera AG"
       stCamera:CameraRawProfile="True"
       stCamera:CameraPrettyName="Leica Camera AG"
       stCamera:LensPrettyName="Leica SUMMICRON-R 35 mm f/2"
       stCamera:ProfileName="Adobe (Leica SUMMICRON-R 35 mm f/2)"
       stCamera:SensorFormatFactor="1"
       stCamera:FocalLength="35"
       stCamera:FocusDistance="10000"
       stCamera:ApertureValue="6">
      <stCamera:PerspectiveModel
       stCamera:Version="2"
       stCamera:ResidualMeanError="0.000014"
       stCamera:ResidualStandardDeviation="0.00001"
       stCamera:RadialDistortParam1="-0.085312"
       stCamera:RadialDistortParam2="0.110327"
       stCamera:RadialDistortParam3="0.040714"/>
      </rdf:Description>
     </rdf:li>
    </rdf:Seq>
   </photoshop:CameraProfiles>
  </rdf:Description>
 </rdf:RDF>
</x:xmpmeta>
)lcp";

/// Temporary folder holding the single LCP file above, removed at destruction.
struct LcpFolder
{
    std::filesystem::path path;
    LcpFolder()
    {
        path = std::filesystem::temp_directory_path() / ("cameraInit_pipeline_test_lcp_" + std::to_string(std::random_device()()));
        std::filesystem::create_directories(path);
        std::ofstream(path / "leica.lcp") << leicaLcp;
    }
    ~LcpFolder() { std::filesystem::remove_all(path); }
};

}  // namespace

BOOST_AUTO_TEST_CASE(noLcpNoLcpSources)
{
    const auto p = PipelineFactory::createIntrinsicPipeline(Options(), Databases());
    BOOST_CHECK(!contains(p.describe(), "Lcp"));
}

BOOST_AUTO_TEST_CASE(noFovNoFovSource)
{
    const auto p = PipelineFactory::createIntrinsicPipeline(Options(), Databases());
    BOOST_CHECK(!contains(p.describe(), "Fov"));
    BOOST_CHECK(!contains(p.describe(), "SensorProvided"));
    BOOST_CHECK(!contains(p.describe(), "SensorFromDatabase"));
}

BOOST_AUTO_TEST_CASE(endToEndCanon)
{
    Databases dbs;
    dbs.sensors = &db;
    const auto p = PipelineFactory::createIntrinsicPipeline(Options(), dbs);
    auto v = makeView(4368, 2912);
    v.getImage().addMetadata("Make", "Canon");
    v.getImage().addMetadata("Model", "Canon EOS 5D");
    v.getImage().addMetadata("Exif:FocalLength", "50");
    const auto r = p.run(v);
    BOOST_CHECK(r.sensorOrigin == ESensorOrigin::Database);
    BOOST_REQUIRE(r.focalOrigin.has_value());
    BOOST_CHECK(*r.focalOrigin == EFocalOrigin::Exif);
    BOOST_REQUIRE(r.intrinsic);
    BOOST_CHECK(r.intrinsic->getInitializationMode() == camera::EInitMode::ESTIMATED);
    BOOST_CHECK(r.intrinsic->getType() == camera::EINTRINSIC::PINHOLE_CAMERA);
    const auto d = std::dynamic_pointer_cast<camera::IntrinsicScaleOffsetDisto>(r.intrinsic);
    BOOST_REQUIRE(d);
    BOOST_CHECK_EQUAL(d->getDistortionParamsSize(), 3u);  // radial K3
    BOOST_CHECK_CLOSE(fx(r), 50.0 / 35.8 * 4368.0, 1e-6);
}

BOOST_AUTO_TEST_CASE(endToEndNoMetadataFov45)
{
    Options o;
    o.defaultFieldOfView = 45.0;
    const auto p = PipelineFactory::createIntrinsicPipeline(o, Databases());
    const auto r = p.run(makeView(6000, 4000));
    BOOST_CHECK(r.sensorOrigin == ESensorOrigin::Default);
    BOOST_REQUIRE(r.focalOrigin.has_value());
    BOOST_CHECK(*r.focalOrigin == EFocalOrigin::UserFov);
    BOOST_CHECK(r.intrinsic->getInitializationMode() == camera::EInitMode::UNKNOWN);
    const double focalMm = 0.5 / std::tan(22.5 * M_PI / 180.0) * 36.0;
    BOOST_CHECK_CLOSE(fx(r), focalMm / 36.0 * 6000.0, 1e-6);
}

BOOST_AUTO_TEST_CASE(noFocalAtAll)
{
    const auto p = PipelineFactory::createIntrinsicPipeline(Options(), Databases());
    const auto r = p.run(makeView(6000, 4000));
    BOOST_REQUIRE(r.intrinsic);
    BOOST_CHECK(fx(r) <= 0.0);
    BOOST_CHECK(!r.focalOrigin.has_value());
}

BOOST_AUTO_TEST_CASE(userModelBeatsFisheyeFov)
{
    Options o;
    o.defaultFieldOfView = 120.0;
    o.defaultCameraModel = camera::EINTRINSIC::PINHOLE_CAMERA;
    o.defaultDistortionModel = camera::EDISTORTION::DISTORTION_RADIALK3;
    auto r = PipelineFactory::createIntrinsicPipeline(o, Databases()).run(makeView(6000, 4000));
    auto d = std::dynamic_pointer_cast<camera::IntrinsicScaleOffsetDisto>(r.intrinsic);
    BOOST_REQUIRE(d);
    BOOST_CHECK_EQUAL(d->getDistortionParamsSize(), 3u);  // radial K3
    BOOST_CHECK(contains(PipelineFactory::createIntrinsicPipeline(o, Databases()).describe(), "ModelUserDefault"));

    o.defaultCameraModel = camera::EINTRINSIC::UNKNOWN;
    r = PipelineFactory::createIntrinsicPipeline(o, Databases()).run(makeView(6000, 4000));
    d = std::dynamic_pointer_cast<camera::IntrinsicScaleOffsetDisto>(r.intrinsic);
    BOOST_REQUIRE(d);
    BOOST_CHECK_EQUAL(d->getDistortionParamsSize(), 4u);  // fisheye
}

BOOST_AUTO_TEST_CASE(goProIsFisheyeWithPreset)
{
    auto v = makeView(4000, 3000);
    v.getImage().addMetadata("Make", "GoPro");
    v.getImage().addMetadata("Exif:FocalLength", "3");

    Options o;
    auto r = PipelineFactory::createIntrinsicPipeline(o, Databases()).run(v);
    auto d = std::dynamic_pointer_cast<camera::IntrinsicScaleOffsetDisto>(r.intrinsic);
    BOOST_REQUIRE(d);
    BOOST_REQUIRE_EQUAL(d->getDistortionParamsSize(), 4u);  // fisheye
    const std::vector<double> preset{0.0524, 0.0094, -0.0037, -0.0004};
    for (std::size_t i = 0; i < preset.size(); ++i)
        BOOST_CHECK_CLOSE(d->getDistortionParams()[i], preset[i], 1e-9);
    BOOST_CHECK(d->getDistortionInitializationMode() == camera::EInitMode::ESTIMATED);

    // an explicit user camera model still wins
    o.defaultCameraModel = camera::EINTRINSIC::PINHOLE_CAMERA;
    o.defaultDistortionModel = camera::EDISTORTION::DISTORTION_RADIALK3;
    r = PipelineFactory::createIntrinsicPipeline(o, Databases()).run(v);
    d = std::dynamic_pointer_cast<camera::IntrinsicScaleOffsetDisto>(r.intrinsic);
    BOOST_REQUIRE(d);
    BOOST_CHECK_EQUAL(d->getDistortionParamsSize(), 3u);  // radial K3
}

BOOST_AUTO_TEST_CASE(providedSensorExifFocal)
{
    Options o;
    o.providedSensorWidth = 6.17;
    const auto p = PipelineFactory::createIntrinsicPipeline(o, Databases());
    auto v = makeView(4000, 3000);
    v.getImage().addMetadata("Exif:FocalLength", "4.25");
    const auto r = p.run(v);
    BOOST_CHECK(r.sensorOrigin == ESensorOrigin::Provided);
    BOOST_REQUIRE(r.focalOrigin.has_value());
    BOOST_CHECK(*r.focalOrigin == EFocalOrigin::Exif);
    BOOST_CHECK(r.intrinsic->getInitializationMode() == camera::EInitMode::ESTIMATED);
    BOOST_CHECK_CLOSE(fx(r), 4.25 / 6.17 * 4000.0, 1e-6);
}

// KeyframeSelector: provided focal, no sensor width -> sensor from the metadata (here the 36mm fallback), UNKNOWN mode
BOOST_AUTO_TEST_CASE(keyframeProvidedFocalOnly)
{
    const auto p = PipelineFactory::createIntrinsicPipeline(keyframeOptions(50.0, -1.0), Databases());
    BOOST_CHECK(!contains(p.describe(), "SensorProvided"));
    auto v = makeView(6000, 4000);
    v.getImage().addMetadata("Exif:FocalLength", "24");  // ignored: the provided focal wins
    const auto r = p.run(v);
    BOOST_CHECK(r.sensorOrigin == ESensorOrigin::Default);
    BOOST_REQUIRE(r.focalOrigin.has_value());
    BOOST_CHECK(*r.focalOrigin == EFocalOrigin::Provided);
    BOOST_CHECK(r.intrinsic->getInitializationMode() == camera::EInitMode::UNKNOWN);
    BOOST_CHECK_CLOSE(r.intrinsic->sensorWidth(), 36.0, 1e-9);
    BOOST_CHECK_CLOSE(fx(r), 50.0 / 36.0 * 6000.0, 1e-6);

    // with a sensor read from the 35mm equivalent: still UNKNOWN (the focal is not an Exif one)
    auto v35 = makeView(6000, 4000);
    v35.getImage().addMetadata("Exif:FocalLength", "24");
    v35.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "36");
    const auto r35 = p.run(v35);
    BOOST_CHECK(r35.sensorOrigin == ESensorOrigin::Exif35mm);
    BOOST_CHECK(*r35.focalOrigin == EFocalOrigin::Provided);
    BOOST_CHECK(r35.intrinsic->getInitializationMode() == camera::EInitMode::UNKNOWN);
}

// KeyframeSelector: provided sensor width, no focal, Exif focal -> ESTIMATED
BOOST_AUTO_TEST_CASE(keyframeProvidedSensorExifFocal)
{
    const auto p = PipelineFactory::createIntrinsicPipeline(keyframeOptions(0.0, 6.17), Databases());
    BOOST_CHECK(!contains(p.describe(), "FocalProvided"));
    auto v = makeView(4000, 3000);
    v.getImage().addMetadata("Exif:FocalLength", "4.25");
    const auto r = p.run(v);
    BOOST_CHECK(r.sensorOrigin == ESensorOrigin::Provided);
    BOOST_REQUIRE(r.focalOrigin.has_value());
    BOOST_CHECK(*r.focalOrigin == EFocalOrigin::Exif);
    BOOST_CHECK(r.intrinsic->getInitializationMode() == camera::EInitMode::ESTIMATED);
    BOOST_CHECK_CLOSE(fx(r), 4.25 / 6.17 * 4000.0, 1e-6);
}

// KeyframeSelector: focal and sensor width provided -> providedInitMode (ESTIMATED)
BOOST_AUTO_TEST_CASE(keyframeBothProvided)
{
    const auto p = PipelineFactory::createIntrinsicPipeline(keyframeOptions(4.25, 6.17), Databases());
    const auto r = p.run(makeView(4000, 3000));
    BOOST_CHECK(r.sensorOrigin == ESensorOrigin::Provided);
    BOOST_REQUIRE(r.focalOrigin.has_value());
    BOOST_CHECK(*r.focalOrigin == EFocalOrigin::Provided);
    BOOST_CHECK(r.intrinsic->getInitializationMode() == camera::EInitMode::ESTIMATED);
    BOOST_CHECK_CLOSE(fx(r), 4.25 / 6.17 * 4000.0, 1e-6);

    // providedInitMode is used only when both are provided
    Options o = keyframeOptions(4.25, 6.17);
    o.providedInitMode = camera::EInitMode::CALIBRATED;
    BOOST_CHECK(PipelineFactory::createIntrinsicPipeline(o, Databases()).run(makeView(4000, 3000)).intrinsic->getInitializationMode() ==
                camera::EInitMode::CALIBRATED);
}

// KeyframeSelector: sensor height = provided width / image ratio (landscape and portrait)
BOOST_AUTO_TEST_CASE(keyframeSensorHeightFromRatio)
{
    const auto p = PipelineFactory::createIntrinsicPipeline(keyframeOptions(4.25, 6.17), Databases());
    BOOST_CHECK_CLOSE(p.run(makeView(4000, 3000)).intrinsic->sensorHeight(), 6.17 * 3.0 / 4.0, 1e-9);
    BOOST_CHECK_CLOSE(p.run(makeView(3000, 4000)).intrinsic->sensorHeight(), 6.17 * 3.0 / 4.0, 1e-9);
    BOOST_CHECK_CLOSE(p.run(makeView(1920, 1080)).intrinsic->sensorHeight(), 6.17 * 1080.0 / 1920.0, 1e-9);
}

// The LCP profile is evaluated only at a focal read from the image or provided, never at a user default focal / FOV
BOOST_AUTO_TEST_CASE(lensNotEvaluatedAtUserDefaultFocal)
{
    const LcpFolder folder;
    LCPdatabase lcpDb(folder.path.string());
    BOOST_REQUIRE_EQUAL(lcpDb.size(), 1u);
    Databases dbs;
    dbs.lcp = &lcpDb;

    Options o;
    o.defaultFieldOfView = 45.0;
    o.defaultFocalLength = 35.0;
    const auto p = PipelineFactory::createIntrinsicPipeline(o, dbs);

    // Exif focal: the single profile of the database is evaluated
    auto exif = makeView(6000, 4000);
    exif.getImage().addMetadata("Exif:FocalLength", "35");
    const auto rExif = p.run(exif);
    BOOST_CHECK(*rExif.focalOrigin == EFocalOrigin::Exif);
    BOOST_REQUIRE(rExif.lensProfile.has_value());
    BOOST_CHECK(!rExif.lensProfile->isEmpty());

    // focal from the user FOV: no focal given to the lens resolver, so no profile
    const auto rFov = p.run(makeView(6000, 4000));
    BOOST_CHECK(*rFov.focalOrigin == EFocalOrigin::UserFov);
    BOOST_CHECK(!rFov.lensProfile.has_value());
    BOOST_CHECK(rFov.intrinsic->getDistortionInitializationMode() == camera::EInitMode::NONE);

    // focal from the user focal length: same
    o.defaultFieldOfView = -1.0;
    const auto rFocal = PipelineFactory::createIntrinsicPipeline(o, dbs).run(makeView(6000, 4000));
    BOOST_CHECK(*rFocal.focalOrigin == EFocalOrigin::UserFocal);
    BOOST_CHECK(!rFocal.lensProfile.has_value());

    // provided focal (KeyframeSelector): evaluated
    Options k = keyframeOptions(35.0, -1.0);
    const auto rProvided = PipelineFactory::createIntrinsicPipeline(k, dbs).run(makeView(6000, 4000));
    BOOST_CHECK(*rProvided.focalOrigin == EFocalOrigin::Provided);
    BOOST_CHECK(rProvided.lensProfile.has_value());
}
