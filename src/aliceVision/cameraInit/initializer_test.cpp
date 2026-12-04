// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/IntrinsicInitializer.hpp>
#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/camera/IntrinsicScaleOffset.hpp>

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

#define BOOST_TEST_MODULE cameraInitInitializer

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

const std::vector<sensorDB::Datasheet> db = {sensorDB::Datasheet("Canon", "Canon EOS 5D", 35.8)};

std::shared_ptr<sfmData::View> addView(sfmData::SfMData& sfmData, IndexT viewId, const std::string& path, const std::string& focal = "50")
{
    auto v = std::make_shared<sfmData::View>();
    v->setViewId(viewId);
    v->getImage().setImagePath(path);
    v->getImage().setWidth(4368);
    v->getImage().setHeight(2912);
    v->getImage().addMetadata("Make", "Canon");
    v->getImage().addMetadata("Model", "Canon EOS 5D");
    if (!focal.empty())
        v->getImage().addMetadata("Exif:FocalLength", focal);
    sfmData.getViews().emplace(viewId, v);
    return v;
}

/// Initializes the views in the given order of view ids (all views if empty), then inserts the intrinsics in view order, as main does.
std::vector<IntrinsicResult> initializeAll(const IntrinsicInitializer& initializer, sfmData::SfMData& sfmData, std::vector<IndexT> callOrder = {})
{
    std::vector<const sfmData::View*> views;
    std::map<IndexT, std::size_t> indexOf;
    for (auto& [id, view] : sfmData.getViews())
    {
        indexOf[id] = views.size();
        views.push_back(view.get());
        if (std::find(callOrder.begin(), callOrder.end(), id) == callOrder.end())
            callOrder.push_back(id);
    }

    std::vector<IntrinsicResult> results(views.size());
    for (const IndexT viewId : callOrder)
        results[indexOf.at(viewId)] = initializer.initialize(sfmData.getView(viewId), sfmData);

    IntrinsicInitializer::insertIntrinsics(sfmData, views, results);
    return results;
}

Databases canonDb()
{
    Databases d;
    d.sensors = &db;
    return d;
}

double focalOf(const std::shared_ptr<camera::IntrinsicBase>& intrinsic)
{
    const auto sc = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(intrinsic);
    BOOST_REQUIRE(sc);
    return sc->getScale().x();
}

}  // namespace

BOOST_AUTO_TEST_CASE(existingIntrinsicUntouched)
{
    sfmData::SfMData sfmData;
    auto v = addView(sfmData, 1, "/a/img1.jpg");
    auto existing = std::make_shared<camera::Pinhole>(4368, 2912, 1234.0, 1234.0, 0.0, 0.0);
    sfmData.getIntrinsics().emplace(77, existing);
    v->setIntrinsicId(77);

    const IntrinsicInitializer initializer(Options(), canonDb());
    const IntrinsicResult r = initializer.initialize(*v, sfmData);

    BOOST_CHECK(r.existingKept);
    BOOST_CHECK(r.intrinsic == existing);
    BOOST_CHECK_EQUAL(r.key, 77);
    BOOST_REQUIRE(r.focalOrigin.has_value());
    BOOST_CHECK(*r.focalOrigin == EFocalOrigin::Provided);
    BOOST_CHECK_EQUAL(v->getIntrinsicId(), 77);
    BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), 1);
    BOOST_CHECK(sfmData.getIntrinsicSharedPtr(77) == existing);
}

BOOST_AUTO_TEST_CASE(existingIntrinsicWithoutFocalRebuiltKeepsId)
{
    sfmData::SfMData sfmData;
    auto v = addView(sfmData, 1, "/a/img1.jpg");
    sfmData.getIntrinsics().emplace(78, std::make_shared<camera::Pinhole>(4368, 2912, 0.0, 0.0, 0.0, 0.0));
    v->setIntrinsicId(78);

    const IntrinsicResult r = initializeAll(IntrinsicInitializer(Options(), canonDb()), sfmData)[0];

    BOOST_CHECK(!r.existingKept);
    BOOST_CHECK_EQUAL(v->getIntrinsicId(), 78);
    BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), 1);
    BOOST_CHECK_GT(focalOf(sfmData.getIntrinsics().at(78)), 0.0);
}

BOOST_AUTO_TEST_CASE(sameCameraGrouped)
{
    sfmData::SfMData sfmData;
    for (IndexT i = 0; i < 10; ++i)
        addView(sfmData, i, "/a/img" + std::to_string(i) + ".jpg");

    initializeAll(IntrinsicInitializer(Options(), canonDb()), sfmData);

    BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), 1);
    for (const auto& [id, view] : sfmData.getViews())
        BOOST_CHECK(sfmData.getIntrinsics().count(view->getIntrinsicId()) == 1);
}

BOOST_AUTO_TEST_CASE(differentFoldersSplit)
{
    for (const auto& [strategy, expected] :
         std::vector<std::pair<EGroupCameraFallback, std::size_t>>{{EGroupCameraFallback::FOLDER, 2}, {EGroupCameraFallback::GLOBAL, 1}})
    {
        sfmData::SfMData sfmData;
        addView(sfmData, 1, "/a/img1.jpg");
        addView(sfmData, 2, "/a/img2.jpg");
        addView(sfmData, 3, "/b/img3.jpg");
        addView(sfmData, 4, "/b/img4.jpg");

        Options o;
        o.groupCameraFallback = strategy;
        initializeAll(IntrinsicInitializer(o, canonDb()), sfmData);

        BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), expected);
    }
}

BOOST_AUTO_TEST_CASE(zoomSplits)
{
    sfmData::SfMData sfmData;
    addView(sfmData, 1, "/a/img1.jpg", "24");
    addView(sfmData, 2, "/a/img2.jpg", "70");

    initializeAll(IntrinsicInitializer(Options(), canonDb()), sfmData);

    BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), 2);
}

BOOST_AUTO_TEST_CASE(rigSubPosesSplit)
{
    sfmData::SfMData sfmData;
    addView(sfmData, 1, "/rig/0/img1.jpg")->setRigAndSubPoseId(5, 0);
    addView(sfmData, 2, "/rig/1/img1.jpg")->setRigAndSubPoseId(5, 1);

    Options o;
    o.groupCameraFallback = EGroupCameraFallback::GLOBAL;  // the folder must not be what splits them
    initializeAll(IntrinsicInitializer(o, canonDb()), sfmData);

    BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), 2);
}

BOOST_AUTO_TEST_CASE(sensorWidthMetadataFromDatabase)
{
    sfmData::SfMData sfmData;
    auto v = addView(sfmData, 1, "/a/img1.jpg");

    const IntrinsicResult r = IntrinsicInitializer(Options(), canonDb()).initialize(*v, sfmData);

    BOOST_CHECK(r.sensorOrigin == ESensorOrigin::Database);
    BOOST_CHECK(v->getImage().hasMetadata({"AliceVision:SensorWidth"}));
    BOOST_CHECK_CLOSE(v->getImage().getDoubleMetadata({"AliceVision:SensorWidth"}), 35.8, 1e-4);
    BOOST_CHECK(!v->getImage().hasMetadata({"AliceVision:SensorWidthEstimation"}));
}

BOOST_AUTO_TEST_CASE(noSensorWidthMetadataWithoutMetadata)
{
    sfmData::SfMData sfmData;
    auto v = std::make_shared<sfmData::View>();
    v->setViewId(1);
    v->getImage().setImagePath("/a/img1.jpg");
    v->getImage().setWidth(4368);
    v->getImage().setHeight(2912);
    sfmData.getViews().emplace(1, v);

    IntrinsicInitializer(Options(), canonDb()).initialize(*v, sfmData);

    BOOST_CHECK(!v->getImage().hasMetadata({"AliceVision:SensorWidth"}));
    BOOST_CHECK(!v->getImage().hasMetadata({"AliceVision:SensorWidthEstimation"}));
}

BOOST_AUTO_TEST_CASE(sharedExistingIdWithoutFocalRebuiltForAllViews)
{
    // several views share an existing intrinsic without focal: all are rebuilt and get their metadata,
    // and the stored intrinsic is the one of the first view in view order, whatever the order of the initialize calls.
    for (const std::vector<IndexT>& callOrder : std::vector<std::vector<IndexT>>{{1, 2, 3}, {3, 2, 1}, {2, 3, 1}})
    {
        sfmData::SfMData sfmData;
        std::vector<std::shared_ptr<sfmData::View>> views;
        views.push_back(addView(sfmData, 1, "/a/img1.jpg", "50"));
        views.push_back(addView(sfmData, 2, "/a/img2.jpg", "24"));
        views.push_back(addView(sfmData, 3, "/a/img3.jpg", "70"));
        sfmData.getIntrinsics().emplace(78, std::make_shared<camera::Pinhole>(4368, 2912, 0.0, 0.0, 0.0, 0.0));
        for (auto& v : views)
            v->setIntrinsicId(78);

        const auto results = initializeAll(IntrinsicInitializer(Options(), canonDb()), sfmData, callOrder);

        for (std::size_t i = 0; i < views.size(); ++i)
        {
            BOOST_CHECK(!results[i].existingKept);
            BOOST_CHECK_EQUAL(views[i]->getIntrinsicId(), 78);
            BOOST_CHECK(views[i]->getImage().hasMetadata({"AliceVision:SensorWidth"}));
        }
        BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), 1);
        BOOST_CHECK(sfmData.getIntrinsicSharedPtr(78) == results[0].intrinsic);
    }
}

BOOST_AUTO_TEST_CASE(rebuiltKeyCollidingWithLoadedIdWithoutFocal)
{
    // view A has no intrinsic id and its grouping key is K; view B has the loaded id K whose intrinsic has no focal.
    // The stored intrinsic is the one of the first view in view order, whatever the order of the initialize calls.
    IndexT keyA;
    {
        sfmData::SfMData scratch;
        auto a = addView(scratch, 1, "/a/img1.jpg", "50");
        keyA = IntrinsicInitializer(Options(), canonDb()).initialize(*a, scratch).key;
    }

    for (const IndexT viewIdA : {IndexT(1), IndexT(2)})
    {
        const IndexT viewIdB = 3 - viewIdA;
        for (const std::vector<IndexT>& callOrder : std::vector<std::vector<IndexT>>{{1, 2}, {2, 1}})
        {
            sfmData::SfMData sfmData;
            auto a = addView(sfmData, viewIdA, "/a/img1.jpg", "50");
            auto b = addView(sfmData, viewIdB, "/a/img2.jpg", "24");
            sfmData.getIntrinsics().emplace(keyA, std::make_shared<camera::Pinhole>(4368, 2912, 0.0, 0.0, 0.0, 0.0));
            b->setIntrinsicId(keyA);

            const auto results = initializeAll(IntrinsicInitializer(Options(), canonDb()), sfmData, callOrder);

            BOOST_CHECK_EQUAL(a->getIntrinsicId(), keyA);
            BOOST_CHECK_EQUAL(b->getIntrinsicId(), keyA);
            BOOST_CHECK(a->getImage().hasMetadata({"AliceVision:SensorWidth"}));
            BOOST_CHECK(b->getImage().hasMetadata({"AliceVision:SensorWidth"}));
            BOOST_CHECK(!results[0].existingKept && !results[1].existingKept);
            BOOST_CHECK_EQUAL(sfmData.getIntrinsics().size(), 1);
            BOOST_CHECK(sfmData.getIntrinsicSharedPtr(keyA) == results[0].intrinsic);  // index 0 = smallest view id
        }
    }
}
