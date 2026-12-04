// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/lens/LensSources.hpp>

#define BOOST_TEST_MODULE cameraInitLens

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

BOOST_AUTO_TEST_CASE(lensNeedsFocal)
{
    LCPdatabase db;
    LcpProvider provider(db);
    const auto r = LensFromLcp(provider).provide(sfmData::View(), std::optional<double>());
    BOOST_CHECK(!r.has_value());
    // no profile in an empty database
    BOOST_CHECK(!provider.evaluate(sfmData::View(), 35.0).has_value());
}

BOOST_AUTO_TEST_CASE(originToString) { BOOST_CHECK_EQUAL(ELensOrigin_enumToString(ELensOrigin::Lcp), "Lcp"); }
