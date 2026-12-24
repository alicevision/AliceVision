// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/Resolver.hpp>

#include <memory>

#define BOOST_TEST_MODULE cameraInitResolver

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

enum class ETestOrigin
{
    A,
    B,
    C
};

struct AlwaysNull : public Source<double, ETestOrigin>
{
    std::optional<Resolved<double, ETestOrigin>> provide(const sfmData::View&) const override { return std::nullopt; }
    std::string name() const override { return "null"; }
};

struct Const : public Source<double, ETestOrigin>
{
    Const(double v, ETestOrigin o, std::string n = "const")
      : value(v),
        origin(o),
        _name(std::move(n))
    {}
    std::optional<Resolved<double, ETestOrigin>> provide(const sfmData::View&) const override { return Resolved<double, ETestOrigin>{value, origin}; }
    std::string name() const override { return _name; }
    double value;
    ETestOrigin origin;
    std::string _name;
};

struct AddInt : public Source<double, ETestOrigin, int>
{
    std::optional<Resolved<double, ETestOrigin>> provide(const sfmData::View&, const int& i) const override
    { return Resolved<double, ETestOrigin>{10.0 + i, ETestOrigin::A}; }
    std::string name() const override { return "addInt"; }
};

}  // namespace

BOOST_AUTO_TEST_CASE(firstNonEmptyWins)
{
    Resolver<double, ETestOrigin> r;
    r.add(std::make_unique<AlwaysNull>());
    r.add(std::make_unique<Const>(5, ETestOrigin::B));
    r.add(std::make_unique<Const>(7, ETestOrigin::C));
    const auto res = r.resolve(sfmData::View());
    BOOST_REQUIRE(res.has_value());
    BOOST_CHECK_CLOSE(res->value, 5.0, 1e-9);
    BOOST_CHECK(res->origin == ETestOrigin::B);
}

BOOST_AUTO_TEST_CASE(emptyResolverReturnsNullopt)
{
    Resolver<double, ETestOrigin> r;
    BOOST_CHECK(!r.resolve(sfmData::View()).has_value());
}

BOOST_AUTO_TEST_CASE(allNullReturnsNullopt)
{
    Resolver<double, ETestOrigin> r;
    r.add(std::make_unique<AlwaysNull>());
    r.add(std::make_unique<AlwaysNull>());
    BOOST_CHECK(!r.resolve(sfmData::View()).has_value());
}

BOOST_AUTO_TEST_CASE(argumentIsForwarded)
{
    Resolver<double, ETestOrigin, int> r;
    r.add(std::make_unique<AddInt>());
    const auto res = r.resolve(sfmData::View(), 3);
    BOOST_REQUIRE(res.has_value());
    BOOST_CHECK_CLOSE(res->value, 13.0, 1e-9);
}

BOOST_AUTO_TEST_CASE(sourceNamesInOrder)
{
    Resolver<double, ETestOrigin> r;
    r.add(std::make_unique<AlwaysNull>());
    r.add(std::make_unique<Const>(1, ETestOrigin::B, "a"));
    const std::vector<std::string> expected{"null", "a"};
    BOOST_CHECK(r.sourceNames() == expected);
}
