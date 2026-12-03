/*
 * Copyright 2026 Duatic AG
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "duatic_duadrive_interface/collision_pairs.hpp"

namespace collision_pairs = duatic::duadrive_interface::collision_pairs;

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kSafety = 0.02;
constexpr double kTolerance = 0.001;
}  // namespace

TEST(CollisionPairsTest, ClosestIsTheSmallestFiniteDistance)
{
  EXPECT_EQ(collision_pairs::closest({ kInf, 0.04, 0.03, kInf }), 2U);
  EXPECT_EQ(collision_pairs::closest({ kInf, kInf }), collision_pairs::kNone);
  EXPECT_EQ(collision_pairs::closest({}), collision_pairs::kNone);
}

TEST(CollisionPairsTest, ReleaseTripsThePairThatGotCloserNotTheClosestOne)
{
  // Pair 0 rests closest at 0.027 m; pair 1 had moved out to 0.045 m and comes back to 0.040 m
  std::vector<double> limits{ 0.027 - kTolerance, 0.045 - kTolerance };
  const auto check = collision_pairs::release_step({ 0.027, 0.040 }, limits, kSafety, kTolerance);
  EXPECT_FALSE(check.rearm);
  EXPECT_EQ(check.trip, 1U);
}

TEST(CollisionPairsTest, ReleaseLimitFollowsOutwardMotion)
{
  std::vector<double> limits{ 0.030 - kTolerance };
  auto check = collision_pairs::release_step({ 0.035 }, limits, kSafety, kTolerance);
  EXPECT_EQ(check.trip, collision_pairs::kNone);
  EXPECT_DOUBLE_EQ(limits[0], 0.035 - kTolerance);
  check = collision_pairs::release_step({ 0.0335 }, limits, kSafety, kTolerance);
  EXPECT_EQ(check.trip, 0U);
}

TEST(CollisionPairsTest, ReleaseWithoutLimitTripsBelowTheSafetyDistance)
{
  std::vector<double> limits{ kInf, kInf };
  auto check = collision_pairs::release_step({ 0.03, kInf }, limits, kSafety, kTolerance);
  EXPECT_EQ(check.trip, collision_pairs::kNone);
  EXPECT_FALSE(check.rearm);
  EXPECT_TRUE(std::isinf(limits[0]));
  check = collision_pairs::release_step({ 0.019, kInf }, limits, kSafety, kTolerance);
  EXPECT_EQ(check.trip, 0U);
}

TEST(CollisionPairsTest, ReleaseOfSeveralTripsTheDeepestBelowItsLimit)
{
  std::vector<double> limits{ 0.030, 0.050 };
  const auto check = collision_pairs::release_step({ 0.029, 0.045 }, limits, kSafety, kTolerance);
  EXPECT_EQ(check.trip, 1U);
}

TEST(CollisionPairsTest, ReleaseRearmsWhenNoPairIsWithinTheReleaseDistance)
{
  std::vector<double> limits{ 0.03, kInf };
  const auto check = collision_pairs::release_step({ kInf, kInf }, limits, kSafety, kTolerance);
  EXPECT_TRUE(check.rearm);
  EXPECT_EQ(check.trip, collision_pairs::kNone);
  EXPECT_TRUE(std::isinf(limits[0]));
}
