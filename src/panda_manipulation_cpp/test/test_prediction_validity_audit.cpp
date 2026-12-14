#include "panda_manipulation_cpp/prediction_validity_audit.hpp"
#include <gtest/gtest.h>
#include <stdexcept>

using panda_manipulation_cpp::PredictionValidityAudit;

TEST(PredictionValidityAudit, AllPredicateCombinationsPreserveDecisionAndShortCircuit)
{
  for (const bool bounds : {false, true}) {
    for (const bool collides : {false, true}) {
      PredictionValidityAudit audit;
      int collision_calls = 0, detail_calls = 0;
      const auto valid = audit.check([&]() {return bounds;}, [&]() {++collision_calls; return collides;},
        [&]() {++detail_calls; return std::make_pair(std::string("arm"), std::string("table"));});
      EXPECT_EQ(valid, bounds && !collides);
      EXPECT_EQ(audit.validity_checks, 1u);
      EXPECT_EQ(audit.bound_rejections, bounds ? 0u : 1u);
      EXPECT_EQ(audit.collision_rejections, bounds && collides ? 1u : 0u);
      EXPECT_EQ(collision_calls, bounds ? 1 : 0);
      EXPECT_EQ(detail_calls, bounds && collides ? 1 : 0);
    }
  }
}

TEST(PredictionValidityAudit, OnlyFirstCollisionGetsDetails)
{
  PredictionValidityAudit audit;
  int details = 0;
  const auto contact = [&]() {++details; return std::make_pair(std::string("arm"), std::string("table"));};
  EXPECT_FALSE(audit.check([]() {return true;}, []() {return true;}, contact));
  EXPECT_FALSE(audit.check([]() {return true;}, []() {return true;}, contact));
  EXPECT_TRUE(audit.check([]() {return true;}, []() {return false;}, contact));
  EXPECT_EQ(details, 1);
  EXPECT_EQ(audit.validity_checks, 3u);
  EXPECT_EQ(audit.collision_rejections, 2u);
  EXPECT_EQ(audit.first_body_a, "arm");
  EXPECT_EQ(audit.first_body_b, "table");
}

TEST(PredictionValidityAudit, DetailExceptionsStayRejectedAndAreNotRetried)
{
  for (const bool standard : {true, false}) {
    PredictionValidityAudit audit;
    int details = 0;
    const auto contact = [&]() -> std::pair<std::string, std::string> {
        ++details;
        if (standard) {throw std::runtime_error("detail unavailable");}
        throw 7;
      };
    EXPECT_FALSE(audit.check([]() {return true;}, []() {return true;}, contact));
    EXPECT_FALSE(audit.check([]() {return true;}, []() {return true;}, contact));
    EXPECT_EQ(details, 1);
    EXPECT_EQ(audit.collision_rejections, 2u);
    EXPECT_FALSE(audit.details_error.empty());
  }
}

TEST(PredictionValidityAudit, MissingContactPairDoesNotPromoteCollision)
{
  PredictionValidityAudit audit;
  EXPECT_FALSE(audit.check([]() {return true;}, []() {return true;},
    []() {return std::make_pair(std::string{}, std::string{});}));
  EXPECT_EQ(audit.details_error, "collision result has no contact pair");
  EXPECT_EQ(audit.collision_rejections, 1u);
}

TEST(PredictionValidityAudit, OriginalPredicateExceptionsStillPropagate)
{
  PredictionValidityAudit audit;
  const auto contact = []() {return std::make_pair(std::string{}, std::string{});};
  EXPECT_THROW(audit.check([]() -> bool {throw std::runtime_error("bounds failure");},
    []() {return false;}, contact), std::runtime_error);
  EXPECT_THROW(audit.check([]() {return true;}, []() -> bool {throw std::runtime_error("collision failure");},
    contact), std::runtime_error);
  EXPECT_FALSE(audit.contact_details_attempted);
}

TEST(PredictionValidityAudit, CountsRemainAdditiveAcrossValidAndRejectedStates)
{
  PredictionValidityAudit audit;
  const auto contact = []() {return std::make_pair(std::string("first"), std::string("second"));};
  for (int index = 0; index < 100; ++index) {
    const bool bounds = index % 4 != 0, collides = index % 4 == 1;
    EXPECT_EQ(audit.check([&]() {return bounds;}, [&]() {return collides;}, contact), bounds && !collides);
  }
  EXPECT_EQ(audit.validity_checks, 100u);
  EXPECT_EQ(audit.bound_rejections, 25u);
  EXPECT_EQ(audit.collision_rejections, 25u);
}
