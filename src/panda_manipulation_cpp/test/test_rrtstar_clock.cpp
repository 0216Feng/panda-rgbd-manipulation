#include "panda_manipulation_cpp/rrtstar_clock.hpp"
#include <gtest/gtest.h>

namespace
{
using panda_manipulation_cpp::RrtStarClock;

void send_event(RrtStarClock & clock, const std::string & event)
{
  clock.log("arm[RRTstarkConfigDefault]: " + event, ompl::msg::LOG_INFO, "RRTstar.cpp", 42);
}

TEST(RrtStarClock, FirstEventAndRestoration)
{
  auto * original = ompl::msg::getOutputHandler();
  const auto level = ompl::msg::getLogLevel();
  {
    RrtStarClock clock(true);
    EXPECT_EQ(ompl::msg::getOutputHandler(), &clock);
    send_event(clock, "Started planning with 1 states.");
    send_event(clock, "Found an initial solution with a cost of 5");
    send_event(clock, "Created 32 new states. 10 goal states in tree.");
    EXPECT_NE(clock.result().find("\"valid\":true"), std::string::npos);
    EXPECT_EQ(clock.result().find("null"), std::string::npos);
    send_event(clock, "Found an initial solution with a cost of 6");
    EXPECT_NE(clock.result().find("\"valid\":false"), std::string::npos);
  }
  EXPECT_EQ(ompl::msg::getOutputHandler(), original);
  EXPECT_EQ(ompl::msg::getLogLevel(), level);
}

TEST(RrtStarClock, ApproximateHasNoFirstExactTime)
{
  RrtStarClock clock(true);
  send_event(clock, "Started planning with 1 states.");
  clock.log("ProblemDefinition: Adding approximate solution from planner arm[RRTstarkConfigDefault]",
    ompl::msg::LOG_INFO, "ProblemDefinition.cpp", 11);
  send_event(clock, "Created 12 new states. 0 goal states in tree.");
  EXPECT_NE(clock.result().find("\"first_s\":null"), std::string::npos);
  EXPECT_NE(clock.result().find("\"approximate\":true"), std::string::npos);
}

TEST(RrtStarClock, RejectIncompleteOrInconsistentEvents)
{
  RrtStarClock clock(true);
  send_event(clock, "Started planning with 1 states.");
  EXPECT_NE(clock.result().find("\"valid\":false"), std::string::npos);
  send_event(clock, "Created 12 new states. 1 goal states in tree.");
  EXPECT_NE(clock.result().find("\"valid\":false"), std::string::npos);
}

TEST(RrtStarClock, DisabledLeavesOriginalHandlerAlone)
{
  auto * original = ompl::msg::getOutputHandler();
  RrtStarClock clock(false);
  EXPECT_EQ(ompl::msg::getOutputHandler(), original);
}
}  // namespace

TEST(ConnectClock, TimesStockSearchSeparatelyFromAdapters)
{
  RrtStarClock clock(true, true);
  clock.log("arm[RRTConnectkConfigDefault]: Starting planning with 1 states already in datastructure",
    ompl::msg::LOG_INFO, "RRTConnect.cpp", 1);
  EXPECT_NE(clock.connection().find("\"valid\":false"), std::string::npos);
  clock.log("arm[RRTConnectkConfigDefault]: Created 7 states (2 start + 5 goal)",
    ompl::msg::LOG_INFO, "RRTConnect.cpp", 2);
  EXPECT_NE(clock.connection().find("\"valid\":true"), std::string::npos);
  EXPECT_NE(clock.connection().find("\"approximate\":false"), std::string::npos);
  clock.log("ProblemDefinition: Adding approximate solution from planner arm[RRTConnectkConfigDefault]",
    ompl::msg::LOG_INFO, "ProblemDefinition.cpp", 3);
  EXPECT_NE(clock.connection().find("\"approximate\":true"), std::string::npos);
}
