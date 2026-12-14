#include <gtest/gtest.h>
#include "panda_manipulation_cpp/measured_start_state.hpp"
#include "panda_manipulation_cpp/recovery_clock_alignment.hpp"
#include "panda_manipulation_cpp/start_scene_admission.hpp"
#include "panda_manipulation_cpp/guarded_start_discovery.hpp"
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>

#include <algorithm>
#include <limits>
#include <cstring>

using panda_manipulation_cpp::validate_measured_start_state;
using panda_manipulation_cpp::bounded_measured_position;

TEST(NativeGuardedStartDiscovery, ReadinessReplyNeverSubstitutesForAuthority)
{
  using panda_manipulation_cpp::StartDiscovery;
  using panda_manipulation_cpp::classify_start_readiness;
  const std::string prefix = "{\"policy\":\"shared_start_scene_discovery_readiness_v1\",\"missing\":";
  const std::string suffix = ",\"authority_reads_started\":false,\"motion_commanded\":false}";
  EXPECT_EQ(classify_start_readiness(true, prefix + "[]" + suffix), StartDiscovery::Ready);
  EXPECT_EQ(classify_start_readiness(false, prefix + "[\"/move_group/get_parameters\"]" + suffix),
    StartDiscovery::Waiting);
  EXPECT_EQ(classify_start_readiness(true, prefix + "[\"/compute_fk\"]" + suffix), StartDiscovery::Invalid);
  EXPECT_EQ(classify_start_readiness(false, prefix + "[]" + suffix), StartDiscovery::Invalid);
  EXPECT_EQ(classify_start_readiness(false, prefix + "[\"unknown\"]" + suffix), StartDiscovery::Invalid);
  EXPECT_EQ(classify_start_readiness(false, prefix + "[\"/compute_fk\",\"/compute_fk\"]" + suffix), StartDiscovery::Invalid);
  EXPECT_EQ(classify_start_readiness(true, prefix + "[]}"), StartDiscovery::Invalid);
  EXPECT_EQ(classify_start_readiness(true, prefix + "[],\"authority_reads_started\":true,\"motion_commanded\":false}"),
    StartDiscovery::Invalid);
}

TEST(NativeGuardedStartDiscovery, PendingDependenciesCanRecoverWithinTheOriginalWindow)
{
  using namespace std::chrono_literals;
  using namespace panda_manipulation_cpp;
  std::chrono::steady_clock::time_point now;
  const auto deadline = now + native_start_discovery_budget;
  unsigned polls = 0;
  const auto ready = wait_for_native_start_discovery(deadline, [&]() {return now;}, [&](auto bound) {
    EXPECT_EQ(bound, deadline);
    return ++polls == 3 ? StartDiscovery::Ready : StartDiscovery::Waiting;
  }, [&](auto wake) {now = wake;});
  EXPECT_TRUE(ready);
  EXPECT_EQ(polls, 3u);
  EXPECT_EQ(now.time_since_epoch(), 100ms);
}

TEST(NativeGuardedStartDiscovery, NeverAcceptsAReplyAtOrAfterItsDeadline)
{
  using namespace std::chrono_literals;
  using namespace panda_manipulation_cpp;
  std::chrono::steady_clock::time_point now;
  const auto deadline = now + native_start_discovery_budget;
  unsigned polls = 0;
  EXPECT_FALSE(wait_for_native_start_discovery(deadline, [&]() {return now;}, [&](auto bound) {
    ++polls;
    now = bound;
    return StartDiscovery::Ready;
  }, [&](auto wake) {now = wake;}));
  EXPECT_EQ(polls, 1u);
  EXPECT_EQ(now.time_since_epoch(), 2000ms);
}

TEST(NativeGuardedStartDiscovery, UnavailableAndInvalidAreNotReady)
{
  using namespace std::chrono_literals;
  using namespace panda_manipulation_cpp;
  std::chrono::steady_clock::time_point now;
  auto deadline = now + native_start_discovery_budget;
  unsigned polls = 0;
  EXPECT_FALSE(wait_for_native_start_discovery(deadline, [&]() {return now;}, [&](auto) {
    ++polls;
    return StartDiscovery::Waiting;
  }, [&](auto wake) {now = wake;}));
  EXPECT_EQ(polls, 40u);
  EXPECT_EQ(now.time_since_epoch(), 2000ms);
  deadline = now + native_start_discovery_budget;
  EXPECT_THROW(wait_for_native_start_discovery(deadline, [&]() {return now;}, [](auto) {
    return StartDiscovery::Invalid;
  }, [&](auto wake) {now = wake;}), std::runtime_error);
}

namespace
{
std::string admission_fixture()
{
  const std::string hash(64,'a');
  return "{\"policy\":\"shared_start_scene_admission_v1\",\"verified\":true,\"motion_commanded\":false,"
    "\"robot_description_sha256\":\""+hash+"\",\"robot_description_semantic_sha256\":\""+hash+"\","
    "\"world_sha256\":\""+hash+"\",\"wall_elapsed_s\":0.01,\"requested_scene_components\":1023,"
    "\"joint_state\":{\"names\":[\"panda_joint1\",\"panda_joint2\",\"panda_joint3\",\"panda_joint4\","
    "\"panda_joint5\",\"panda_joint6\",\"panda_joint7\",\"panda_finger_joint1\",\"panda_finger_joint2\"],"
    "\"positions\":[0,-0.785,0,-2.356,0,1.571,0.785,0.04,0.04],\"velocities\":[0,0,0,0,0,0,0,0,0],"
    "\"stamp_ns\":20000000000,\"received_monotonic_s\":100.0,\"header_age_s\":0.02,\"receipt_age_s\":0.01,"
    "\"positions_rewritten\":false,\"timestamps_rewritten\":false},\"active_scene\":{\"signature\":{},"
    "\"signature_sha256\":\""+hash+"\",\"raw_geometry_rounded\":false,\"target_scope\":\"absent_before_task_insertion\"}}";
}
std::string admission_json(const rapidjson::Document & value)
{
  rapidjson::StringBuffer buffer;
  rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
  value.Accept(writer);
  return buffer.GetString();
}
void check_admission(const std::string & text, double ros=20.02, double steady=100.02)
{
  panda_manipulation_cpp::validate_start_scene_admission(text,
    {0.,-.785,0.,-2.356,0.,1.571,.785,.04,.04},std::string(64,'a'),std::string(64,'a'),std::string(64,'a'),
    static_cast<std::int64_t>(std::llround(ros * 1e9)),steady);
}

void check_admission_ns(const std::string & text, std::int64_t ros_ns, double steady=100.02)
{
  panda_manipulation_cpp::validate_start_scene_admission(text,
    {0.,-.785,0.,-2.356,0.,1.571,.785,.04,.04},std::string(64,'a'),std::string(64,'a'),std::string(64,'a'),
    ros_ns,steady);
}
}

TEST(InitialAdmission, AcceptsBoundStationaryFullInitialState)
{
  EXPECT_NO_THROW(check_admission(admission_fixture()));
}
TEST(InitialAdmission, RejectsMissingMalformedAndRewrittenEvidence)
{
  EXPECT_THROW(check_admission("{}"),std::runtime_error);
  EXPECT_THROW(check_admission("not JSON"),std::runtime_error);
  for (const auto * field : {"positions_rewritten","timestamps_rewritten"}) {
    rapidjson::Document value; value.Parse(admission_fixture().c_str());
    value["joint_state"][field].SetBool(true);
    EXPECT_THROW(check_admission(admission_json(value)),std::runtime_error);
  }
  rapidjson::Document value; value.Parse(admission_fixture().c_str());
  value["joint_state"]["positions"].PopBack();
  EXPECT_THROW(check_admission(admission_json(value)),std::runtime_error);
}
TEST(InitialAdmission, RejectsMovedStartAndModelOrBudgetMismatch)
{
  rapidjson::Document value; value.Parse(admission_fixture().c_str());
  value["joint_state"]["positions"][0].SetDouble(.0006);
  EXPECT_THROW(check_admission(admission_json(value)),std::runtime_error);
  value.Parse(admission_fixture().c_str()); value["wall_elapsed_s"].SetDouble(2.01);
  EXPECT_THROW(check_admission(admission_json(value)),std::runtime_error);
  value.Parse(admission_fixture().c_str()); value["world_sha256"].SetString("wrong");
  EXPECT_THROW(check_admission(admission_json(value)),std::runtime_error);
}
TEST(InitialAdmission, TransportCannotTurnOldOrFutureFeedbackIntoFreshAdmission)
{
  EXPECT_THROW(check_admission(admission_fixture(),20.6),std::runtime_error);
  EXPECT_THROW(check_admission(admission_fixture(),19.9),std::runtime_error);
  EXPECT_THROW(check_admission(admission_fixture(),20.02,100.6),std::runtime_error);
  EXPECT_THROW(check_admission(admission_fixture(),20.02,99.9),std::runtime_error);
}

TEST(InitialAdmission, SameNanosecondCannotBecomeFutureThroughSecondsRounding)
{
  rapidjson::Document value; value.Parse(admission_fixture().c_str());
  for (const std::int64_t stamp : {1400000000LL, 2300000000LL, 4100000000LL, 19000000000LL}) {
    value["joint_state"]["stamp_ns"].SetInt64(stamp);
    EXPECT_NO_THROW(check_admission_ns(admission_json(value),stamp));
    EXPECT_THROW(check_admission_ns(admission_json(value),stamp-1),std::runtime_error);
  }
  EXPECT_LT(1400000000. / 1e9 - 1400000000LL * 1e-9, 0.);
}

TEST(InitialAdmission, ExactHalfSecondBoundaryDoesNotGainAnEpsilon)
{
  rapidjson::Document value; value.Parse(admission_fixture().c_str());
  for (const std::int64_t stamp : {1400000000LL, 20000000000LL, 9223372036354775807LL}) {
    value["joint_state"]["stamp_ns"].SetInt64(stamp);
    EXPECT_NO_THROW(check_admission_ns(admission_json(value),stamp+500000000));
    if (stamp < std::numeric_limits<std::int64_t>::max()-500000000) {
      EXPECT_THROW(check_admission_ns(admission_json(value),stamp+500000001),std::runtime_error);
    }
    EXPECT_THROW(check_admission_ns(admission_json(value),0),std::runtime_error);
    EXPECT_THROW(check_admission_ns(admission_json(value),std::numeric_limits<std::int64_t>::min()),std::runtime_error);
  }
}

TEST(InitialAdmission, RefusalIdentifiesTheCheckedField)
{
  rapidjson::Document value; value.Parse(admission_fixture().c_str());
  value["world_sha256"].SetString("wrong");
  try {
    check_admission(admission_json(value));
    FAIL() << "different world must be refused";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("world_sha256"),std::string::npos);
  }
  try {
    check_admission_ns(admission_fixture(),19999999999LL);
    FAIL() << "one nanosecond in the future must be refused";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("now_ns=19999999999, stamp_ns=20000000000"),std::string::npos);
  }
}

TEST(MeasuredStart, BoundsCorrectionIsLimitedAndExplicit)
{
  EXPECT_DOUBLE_EQ(bounded_measured_position(0.040000001, 0.0, 0.04), 0.04);
  EXPECT_DOUBLE_EQ(bounded_measured_position(-1e-9, 0.0, 0.04), 0.0);
  EXPECT_DOUBLE_EQ(bounded_measured_position(0.024, 0.0, 0.04), 0.024);
  EXPECT_THROW(bounded_measured_position(0.041, 0.0, 0.04), std::runtime_error);
  EXPECT_THROW(bounded_measured_position(-0.001, 0.0, 0.04), std::runtime_error);
  EXPECT_THROW(bounded_measured_position(0.024, 0.04, 0.0), std::runtime_error);
  EXPECT_THROW(bounded_measured_position(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.04),
    std::runtime_error);
}

namespace
{
sensor_msgs::msg::JointState valid_state()
{
  sensor_msgs::msg::JointState result;
  result.header.stamp.sec = 10;
  result.name = panda_manipulation_cpp::panda_start_joint_names();
  result.position = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.04, 0.04};
  result.velocity.resize(9, 0.0);
  result.effort.resize(9, std::numeric_limits<double>::quiet_NaN());
  return result;
}
}

TEST(MeasuredStart, PreservesMeasuredValuesAndIgnoresUnavailableEffort)
{
  auto input = valid_state();
  input.position[0] = 0.1;
  input.velocity[0] = 0.01;
  const auto result = validate_measured_start_state(input, 10.1, 0.5);
  EXPECT_EQ(result.positions, input.position);
  EXPECT_EQ(result.velocities, input.velocity);
  EXPECT_NEAR(result.header_age_s, 0.1, 1e-12);
}

TEST(MeasuredStart, ObservationOnlyReaderRetainsFiniteMotionButCannotWeakenCommandReader)
{
  for (std::size_t joint=0; joint<9; ++joint) {
    for (const double sign : {-1.,1.}) {
      auto input=valid_state();
      input.velocity[joint]=sign*(joint<7 ? .020001 : .003679383297414074);
      const auto observed=panda_manipulation_cpp::validate_settling_observation_state(input,10.1,.15);
      EXPECT_EQ(observed.positions,input.position);
      EXPECT_EQ(observed.velocities,input.velocity);
      EXPECT_THROW(validate_measured_start_state(input,10.1,.15),std::runtime_error);
    }
  }
}

TEST(MeasuredStart, ObservationOnlyReaderRejectsNonfiniteStaleDuplicateAndAsymmetricInput)
{
  for (int fault=0; fault<5; ++fault) {
    auto input=valid_state();
    if (fault==0) {input.velocity[7]=std::numeric_limits<double>::quiet_NaN();}
    if (fault==1) {input.position[7]=std::numeric_limits<double>::infinity();}
    if (fault==2) {input.header.stamp.sec=9;}
    if (fault==3) {input.name[8]=input.name[7];}
    if (fault==4) {input.position[8]-=.002;}
    EXPECT_THROW(panda_manipulation_cpp::validate_settling_observation_state(input,10.1,.15),std::runtime_error);
  }
}

TEST(MeasuredStart, RefusalRetainsTheOffendingValueWithoutChangingSpeedLimits)
{
  for (const double velocity : {.003, std::numeric_limits<double>::quiet_NaN()}) {
    auto input = valid_state();input.velocity[7] = velocity;
    try {
      validate_measured_start_state(input,10.1,.5);
      FAIL() << "moving or nonfinite feedback must still be refused";
    } catch (const std::runtime_error & error) {
      const std::string reason = error.what();
      EXPECT_NE(reason.find("panda_finger_joint1"),std::string::npos);
      EXPECT_NE(reason.find("speed_limit=0.002"),std::string::npos);
      EXPECT_NE(reason.find("position_finite=true"),std::string::npos);
      EXPECT_NE(reason.find(std::isfinite(velocity) ? "velocity_finite=true" : "velocity_finite=false"),std::string::npos);
    }
  }
  auto allowed = valid_state();allowed.velocity[7] = .002;
  EXPECT_NO_THROW(validate_measured_start_state(allowed,10.1,.5));
}

TEST(RecoveryClock, WaitsForRealClockWithoutChangingFrozenMessage)
{
  auto input = valid_state();
  input.header.stamp.nanosec = 5000000;
  const auto before = input;
  double wall = 100., ros = 10.;
  EXPECT_THROW(validate_measured_start_state(input, ros, .15), std::runtime_error);
  const auto result = panda_manipulation_cpp::align_recovery_clock(input, 100., .15,
    [&]() {return ros;}, [&]() {return wall;}, [&]() {wall += .002; ros += .002;});
  EXPECT_EQ(input.header, before.header);
  EXPECT_EQ(input.name, before.name);
  EXPECT_EQ(input.position, before.position);
  EXPECT_EQ(input.velocity, before.velocity);
  ASSERT_EQ(input.effort.size(), before.effort.size());
  // Unavailable effort contains NaNs: preserve its bytes, not non-reflexive equality.
  EXPECT_EQ(std::memcmp(input.effort.data(), before.effort.data(), input.effort.size()*sizeof(double)), 0);
  EXPECT_GE(result.accepted_ros_s, result.stamp_s);
  EXPECT_LE(result.wait_wall_s, .15);
  EXPECT_GE(result.wait_wall_s, .005);
  EXPECT_EQ(validate_measured_start_state(input, result.accepted_ros_s, .15).positions, before.position);
}

TEST(RecoveryClock, AlreadyAlignedFeedbackDoesNotWait)
{
  const auto input = valid_state();
  int sleeps = 0;
  const auto result = panda_manipulation_cpp::align_recovery_clock(input, 100., .15,
    []() {return 10.01;}, []() {return 100.01;}, [&]() {++sleeps;});
  EXPECT_EQ(sleeps, 0);
  EXPECT_DOUBLE_EQ(result.wait_wall_s, 0.);
}

TEST(RecoveryClock, FrozenOrBackwardClockCannotInventFreshness)
{
  auto input = valid_state();
  input.header.stamp.nanosec = 10000000;
  double wall = 100.;
  EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, 100., .15,
      []() {return 10.;}, [&]() {return wall;}, [&]() {wall += .002;}), std::runtime_error);
  wall = 100.;
  double ros = 10.;
  EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, 100., .15,
      [&]() {return ros;}, [&]() {return wall;}, [&]() {wall += .002; ros -= .001;}), std::runtime_error);
}

TEST(RecoveryClock, OriginalMovingAndNonfiniteStateChecksStillReject)
{
  for (const double velocity : {.03, std::numeric_limits<double>::quiet_NaN()}) {
    auto input = valid_state();
    input.velocity[0] = velocity;
    EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, 100., .15,
        []() {return 10.01;}, []() {return 100.01;}, []() {}), std::runtime_error);
  }
}

TEST(SettlingObservationClock, AllNineSignedFiniteSpeedsRemainReadOnlyAndCommandsStayStrict)
{
  for (std::size_t joint=0; joint<9; ++joint) {
    for (const double sign : {-1.,1.}) {
      auto input=valid_state();input.velocity[joint]=sign*(joint<7 ? .020001 : .003184665054483074);
      const auto before=input;int sleeps=0;
      const auto aligned=panda_manipulation_cpp::align_settling_observation_clock(input,100.,.15,
        []() {return 10.01;},[]() {return 100.01;},[&]() {++sleeps;});
      EXPECT_EQ(sleeps,0);EXPECT_DOUBLE_EQ(aligned.wait_wall_s,0.);
      EXPECT_EQ(input.header,before.header);EXPECT_EQ(input.name,before.name);
      EXPECT_EQ(input.position,before.position);EXPECT_EQ(input.velocity,before.velocity);
      EXPECT_EQ(std::memcmp(input.effort.data(),before.effort.data(),input.effort.size()*sizeof(double)),0);
      EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input,100.,.15,
        []() {return 10.01;},[]() {return 100.01;},[]() {}),std::runtime_error);
    }
  }
}

TEST(SettlingObservationClock, FutureStampWaitsForRealClockWithoutRewritingMotionOrReceipt)
{
  auto input=valid_state();input.header.stamp.nanosec=5000000;
  input.velocity[7]=.003184665054483074;const auto before=input;
  double wall=100.,ros=10.;
  const auto result=panda_manipulation_cpp::align_settling_observation_clock(input,100.,.15,
    [&]() {return ros;},[&]() {return wall;},[&]() {wall+=.002;ros+=.002;});
  EXPECT_GE(result.accepted_ros_s,result.stamp_s);EXPECT_GE(result.wait_wall_s,.005);
  EXPECT_LE(result.wait_wall_s,.15);EXPECT_DOUBLE_EQ(result.received_wall_s,100.);
  EXPECT_EQ(input.header,before.header);EXPECT_EQ(input.position,before.position);
  EXPECT_EQ(input.velocity,before.velocity);
}

TEST(SettlingObservationClock, NonfiniteMalformedAndStaleInputsCannotBeObservedAsFiniteMotion)
{
  for (int fault=0; fault<7; ++fault) {
    auto input=valid_state();double received=100.,ros=10.01;
    if (fault==0) {input.velocity[7]=std::numeric_limits<double>::quiet_NaN();}
    if (fault==1) {input.position[7]=std::numeric_limits<double>::infinity();}
    if (fault==2) {input.velocity.pop_back();}
    if (fault==3) {input.name[8]=input.name[7];}
    if (fault==4) {input.position[8]-=.002;}
    if (fault==5) {received=99.8;}
    if (fault==6) {ros=10.2;}
    EXPECT_THROW(panda_manipulation_cpp::align_settling_observation_clock(input,received,.15,
      [&]() {return ros;},[]() {return 100.;},[]() {}),std::runtime_error);
  }
}

TEST(SettlingObservationClock, FrozenBackwardAndExhaustedClockBudgetsStillReject)
{
  for (int fault=0; fault<3; ++fault) {
    auto input=valid_state();input.header.stamp.nanosec=20000000;input.velocity[7]=.003;
    double wall=100.,ros=10.;const double wait=fault==2 ? .01 : .15;
    EXPECT_THROW(panda_manipulation_cpp::align_settling_observation_clock(input,100.,wait,
      [&]() {return ros;},[&]() {return wall;},[&]() {
        wall+=.002;if (fault==1) {ros-=.001;} else if (fault==2) {ros+=.002;}
      }),std::runtime_error);
  }
}

TEST(RecoveryClock, ZeroStampAndStaleReceiptRemainInvalid)
{
  auto input = valid_state();
  EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, 99.8, .15,
      []() {return 10.01;}, []() {return 100.;}, []() {}), std::runtime_error);
  input.header.stamp.sec = 0;
  EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, 100., .15,
      []() {return 10.01;}, []() {return 100.;}, []() {}), std::runtime_error);
}

TEST(RecoveryClock, CatchupCannotExtendReceiptOrRemainingWindow)
{
  auto input = valid_state();
  input.header.stamp.nanosec = 20000000;
  for (const double received : {100., 99.855}) {
    double wall = 100., ros = 10.;
    EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, received, .01,
        [&]() {return ros;}, [&]() {return wall;}, [&]() {wall += .002; ros += .002;}), std::runtime_error);
  }
}

TEST(RecoveryClock, InvalidBudgetOrClockIsRejected)
{
  auto input = valid_state();
  for (const double wait : {-.001, .150001, std::numeric_limits<double>::infinity()}) {
    EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, 100., wait,
        []() {return 10.01;}, []() {return 100.;}, []() {}), std::runtime_error);
  }
  EXPECT_THROW(panda_manipulation_cpp::align_recovery_clock(input, 100., .15,
      []() {return std::numeric_limits<double>::quiet_NaN();}, []() {return 100.;}, []() {}), std::runtime_error);
}

TEST(MeasuredStart, ReordersNamedJoints)
{
  auto input = valid_state();
  const auto expected = input.position;
  std::reverse(input.name.begin(), input.name.end());
  std::reverse(input.position.begin(), input.position.end());
  EXPECT_EQ(validate_measured_start_state(input, 10.1, 0.5).positions, expected);
}

TEST(MeasuredStart, RejectsMissingDuplicateAndEmptyNames)
{
  for (const auto & name : {"", "other_joint", "panda_joint2"}) {
    auto input = valid_state();
    input.name[0] = name;
    EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
  }
}

TEST(MeasuredStart, RequiresCompletePositionsAndVelocities)
{
  auto input = valid_state();
  input.position.pop_back();
  EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
  input = valid_state();
  input.velocity.clear();
  EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
}

TEST(MeasuredStart, RejectsNonfiniteState)
{
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    auto input = valid_state();
    input.position[0] = invalid;
    EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
    input = valid_state();
    input.velocity[8] = invalid;
    EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
  }
}

TEST(MeasuredStart, RejectsMovingArmOrFingers)
{
  auto input = valid_state();
  input.velocity[2] = -0.0201;
  EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
  input = valid_state();
  input.velocity[8] = 0.0021;
  EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
}

TEST(MeasuredStart, RejectsAsymmetricFingers)
{
  auto input = valid_state();
  input.position[8] -= 0.002;
  EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
}

TEST(MeasuredStart, RejectsZeroFutureAndStaleStamp)
{
  auto input = valid_state();
  EXPECT_THROW(validate_measured_start_state(input, 9.9, 0.5), std::runtime_error);
  EXPECT_THROW(validate_measured_start_state(input, 10.6, 0.5), std::runtime_error);
  input.header.stamp.sec = 0;
  EXPECT_THROW(validate_measured_start_state(input, 0.1, 0.5), std::runtime_error);
}

TEST(MeasuredStart, RejectsMalformedStamp)
{
  auto input = valid_state();
  input.header.stamp.sec = -1;
  EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
  input.header.stamp.sec = 10;
  input.header.stamp.nanosec = 1000000000U;
  EXPECT_THROW(validate_measured_start_state(input, 10.1, 0.5), std::runtime_error);
}

TEST(MeasuredStart, RejectsInvalidClockAndBudget)
{
  for (double invalid : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_THROW(validate_measured_start_state(valid_state(), invalid, 0.5), std::runtime_error);
    EXPECT_THROW(validate_measured_start_state(valid_state(), 10.1, invalid), std::runtime_error);
  }
  EXPECT_THROW(validate_measured_start_state(valid_state(), 10.1, 1.1), std::runtime_error);
}
