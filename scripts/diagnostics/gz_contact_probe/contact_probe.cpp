// In-process Gazebo controls for an obstacle contact witness. No ROS graph.
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Name.hh>

#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

namespace sim = gz::sim;
namespace c = sim::components;

namespace
{
constexpr std::uint64_t steps = 100;

std::string world(bool sensor, bool touching)
{
  // Same 120 x 120 x 300 mm obstacle as panda_table.sdf. Let a dynamic
  // 50 mm cube fall onto the top face or fall past it in an empty world.
  const std::string contact = sensor ? R"(
      <sensor name="obstacle_contact" type="contact">
        <always_on>true</always_on>
        <update_rate>0</update_rate>
        <contact><collision>obstacle_box</collision></contact>
      </sensor>)" : "";
  return R"(<sdf version="1.9">
    <world name="contact_control">
      <physics name="step" type="ignored"><max_step_size>0.001</max_step_size></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
      <model name="obstacle">
        <static>true</static>
        <link name="obstacle_link">
          <collision name="obstacle_box">
            <geometry><box><size>0.12 0.12 0.30</size></box></geometry>
          </collision>)" + contact + R"(
        </link>
      </model>
      <model name="probe">
        <pose>)" + (touching ? "0" : "0.3") + R"( 0 0.185 0 0 0</pose>
        <link name="probe_link">
          <collision name="probe_box">
            <geometry><box><size>0.05 0.05 0.05</size></box></geometry>
          </collision>
        </link>
      </model>
    </world>
  </sdf>)";
}

struct Observations
{
  std::uint64_t count{0}, covered{0}, contacts{0}, first_contact{0};
  bool consistent{true};

  void observe(const sim::UpdateInfo & info, const sim::EntityComponentManager & ecm)
  {
    if (info.paused) {
      return;
    }
    ++count;
    const auto obstacle = ecm.EntityByComponents(c::Collision(), c::Name("obstacle_box"));
    const auto probe = ecm.EntityByComponents(c::Collision(), c::Name("probe_box"));
    if (info.iterations != count || obstacle == sim::kNullEntity || probe == sim::kNullEntity) {
      consistent = false;
      return;
    }
    const auto * data = ecm.Component<c::ContactSensorData>(obstacle);
    if (!data) {
      return;
    }
    ++covered;
    for (const auto & pair : data->Data().contact()) {
      const auto a = pair.collision1().id();
      const auto b = pair.collision2().id();
      if (!((a == obstacle && b == probe) || (b == obstacle && a == probe))) {
        consistent = false;
      }
    }
    if (data->Data().contact_size() > 0) {
      if (!contacts) {
        first_contact = count;
      }
      ++contacts;
    }
  }

  std::string verdict() const
  {
    if (!consistent || count != steps || covered != steps) {
      return "UNOBSERVED";
    }
    return contacts ? "CONTACT" : "CLEAR";
  }
};

bool check(bool sensor, bool touching, const std::string & expected)
{
  sim::ServerConfig config;
  if (!config.SetSdfString(world(sensor, touching))) {
    throw std::runtime_error("invalid SDF");
  }
  config.SetUpdateRate(1000);
  Observations samples;
  sim::TestFixture fixture(config);
  fixture.OnPostUpdate([&](const sim::UpdateInfo & info,
      const sim::EntityComponentManager & ecm) { samples.observe(info, ecm); }).Finalize();
  const bool ran = fixture.Server()->Run(true, steps, false);
  std::cout << "{\"expected\":\"" << expected << "\",\"observed\":\"" << samples.verdict()
            << "\",\"steps\":" << samples.count << ",\"covered\":" << samples.covered
            << ",\"contact_steps\":" << samples.contacts << ",\"first_contact\":"
            << samples.first_contact << ",\"consistent\":" << (samples.consistent ? "true" : "false")
            << "}" << std::endl;
  return ran && samples.consistent && samples.count == steps && samples.verdict() == expected &&
         (sensor ? samples.covered == steps : samples.covered == 0) &&
         (expected != "CONTACT" || samples.first_contact > 1);
}
}  // namespace

int main()
{
  const bool clear = check(true, false, "CLEAR");
  const bool touch = check(true, true, "CONTACT");
  const bool missing = check(false, true, "UNOBSERVED");
  return clear && touch && missing ? 0 : 1;
}
