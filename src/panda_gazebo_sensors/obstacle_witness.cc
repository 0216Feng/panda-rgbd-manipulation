// Observe the obstacle's own collision component after every physics step.
// No ROS subscription or transport queue lies between the sampler and physics.
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ContactSensorData.hh>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace panda
{
namespace sim = gz::sim;

class ObstacleWitness final : public sim::System,
  public sim::ISystemConfigure, public sim::ISystemPostUpdate
{
public:
  void Configure(const sim::Entity & model, const std::shared_ptr<const sdf::Element> & sdf,
    sim::EntityComponentManager & ecm, sim::EventManager &) override
  {
    const char * path = std::getenv("PANDA_OBSTACLE_TRACE");
    if (!path || !sdf->HasElement("witness_id") || sim::Model(model).Name(ecm) != "dynamic_obstacle") {
      return;
    }
    const auto link = sim::Model(model).LinkByName(ecm, "dynamic_obstacle_link");
    if (link == sim::kNullEntity) {
      return;
    }
    box = sim::Link(link).CollisionByName(ecm, "collision");
    if (box == sim::kNullEntity) {
      return;
    }
    file = std::fopen(path, "wx");
    if (file) {
      std::fprintf(file, "OBSTACLE1 %s %llu\n", sdf->Get<std::string>("witness_id").c_str(),
        static_cast<unsigned long long>(box));
    }
  }

  void PostUpdate(const sim::UpdateInfo & info, const sim::EntityComponentManager & ecm) override
  {
    if (!file || info.paused) {
      return;
    }
    const auto * data = ecm.Component<sim::components::ContactSensorData>(box);
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    const int count = data ? data->Data().contact_size() : -1;
    std::fprintf(file, "%llu %lld %d", static_cast<unsigned long long>(info.iterations),
      static_cast<long long>(ns), count);
    if (count > 0) {
      for (const auto & pair : data->Data().contact()) {
        const auto a = pair.collision1().id();
        const auto b = pair.collision2().id();
        const sim::Entity other = a == box ? b : b == box ? a : sim::kNullEntity;
        std::fprintf(file, " %llu:%llu:%s", static_cast<unsigned long long>(a),
          static_cast<unsigned long long>(b),
          other == sim::kNullEntity ? "unknown" : sim::scopedName(other, ecm).c_str());
      }
    }
    std::fputc('\n', file);
    if (++samples % 1000 == 0) {
      std::fflush(file);
    }
  }

  ~ObstacleWitness() override
  {
    if (file) {
      if (!std::ferror(file)) {
        std::fprintf(file, "END %llu\n", samples);
      }
      std::fclose(file);
    }
  }

private:
  std::FILE * file{nullptr};
  sim::Entity box{sim::kNullEntity};
  unsigned long long samples{0};
};
}  // namespace panda

GZ_ADD_PLUGIN(panda::ObstacleWitness, gz::sim::System,
  gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
