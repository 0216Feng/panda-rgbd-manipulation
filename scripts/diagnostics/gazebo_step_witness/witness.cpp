#include <gz/msgs/contacts.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <string>
#include <unistd.h>
#include <vector>

namespace
{
constexpr std::size_t limit = 262144;
constexpr char contact_topic[] =
  "/world/panda_table/model/target_cube/link/target_link/sensor/target_cube_contact/contact";

template<typename Clock>
int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

struct TimedSample
{
  uint64_t index;
  int64_t sim_ns;
  int64_t steady_ns;
  int64_t system_ns;
  TimedSample(uint64_t i, int64_t sim)
  : index(i), sim_ns(sim), steady_ns(now_ns<std::chrono::steady_clock>()),
    system_ns(now_ns<std::chrono::system_clock>()) {}
};

struct ContactSamples
{
  std::mutex mutex;
  std::vector<TimedSample> rows;
  uint64_t seen{0}, dropped{0}, invalid_stamp{0};
};
}

namespace panda_gazebo_diagnostics
{
class StepWitness : public gz::sim::System,
  public gz::sim::ISystemConfigure, public gz::sim::ISystemPostUpdate
{
public:
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & settings,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    if (!settings || !settings->HasElement("output") || output_) {return;}
    const auto path = settings->Get<std::string>("output");
    if (path.empty() || path.front() != '/') {return;}
    const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0) {
      std::fprintf(stderr, "PANDA_STEP_WITNESS output refused\n");
      return;
    }
    output_ = fdopen(fd, "w");
    if (!output_) {close(fd);return;}
    steps_.reserve(limit);
    contacts_ = std::make_shared<ContactSamples>();
    contacts_->rows.reserve(limit);
    node_ = std::make_unique<gz::transport::Node>();
    const std::weak_ptr<ContactSamples> subscription = contacts_;
    subscribed_ = node_->Subscribe<gz::msgs::Contacts>(contact_topic,
      [subscription](const gz::msgs::Contacts & msg) {
        const auto state = subscription.lock();
        if (!state) {return;}
        std::lock_guard<std::mutex> lock(state->mutex);
        const auto index = ++state->seen;
        if (!msg.has_header() || !msg.header().has_stamp() ||
          msg.header().stamp().sec() < 0 || msg.header().stamp().sec() > INT64_MAX / 1000000000 - 1 ||
          msg.header().stamp().nsec() < 0 || msg.header().stamp().nsec() >= 1000000000)
        {
          ++state->invalid_stamp;
          return;
        }
        if (state->rows.size() == limit) {++state->dropped;return;}
        const auto &stamp = msg.header().stamp();
        state->rows.emplace_back(index, stamp.sec() * 1000000000 + stamp.nsec());
      });
    std::fprintf(stderr, "PANDA_STEP_WITNESS armed sdk_pid=%ld contact_subscription=%d\n",
      static_cast<long>(getpid()), static_cast<int>(subscribed_));
  }

  void PostUpdate(const gz::sim::UpdateInfo & info, const gz::sim::EntityComponentManager &) override
  {
    if (!output_ || info.paused || info.dt.count() <= 0) {return;}
    if (steps_.size() == limit) {++dropped_steps_;return;}
    steps_.emplace_back(info.iterations,
      std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count());
  }

  ~StepWitness() override
  {
    if (!output_) {return;}
    if (subscribed_) {node_->Unsubscribe(contact_topic);}
    node_.reset();
    std::lock_guard<std::mutex> lock(contacts_->mutex);
    std::fputs("lane,index,sim_ns,steady_ns,system_ns\n", output_);
    for (const auto &s : steps_) {write("world_step", s);}
    for (const auto &s : contacts_->rows) {write("gazebo_contact_receipt", s);}
    std::fprintf(output_, "#status,%ld,%d,%zu,%" PRIu64 ",%zu,%" PRIu64 ",%" PRIu64 "\n",
      static_cast<long>(getpid()), static_cast<int>(subscribed_), steps_.size(), dropped_steps_,
      contacts_->rows.size(), contacts_->dropped, contacts_->invalid_stamp);
    const bool good = !std::ferror(output_);
    const auto rc = std::fclose(output_);
    std::fprintf(stderr, "PANDA_STEP_WITNESS finalized=%d\n", static_cast<int>(good && rc == 0));
  }

private:
  void write(const char *lane, const TimedSample &s)
  {
    std::fprintf(output_, "%s,%" PRIu64 ",%" PRId64 ",%" PRId64 ",%" PRId64 "\n",
      lane, s.index, s.sim_ns, s.steady_ns, s.system_ns);
  }
  FILE *output_{nullptr};
  std::vector<TimedSample> steps_;
  uint64_t dropped_steps_{0};
  std::shared_ptr<ContactSamples> contacts_;
  std::unique_ptr<gz::transport::Node> node_;
  bool subscribed_{false};
};
}

GZ_ADD_PLUGIN(panda_gazebo_diagnostics::StepWitness, gz::sim::System,
  panda_gazebo_diagnostics::StepWitness::ISystemConfigure,
  panda_gazebo_diagnostics::StepWitness::ISystemPostUpdate)
