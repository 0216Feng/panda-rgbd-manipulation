// Exercise the actual pinned Stop body; replace only the worker with a slow exit.
#include PANDA_SENSOR_IMPLEMENTATION
#include <future>
#include <iostream>

int main(int argc, char **argv)
{
  gz::sim::systems::SensorsPrivate sensor;
  const std::string mode = argc == 2 ? argv[1] : "overlap";
  if (mode == "empty")
  {
    sensor.Stop();
    sensor.Stop();
    std::cout << "EMPTY_REPEATED_STOP_END" << std::endl;
    return 0;
  }
  if (mode != "overlap" && mode != "sequential")
    return 2;
  sensor.running = true;
  std::promise<void> worker_ready;
  sensor.renderThread = std::thread([&] {
    worker_ready.set_value();
    while (sensor.running.load())
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    std::cout << "WORKER_EXIT" << std::endl;
  });
  worker_ready.get_future().wait();
  std::thread first([&] {
    std::cout << "FIRST_STOP_BEGIN" << std::endl;
    sensor.Stop();
    std::cout << "FIRST_STOP_END" << std::endl;
  });
  while (sensor.running.load())
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  if (mode == "sequential")
    first.join();
  else
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  std::thread second([&] {
    std::cout << "SECOND_STOP_BEGIN" << std::endl;
    sensor.Stop();
    std::cout << "SECOND_STOP_END" << std::endl;
  });
  if (first.joinable())
    first.join();
  second.join();
  sensor.Stop();
  std::cout << "REPEATED_STOP_END" << std::endl;
}
