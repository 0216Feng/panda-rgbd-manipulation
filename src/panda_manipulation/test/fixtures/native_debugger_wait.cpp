#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <unistd.h>

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "wait";
  if (mode == "success") {return 0;}
  if (mode == "failure") {return 7;}
  std::printf("PANDA_DEBUGGER_FIXTURE_WAITING pid=%ld pgid=%ld\n",
    static_cast<long>(getpid()), static_cast<long>(getpgrp()));
  std::fflush(stdout);
  while (true) {std::this_thread::sleep_for(std::chrono::milliseconds(20));}
}
