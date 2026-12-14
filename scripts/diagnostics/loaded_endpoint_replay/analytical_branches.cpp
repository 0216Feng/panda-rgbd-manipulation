// Optional offline adapter for He & Liu's Apache-2.0 solver. No ROS graph or controller.
#include "franka_ik_He.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

PYBIND11_MODULE(offline_panda_ik, m)
{
  m.def("solutions", &franka_IK_EE);
}
