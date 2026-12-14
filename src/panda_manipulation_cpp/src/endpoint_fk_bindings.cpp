#include "panda_manipulation_cpp/endpoint_fk.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#ifdef PANDA_INSTALLED_ANALYTICAL_IK
#include "panda_manipulation_cpp/analytical_ik.hpp"
#endif

using panda_manipulation_cpp::EndpointFk;

PYBIND11_MODULE(endpoint_fk, module)
{
#ifdef PANDA_INSTALLED_ANALYTICAL_IK
  module.def("hand_solutions", &panda_manipulation_cpp::hand_solutions);
  using panda_manipulation_cpp::BranchProposal;
  pybind11::class_<BranchProposal>(module, "BranchProposal", pybind11::module_local())
    .def_readonly("wrist_index", &BranchProposal::wrist_index)
    .def_readonly("branch", &BranchProposal::branch)
    .def_readonly("joints", &BranchProposal::joints);
  module.def("propose_hand_branches", &panda_manipulation_cpp::propose_hand_branches);
  module.def("propose_release_midpoints", &panda_manipulation_cpp::propose_release_midpoints);
#endif
  pybind11::class_<EndpointFk>(module, "EndpointFk", pybind11::module_local())
    .def(pybind11::init<const std::string &>())
    .def("pose", &EndpointFk::pose)
    .def("link_matrix", &EndpointFk::link_matrix)
    .def("residual", &EndpointFk::residual);
}
