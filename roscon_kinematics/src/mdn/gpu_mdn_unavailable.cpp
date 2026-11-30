#include "roscon_kinematics/gpu_mdn.hpp"
#include <stdexcept>
namespace roscon_kinematics
{
GpuMdn::~GpuMdn() = default;
void GpuMdn::initialize(int, int, const std::vector<double> &)
{
  throw std::runtime_error(
      "MDN CUDA support was not built; rebuild with ROSCON_ENABLE_CUDA=ON or explicitly select cpu");
}
std::vector<double> GpuMdn::infer(const std::vector<double> &)
{
  throw std::runtime_error("MDN CUDA support was not built");
}
}
