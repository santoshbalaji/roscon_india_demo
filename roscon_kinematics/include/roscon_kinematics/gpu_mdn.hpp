#pragma once
#include <vector>

namespace roscon_kinematics
{
// Persistent CUDA buffers for the two dense layers. Sampling and IK validation
// stay separate from neural inference, so the checkpoint format is unchanged.
class GpuMdn
{
public:
  GpuMdn() = default;
  ~GpuMdn();
  GpuMdn(const GpuMdn &) = delete;
  GpuMdn & operator=(const GpuMdn &) = delete;
  void initialize(int hidden, int outputs, const std::vector<double> & parameters);
  std::vector<double> infer(const std::vector<double> & features);

private:
  double *buffer_ = nullptr;
  double *input_ = nullptr, *hidden_ = nullptr, *output_ = nullptr;
  double *weights1_ = nullptr, *bias1_ = nullptr, *weights2_ = nullptr, *bias2_ = nullptr;
  int hidden_size_ = 0, output_size_ = 0;
};
}
