#include "roscon_kinematics/gpu_mdn.hpp"
#include <cuda_runtime.h>
#include <cmath>
#include <stdexcept>
#include <string>

namespace roscon_kinematics
{
namespace
{
void requireCuda(cudaError_t result, const char * operation)
{
  if (result != cudaSuccess) {
    throw std::runtime_error(std::string(operation) + ": " + cudaGetErrorString(result));
  }
}

// One thread computes one neuron. Weights are row-major and uploaded once.
__global__ void dense(
  const double * input, const double * weights, const double * bias,
  double * output, int inputs, int outputs, bool activate)
{
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row >= outputs) {return;}
  double value = bias[row];
  for (int col = 0; col < inputs; ++col) {
    value += weights[row * inputs + col] * input[col];
  }
  output[row] = activate ? tanh(value) : value;
}
}

GpuMdn::~GpuMdn()
{
  cudaFree(buffer_);
}

void GpuMdn::initialize(int hidden, int outputs, const std::vector<double> & parameters)
{
  if (hidden < 1 || outputs < 1 ||
    parameters.size() != static_cast<size_t>(hidden * 10 + outputs * (hidden + 1)))
  {
    throw std::runtime_error("Invalid CUDA MDN dimensions");
  }
  int count = 0;
  requireCuda(cudaGetDeviceCount(&count), "MDN CUDA device discovery");
  if (!count) {throw std::runtime_error("No CUDA GPU available for MDN inference");}
  requireCuda(cudaSetDevice(0), "Select MDN GPU");
  cudaFree(buffer_);
  buffer_ = nullptr;
  hidden_size_ = hidden;
  output_size_ = outputs;
  const size_t workspace = 9 + hidden + outputs;
  requireCuda(cudaMalloc(&buffer_, (workspace + parameters.size()) * sizeof(double)),
      "Allocate MDN buffers");
  input_ = buffer_;
  hidden_ = input_ + 9;
  output_ = hidden_ + hidden;
  weights1_ = output_ + outputs;
  bias1_ = weights1_ + hidden * 9;
  weights2_ = bias1_ + hidden;
  bias2_ = weights2_ + outputs * hidden;
  requireCuda(cudaMemcpy(weights1_, parameters.data(), parameters.size() * sizeof(double),
      cudaMemcpyHostToDevice),
              "Upload MDN weights");
  // Verify the kernels at load time and keep first-search JIT work out of the UI.
  infer(std::vector<double>(9, 0.0));
}

std::vector<double> GpuMdn::infer(const std::vector<double> & features)
{
  if (!buffer_ || features.size() != 9) {
    throw std::runtime_error("CUDA MDN not initialized or invalid features");
  }
  requireCuda(cudaMemcpy(input_, features.data(), 9 * sizeof(double), cudaMemcpyHostToDevice),
      "Upload MDN features");
  dense<<<(hidden_size_ + 127) / 128,
      128>>>(input_, weights1_, bias1_, hidden_, 9, hidden_size_, true);
  requireCuda(cudaGetLastError(), "Launch MDN hidden layer");
  dense<<<(output_size_ + 127) / 128,
      128>>>(hidden_, weights2_, bias2_, output_, hidden_size_, output_size_, false);
  requireCuda(cudaGetLastError(), "Launch MDN output layer");
  std::vector<double> result(output_size_);
  // The blocking copy also waits for both kernels and reports execution errors.
  requireCuda(cudaMemcpy(result.data(), output_, result.size() * sizeof(double),
      cudaMemcpyDeviceToHost), "Read MDN output");
  return result;
}
}
