// 자세 묶음의 충돌 비용, OpenCL GPU. 식은 trajopt_math.inl 한 벌, 일꾼 하나가 자세 하나 (trajopt_backend.hpp 의 collide 와 같은 차례)
#include "trajopt_backend.hpp"

#ifdef SRF_ENGINE_HAS_OPENCL
#include <stdexcept>
#include <utility>

#include "srf_engine/compute/opencl_device.hpp"

namespace srf_manipulation::trajopt {
namespace {

#define TRAJOPT_MATH(...) #__VA_ARGS__
const char* kMath =
#include "trajopt_math.inl"
    ;
#undef TRAJOPT_MATH

const char* kHead = R"CL(
#define FN
#define MEM __global const
typedef float real;
)CL";
const char* kKernel = R"CL(
__kernel void collide(__global const float* poses, __global const float* joints, __global const float* spheres, __global const float* grids,
                      __global const float* distances, __global const float* pairs, const int count, __global float* out) {
  const int i = get_global_id(0);
  float q[JOINTS], at[12 * (JOINTS + 1)], axis[3 * JOINTS], origin[3 * JOINTS], slope[JOINTS];
  for (int k = 0; k < JOINTS; ++k) { q[k] = poses[JOINTS * i + k]; slope[k] = 0; }
  trajopt_place(JOINTS, joints, q, at, axis, origin);
  float cost = 0;
  for (int n = 0; n < count; ++n) cost += trajopt_pair(pairs + 4 * n, spheres, grids, distances, at, axis, origin, slope);
  out[(JOINTS + 1) * i] = cost;
  for (int k = 0; k < JOINTS; ++k) out[(JOINTS + 1) * i + 1 + k] = slope[k];
}
)CL";

void check(cl_int status, const char* what) {
  if (status != CL_SUCCESS) throw std::runtime_error(std::string(what) + " (OpenCL " + std::to_string(status) + ")");
}

class OpenClBackend final : public Backend {
 public:
  OpenClBackend(cl_device_id device, std::string name, std::size_t joints) : name_(std::move(name)), joints_(joints) {
    try {
      cl_int status = CL_SUCCESS;
      context_ = clCreateContext(nullptr, 1, &device, nullptr, nullptr, &status), check(status, "clCreateContext");
      queue_ = clCreateCommandQueue(context_, device, 0, &status), check(status, "clCreateCommandQueue");
      const char* sources[] = {kHead, kMath, kKernel};
      program_ = clCreateProgramWithSource(context_, 3, sources, nullptr, &status), check(status, "clCreateProgramWithSource");
      status = clBuildProgram(program_, 1, &device, ("-DJOINTS=" + std::to_string(joints)).c_str(), nullptr, nullptr);
      if (status != CL_SUCCESS) {
        char text[1000] = {};
        clGetProgramBuildInfo(program_, device, CL_PROGRAM_BUILD_LOG, sizeof(text) - 1, text, nullptr);
        throw std::runtime_error(std::string("clBuildProgram: ") + text);
      }
      kernel_ = clCreateKernel(program_, "collide", &status), check(status, "clCreateKernel");
    } catch (...) {
      release();
      throw;
    }
  }
  ~OpenClBackend() override { release(); }
  OpenClBackend(const OpenClBackend&) = delete;
  OpenClBackend& operator=(const OpenClBackend&) = delete;
  [[nodiscard]] std::string name() const override { return name_; }

  void load(const CollisionModel& model) override {
    if (model.joints.size() != 6 * joints_) throw std::invalid_argument("the scene has " + std::to_string(model.joints.size() / 6) + " joints, the kernel " + std::to_string(joints_));
    pairs_ = static_cast<int>(model.pairs.size() / 4);
    std::size_t at = 1;
    for (const auto* v : {&model.joints, &model.spheres, &model.grids, &model.distances, &model.pairs}) fill(buffers_[at++], *v);
  }
  void collide(const std::vector<float>& q, std::vector<float>& out) override {
    const std::size_t poses = q.size() / joints_;
    out.resize(poses * (joints_ + 1));
    if (poses == 0) return;
    fill(buffers_[0], q), reserve(buffers_[6], out.size() * sizeof(float));
    cl_uint arg = 0;
    for (std::size_t i = 0; i < 6; ++i) check(clSetKernelArg(kernel_, arg++, sizeof(cl_mem), &buffers_[i].memory), "arg");
    check(clSetKernelArg(kernel_, arg++, sizeof(int), &pairs_), "arg"), check(clSetKernelArg(kernel_, arg, sizeof(cl_mem), &buffers_[6].memory), "arg");
    check(clEnqueueNDRangeKernel(queue_, kernel_, 1, nullptr, &poses, nullptr, 0, nullptr, nullptr), "clEnqueueNDRangeKernel");
    check(clEnqueueReadBuffer(queue_, buffers_[6].memory, CL_TRUE, 0, out.size() * sizeof(float), out.data(), 0, nullptr, nullptr), "read");
  }

 private:
  struct Buffer {
    cl_mem memory = nullptr;
    std::size_t bytes = 0;
  };
  void reserve(Buffer& buffer, std::size_t bytes) {
    if (bytes <= buffer.bytes) return;
    if (buffer.memory != nullptr) clReleaseMemObject(std::exchange(buffer.memory, nullptr));
    buffer.bytes = 0;
    cl_int status = CL_SUCCESS;
    buffer.memory = clCreateBuffer(context_, CL_MEM_READ_WRITE, bytes, nullptr, &status), check(status, "clCreateBuffer");
    buffer.bytes = bytes;
  }
  void fill(Buffer& buffer, const std::vector<float>& values) {
    reserve(buffer, std::max<std::size_t>(values.size(), 1) * sizeof(float));
    if (!values.empty()) check(clEnqueueWriteBuffer(queue_, buffer.memory, CL_TRUE, 0, values.size() * sizeof(float), values.data(), 0, nullptr, nullptr), "write");
  }
  void release() {
    for (auto& b : buffers_) if (b.memory != nullptr) clReleaseMemObject(b.memory);
    if (kernel_ != nullptr) clReleaseKernel(kernel_);
    if (program_ != nullptr) clReleaseProgram(program_);
    if (queue_ != nullptr) clReleaseCommandQueue(queue_);
    if (context_ != nullptr) clReleaseContext(context_);
  }
  std::string name_;
  std::size_t joints_;
  cl_context context_ = nullptr;
  cl_command_queue queue_ = nullptr;
  cl_program program_ = nullptr;
  cl_kernel kernel_ = nullptr;
  Buffer buffers_[7];  // 자세 · 관절 · 공 · 거리장 표 · 거리 · 쌍 · 답
  int pairs_ = 0;
};

}  // namespace

std::unique_ptr<Backend> make_opencl_backend(const std::string& want, std::size_t joints, std::string& log) {
  for (const auto& found : srf_engine::compute::opencl_devices(want, log)) {
    try {
      return std::make_unique<OpenClBackend>(found.device, found.kind + ": " + found.name, joints);
    } catch (const std::exception& error) {
      log += found.kind + " (" + found.name + ") failed: " + error.what() + " · ";
    }
  }
  return nullptr;
}

}  // namespace srf_manipulation::trajopt
#endif
