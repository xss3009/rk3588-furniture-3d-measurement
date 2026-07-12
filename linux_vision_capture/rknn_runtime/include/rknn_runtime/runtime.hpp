#ifndef RKNN_RUNTIME_RUNTIME_HPP
#define RKNN_RUNTIME_RUNTIME_HPP

#include "rknn_runtime/postprocess.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rknn_runtime {

struct RuntimeVersions {
  std::string api;
  std::string driver;
};

struct InferenceResult {
  std::vector<std::uint8_t> output;
  double inference_ms = 0.0;
};

class RknnSession {
 public:
  explicit RknnSession(const std::vector<std::uint8_t>& model);
  ~RknnSession();

  RknnSession(const RknnSession&) = delete;
  RknnSession& operator=(const RknnSession&) = delete;

  const TensorContract& input_contract() const;
  const TensorContract& native_input_contract() const;
  const TensorContract& output_contract() const;
  const TensorContract& native_output_contract() const;
  const RuntimeVersions& versions() const;

  InferenceResult infer_rgb(const std::vector<std::uint8_t>& rgb);
  InferenceResult infer_raw(const std::vector<std::uint8_t>& raw,
                            const TensorContract& declaration);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

std::size_t native_buffer_size(const TensorContract& contract);

}  // namespace rknn_runtime

#endif
