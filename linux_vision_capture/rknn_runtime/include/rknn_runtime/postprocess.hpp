#ifndef RKNN_RUNTIME_POSTPROCESS_HPP
#define RKNN_RUNTIME_POSTPROCESS_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rknn_runtime {

enum class TensorType {
  kFloat32,
  kFloat16,
  kInt8,
  kUInt8,
  kInt16,
  kUInt16,
  kInt32,
  kUInt32,
  kInt64,
  kBool,
  kBFloat16,
  kUnknown,
};

enum class TensorLayout { kNchw, kNhwc, kNc1hwc2, kUndefined };

enum class Quantization { kNone, kDfp, kAffineAsymmetric, kUnknown };

struct TensorContract {
  std::uint32_t index = 0;
  std::string name;
  TensorType type = TensorType::kUnknown;
  TensorLayout layout = TensorLayout::kUndefined;
  std::vector<std::uint32_t> dims;
  std::uint32_t element_count = 0;
  std::uint32_t byte_size = 0;
  std::uint32_t byte_size_with_stride = 0;
  std::uint32_t width_stride = 0;
  std::uint32_t height_stride = 0;
  Quantization quantization = Quantization::kNone;
  std::int32_t zero_point = 0;
  float scale = 1.0F;
  std::int8_t fractional_length = 0;
};

struct SegmentationOutput {
  std::vector<float> foreground_probability;
  std::vector<std::uint8_t> mask;
};

void validate_fast_scnn_contract(const TensorContract& input, const TensorContract& output);

SegmentationOutput postprocess_binary_logits(const void* data,
                                             std::size_t byte_count,
                                             const TensorContract& contract,
                                             float threshold);

}  // namespace rknn_runtime

#endif
