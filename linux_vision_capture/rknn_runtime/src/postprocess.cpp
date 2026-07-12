#include "rknn_runtime/postprocess.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace rknn_runtime {
namespace {

struct Shape {
  std::uint32_t batch;
  std::uint32_t channels;
  std::uint32_t height;
  std::uint32_t width;
  std::uint32_t channel_inner;
};

Shape shape_of(const TensorContract& contract) {
  if (contract.layout == TensorLayout::kNchw) {
    if (contract.dims.size() != 4) {
      throw std::runtime_error("NCHW tensor rank must be 4");
    }
    return {contract.dims[0], contract.dims[1], contract.dims[2], contract.dims[3], 1};
  }
  if (contract.layout == TensorLayout::kNhwc) {
    if (contract.dims.size() != 4) {
      throw std::runtime_error("NHWC tensor rank must be 4");
    }
    return {contract.dims[0], contract.dims[3], contract.dims[1], contract.dims[2], 1};
  }
  if (contract.layout == TensorLayout::kNc1hwc2) {
    if (contract.dims.size() != 5) {
      throw std::runtime_error("NC1HWC2 tensor rank must be 5");
    }
    return {contract.dims[0], contract.dims[1] * contract.dims[4], contract.dims[2],
            contract.dims[3], contract.dims[4]};
  }
  throw std::runtime_error("tensor layout must be NCHW, NHWC or NC1HWC2");
}

std::size_t type_size(TensorType type) {
  switch (type) {
    case TensorType::kFloat32:
      return sizeof(float);
    case TensorType::kFloat16:
      return sizeof(std::uint16_t);
    case TensorType::kInt8:
    case TensorType::kUInt8:
      return 1;
    default:
      throw std::runtime_error("unsupported output tensor type");
  }
}

float half_to_float(std::uint16_t bits) {
  const float sign = (bits & 0x8000U) != 0 ? -1.0F : 1.0F;
  const std::uint16_t exponent = static_cast<std::uint16_t>((bits >> 10U) & 0x1fU);
  const std::uint16_t mantissa = static_cast<std::uint16_t>(bits & 0x03ffU);
  if (exponent == 0) {
    return sign * std::ldexp(static_cast<float>(mantissa), -24);
  }
  if (exponent == 0x1fU) {
    return mantissa == 0 ? sign * std::numeric_limits<float>::infinity()
                         : std::numeric_limits<float>::quiet_NaN();
  }
  return sign * std::ldexp(1.0F + static_cast<float>(mantissa) / 1024.0F,
                           static_cast<int>(exponent) - 15);
}

float read_value(const void* data, std::size_t index, const TensorContract& contract) {
  if (contract.type == TensorType::kFloat32) {
    float value = 0.0F;
    std::memcpy(&value, static_cast<const std::uint8_t*>(data) + index * sizeof(float), sizeof(value));
    if (!std::isfinite(value)) {
      throw std::runtime_error("output contains a non-finite logit");
    }
    return value;
  }
  if (contract.type == TensorType::kFloat16) {
    std::uint16_t bits = 0;
    std::memcpy(&bits, static_cast<const std::uint8_t*>(data) + index * sizeof(bits), sizeof(bits));
    const float value = half_to_float(bits);
    if (!std::isfinite(value)) {
      throw std::runtime_error("output contains a non-finite logit");
    }
    return value;
  }
  int value = 0;
  if (contract.type == TensorType::kInt8) {
    value = static_cast<const std::int8_t*>(data)[index];
  } else if (contract.type == TensorType::kUInt8) {
    value = static_cast<const std::uint8_t*>(data)[index];
  } else {
    throw std::runtime_error("unsupported output tensor type");
  }
  float decoded = 0.0F;
  if (contract.quantization == Quantization::kAffineAsymmetric) {
    if (!std::isfinite(contract.scale) || contract.scale <= 0.0F) {
      throw std::runtime_error("affine output requires a positive finite scale");
    }
    decoded = static_cast<float>(value - contract.zero_point) * contract.scale;
  } else if (contract.quantization == Quantization::kDfp) {
    decoded = std::ldexp(static_cast<float>(value), -contract.fractional_length);
  } else {
    throw std::runtime_error("integer output requires affine or DFP quantization parameters");
  }
  if (!std::isfinite(decoded)) {
    throw std::runtime_error("output quantization produced a non-finite logit");
  }
  return decoded;
}

std::size_t value_index(const Shape& shape,
                        TensorLayout layout,
                        std::uint32_t channel,
                        std::uint32_t y,
                        std::uint32_t x) {
  if (layout == TensorLayout::kNchw) {
    return (static_cast<std::size_t>(channel) * shape.height + y) * shape.width + x;
  }
  if (layout == TensorLayout::kNhwc) {
    return (static_cast<std::size_t>(y) * shape.width + x) * shape.channels + channel;
  }
  const std::uint32_t outer = channel / shape.channel_inner;
  const std::uint32_t inner = channel % shape.channel_inner;
  return (((static_cast<std::size_t>(outer) * shape.height + y) * shape.width + x) *
          shape.channel_inner) + inner;
}

}  // namespace

void validate_fast_scnn_contract(const TensorContract& input, const TensorContract& output) {
  const Shape input_shape = shape_of(input);
  if (input_shape.batch != 1 || input_shape.channels != 3 || input_shape.height != 320 ||
      input_shape.width != 320) {
    throw std::runtime_error("input contract must describe 1x3x320x320 RGB");
  }
  const Shape output_shape = shape_of(output);
  if (output_shape.batch != 1 || output_shape.channels != 2 || output_shape.height != 320 ||
      output_shape.width != 320) {
    throw std::runtime_error("output contract must describe 1x2x320x320 logits");
  }
}

SegmentationOutput postprocess_binary_logits(const void* data,
                                             std::size_t byte_count,
                                             const TensorContract& contract,
                                             float threshold) {
  if (data == nullptr) {
    throw std::runtime_error("output buffer is null");
  }
  if (!std::isfinite(threshold) || threshold < 0.0F || threshold > 1.0F) {
    throw std::runtime_error("threshold must be between zero and one");
  }
  const Shape shape = shape_of(contract);
  if (shape.batch != 1 || shape.channels != 2 || shape.height == 0 || shape.width == 0) {
    throw std::runtime_error("binary logits must have one batch and two classes");
  }
  const std::size_t expected_elements =
      static_cast<std::size_t>(shape.channels) * shape.height * shape.width;
  const std::size_t expected_bytes = expected_elements * type_size(contract.type);
  if (byte_count != expected_bytes || contract.element_count != expected_elements ||
      contract.byte_size != expected_bytes) {
    throw std::runtime_error("output byte count does not match queried tensor contract");
  }

  SegmentationOutput result;
  const std::size_t pixels = static_cast<std::size_t>(shape.height) * shape.width;
  result.foreground_probability.resize(pixels);
  result.mask.resize(pixels);
  for (std::uint32_t y = 0; y < shape.height; ++y) {
    for (std::uint32_t x = 0; x < shape.width; ++x) {
      const float background = read_value(data, value_index(shape, contract.layout, 0, y, x), contract);
      const float foreground = read_value(data, value_index(shape, contract.layout, 1, y, x), contract);
      const float difference = background - foreground;
      float probability = 0.0F;
      if (difference >= 0.0F) {
        const float exp_neg = std::exp(-difference);
        probability = exp_neg / (1.0F + exp_neg);
      } else {
        probability = 1.0F / (1.0F + std::exp(difference));
      }
      const std::size_t pixel = static_cast<std::size_t>(y) * shape.width + x;
      result.foreground_probability[pixel] = probability;
      result.mask[pixel] = probability >= threshold ? 255 : 0;
    }
  }
  return result;
}

}  // namespace rknn_runtime
