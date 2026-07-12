#include "rknn_runtime/preprocess.hpp"

#include <stdexcept>

namespace rknn_runtime {

std::vector<std::uint8_t> preprocess_rgb_cpu(const std::vector<std::uint8_t>& packed_rgb,
                                             std::uint32_t width,
                                             std::uint32_t height) {
  constexpr std::uint32_t kWidth = 320;
  constexpr std::uint32_t kHeight = 320;
  constexpr std::size_t kBytes = static_cast<std::size_t>(kWidth) * kHeight * 3U;
  if (width != kWidth || height != kHeight || packed_rgb.size() != kBytes) {
    throw std::runtime_error("RGB input must be exactly 320x320 packed RGB24");
  }
  return packed_rgb;
}

std::vector<std::uint8_t> preprocess_rgb_rga(const std::vector<std::uint8_t>&,
                                             std::uint32_t,
                                             std::uint32_t) {
  throw std::runtime_error(
      "RGA preprocessing is not available in this build; no CPU fallback was used");
}

}  // namespace rknn_runtime
