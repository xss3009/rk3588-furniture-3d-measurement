#ifndef RKNN_RUNTIME_PREPROCESS_HPP
#define RKNN_RUNTIME_PREPROCESS_HPP

#include <cstdint>
#include <vector>

namespace rknn_runtime {

std::vector<std::uint8_t> preprocess_rgb_cpu(const std::vector<std::uint8_t>& packed_rgb,
                                             std::uint32_t width,
                                             std::uint32_t height);

std::vector<std::uint8_t> preprocess_rgb_rga(const std::vector<std::uint8_t>& packed_rgb,
                                             std::uint32_t width,
                                             std::uint32_t height);

}  // namespace rknn_runtime

#endif
