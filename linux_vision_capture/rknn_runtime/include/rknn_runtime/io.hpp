#ifndef RKNN_RUNTIME_IO_HPP
#define RKNN_RUNTIME_IO_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rknn_runtime {

std::vector<std::uint8_t> read_binary_file(const std::string& path);
std::vector<std::uint8_t> read_binary_file_exact(const std::string& path,
                                                 std::size_t expected_size);
void write_binary_atomic(const std::string& path, const void* data, std::size_t size);

std::string sha256_hex(const void* data, std::size_t size);
std::string sha256_file(const std::string& path);
std::string json_escape(const std::string& value);

}  // namespace rknn_runtime

#endif
