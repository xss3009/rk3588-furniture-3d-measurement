#include "rknn_runtime/io.hpp"

#include <array>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace rknn_runtime {
namespace {

constexpr std::array<std::uint32_t, 64> kRoundConstants = {
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U,
    0x923f82a4U, 0xab1c5ed5U, 0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
    0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U, 0xe49b69c1U, 0xefbe4786U,
    0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
    0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U,
    0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
    0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U, 0xa2bfe8a1U, 0xa81a664bU,
    0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
    0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU,
    0x5b9cca4fU, 0x682e6ff3U, 0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
    0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
};

std::uint32_t rotate_right(std::uint32_t value, unsigned count) {
  return (value >> count) | (value << (32U - count));
}

void sha256_transform(const std::uint8_t* block, std::array<std::uint32_t, 8>* state) {
  std::array<std::uint32_t, 64> words{};
  for (std::size_t i = 0; i < 16; ++i) {
    words[i] = (static_cast<std::uint32_t>(block[i * 4]) << 24U) |
               (static_cast<std::uint32_t>(block[i * 4 + 1]) << 16U) |
               (static_cast<std::uint32_t>(block[i * 4 + 2]) << 8U) |
               static_cast<std::uint32_t>(block[i * 4 + 3]);
  }
  for (std::size_t i = 16; i < words.size(); ++i) {
    const std::uint32_t s0 = rotate_right(words[i - 15], 7) ^ rotate_right(words[i - 15], 18) ^
                             (words[i - 15] >> 3U);
    const std::uint32_t s1 = rotate_right(words[i - 2], 17) ^ rotate_right(words[i - 2], 19) ^
                             (words[i - 2] >> 10U);
    words[i] = words[i - 16] + s0 + words[i - 7] + s1;
  }

  std::uint32_t a = (*state)[0];
  std::uint32_t b = (*state)[1];
  std::uint32_t c = (*state)[2];
  std::uint32_t d = (*state)[3];
  std::uint32_t e = (*state)[4];
  std::uint32_t f = (*state)[5];
  std::uint32_t g = (*state)[6];
  std::uint32_t h = (*state)[7];
  for (std::size_t i = 0; i < words.size(); ++i) {
    const std::uint32_t sum1 = rotate_right(e, 6) ^ rotate_right(e, 11) ^ rotate_right(e, 25);
    const std::uint32_t choose = (e & f) ^ (~e & g);
    const std::uint32_t temp1 = h + sum1 + choose + kRoundConstants[i] + words[i];
    const std::uint32_t sum0 = rotate_right(a, 2) ^ rotate_right(a, 13) ^ rotate_right(a, 22);
    const std::uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
    const std::uint32_t temp2 = sum0 + majority;
    h = g;
    g = f;
    f = e;
    e = d + temp1;
    d = c;
    c = b;
    b = a;
    a = temp1 + temp2;
  }
  (*state)[0] += a;
  (*state)[1] += b;
  (*state)[2] += c;
  (*state)[3] += d;
  (*state)[4] += e;
  (*state)[5] += f;
  (*state)[6] += g;
  (*state)[7] += h;
}

}  // namespace

std::vector<std::uint8_t> read_binary_file(const std::string& path) {
  std::ifstream stream(path, std::ios::binary | std::ios::ate);
  if (!stream) {
    throw std::runtime_error("cannot open binary file: " + path);
  }
  const std::streamoff end = stream.tellg();
  if (end < 0 || static_cast<unsigned long long>(end) >
                     static_cast<unsigned long long>(std::numeric_limits<std::size_t>::max())) {
    throw std::runtime_error("invalid binary file size: " + path);
  }
  std::vector<std::uint8_t> data(static_cast<std::size_t>(end));
  stream.seekg(0, std::ios::beg);
  if (!data.empty()) {
    stream.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(data.size()));
  }
  if (!stream || stream.gcount() != static_cast<std::streamsize>(data.size())) {
    throw std::runtime_error("failed to read complete binary file: " + path);
  }
  return data;
}

std::vector<std::uint8_t> read_binary_file_exact(const std::string& path,
                                                 std::size_t expected_size) {
  auto data = read_binary_file(path);
  if (data.size() != expected_size) {
    throw std::runtime_error("binary file size mismatch: " + path + " expected=" +
                             std::to_string(expected_size) + " actual=" +
                             std::to_string(data.size()));
  }
  return data;
}

void write_binary_atomic(const std::string& path, const void* data, std::size_t size) {
  if (data == nullptr && size != 0) {
    throw std::runtime_error("cannot write a null binary buffer");
  }
  const std::filesystem::path destination(path);
  if (destination.has_parent_path()) {
    std::filesystem::create_directories(destination.parent_path());
  }
  const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
  const std::filesystem::path temporary = destination.string() + ".tmp." + std::to_string(nonce);
  try {
    std::ofstream stream(temporary, std::ios::binary | std::ios::trunc);
    if (!stream) {
      throw std::runtime_error("cannot create output file: " + temporary.string());
    }
    if (size != 0) {
      stream.write(static_cast<const char*>(data), static_cast<std::streamsize>(size));
    }
    stream.flush();
    if (!stream) {
      throw std::runtime_error("failed to write complete output file: " + temporary.string());
    }
    stream.close();
    std::filesystem::rename(temporary, destination);
  } catch (...) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    throw;
  }
}

std::string sha256_hex(const void* data, std::size_t size) {
  if (data == nullptr && size != 0) {
    throw std::runtime_error("cannot hash a null buffer");
  }
  const auto* bytes = static_cast<const std::uint8_t*>(data);
  std::array<std::uint32_t, 8> state = {
      0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
      0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U,
  };
  std::size_t offset = 0;
  while (size - offset >= 64) {
    sha256_transform(bytes + offset, &state);
    offset += 64;
  }
  std::array<std::uint8_t, 128> tail{};
  const std::size_t remainder = size - offset;
  if (remainder != 0) {
    std::memcpy(tail.data(), bytes + offset, remainder);
  }
  tail[remainder] = 0x80U;
  const std::size_t tail_size = remainder < 56 ? 64 : 128;
  const std::uint64_t bit_length = static_cast<std::uint64_t>(size) * 8U;
  for (std::size_t i = 0; i < 8; ++i) {
    tail[tail_size - 1 - i] = static_cast<std::uint8_t>(bit_length >> (i * 8U));
  }
  sha256_transform(tail.data(), &state);
  if (tail_size == 128) {
    sha256_transform(tail.data() + 64, &state);
  }
  std::ostringstream digest;
  digest << std::hex << std::setfill('0');
  for (std::uint32_t word : state) {
    digest << std::setw(8) << word;
  }
  return digest.str();
}

std::string sha256_file(const std::string& path) {
  const auto data = read_binary_file(path);
  return sha256_hex(data.data(), data.size());
}

std::string json_escape(const std::string& value) {
  std::ostringstream output;
  output << std::hex << std::setfill('0');
  for (unsigned char character : value) {
    switch (character) {
      case '\"': output << "\\\""; break;
      case '\\': output << "\\\\"; break;
      case '\b': output << "\\b"; break;
      case '\f': output << "\\f"; break;
      case '\n': output << "\\n"; break;
      case '\r': output << "\\r"; break;
      case '\t': output << "\\t"; break;
      default:
        if (character < 0x20U) {
          output << "\\u" << std::setw(4) << static_cast<unsigned>(character);
        } else {
          output << static_cast<char>(character);
        }
    }
  }
  return output.str();
}

}  // namespace rknn_runtime
