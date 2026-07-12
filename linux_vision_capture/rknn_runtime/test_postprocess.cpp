#include "rknn_runtime/postprocess.hpp"
#include "rknn_runtime/io.hpp"
#include "rknn_runtime/preprocess.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rr = rknn_runtime;

namespace {

int failures = 0;

void expect(bool condition, const std::string& message) {
  if (!condition) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

template <typename Function>
void expect_throw(Function&& function, const std::string& message) {
  try {
    function();
    expect(false, message);
  } catch (const std::exception&) {
  }
}

rr::TensorContract input_contract(rr::TensorLayout layout) {
  rr::TensorContract contract;
  contract.name = "image";
  contract.type = rr::TensorType::kInt8;
  contract.layout = layout;
  contract.dims = layout == rr::TensorLayout::kNchw
                      ? std::vector<std::uint32_t>{1, 3, 320, 320}
                      : std::vector<std::uint32_t>{1, 320, 320, 3};
  contract.element_count = 1U * 3U * 320U * 320U;
  contract.byte_size = contract.element_count;
  return contract;
}

rr::TensorContract output_contract(rr::TensorLayout layout, rr::TensorType type) {
  rr::TensorContract contract;
  contract.name = "logits";
  contract.type = type;
  contract.layout = layout;
  contract.dims = layout == rr::TensorLayout::kNchw
                      ? std::vector<std::uint32_t>{1, 2, 2, 2}
                      : std::vector<std::uint32_t>{1, 2, 2, 2};
  contract.element_count = 8;
  contract.byte_size = type == rr::TensorType::kFloat32 ? 32 : 8;
  return contract;
}

std::vector<std::uint8_t> bytes_from_floats(const std::vector<float>& values) {
  std::vector<std::uint8_t> bytes(values.size() * sizeof(float));
  std::memcpy(bytes.data(), values.data(), bytes.size());
  return bytes;
}

void test_contract_validation() {
  auto input = input_contract(rr::TensorLayout::kNchw);
  auto output = output_contract(rr::TensorLayout::kNchw, rr::TensorType::kFloat32);
  output.dims = {1, 2, 320, 320};
  output.element_count = 1U * 2U * 320U * 320U;
  output.byte_size = output.element_count * sizeof(float);
  rr::validate_fast_scnn_contract(input, output);

  input.dims = {1, 3, 224, 224};
  expect_throw([&] { rr::validate_fast_scnn_contract(input, output); },
               "reject input spatial shape other than 320x320");

  input = input_contract(rr::TensorLayout::kNhwc);
  output.dims = {1, 320, 320, 3};
  expect_throw([&] { rr::validate_fast_scnn_contract(input, output); },
               "reject output with other than two classes");
}

void test_nchw_fp32_softmax_and_threshold() {
  auto contract = output_contract(rr::TensorLayout::kNchw, rr::TensorType::kFloat32);
  const std::vector<float> logits = {
      1000.0F, 0.0F, 2.0F, -2.0F,
      1000.0F, 2.0F, 0.0F, -1.0F,
  };
  const auto bytes = bytes_from_floats(logits);
  const auto output = rr::postprocess_binary_logits(bytes.data(), bytes.size(), contract, 0.5F);

  expect(output.foreground_probability.size() == 4, "produce one probability per pixel");
  expect(std::fabs(output.foreground_probability[0] - 0.5F) < 1e-6F,
         "stable softmax handles very large equal logits");
  expect(output.foreground_probability[1] > 0.88F, "NCHW class indexing is correct");
  expect(output.foreground_probability[2] < 0.12F, "NCHW background logit is correct");
  expect(output.mask == std::vector<std::uint8_t>({255, 255, 0, 255}),
         "threshold is inclusive and mask uses 0/255");
}

void test_nhwc_int8_affine_dequantization() {
  auto contract = output_contract(rr::TensorLayout::kNhwc, rr::TensorType::kInt8);
  contract.quantization = rr::Quantization::kAffineAsymmetric;
  contract.zero_point = -3;
  contract.scale = 0.5F;
  const std::vector<std::int8_t> logits = {
      -3, -1, 1, -3, -3, -3, -5, -3,
  };
  const auto output = rr::postprocess_binary_logits(logits.data(), logits.size(), contract, 0.6F);

  expect(output.foreground_probability[0] > 0.73F, "INT8 affine values are dequantized");
  expect(output.foreground_probability[1] < 0.13F, "NHWC class indexing is correct");
  expect(std::fabs(output.foreground_probability[2] - 0.5F) < 1e-6F,
         "zero-point cancellation preserves equal logits");
  expect(output.mask == std::vector<std::uint8_t>({255, 0, 0, 255}),
         "custom threshold applies to dequantized logits");
}

void test_uint8_and_errors() {
  auto contract = output_contract(rr::TensorLayout::kNhwc, rr::TensorType::kUInt8);
  contract.quantization = rr::Quantization::kAffineAsymmetric;
  contract.zero_point = 128;
  contract.scale = 0.25F;
  const std::vector<std::uint8_t> logits = {128, 132, 132, 128, 128, 128, 124, 128};
  const auto output = rr::postprocess_binary_logits(logits.data(), logits.size(), contract, 0.5F);
  expect(output.mask == std::vector<std::uint8_t>({255, 0, 255, 255}),
         "UINT8 affine output is supported");

  expect_throw(
      [&] { rr::postprocess_binary_logits(logits.data(), logits.size() - 1, contract, 0.5F); },
      "reject a short output buffer");
  contract.type = rr::TensorType::kInt16;
  expect_throw([&] { rr::postprocess_binary_logits(logits.data(), logits.size(), contract, 0.5F); },
               "reject unsupported native output type");
  contract.type = rr::TensorType::kUInt8;
  expect_throw([&] { rr::postprocess_binary_logits(logits.data(), logits.size(), contract, 1.1F); },
               "reject threshold outside zero to one");
}

void test_fp16_dfp_and_nc1hwc2_outputs() {
  auto fp16 = output_contract(rr::TensorLayout::kNchw, rr::TensorType::kFloat16);
  fp16.byte_size = 16;
  const std::vector<std::uint16_t> fp16_logits = {
      0x0000, 0x3c00, 0x4000, 0xbc00,
      0x3c00, 0x0000, 0x4000, 0x0000,
  };
  const auto fp16_output =
      rr::postprocess_binary_logits(fp16_logits.data(), fp16.byte_size, fp16, 0.5F);
  expect(fp16_output.mask == std::vector<std::uint8_t>({255, 0, 255, 255}),
         "FP16 logits are decoded without forcing FP32 output");

  auto dfp = output_contract(rr::TensorLayout::kNhwc, rr::TensorType::kInt8);
  dfp.quantization = rr::Quantization::kDfp;
  dfp.fractional_length = 1;
  const std::vector<std::int8_t> dfp_logits = {0, 2, 2, 0, 0, 0, -2, 0};
  const auto dfp_output =
      rr::postprocess_binary_logits(dfp_logits.data(), dfp_logits.size(), dfp, 0.5F);
  expect(dfp_output.mask == std::vector<std::uint8_t>({255, 0, 255, 255}),
         "DFP INT8 output uses the queried fractional length");

  auto blocked = output_contract(rr::TensorLayout::kNc1hwc2, rr::TensorType::kInt8);
  blocked.dims = {1, 1, 2, 2, 2};
  blocked.quantization = rr::Quantization::kAffineAsymmetric;
  blocked.scale = 1.0F;
  const std::vector<std::int8_t> blocked_logits = {0, 2, 2, 0, 0, 0, -2, 0};
  const auto blocked_output =
      rr::postprocess_binary_logits(blocked_logits.data(), blocked_logits.size(), blocked, 0.5F);
  expect(blocked_output.mask == std::vector<std::uint8_t>({255, 0, 255, 255}),
         "NC1HWC2 two-class output is indexed using the queried blocked layout");
}

void test_preprocess_contract() {
  const std::vector<std::uint8_t> rgb(320U * 320U * 3U, 7);
  expect(rr::preprocess_rgb_cpu(rgb, 320, 320) == rgb,
         "CPU preprocessor preserves exact packed RGB24 input");
  expect_throw([&] { rr::preprocess_rgb_cpu(rgb, 319, 320); },
               "CPU preprocessor rejects shape mismatch");
  expect_throw([&] { rr::preprocess_rgb_rga(rgb, 320, 320); },
               "unavailable RGA hook fails instead of falling back");
}

void test_sha256_and_json_escape() {
  const std::vector<std::uint8_t> empty;
  expect(rr::sha256_hex(empty.data(), empty.size()) ==
             "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
         "SHA-256 empty vector matches the standard digest");
  const std::string abc = "abc";
  expect(rr::sha256_hex(abc.data(), abc.size()) ==
             "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
         "SHA-256 abc vector matches the standard digest");
  const std::string million_a(1000000, 'a');
  expect(rr::sha256_hex(million_a.data(), million_a.size()) ==
             "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0",
         "SHA-256 handles many complete blocks and final padding");
  expect(rr::json_escape("quote\" slash\\ newline\n tab\t control\x01") ==
             "quote\\\" slash\\\\ newline\\n tab\\t control\\u0001",
         "JSON string escaping covers quotes, slashes, whitespace and controls");
}

void test_strict_binary_io() {
  const auto directory = std::filesystem::temp_directory_path() / "rknn_runtime_host_test";
  std::filesystem::create_directories(directory);
  const auto path = directory / "values.bin";
  const std::vector<std::uint8_t> values = {1, 2, 3, 4};
  rr::write_binary_atomic(path.string(), values.data(), values.size());
  expect(rr::read_binary_file(path.string()) == values, "binary file round-trips exactly");
  expect(rr::read_binary_file_exact(path.string(), values.size()) == values,
         "exact binary read accepts the queried byte count");
  expect_throw([&] { rr::read_binary_file_exact(path.string(), values.size() + 1); },
               "exact binary read rejects a byte count mismatch");
  expect_throw([&] { rr::read_binary_file((directory / "missing.rknn").string()); },
               "missing model/input file is rejected");
  expect(rr::sha256_file(path.string()) == rr::sha256_hex(values.data(), values.size()),
         "file SHA-256 hashes the exact bytes read");
  std::filesystem::remove_all(directory);
}

}  // namespace

int main() {
  test_contract_validation();
  test_nchw_fp32_softmax_and_threshold();
  test_nhwc_int8_affine_dequantization();
  test_uint8_and_errors();
  test_fp16_dfp_and_nc1hwc2_outputs();
  test_preprocess_contract();
  test_sha256_and_json_escape();
  test_strict_binary_io();
  if (failures != 0) {
    std::cerr << failures << " assertion(s) failed\n";
    return 1;
  }
  std::cout << "pure postprocess tests passed\n";
  return 0;
}
