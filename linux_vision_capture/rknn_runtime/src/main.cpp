#include "rknn_runtime/io.hpp"
#include "rknn_runtime/postprocess.hpp"
#include "rknn_runtime/preprocess.hpp"
#include "rknn_runtime/runtime.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rr = rknn_runtime;

namespace {

struct Options {
  std::string model_path;
  std::string rgb_path;
  std::string raw_path;
  std::string raw_type;
  std::string raw_layout;
  std::string raw_shape;
  std::string probability_path;
  std::string mask_path;
  std::string preprocess = "cpu";
  float threshold = 0.5F;
};

std::string lower(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char character) {
    return static_cast<char>(std::tolower(character));
  });
  return value;
}

std::string required_value(int argc, char** argv, int* index, const std::string& option) {
  if (*index + 1 >= argc) {
    throw std::runtime_error("missing value for " + option);
  }
  ++*index;
  return argv[*index];
}

float parse_threshold(const std::string& text) {
  std::size_t consumed = 0;
  const float value = std::stof(text, &consumed);
  if (consumed != text.size() || !std::isfinite(value) || value < 0.0F || value > 1.0F) {
    throw std::runtime_error("--threshold must be a finite number from 0 to 1");
  }
  return value;
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--model") {
      options.model_path = required_value(argc, argv, &index, argument);
    } else if (argument == "--rgb") {
      options.rgb_path = required_value(argc, argv, &index, argument);
    } else if (argument == "--raw") {
      options.raw_path = required_value(argc, argv, &index, argument);
    } else if (argument == "--raw-type") {
      options.raw_type = required_value(argc, argv, &index, argument);
    } else if (argument == "--raw-layout") {
      options.raw_layout = required_value(argc, argv, &index, argument);
    } else if (argument == "--raw-shape") {
      options.raw_shape = required_value(argc, argv, &index, argument);
    } else if (argument == "--prob-out") {
      options.probability_path = required_value(argc, argv, &index, argument);
    } else if (argument == "--mask-out") {
      options.mask_path = required_value(argc, argv, &index, argument);
    } else if (argument == "--threshold") {
      options.threshold = parse_threshold(required_value(argc, argv, &index, argument));
    } else if (argument == "--preprocess") {
      options.preprocess = lower(required_value(argc, argv, &index, argument));
    } else if (argument == "--help") {
      std::cout
          << "Usage: rknn_fast_scnn --model MODEL (--rgb RGB24 | --raw TENSOR "
             "--raw-type TYPE --raw-layout LAYOUT --raw-shape DIMS) "
             "--prob-out PROB.f32 --mask-out MASK.u8 [--threshold 0.5] "
             "[--preprocess cpu|rga]\n";
      std::exit(0);
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  if (options.model_path.empty() || options.probability_path.empty() || options.mask_path.empty()) {
    throw std::runtime_error("--model, --prob-out and --mask-out are required");
  }
  if (options.rgb_path.empty() == options.raw_path.empty()) {
    throw std::runtime_error("exactly one of --rgb or --raw is required");
  }
  if (!options.raw_path.empty()) {
    if (options.raw_type.empty() || options.raw_layout.empty() || options.raw_shape.empty()) {
      throw std::runtime_error("--raw requires --raw-type, --raw-layout and --raw-shape");
    }
    if (options.preprocess != "cpu") {
      throw std::runtime_error("--preprocess applies only to --rgb input");
    }
  } else if (!options.raw_type.empty() || !options.raw_layout.empty() || !options.raw_shape.empty()) {
    throw std::runtime_error("raw tensor declarations are invalid with --rgb");
  }
  if (options.preprocess != "cpu" && options.preprocess != "rga") {
    throw std::runtime_error("--preprocess must be cpu or rga");
  }
  return options;
}

rr::TensorType parse_type(const std::string& value) {
  const std::string type = lower(value);
  if (type == "float32" || type == "fp32") return rr::TensorType::kFloat32;
  if (type == "float16" || type == "fp16") return rr::TensorType::kFloat16;
  if (type == "int8") return rr::TensorType::kInt8;
  if (type == "uint8") return rr::TensorType::kUInt8;
  if (type == "int16") return rr::TensorType::kInt16;
  if (type == "uint16") return rr::TensorType::kUInt16;
  if (type == "int32") return rr::TensorType::kInt32;
  if (type == "uint32") return rr::TensorType::kUInt32;
  if (type == "int64") return rr::TensorType::kInt64;
  if (type == "bool") return rr::TensorType::kBool;
  if (type == "bfloat16" || type == "bf16") return rr::TensorType::kBFloat16;
  throw std::runtime_error("unsupported --raw-type: " + value);
}

rr::TensorLayout parse_layout(const std::string& value) {
  const std::string layout = lower(value);
  if (layout == "nchw") return rr::TensorLayout::kNchw;
  if (layout == "nhwc") return rr::TensorLayout::kNhwc;
  if (layout == "nc1hwc2") return rr::TensorLayout::kNc1hwc2;
  if (layout == "undefined") return rr::TensorLayout::kUndefined;
  throw std::runtime_error("unsupported --raw-layout: " + value);
}

std::vector<std::uint32_t> parse_shape(const std::string& text) {
  std::vector<std::uint32_t> dimensions;
  std::size_t begin = 0;
  while (begin <= text.size()) {
    const std::size_t end = text.find(',', begin);
    const std::string part = text.substr(begin, end == std::string::npos ? end : end - begin);
    if (part.empty()) {
      throw std::runtime_error("--raw-shape contains an empty dimension");
    }
    std::size_t consumed = 0;
    const unsigned long value = std::stoul(part, &consumed);
    if (consumed != part.size() || value == 0 || value > UINT32_MAX) {
      throw std::runtime_error("--raw-shape contains an invalid dimension");
    }
    dimensions.push_back(static_cast<std::uint32_t>(value));
    if (end == std::string::npos) break;
    begin = end + 1;
  }
  if (dimensions.empty()) {
    throw std::runtime_error("--raw-shape is empty");
  }
  return dimensions;
}

const char* type_name(rr::TensorType type) {
  switch (type) {
    case rr::TensorType::kFloat32: return "float32";
    case rr::TensorType::kFloat16: return "float16";
    case rr::TensorType::kInt8: return "int8";
    case rr::TensorType::kUInt8: return "uint8";
    case rr::TensorType::kInt16: return "int16";
    case rr::TensorType::kUInt16: return "uint16";
    case rr::TensorType::kInt32: return "int32";
    case rr::TensorType::kUInt32: return "uint32";
    case rr::TensorType::kInt64: return "int64";
    case rr::TensorType::kBool: return "bool";
    case rr::TensorType::kBFloat16: return "bfloat16";
    default: return "unknown";
  }
}

const char* layout_name(rr::TensorLayout layout) {
  switch (layout) {
    case rr::TensorLayout::kNchw: return "NCHW";
    case rr::TensorLayout::kNhwc: return "NHWC";
    case rr::TensorLayout::kNc1hwc2: return "NC1HWC2";
    default: return "UNDEFINED";
  }
}

const char* quantization_name(rr::Quantization quantization) {
  switch (quantization) {
    case rr::Quantization::kNone: return "none";
    case rr::Quantization::kDfp: return "dfp";
    case rr::Quantization::kAffineAsymmetric: return "affine_asymmetric";
    default: return "unknown";
  }
}

std::string contract_json(const rr::TensorContract& contract) {
  std::ostringstream json;
  json << "{\"index\":" << contract.index << ",\"name\":\"" << rr::json_escape(contract.name)
       << "\",\"type\":\"" << type_name(contract.type) << "\",\"layout\":\""
       << layout_name(contract.layout) << "\",\"shape\":[";
  for (std::size_t index = 0; index < contract.dims.size(); ++index) {
    if (index != 0) json << ',';
    json << contract.dims[index];
  }
  json << "],\"elements\":" << contract.element_count << ",\"size_bytes\":"
       << contract.byte_size << ",\"size_with_stride_bytes\":"
       << contract.byte_size_with_stride << ",\"width_stride\":" << contract.width_stride
       << ",\"height_stride\":" << contract.height_stride << ",\"quantization\":\""
       << quantization_name(contract.quantization) << "\",\"zero_point\":"
       << contract.zero_point << ",\"scale\":";
  if (std::isfinite(contract.scale)) {
    json << std::setprecision(9) << contract.scale;
  } else {
    json << "null";
  }
  json << ",\"fractional_length\":" << static_cast<int>(contract.fractional_length) << '}';
  return json.str();
}

std::string grouped_contract_json(const std::optional<rr::TensorContract>& logical,
                                  const std::optional<rr::TensorContract>& native) {
  if (!logical || !native) return "null";
  return "{\"logical\":" + contract_json(*logical) + ",\"native\":" +
         contract_json(*native) + '}';
}

std::string error_status(const std::string& message,
                         const std::optional<std::string>& model_sha256,
                         const std::optional<double>& inference_ms,
                         const std::optional<rr::TensorContract>& input,
                         const std::optional<rr::TensorContract>& native_input,
                         const std::optional<rr::TensorContract>& output,
                         const std::optional<rr::TensorContract>& native_output) {
  std::ostringstream json;
  json << "{\"status\":\"error\",\"model_sha256\":";
  if (model_sha256) json << '\"' << *model_sha256 << '\"'; else json << "null";
  json << ",\"inference_ms\":";
  if (inference_ms && std::isfinite(*inference_ms)) {
    json << std::fixed << std::setprecision(3) << *inference_ms;
  } else {
    json << "null";
  }
  json << ",\"input_contract\":" << grouped_contract_json(input, native_input)
       << ",\"output_contract\":"
       << grouped_contract_json(output, native_output)
       << ",\"error\":{\"code\":\"runtime_failure\",\"message\":\""
       << rr::json_escape(message) << "\"},\"fallback_used\":false,\"fallback_reason\":\""
       << rr::json_escape(message) << "\"}";
  return json.str();
}

}  // namespace

int main(int argc, char** argv) {
  std::optional<std::string> model_sha256;
  std::optional<double> inference_ms;
  std::optional<rr::TensorContract> input;
  std::optional<rr::TensorContract> native_input;
  std::optional<rr::TensorContract> output;
  std::optional<rr::TensorContract> native_output;
  try {
    const Options options = parse_options(argc, argv);
    const auto model = rr::read_binary_file(options.model_path);
    model_sha256 = rr::sha256_hex(model.data(), model.size());
    rr::RknnSession session(model);
    input = session.input_contract();
    native_input = session.native_input_contract();
    output = session.output_contract();
    native_output = session.native_output_contract();
    rr::validate_fast_scnn_contract(*input, *output);

    rr::InferenceResult inference;
    std::string input_mode;
    if (!options.rgb_path.empty()) {
      const auto packed = rr::read_binary_file_exact(options.rgb_path, 320U * 320U * 3U);
      const auto rgb = options.preprocess == "rga"
                           ? rr::preprocess_rgb_rga(packed, 320, 320)
                           : rr::preprocess_rgb_cpu(packed, 320, 320);
      inference = session.infer_rgb(rgb);
      input_mode = "rgb24";
    } else {
      rr::TensorContract declaration;
      declaration.type = parse_type(options.raw_type);
      declaration.layout = parse_layout(options.raw_layout);
      declaration.dims = parse_shape(options.raw_shape);
      const auto raw = rr::read_binary_file_exact(
          options.raw_path, rr::native_buffer_size(session.native_input_contract()));
      inference = session.infer_raw(raw, declaration);
      input_mode = "raw_native";
    }
    inference_ms = inference.inference_ms;

    const auto segmentation = rr::postprocess_binary_logits(
        inference.output.data(), inference.output.size(), session.output_contract(), options.threshold);
    rr::write_binary_atomic(options.probability_path, segmentation.foreground_probability.data(),
                            segmentation.foreground_probability.size() * sizeof(float));
    rr::write_binary_atomic(options.mask_path, segmentation.mask.data(), segmentation.mask.size());

    const rr::RuntimeVersions& versions = session.versions();
    std::ostringstream json;
    json << "{\"status\":\"ok\",\"model_sha256\":\"" << *model_sha256
         << "\",\"inference_ms\":" << std::fixed << std::setprecision(3)
         << inference.inference_ms << ",\"input_contract\":"
         << grouped_contract_json(input, native_input) << ",\"output_contract\":"
         << grouped_contract_json(output, native_output) << ",\"input_mode\":\"" << input_mode
         << "\",\"threshold\":" << options.threshold << ",\"probability_output\":\""
         << rr::json_escape(options.probability_path) << "\",\"mask_output\":\""
         << rr::json_escape(options.mask_path) << "\",\"rknn_api_version\":\""
         << rr::json_escape(versions.api) << "\",\"rknn_driver_version\":\""
         << rr::json_escape(versions.driver)
         << "\",\"error\":null,\"fallback_used\":false,\"fallback_reason\":null}";
    std::cout << json.str() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cout << error_status(error.what(), model_sha256, inference_ms, input, native_input, output,
                              native_output)
              << '\n';
    return 2;
  }
}
