#include "rknn_runtime/runtime.hpp"

#include <rknn_api.h>

#include <chrono>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace rknn_runtime {
namespace {

void require_rknn_success(int result, const char* operation) {
  if (result != RKNN_SUCC) {
    throw std::runtime_error(std::string(operation) + " failed with RKNN code " +
                             std::to_string(result));
  }
}

TensorType convert_type(rknn_tensor_type type) {
  switch (type) {
    case RKNN_TENSOR_FLOAT32: return TensorType::kFloat32;
    case RKNN_TENSOR_FLOAT16: return TensorType::kFloat16;
    case RKNN_TENSOR_INT8: return TensorType::kInt8;
    case RKNN_TENSOR_UINT8: return TensorType::kUInt8;
    case RKNN_TENSOR_INT16: return TensorType::kInt16;
    case RKNN_TENSOR_UINT16: return TensorType::kUInt16;
    case RKNN_TENSOR_INT32: return TensorType::kInt32;
    case RKNN_TENSOR_UINT32: return TensorType::kUInt32;
    case RKNN_TENSOR_INT64: return TensorType::kInt64;
    case RKNN_TENSOR_BOOL: return TensorType::kBool;
    case RKNN_TENSOR_BFLOAT16: return TensorType::kBFloat16;
    default: return TensorType::kUnknown;
  }
}

rknn_tensor_type convert_type(TensorType type) {
  switch (type) {
    case TensorType::kFloat32: return RKNN_TENSOR_FLOAT32;
    case TensorType::kFloat16: return RKNN_TENSOR_FLOAT16;
    case TensorType::kInt8: return RKNN_TENSOR_INT8;
    case TensorType::kUInt8: return RKNN_TENSOR_UINT8;
    case TensorType::kInt16: return RKNN_TENSOR_INT16;
    case TensorType::kUInt16: return RKNN_TENSOR_UINT16;
    case TensorType::kInt32: return RKNN_TENSOR_INT32;
    case TensorType::kUInt32: return RKNN_TENSOR_UINT32;
    case TensorType::kInt64: return RKNN_TENSOR_INT64;
    case TensorType::kBool: return RKNN_TENSOR_BOOL;
    case TensorType::kBFloat16: return RKNN_TENSOR_BFLOAT16;
    default: throw std::runtime_error("unsupported raw tensor type");
  }
}

TensorLayout convert_layout(rknn_tensor_format layout) {
  switch (layout) {
    case RKNN_TENSOR_NCHW: return TensorLayout::kNchw;
    case RKNN_TENSOR_NHWC: return TensorLayout::kNhwc;
    case RKNN_TENSOR_NC1HWC2: return TensorLayout::kNc1hwc2;
    default: return TensorLayout::kUndefined;
  }
}

rknn_tensor_format convert_layout(TensorLayout layout) {
  switch (layout) {
    case TensorLayout::kNchw: return RKNN_TENSOR_NCHW;
    case TensorLayout::kNhwc: return RKNN_TENSOR_NHWC;
    case TensorLayout::kNc1hwc2: return RKNN_TENSOR_NC1HWC2;
    case TensorLayout::kUndefined: return RKNN_TENSOR_UNDEFINED;
  }
  return RKNN_TENSOR_UNDEFINED;
}

Quantization convert_quantization(rknn_tensor_qnt_type quantization) {
  switch (quantization) {
    case RKNN_TENSOR_QNT_NONE: return Quantization::kNone;
    case RKNN_TENSOR_QNT_DFP: return Quantization::kDfp;
    case RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC: return Quantization::kAffineAsymmetric;
    default: return Quantization::kUnknown;
  }
}

TensorContract convert_contract(const rknn_tensor_attr& attribute) {
  TensorContract contract;
  contract.index = attribute.index;
  contract.name = attribute.name;
  contract.type = convert_type(attribute.type);
  contract.layout = convert_layout(attribute.fmt);
  contract.dims.assign(attribute.dims, attribute.dims + attribute.n_dims);
  contract.element_count = attribute.n_elems;
  contract.byte_size = attribute.size;
  contract.byte_size_with_stride = attribute.size_with_stride;
  contract.width_stride = attribute.w_stride;
  contract.height_stride = attribute.h_stride;
  contract.quantization = convert_quantization(attribute.qnt_type);
  contract.zero_point = attribute.zp;
  contract.scale = attribute.scale;
  contract.fractional_length = attribute.fl;
  return contract;
}

rknn_tensor_attr query_attribute(rknn_context context,
                                 rknn_query_cmd command,
                                 std::uint32_t index,
                                 const char* operation) {
  rknn_tensor_attr attribute{};
  attribute.index = index;
  require_rknn_success(rknn_query(context, command, &attribute, sizeof(attribute)), operation);
  if (attribute.n_dims == 0 || attribute.n_dims > RKNN_MAX_DIMS) {
    throw std::runtime_error(std::string(operation) + " returned invalid tensor rank");
  }
  return attribute;
}

class OutputLease {
 public:
  OutputLease(rknn_context context, rknn_output* output) : context_(context), output_(output) {}
  ~OutputLease() {
    if (active_) {
      rknn_outputs_release(context_, 1, output_);
    }
  }
  void activate() { active_ = true; }
  void release() {
    const int result = rknn_outputs_release(context_, 1, output_);
    active_ = false;
    require_rknn_success(result, "rknn_outputs_release");
  }

 private:
  rknn_context context_;
  rknn_output* output_;
  bool active_ = false;
};

}  // namespace

std::size_t native_buffer_size(const TensorContract& contract) {
  return contract.byte_size_with_stride != 0 ? contract.byte_size_with_stride : contract.byte_size;
}

class RknnSession::Impl {
 public:
  explicit Impl(const std::vector<std::uint8_t>& model) {
    if (model.empty()) {
      throw std::runtime_error("RKNN model file is empty");
    }
    if (model.size() > std::numeric_limits<std::uint32_t>::max()) {
      throw std::runtime_error("RKNN model is larger than the runtime API limit");
    }
    require_rknn_success(rknn_init(&context_, const_cast<std::uint8_t*>(model.data()),
                                   static_cast<std::uint32_t>(model.size()), 0, nullptr),
                         "rknn_init");
    initialized_ = true;
    try {
      rknn_input_output_num counts{};
      require_rknn_success(
          rknn_query(context_, RKNN_QUERY_IN_OUT_NUM, &counts, sizeof(counts)),
          "RKNN_QUERY_IN_OUT_NUM");
      if (counts.n_input != 1 || counts.n_output != 1) {
        throw std::runtime_error("Fast-SCNN runtime requires exactly one input and one output");
      }
      input_ = convert_contract(
          query_attribute(context_, RKNN_QUERY_INPUT_ATTR, 0, "RKNN_QUERY_INPUT_ATTR"));
      output_ = convert_contract(
          query_attribute(context_, RKNN_QUERY_OUTPUT_ATTR, 0, "RKNN_QUERY_OUTPUT_ATTR"));
      native_input_ = convert_contract(query_attribute(
          context_, RKNN_QUERY_NATIVE_INPUT_ATTR, 0, "RKNN_QUERY_NATIVE_INPUT_ATTR"));
      native_output_ = convert_contract(query_attribute(
          context_, RKNN_QUERY_NATIVE_OUTPUT_ATTR, 0, "RKNN_QUERY_NATIVE_OUTPUT_ATTR"));
      rknn_sdk_version version{};
      require_rknn_success(
          rknn_query(context_, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)),
          "RKNN_QUERY_SDK_VERSION");
      versions_.api = version.api_version;
      versions_.driver = version.drv_version;
    } catch (...) {
      rknn_destroy(context_);
      initialized_ = false;
      throw;
    }
  }

  ~Impl() {
    if (initialized_) {
      rknn_destroy(context_);
    }
  }

  InferenceResult infer_rgb(const std::vector<std::uint8_t>& rgb) {
    validate_fast_scnn_contract(input_, output_);
    constexpr std::size_t kRgbBytes = 320U * 320U * 3U;
    if (rgb.size() != kRgbBytes) {
      throw std::runtime_error("RGB input must contain exactly 320x320x3 bytes");
    }
    rknn_input input{};
    input.index = 0;
    input.buf = const_cast<std::uint8_t*>(rgb.data());
    input.size = static_cast<std::uint32_t>(rgb.size());
    input.pass_through = 0;
    input.type = RKNN_TENSOR_UINT8;
    input.fmt = RKNN_TENSOR_NHWC;
    return run(input);
  }

  InferenceResult infer_raw(const std::vector<std::uint8_t>& raw,
                            const TensorContract& declaration) {
    validate_fast_scnn_contract(input_, output_);
    if (declaration.type != native_input_.type || declaration.layout != native_input_.layout ||
        declaration.dims != native_input_.dims) {
      throw std::runtime_error(
          "raw tensor declaration does not match queried input contract");
    }
    const std::size_t expected_size = native_buffer_size(native_input_);
    if (raw.size() != expected_size || raw.size() > std::numeric_limits<std::uint32_t>::max()) {
      throw std::runtime_error("raw tensor byte count does not match queried native input size");
    }
    rknn_input input{};
    input.index = 0;
    input.buf = const_cast<std::uint8_t*>(raw.data());
    input.size = static_cast<std::uint32_t>(raw.size());
    input.pass_through = 1;
    input.type = convert_type(declaration.type);
    input.fmt = convert_layout(declaration.layout);
    return run(input);
  }

  InferenceResult run(rknn_input& input) {
    require_rknn_success(rknn_inputs_set(context_, 1, &input), "rknn_inputs_set");
    const auto started = std::chrono::steady_clock::now();
    require_rknn_success(rknn_run(context_, nullptr), "rknn_run");
    rknn_output output{};
    output.index = 0;
    output.want_float = 0;
    output.is_prealloc = 0;
    OutputLease lease(context_, &output);
    require_rknn_success(rknn_outputs_get(context_, 1, &output, nullptr), "rknn_outputs_get");
    lease.activate();
    const auto finished = std::chrono::steady_clock::now();
    if (output.buf == nullptr || output.size != output_.byte_size) {
      throw std::runtime_error("RKNN output byte count does not match queried output contract");
    }
    InferenceResult result;
    const auto* begin = static_cast<const std::uint8_t*>(output.buf);
    result.output.assign(begin, begin + output.size);
    result.inference_ms = std::chrono::duration<double, std::milli>(finished - started).count();
    lease.release();
    return result;
  }

  rknn_context context_ = 0;
  bool initialized_ = false;
  TensorContract input_;
  TensorContract native_input_;
  TensorContract output_;
  TensorContract native_output_;
  RuntimeVersions versions_;
};

RknnSession::RknnSession(const std::vector<std::uint8_t>& model)
    : impl_(std::make_unique<Impl>(model)) {}
RknnSession::~RknnSession() = default;

const TensorContract& RknnSession::input_contract() const { return impl_->input_; }
const TensorContract& RknnSession::native_input_contract() const { return impl_->native_input_; }
const TensorContract& RknnSession::output_contract() const { return impl_->output_; }
const TensorContract& RknnSession::native_output_contract() const { return impl_->native_output_; }
const RuntimeVersions& RknnSession::versions() const { return impl_->versions_; }
InferenceResult RknnSession::infer_rgb(const std::vector<std::uint8_t>& rgb) {
  return impl_->infer_rgb(rgb);
}
InferenceResult RknnSession::infer_raw(const std::vector<std::uint8_t>& raw,
                                       const TensorContract& declaration) {
  return impl_->infer_raw(raw, declaration);
}

}  // namespace rknn_runtime
