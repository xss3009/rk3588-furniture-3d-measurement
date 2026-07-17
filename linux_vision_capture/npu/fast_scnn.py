"""Fast-SCNN semantic segmentation network."""

from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F


class ConvBNReLU(nn.Sequential):
    def __init__(self, in_channels: int, out_channels: int, kernel_size: int = 3, stride: int = 1, groups: int = 1) -> None:
        padding = (kernel_size - 1) // 2
        super().__init__(
            nn.Conv2d(in_channels, out_channels, kernel_size, stride, padding, groups=groups, bias=False),
            nn.BatchNorm2d(out_channels),
            nn.ReLU(inplace=True),
        )


class DepthwiseSeparableConv(nn.Sequential):
    def __init__(self, in_channels: int, out_channels: int, stride: int = 1) -> None:
        super().__init__(
            ConvBNReLU(in_channels, in_channels, 3, stride, groups=in_channels),
            ConvBNReLU(in_channels, out_channels, 1),
        )


class InvertedResidual(nn.Module):
    def __init__(self, in_channels: int, out_channels: int, stride: int, expansion: int = 6) -> None:
        super().__init__()
        hidden_channels = in_channels * expansion
        self.use_residual = stride == 1 and in_channels == out_channels
        self.block = nn.Sequential(
            ConvBNReLU(in_channels, hidden_channels, 1),
            ConvBNReLU(hidden_channels, hidden_channels, 3, stride, groups=hidden_channels),
            nn.Conv2d(hidden_channels, out_channels, 1, bias=False),
            nn.BatchNorm2d(out_channels),
        )

    def forward(self, inputs: torch.Tensor) -> torch.Tensor:
        output = self.block(inputs)
        return inputs + output if self.use_residual else output


def _inverted_stage(in_channels: int, out_channels: int, blocks: int, stride: int) -> nn.Sequential:
    layers = [InvertedResidual(in_channels, out_channels, stride)]
    layers.extend(InvertedResidual(out_channels, out_channels, 1) for _ in range(blocks - 1))
    return nn.Sequential(*layers)


def _exportable_adaptive_avg_pool2d(inputs: torch.Tensor, output_size: int) -> torch.Tensor:
    input_height, input_width = inputs.shape[-2:]
    rows = []
    for output_y in range(output_size):
        start_y = output_y * input_height // output_size
        end_y = ((output_y + 1) * input_height + output_size - 1) // output_size
        columns = []
        for output_x in range(output_size):
            start_x = output_x * input_width // output_size
            end_x = ((output_x + 1) * input_width + output_size - 1) // output_size
            columns.append(inputs[..., start_y:end_y, start_x:end_x].mean(dim=(-2, -1), keepdim=True))
        rows.append(torch.cat(columns, dim=-1))
    return torch.cat(rows, dim=-2)


class PyramidPooling(nn.Module):
    def __init__(self, in_channels: int, out_channels: int) -> None:
        super().__init__()
        branch_channels = in_channels // 4
        self.pool_sizes = (1, 2, 3, 6)
        self.branches = nn.ModuleList(
            nn.Sequential(
                nn.Conv2d(in_channels, branch_channels, 1, bias=False),
                nn.ReLU(inplace=True),
            )
            for _ in self.pool_sizes
        )
        self.bottleneck = ConvBNReLU(in_channels + branch_channels * len(self.pool_sizes), out_channels, 1)

    def forward(self, inputs: torch.Tensor) -> torch.Tensor:
        size = inputs.shape[-2:]
        features = [inputs]
        for pool_size, branch in zip(self.pool_sizes, self.branches):
            if torch.onnx.is_in_onnx_export():
                pooled = _exportable_adaptive_avg_pool2d(inputs, pool_size)
            else:
                pooled = F.adaptive_avg_pool2d(inputs, pool_size)
            features.append(F.interpolate(branch(pooled), size=size, mode="bilinear", align_corners=False))
        return self.bottleneck(torch.cat(features, dim=1))


class LearningToDownsample(nn.Sequential):
    def __init__(self) -> None:
        super().__init__(
            ConvBNReLU(3, 32, 3, 2),
            DepthwiseSeparableConv(32, 48, 2),
            DepthwiseSeparableConv(48, 64, 2),
        )


class GlobalFeatureExtractor(nn.Sequential):
    def __init__(self) -> None:
        super().__init__(
            _inverted_stage(64, 64, 3, 2),
            _inverted_stage(64, 96, 3, 2),
            _inverted_stage(96, 128, 3, 1),
            PyramidPooling(128, 128),
        )


class FeatureFusion(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.low_resolution = nn.Sequential(
            nn.Conv2d(128, 128, 3, 1, 1, groups=128, bias=False),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.Conv2d(128, 128, 1, bias=False),
            nn.BatchNorm2d(128),
        )
        self.high_resolution = nn.Sequential(
            nn.Conv2d(64, 128, 1, bias=False),
            nn.BatchNorm2d(128),
        )
        self.relu = nn.ReLU(inplace=True)

    def forward(self, high_resolution: torch.Tensor, low_resolution: torch.Tensor) -> torch.Tensor:
        low_resolution = F.interpolate(low_resolution, size=high_resolution.shape[-2:], mode="bilinear", align_corners=False)
        return self.relu(self.low_resolution(low_resolution) + self.high_resolution(high_resolution))


class Classifier(nn.Sequential):
    def __init__(self, num_classes: int) -> None:
        super().__init__(
            DepthwiseSeparableConv(128, 128),
            DepthwiseSeparableConv(128, 128),
            nn.Dropout(0.1),
            nn.Conv2d(128, num_classes, 1),
        )


class FastSCNN(nn.Module):
    def __init__(self, num_classes: int = 2) -> None:
        super().__init__()
        if num_classes < 2:
            raise ValueError("num_classes must be at least two")
        self.learning_to_downsample = LearningToDownsample()
        self.global_feature_extractor = GlobalFeatureExtractor()
        self.feature_fusion = FeatureFusion()
        self.classifier = Classifier(num_classes)
        self._initialize_weights()

    def _initialize_weights(self) -> None:
        for module in self.modules():
            if isinstance(module, nn.Conv2d):
                nn.init.kaiming_normal_(module.weight, mode="fan_out", nonlinearity="relu")
            elif isinstance(module, nn.BatchNorm2d):
                nn.init.ones_(module.weight)
                nn.init.zeros_(module.bias)

    def forward(self, inputs: torch.Tensor) -> torch.Tensor:
        input_size = inputs.shape[-2:]
        high_resolution = self.learning_to_downsample(inputs)
        low_resolution = self.global_feature_extractor(high_resolution)
        fused = self.feature_fusion(high_resolution, low_resolution)
        logits = self.classifier(fused)
        return F.interpolate(logits, size=input_size, mode="bilinear", align_corners=False)
