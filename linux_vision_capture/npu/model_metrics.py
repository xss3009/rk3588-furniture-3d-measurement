"""Acceptance metrics shared by ONNX and RKNN validation tools."""

from __future__ import annotations

import numpy as np


def foreground_iou(prediction: np.ndarray, target: np.ndarray, *, ignore_index: int = 255) -> float:
    predicted = np.asarray(prediction)
    expected = np.asarray(target)
    if predicted.shape != expected.shape:
        raise ValueError("prediction and target must have the same shape")
    valid = expected != ignore_index
    predicted_foreground = (predicted == 1) & valid
    expected_foreground = (expected == 1) & valid
    union = int((predicted_foreground | expected_foreground).sum())
    if union == 0:
        return 1.0
    intersection = int((predicted_foreground & expected_foreground).sum())
    return intersection / union


def prediction_agreement(onnx_logits: np.ndarray, rknn_logits: np.ndarray) -> float:
    onnx_values = np.asarray(onnx_logits)
    rknn_values = np.asarray(rknn_logits)
    if onnx_values.shape != rknn_values.shape:
        raise ValueError("ONNX and RKNN logits must have the same shape")
    if onnx_values.ndim != 4 or onnx_values.shape[1] != 2:
        raise ValueError("logits must have NCHW shape with two classes")
    onnx_prediction = onnx_values.argmax(axis=1)
    rknn_prediction = rknn_values.argmax(axis=1)
    return float(np.mean(onnx_prediction == rknn_prediction))
