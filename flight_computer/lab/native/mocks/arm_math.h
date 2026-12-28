// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// Host scalar equivalents of the small CMSIS-DSP subset used by the Vega
// filters, following cats-estimator-lab/src-tauri/reference/matrix.hpp.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>

using float32_t = float;
inline constexpr float PI = 3.14159265358979323846F;
inline void arm_sqrt_f32(float x, float* result) { *result = x < 0 ? 0 : std::sqrt(x); }

struct arm_matrix_instance_f32 {
  uint16_t numRows, numCols;
  float* pData;
};
using Matrix = arm_matrix_instance_f32;

inline void arm_mat_init_f32(Matrix* m, uint16_t rows, uint16_t cols, float* data) { *m = {rows, cols, data}; }

inline void arm_mat_trans_f32(const Matrix* a, Matrix* out) {
  assert(out->numRows == a->numCols && out->numCols == a->numRows);
  for (int i = 0; i < a->numRows; ++i) {
    for (int j = 0; j < a->numCols; ++j) {
      out->pData[j * a->numRows + i] = a->pData[i * a->numCols + j];
    }
  }
}

inline void arm_mat_mult_f32(const Matrix* a, const Matrix* b, Matrix* out) {
  assert(a->numCols == b->numRows && out->numRows == a->numRows && out->numCols == b->numCols);
  for (int i = 0; i < a->numRows; ++i) {
    for (int j = 0; j < b->numCols; ++j) {
      float sum = 0;
      for (int k = 0; k < a->numCols; ++k) {
        sum += a->pData[i * a->numCols + k] * b->pData[k * b->numCols + j];
      }
      out->pData[i * b->numCols + j] = sum;
    }
  }
}

inline void arm_mat_scale_f32(const Matrix* a, float s, Matrix* out) {
  assert(a->numRows == out->numRows && a->numCols == out->numCols);
  for (int i = 0; i < a->numRows * a->numCols; ++i) out->pData[i] = a->pData[i] * s;
}

inline void arm_mat_add_f32(const Matrix* a, const Matrix* b, Matrix* out) {
  assert(a->numRows == b->numRows && a->numCols == b->numCols);
  assert(a->numRows == out->numRows && a->numCols == out->numCols);
  for (int i = 0; i < a->numRows * a->numCols; ++i) out->pData[i] = a->pData[i] + b->pData[i];
}

inline void arm_mat_sub_f32(const Matrix* a, const Matrix* b, Matrix* out) {
  assert(a->numRows == b->numRows && a->numCols == b->numCols);
  assert(a->numRows == out->numRows && a->numCols == out->numCols);
  for (int i = 0; i < a->numRows * a->numCols; ++i) out->pData[i] = a->pData[i] - b->pData[i];
}
