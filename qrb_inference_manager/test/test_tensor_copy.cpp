// Copyright (c) 2026 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <gtest/gtest.h>

#include <cstdlib>
#include <cstring>

#include "qnn_inference/qnn_inference_impl.hpp"

using qrb::inference_mgr::QnnTensor;
using qrb::inference_mgr::StatusCode;

class TensorCopyTest : public ::testing::TestWithParam<Qnn_TensorVersion_t>
{
protected:
  QnnTensor ops;
  Qnn_Tensor_t source = QNN_TENSOR_INIT;
  Qnn_Tensor_t destination = QNN_TENSOR_INIT;
  char name[8] = "input";
  uint32_t dims[2] = { 2, 3 };
  Qnn_ScaleOffset_t offsets[2] = { { 0.5f, 1 }, { 0.25f, -2 } };

  template <typename T>
  void configure(T & data)
  {
    data.name = name;
    data.rank = 2;
    data.dimensions = dims;
    data.quantizeParams.quantizationEncoding = QNN_QUANTIZATION_ENCODING_AXIS_SCALE_OFFSET;
    data.quantizeParams.axisScaleOffsetEncoding.axis = 1;
    data.quantizeParams.axisScaleOffsetEncoding.numScaleOffsets = 2;
    data.quantizeParams.axisScaleOffsetEncoding.scaleOffset = offsets;
  }

  void SetUp() override
  {
    source.version = GetParam();
    if (source.version == QNN_TENSOR_VERSION_1) {
      configure(source.v1);
    } else {
      configure(source.v2);
    }
  }

  template <typename T>
  void verify_and_free(T & data)
  {
    EXPECT_STREQ(data.name, "input");
    EXPECT_NE(data.name, name);
    EXPECT_NE(data.dimensions, dims);
    EXPECT_EQ(data.dimensions[0], 2u);
    EXPECT_EQ(data.dimensions[1], 3u);
    auto & quant = data.quantizeParams.axisScaleOffsetEncoding;
    EXPECT_EQ(quant.axis, 1);
    EXPECT_EQ(quant.numScaleOffsets, 2u);
    EXPECT_NE(quant.scaleOffset, offsets);
    EXPECT_FLOAT_EQ(quant.scaleOffset[0].scale, 0.5f);
    EXPECT_EQ(quant.scaleOffset[1].offset, -2);
    free(const_cast<char *>(data.name));
    free(data.dimensions);
    free(quant.scaleOffset);
  }
};

TEST_P(TensorCopyTest, OwnsIndependentMetadataAfterSourceChanges)
{
  ASSERT_EQ(ops.tensor_info_deep_copy(&destination, &source), StatusCode::SUCCESS);
  name[0] = 'x';
  dims[0] = 99;
  offsets[0].scale = 99.0f;
  offsets[1].offset = 99;
  EXPECT_EQ(destination.version, source.version);
  if (destination.version == QNN_TENSOR_VERSION_1) {
    verify_and_free(destination.v1);
  } else {
    verify_and_free(destination.v2);
  }
}

TEST_P(TensorCopyTest, RejectsMissingAxisOffsetsWithoutChangingDestination)
{
  if (source.version == QNN_TENSOR_VERSION_1) {
    source.v1.quantizeParams.axisScaleOffsetEncoding.scaleOffset = nullptr;
  } else {
    source.v2.quantizeParams.axisScaleOffsetEncoding.scaleOffset = nullptr;
  }
  const auto before = destination;
  EXPECT_EQ(ops.tensor_info_deep_copy(&destination, &source), StatusCode::FAILURE);
  EXPECT_EQ(memcmp(&before, &destination, sizeof(destination)), 0);
}

TEST_P(TensorCopyTest, RejectsMissingDimensions)
{
  if (source.version == QNN_TENSOR_VERSION_1) {
    source.v1.dimensions = nullptr;
  } else {
    source.v2.dimensions = nullptr;
  }
  EXPECT_EQ(ops.tensor_info_deep_copy(&destination, &source), StatusCode::FAILURE);
}

TEST_P(TensorCopyTest, RejectsMissingName)
{
  if (source.version == QNN_TENSOR_VERSION_1) {
    source.v1.name = nullptr;
  } else {
    source.v2.name = nullptr;
  }
  EXPECT_EQ(ops.tensor_info_deep_copy(&destination, &source), StatusCode::FAILURE);
}

TEST_P(TensorCopyTest, RejectsNullAndAliasedArguments)
{
  EXPECT_EQ(ops.tensor_info_deep_copy(nullptr, &source), StatusCode::FAILURE);
  EXPECT_EQ(ops.tensor_info_deep_copy(&destination, nullptr), StatusCode::FAILURE);
  EXPECT_EQ(ops.tensor_info_deep_copy(&source, &source), StatusCode::FAILURE);
}

INSTANTIATE_TEST_SUITE_P(TensorVersions,
    TensorCopyTest,
    ::testing::Values(QNN_TENSOR_VERSION_1, QNN_TENSOR_VERSION_2));
