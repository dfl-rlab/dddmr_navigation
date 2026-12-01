#ifndef IMAGEPROJECTIONUTILS_H
#define IMAGEPROJECTIONUTILS_H

#include <algorithm>
#include <cstdint>
#include <opencv2/core/core.hpp>

namespace image_projection_utils
{

constexpr float kDefaultRangeSpan = 50.0f;

/**
 * @brief Convert a distance (range) value into a BGR color using a continuous
 *        4-segment gradient: Blue -> Cyan -> Green -> Yellow -> Red.
 *
 * @param range      Distance value (in meters).
 * @param range_span Span over which range is normalized to [0, 1] (default: 50.0 m).
 * @param range_min  Minimum range offset subtracted before normalization (default: 0.0 m).
 * @return cv::Vec3b BGR pixel value.
 */
inline cv::Vec3b rangeToBGR(float range,
                            float range_span = kDefaultRangeSpan,
                            float range_min = 0.0f)
{
  if (range_span <= 0.0f) {
    return cv::Vec3b(0, 0, 0);
  }

  float norm = std::clamp((range - range_min) / range_span, 0.0f, 1.0f);

  // Continuous 4-segment BGR gradient: Blue -> Cyan -> Green -> Yellow -> Red
  uint8_t b = 0, g = 0, r = 0;
  if (norm < 0.25f) {
    float f = norm / 0.25f;
    b = 255;
    g = static_cast<uint8_t>(f * 255.0f);
    r = 0;
  } else if (norm < 0.5f) {
    float f = (norm - 0.25f) / 0.25f;
    b = static_cast<uint8_t>((1.0f - f) * 255.0f);
    g = 255;
    r = 0;
  } else if (norm < 0.75f) {
    float f = (norm - 0.5f) / 0.25f;
    b = 0;
    g = 255;
    r = static_cast<uint8_t>(f * 255.0f);
  } else {
    float f = (norm - 0.75f) / 0.25f;
    b = 0;
    g = static_cast<uint8_t>((1.0f - f) * 255.0f);
    r = 255;
  }

  return cv::Vec3b(b, g, r);
}

}  // namespace image_projection_utils

#endif  // IMAGEPROJECTIONUTILS_H
