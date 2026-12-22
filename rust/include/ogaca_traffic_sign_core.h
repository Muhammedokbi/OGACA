#ifndef OGACA_TRAFFIC_SIGN_CORE_H
#define OGACA_TRAFFIC_SIGN_CORE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int ogaca_lane_offset_from_mask(
    const uint8_t *mask, size_t image_width, size_t image_height,
    double band_start_ratio, double band_end_ratio,
    size_t minimum_line_pixels, double camera_center_bias_px,
    double *output_offset, double *output_confidence);

/* Returns 0 on success, -1 for invalid buffers/dimensions, -2 on invalid data. */
int ogaca_obstacle_detected_in_depth_roi(
    const float *depth_m, size_t image_width, size_t image_height,
    uint8_t *output_detected);

/* Same rule with a caller-supplied stop distance in metres (must be > 0). */
int ogaca_obstacle_detected_in_depth_roi_threshold(
    const float *depth_m, size_t image_width, size_t image_height,
    float distance_threshold_m, uint8_t *output_detected);

#ifdef __cplusplus
}
#endif

#endif  // OGACA_TRAFFIC_SIGN_CORE_H
