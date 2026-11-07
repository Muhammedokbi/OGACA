#include <sl/Camera.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <vector>

namespace {
struct CameraHandle {
  sl::Camera camera;
  sl::Mat depth;
  sl::Mat image;
  std::vector<float> depth_pixels;
  std::vector<std::uint8_t> bgr_pixels;
  std::uint32_t width{0};
  std::uint32_t height{0};
  bool depth_enabled{false};
};
}

extern "C" {
void *ogaca_zed_camera_create() { return new CameraHandle(); }

int ogaca_zed_camera_open(void *opaque, std::uint32_t serial, int resolution,
                          int fps, int enable_depth) {
  if (opaque == nullptr) return -1;
  auto &handle = *static_cast<CameraHandle *>(opaque);
  sl::InitParameters init;
  init.input.setFromSerialNumber(static_cast<int>(serial));
  init.camera_resolution = resolution == 0 ? sl::RESOLUTION::VGA
                                           : sl::RESOLUTION::HD720;
  init.camera_fps = fps;
  init.depth_mode = enable_depth ? sl::DEPTH_MODE::ULTRA : sl::DEPTH_MODE::NONE;
  if (enable_depth) init.coordinate_units = sl::UNIT::METER;
  const auto result = handle.camera.open(init);
  if (result != sl::ERROR_CODE::SUCCESS) return static_cast<int>(result);
  const auto info = handle.camera.getCameraInformation();
  if (serial != 0 && info.serial_number != serial) {
    handle.camera.close();
    return -2;
  }
  handle.depth_enabled = enable_depth != 0;
  return 0;
}

int ogaca_zed_camera_grab(void *opaque, int with_image) {
  if (opaque == nullptr) return -1;
  auto &handle = *static_cast<CameraHandle *>(opaque);
  if (handle.camera.grab() != sl::ERROR_CODE::SUCCESS) return -2;

  if (handle.depth_enabled) {
    if (handle.camera.retrieveMeasure(handle.depth, sl::MEASURE::DEPTH,
                                      sl::MEM::CPU) != sl::ERROR_CODE::SUCCESS)
      return -3;
    handle.width = handle.depth.getWidth();
    handle.height = handle.depth.getHeight();
    const auto *source = handle.depth.getPtr<float>(sl::MEM::CPU);
    const auto stride = handle.depth.getStepBytes(sl::MEM::CPU) / sizeof(float);
    handle.depth_pixels.resize(static_cast<std::size_t>(handle.width) * handle.height);
    for (std::uint32_t y = 0; y < handle.height; ++y)
      std::copy_n(source + static_cast<std::size_t>(y) * stride, handle.width,
                  handle.depth_pixels.data() + static_cast<std::size_t>(y) * handle.width);
  }

  if (with_image) {
    if (handle.camera.retrieveImage(handle.image, sl::VIEW::LEFT, sl::MEM::CPU) !=
        sl::ERROR_CODE::SUCCESS)
      return -4;
    handle.width = handle.image.getWidth();
    handle.height = handle.image.getHeight();
    const auto *source = handle.image.getPtr<sl::uchar4>(sl::MEM::CPU);
    const auto stride = handle.image.getStepBytes(sl::MEM::CPU) / sizeof(sl::uchar4);
    handle.bgr_pixels.resize(static_cast<std::size_t>(handle.width) * handle.height * 3);
    for (std::uint32_t y = 0; y < handle.height; ++y) {
      for (std::uint32_t x = 0; x < handle.width; ++x) {
        const auto &pixel = source[static_cast<std::size_t>(y) * stride + x];
        const auto offset = (static_cast<std::size_t>(y) * handle.width + x) * 3;
        handle.bgr_pixels[offset] = pixel.z;
        handle.bgr_pixels[offset + 1] = pixel.y;
        handle.bgr_pixels[offset + 2] = pixel.x;
      }
    }
  }
  return 0;
}

std::uint32_t ogaca_zed_camera_width(const void *opaque) {
  return opaque ? static_cast<const CameraHandle *>(opaque)->width : 0;
}
std::uint32_t ogaca_zed_camera_height(const void *opaque) {
  return opaque ? static_cast<const CameraHandle *>(opaque)->height : 0;
}
const float *ogaca_zed_camera_depth(const void *opaque) {
  return opaque ? static_cast<const CameraHandle *>(opaque)->depth_pixels.data() : nullptr;
}
const std::uint8_t *ogaca_zed_camera_bgr(const void *opaque) {
  return opaque ? static_cast<const CameraHandle *>(opaque)->bgr_pixels.data() : nullptr;
}
void ogaca_zed_camera_close(void *opaque) {
  if (opaque) static_cast<CameraHandle *>(opaque)->camera.close();
}
void ogaca_zed_camera_destroy(void *opaque) {
  delete static_cast<CameraHandle *>(opaque);
}
}
