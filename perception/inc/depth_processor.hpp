#ifndef PERCEPTION_INC_DEPTH_PROCESSOR_HPP_
#define PERCEPTION_INC_DEPTH_PROCESSOR_HPP_

#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace YAML {
class Node;
}

// Pinhole intrinsics of the source depth image, librealsense convention:
// pixel (i, j) is centred at coordinates (i, j), principal point (ppx, ppy).
struct CameraIntrinsics {
  int width = 0, height = 0;
  float fx = 0.0f, fy = 0.0f, ppx = 0.0f, ppy = 0.0f;
  bool operator==(const CameraIntrinsics& o) const {
    return width == o.width && height == o.height && fx == o.fx && fy == o.fy &&
           ppx == o.ppx && ppy == o.ppy;
  }
};

// Turns a raw depth image into the network's depth input.
//
// The training camera (learn/legged_gym warp camera) is a pinhole with square
// pixels: f = (out_width / 2) / tan(hfov / 2), and the ray of output pixel
// (x, y) points along ((x - out_width / 2) / f, (y - out_height / 2) / f).
// Pipeline:
//   1. resize:     crop the training FOV out of the source image, then
//                  cv::resize INTER_NEAREST to out_width x out_height. The
//                  crop comes from the source intrinsics (see SetCamera), so
//                  the FOV and the principal point match training; the
//                  source must cover hfov / vfov. Then raw value (* units
//                  for Z16, convertTo) * depth_scale -> meters; invalid
//                  (no sensor return: <= 0, NaN, +-inf) becomes 0
//                  (cv::patchNaNs, cv::compare + setTo)
//   2. clip:       cv::max / cv::min to [near_clip, far_clip] (invalid and
//                  readings closer than near_clip -> near_clip)
//   3. normalize:  cv::subtract near_clip, cv::divide (far_clip -
//                  near_clip), in [0, 1] (far_clip -> exactly 1)
//   4. blur:       cv::GaussianBlur 3x3 (blur_sigma, 0 = off) on the
//                  normalized image, BORDER_REFLECT_101, like training's
//                  gaussian_blur3x3 / cv2.GaussianBlur(img, (3, 3), sigma)
// Output is row-major, out_height * out_width floats.
//
// No image cleanup here: on the real robot the full camera image is filtered
// by librealsense before sampling (go2_depth_pub_real, RsFilterChain).
// depth_scale comes from depth.real (or depth.sim, unused:
// simulation processes in unitree_mujoco), the rest from the shared depth
// block. unitree_mujoco's depth_publisher.py implements the same pipeline in
// Python with the same cv2 calls (sim path, configured in its config.py);
// keep the two in sync.
class DepthProcessor {
 public:
  struct Params {
    float depth_scale = 1.0f;
    float hfov_deg = 75.0f;  // training camera horizontal FOV
    float near_clip = 0.0f, far_clip = 2.0f;
    float blur_sigma = 0.0f;  // 3x3 Gaussian on the output, 0 = off
    int out_width = 0, out_height = 0;
  };

  void Init(const Params& params);
  // depth: the "depth" block of depth_config.yaml; real_robot selects
  // depth.real or depth.sim.
  void Init(const YAML::Node& depth, bool real_robot);
  const Params& params() const { return p_; }
  size_t OutputSize() const { return (size_t)p_.out_width * p_.out_height; }
  // Training camera vertical FOV (deg), from hfov and the output aspect.
  float VfovDeg() const;

  // Source rectangle resized to the network input: x, y = top-left pixel.
  struct Crop {
    int x = 0, y = 0, width = 0, height = 0;
  };

  // Sets the source camera and computes the crop. Per axis (n output
  // pixels, training focal f, source focal f_src, principal point pp):
  //   start = round(pp - f_src * (n / 2) / f)   (where the training ray of
  //            output pixel 0 hits the source)
  //   size  = round(n * f_src / f)              (n output pixels of source)
  // INTER_NEAREST then takes source pixel start + floor(i * size / n) for
  // output pixel i, i.e. the source pixel at the training ray of i (within
  // rounding). Returns false (and sets *error) if the crop does not fit in
  // the source image.
  bool SetCamera(const CameraIntrinsics& cam, std::string* error);
  const CameraIntrinsics& camera() const { return cam_; }
  const Crop& crop() const { return crop_; }  // valid after SetCamera

  // data: width x height, must match SetCamera. Returns false (and sets
  // *error) otherwise. Not thread-safe (scratch buffers).
  bool Process(const float* data, int width, int height,
               std::vector<float>* out, std::string* error);
  // Raw Z16 (e.g. RealSense): width x height pixels, stride pixels per row,
  // units = meters per raw unit (librealsense depth scale). Same result as
  // converting the whole image to meters (raw * units) and calling the float
  // overload, but only the resized pixels are converted.
  bool Process(const uint16_t* raw, int width, int height, int stride,
               float units, std::vector<float>* out, std::string* error);

 private:
  bool CheckInput(int width, int height, std::string* error) const;
  cv::Rect CropRect() const;
  // Step 1 tail (depth_scale, invalid -> 0) and steps 2-4 on img_
  // (resized, meters) -> out.
  void Finish(std::vector<float>* out);

  Params p_;
  CameraIntrinsics cam_;
  Crop crop_;           // width 0 = camera not set
  float range_ = 1.0f;  // far_clip - near_clip
  cv::Mat raw_;         // resized Z16 (Z16 overload)
  cv::Mat img_;         // resized, meters
  cv::Mat invalid_;     // step 1 tail: 255 = +inf
};

#endif  // PERCEPTION_INC_DEPTH_PROCESSOR_HPP_
