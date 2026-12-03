#ifndef PERCEPTION_INC_DEPTH_PROCESSOR_HPP_
#define PERCEPTION_INC_DEPTH_PROCESSOR_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "depth_filter.hpp"

namespace YAML {
class Node;
}

// Pinhole intrinsics of the source depth image, librealsense convention:
// pixel (i, j) is centred at coordinates (i, j), principal point (ppx, ppy).
struct CameraIntrinsics {
  int width = 0, height = 0;
  float fx = 0.0f, fy = 0.0f, ppx = 0.0f, ppy = 0.0f;
  bool operator==(const CameraIntrinsics& o) const {
    return width == o.width && height == o.height && fx == o.fx &&
           fy == o.fy && ppx == o.ppx && ppy == o.ppy;
  }
};

// Turns a raw depth image into the network's depth input.
//
// The training camera (learn/legged_gym warp camera) is a pinhole with square
// pixels: f = (out_width / 2) / tan(hfov / 2), and the ray of output pixel
// (x, y) points along ((x - out_width / 2) / f, (y - out_height / 2) / f).
// Pipeline:
//   1. sample:     nearest neighbour (like cv2.INTER_NEAREST, no
//                  interpolation): each output pixel takes the source pixel
//                  closest to where its training ray hits the source image,
//                  using the source intrinsics. So the FOV and the principal
//                  point match training; the source must cover hfov / vfov.
//                  Only the sampled pixels are converted: raw value
//                  (* units for Z16) * depth_scale -> meters; invalid (<= 0,
//                  NaN, inf: no sensor return) stays invalid.
//   2. filter:     real robot only, see DepthFilter (hole fill, denoise)
//   3. clip:       to [near_clip, far_clip]; still invalid -> far_clip
//   4. normalize:  (d - near_clip) / (far_clip - near_clip), in [0, 1]
//   5. blur:       3x3 Gaussian (blur_sigma, 0 = off) on the normalized
//                  image, BORDER_REFLECT_101, like training's
//                  gaussian_blur3x3 / cv2.GaussianBlur(img, (3, 3), sigma);
//                  separable, horizontal then vertical pass
// Output is row-major, out_height * out_width floats.
//
// depth_scale comes from depth.real (or depth.sim, unused: simulation
// processes in unitree_mujoco), the rest from the shared depth block.
// unitree_mujoco's depth_publisher.py implements the same pipeline in numpy
// (sim path, no filter, configured in its config.py); keep the two in sync.
class DepthProcessor {
 public:
  struct Params {
    float depth_scale = 1.0f;
    float hfov_deg = 75.0f;  // training camera horizontal FOV
    float near_clip = 0.0f, far_clip = 2.0f;
    float blur_sigma = 0.0f;  // 3x3 Gaussian on the output, 0 = off
    int out_width = 0, out_height = 0;
  };

  // filter: null = no cleanup (simulation).
  void Init(const Params& params, std::unique_ptr<DepthFilter> filter);
  // depth: the "depth" block of go2.yaml; real_robot selects depth.real
  // (with DepthFilter) or depth.sim (no filter).
  void Init(const YAML::Node& depth, bool real_robot);
  const Params& params() const { return p_; }
  const DepthFilter* filter() const { return filter_.get(); }
  size_t OutputSize() const { return (size_t)p_.out_width * p_.out_height; }
  // Training camera vertical FOV (deg), from hfov and the output aspect.
  float VfovDeg() const;

  // Sets the source camera and precomputes the sampling. Returns false (and
  // sets *error) if the training FOV does not fit in the source image.
  bool SetCamera(const CameraIntrinsics& cam, std::string* error);
  const CameraIntrinsics& camera() const { return cam_; }
  // Source columns / rows sampled for each output column / row (valid after
  // SetCamera).
  const std::vector<int>& sample_cols() const { return cols_; }
  const std::vector<int>& sample_rows() const { return rows_; }

  // Forget filter history (temporal stage), e.g. after a camera restart.
  void Reset() {
    if (filter_)
      filter_->Reset();
  }

  // data: width x height, must match SetCamera. Returns false (and sets
  // *error) otherwise. Not thread-safe (filter state).
  bool Process(const float* data, int width, int height,
               std::vector<float>* out, std::string* error);
  // Raw Z16 (e.g. RealSense): width x height pixels, stride pixels per row,
  // units = meters per raw unit (librealsense depth scale). Same result as
  // converting the whole image to meters (raw * units) and calling the float
  // overload, but only the sampled pixels are read.
  bool Process(const uint16_t* raw, int width, int height, int stride,
               float units, std::vector<float>* out, std::string* error);

 private:
  bool CheckInput(int width, int height, std::string* error) const;
  // Steps 2-5 on img_ (sampled, meters, 0 = invalid) -> out.
  void Finish(std::vector<float>* out);

  Params p_;
  std::unique_ptr<DepthFilter> filter_;
  CameraIntrinsics cam_;
  std::vector<int> cols_, rows_;  // source index per output column / row
  float blur_k_[3] = {0.0f, 1.0f, 0.0f};  // 3x3 Gaussian, separable taps
  std::vector<float> img_;        // sampled, meters, 0 = invalid
  std::vector<float> tmp_;        // blur: horizontal pass
};

#endif  // PERCEPTION_INC_DEPTH_PROCESSOR_HPP_
