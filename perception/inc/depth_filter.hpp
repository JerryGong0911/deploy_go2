#ifndef PERCEPTION_INC_DEPTH_FILTER_HPP_
#define PERCEPTION_INC_DEPTH_FILTER_HPP_

#include <string>
#include <vector>

namespace YAML {
class Node;
}

// Real-camera cleanup, applied only on the real robot (depth.real), on the
// sampled (network-size) image. Simulated depth is rendered noise-free, so the sim
// path skips this stage.
//
// Works in place on a depth image in meters; a pixel is invalid (no sensor
// return) when it is <= 0 or not finite. Stages, in order:
//   1. hole fill:  invalid pixels take the farthest / nearest valid value of
//                  their 8 neighbours; repeated hole_fill_iters times, so holes
//                  up to ~2 * iters pixels wide are closed. Larger holes stay
//                  invalid and become far_clip later (like a ray with no hit).
//   2. median:     median of the valid pixels in a k x k window (speckle noise)
//   3. temporal:   out = alpha * new + (1 - alpha) * previous per pixel, only
//                  where the change is below temporal_delta (edges stay sharp)
// Not thread-safe: the temporal stage keeps the previous frame.
class DepthFilter {
 public:
  enum class HoleFill { kNone, kFarthest, kNearest };

  struct Params {
    HoleFill hole_fill = HoleFill::kFarthest;
    int hole_fill_iters = 2;
    int median_kernel = 3;        // odd, 1 = off
    float temporal_alpha = 1.0f;  // (0, 1], 1 = off
    float temporal_delta = 0.1f;  // m
  };

  void Init(const Params& params);
  void Init(const YAML::Node& node);  // the "depth.real" block of go2.yaml
  const Params& params() const { return p_; }
  std::string Describe() const;

  void Apply(std::vector<float>* img, int width, int height);
  void Reset() { prev_.clear(); }

 private:
  void HoleFill(std::vector<float>* img, int width, int height);
  void Median(std::vector<float>* img, int width, int height);
  void Temporal(std::vector<float>* img, int width, int height);

  Params p_;
  std::vector<float> scratch_;
  std::vector<float> prev_;  // temporal: last output, empty = no history
  int prev_width_ = 0, prev_height_ = 0;
};

#endif  // PERCEPTION_INC_DEPTH_FILTER_HPP_
