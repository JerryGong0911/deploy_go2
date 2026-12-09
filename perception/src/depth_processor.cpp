#include "depth_processor.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {

constexpr double kPi = 3.14159265358979323846;

// Training camera focal length in output pixels (square pixels).
double TrainingFocal(const DepthProcessor::Params& p) {
  return 0.5 * p.out_width / std::tan((double)p.hfov_deg * kPi / 360.0);
}

// Source index per output index along one axis: the training ray of output
// pixel i has slope (i - n_out / 2) / f; it hits the source at
// pp + f_src * slope, rounded to the nearest pixel centre. Double precision,
// same op order as unitree_mujoco's depth_publisher.py. False if a sample
// falls outside the source image.
bool SampleAxis(int n_out, double f, double pp, double f_src, int n_src,
                std::vector<int>* idx) {
  idx->resize(n_out);
  for (int i = 0; i < n_out; ++i) {
    const double slope = (i - 0.5 * n_out) / f;
    const double u = pp + f_src * slope;
    const int k = (int)std::floor(u + 0.5);
    if (k < 0 || k >= n_src)
      return false;
    (*idx)[i] = k;
  }
  return true;
}

// BORDER_REFLECT_101: -1 -> 1, n -> n - 2.
int Reflect101(int i, int n) {
  if (n == 1)
    return 0;
  return i < 0 ? -i : (i >= n ? 2 * n - 2 - i : i);
}

double Fov(double half_extent, double f) {
  return 2.0 * std::atan(half_extent / f) * 180.0 / kPi;
}

}  // namespace

void DepthProcessor::Init(const Params& params) {
  if (params.out_width <= 0 || params.out_height <= 0)
    throw std::runtime_error("depth: out_width / out_height must be > 0");
  if (!(params.far_clip > params.near_clip))
    throw std::runtime_error("depth: far_clip must be > near_clip");
  if (!(params.hfov_deg > 0.0f && params.hfov_deg < 180.0f))
    throw std::runtime_error("depth: hfov must be in (0, 180) deg");
  if (!(params.blur_sigma >= 0.0f))
    throw std::runtime_error("depth: blur_sigma must be >= 0");
  p_ = params;
  // Gaussian taps as cv2.getGaussianKernel(3, sigma): exp(-x^2 / 2 sigma^2),
  // normalized; double, then float (same in unitree_mujoco).
  if (p_.blur_sigma > 0.0f) {
    const double s = p_.blur_sigma;
    const double e = std::exp(-1.0 / (2.0 * s * s));
    const double sum = e + 1.0 + e;
    blur_k_[0] = blur_k_[2] = (float)(e / sum);
    blur_k_[1] = (float)(1.0 / sum);
  }
  cam_ = CameraIntrinsics();
  cols_.clear();
  rows_.clear();
}

void DepthProcessor::Init(const YAML::Node& depth, bool real_robot) {
  const char* source = real_robot ? "real" : "sim";
  // Moved under depth.real: fail instead of silently ignoring.
  if (depth["depth_scale"])
    throw std::runtime_error("depth.depth_scale moved to depth.real");
  const YAML::Node src = depth[source];
  if (!src)
    throw std::runtime_error(std::string("no 'depth.") + source +
                             "' block in config");
  // The sampled-image cleanup (DepthFilter) was removed: the full image is
  // filtered by librealsense before sampling (depth.real.rs_filters).
  for (const char* key : {"hole_fill", "hole_fill_iters", "median_kernel",
                          "temporal_alpha", "temporal_delta"}) {
    if (src[key])
      throw std::runtime_error(
          std::string("depth.") + source + "." + key +
          " was removed: use depth.real.rs_filters (full image)");
  }
  if (src["invalid_to_far"])
    throw std::runtime_error(std::string("depth.") + source +
                             ".invalid_to_far was removed: invalid pixels "
                             "(0) are clipped like any reading -> near_clip");
  // The FOV now comes from depth.hfov and the camera intrinsics.
  if (depth["crop"] || src["crop"])
    throw std::runtime_error(
        "depth crop was removed: the image is sampled to the training FOV "
        "(depth.hfov) using the camera intrinsics");

  Params p;
  p.depth_scale = src["depth_scale"].as<float>(1.0f);
  p.hfov_deg = depth["hfov"].as<float>();
  p.near_clip = depth["near_clip"].as<float>();
  p.far_clip = depth["far_clip"].as<float>();
  p.blur_sigma = depth["blur_sigma"].as<float>(0.0f);
  p.out_width = depth["width"].as<int>();
  p.out_height = depth["height"].as<int>();

  Init(p);
}

float DepthProcessor::VfovDeg() const {
  return (float)Fov(0.5 * p_.out_height, TrainingFocal(p_));
}

bool DepthProcessor::SetCamera(const CameraIntrinsics& cam,
                               std::string* error) {
  if (cam.width <= 0 || cam.height <= 0 || !(cam.fx > 0.0f) ||
      !(cam.fy > 0.0f)) {
    *error = "invalid camera intrinsics";
    return false;
  }
  const double f = TrainingFocal(p_);
  if (!SampleAxis(p_.out_width, f, cam.ppx, cam.fx, cam.width, &cols_) ||
      !SampleAxis(p_.out_height, f, cam.ppy, cam.fy, cam.height, &rows_)) {
    cols_.clear();
    rows_.clear();
    cam_ = CameraIntrinsics();
    *error = "training FOV " + std::to_string(p_.hfov_deg) + " x " +
             std::to_string(VfovDeg()) + " deg does not fit in the camera (" +
             std::to_string(cam.width) + "x" + std::to_string(cam.height) +
             ", about " + std::to_string(Fov(0.5 * cam.width, cam.fx)) + " x " +
             std::to_string(Fov(0.5 * cam.height, cam.fy)) + " deg)";
    return false;
  }
  cam_ = cam;
  return true;
}

bool DepthProcessor::CheckInput(int width, int height,
                                std::string* error) const {
  if (cols_.empty()) {
    *error = "camera not set";
    return false;
  }
  if (width != cam_.width || height != cam_.height) {
    *error = "depth image " + std::to_string(width) + "x" +
             std::to_string(height) + " != camera " +
             std::to_string(cam_.width) + "x" + std::to_string(cam_.height);
    return false;
  }
  return true;
}

bool DepthProcessor::Process(const float* data, int width, int height,
                             std::vector<float>* out, std::string* error) {
  if (!CheckInput(width, height, error))
    return false;

  // 1: nearest-neighbour sample at the training rays; 0 marks invalid.
  const int ow = p_.out_width, oh = p_.out_height;
  img_.resize((size_t)ow * oh);
  for (int y = 0; y < oh; ++y) {
    const float* row = data + (size_t)rows_[y] * width;
    for (int x = 0; x < ow; ++x) {
      const float d = row[cols_[x]] * p_.depth_scale;
      img_[(size_t)y * ow + x] = std::isfinite(d) && d > 0.0f ? d : 0.0f;
    }
  }
  Finish(out);
  return true;
}

bool DepthProcessor::Process(const uint16_t* raw, int width, int height,
                             int stride, float units, std::vector<float>* out,
                             std::string* error) {
  if (!CheckInput(width, height, error))
    return false;
  if (stride < width) {
    *error = "Z16 stride " + std::to_string(stride) + " < width " +
             std::to_string(width);
    return false;
  }

  // 1: as the float overload, converting only the sampled pixels. Same op
  // order as (float)(raw * units) * depth_scale; raw 0 = no return.
  const int ow = p_.out_width, oh = p_.out_height;
  img_.resize((size_t)ow * oh);
  for (int y = 0; y < oh; ++y) {
    const uint16_t* row = raw + (size_t)rows_[y] * stride;
    for (int x = 0; x < ow; ++x) {
      const float m = (float)row[cols_[x]] * units;
      const float d = m * p_.depth_scale;
      img_[(size_t)y * ow + x] = std::isfinite(d) && d > 0.0f ? d : 0.0f;
    }
  }
  Finish(out);
  return true;
}

void DepthProcessor::Finish(std::vector<float>* out) {
  const int ow = p_.out_width, oh = p_.out_height;

  // 2-3: clip (invalid = 0 -> near_clip), normalize.
  const float inv_range = 1.0f / (p_.far_clip - p_.near_clip);
  out->resize(img_.size());
  for (size_t i = 0; i < img_.size(); ++i) {
    const float d = std::clamp(img_[i], p_.near_clip, p_.far_clip);
    (*out)[i] = (d - p_.near_clip) * inv_range;
  }

  // 4: 3x3 Gaussian, horizontal into tmp_, vertical back into out.
  if (p_.blur_sigma > 0.0f) {
    const float k0 = blur_k_[0], k1 = blur_k_[1], k2 = blur_k_[2];
    float* o = out->data();
    tmp_.resize(img_.size());
    for (int y = 0; y < oh; ++y) {
      const float* r = o + (size_t)y * ow;
      for (int x = 0; x < ow; ++x)
        tmp_[(size_t)y * ow + x] = k0 * r[Reflect101(x - 1, ow)] + k1 * r[x] +
                                   k2 * r[Reflect101(x + 1, ow)];
    }
    for (int y = 0; y < oh; ++y) {
      const float* up = tmp_.data() + (size_t)Reflect101(y - 1, oh) * ow;
      const float* mid = tmp_.data() + (size_t)y * ow;
      const float* dn = tmp_.data() + (size_t)Reflect101(y + 1, oh) * ow;
      for (int x = 0; x < ow; ++x)
        o[(size_t)y * ow + x] = k0 * up[x] + k1 * mid[x] + k2 * dn[x];
    }
  }
}
