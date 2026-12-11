#include "depth_processor.hpp"
#include <cmath>
#include <limits>
#include <sstream>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace {

constexpr double kPi = 3.14159265358979323846;

// Training camera focal length in output pixels (square pixels).
double TrainingFocal(const DepthProcessor::Params& p) {
  return 0.5 * p.out_width / std::tan((double)p.hfov_deg * kPi / 360.0);
}

// Crop along one axis (see DepthProcessor::SetCamera): start = source pixel
// nearest to where the training ray of output pixel 0 (slope -n_out / 2 / f)
// hits, size = n_out output pixels in source pixels. Double precision, same
// op order as unitree_mujoco's depth_publisher.py. False if the crop falls
// outside the source image.
bool CropAxis(int n_out, double f, double pp, double f_src, int n_src,
              int* start, int* size) {
  const double slope = (0 - 0.5 * n_out) / f;
  *start = (int)std::floor(pp + f_src * slope + 0.5);
  *size = (int)std::floor(n_out * (f_src / f) + 0.5);
  return *start >= 0 && *size > 0 && *start + *size <= n_src;
}

double Fov(double half_extent, double f) {
  return 2.0 * std::atan(half_extent / f) * 180.0 / kPi;
}

}  // namespace

DepthProcessor::DepthProcessor(const Params& params) {
  if (params.out_width <= 0 || params.out_height <= 0)
    throw std::runtime_error("depth: out_width / out_height must be > 0");
  if (!(params.far_clip > params.near_clip))
    throw std::runtime_error("depth: far_clip must be > near_clip");
  if (!(params.hfov_deg > 0.0f && params.hfov_deg < 180.0f))
    throw std::runtime_error("depth: hfov must be in (0, 180) deg");
  if (!(params.blur_sigma >= 0.0f))
    throw std::runtime_error("depth: blur_sigma must be >= 0");
  p_ = params;
  range_ = p_.far_clip - p_.near_clip;
}

std::string DepthProcessor::Describe() const {
  std::ostringstream ss;
  ss << "scale " << p_.depth_scale
     << ", crop + INTER_NEAREST resize to training FOV " << p_.hfov_deg
     << " x " << VfovDeg() << " deg, clip [" << p_.near_clip << ", "
     << p_.far_clip << "] m, blur "
     << (p_.blur_sigma > 0.0f ? "3x3 sigma " + std::to_string(p_.blur_sigma)
                              : std::string("off"))
     << " -> " << p_.out_height << "x" << p_.out_width;
  return ss.str();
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
  Crop c;
  if (!CropAxis(p_.out_width, f, cam.ppx, cam.fx, cam.width, &c.x, &c.width) ||
      !CropAxis(p_.out_height, f, cam.ppy, cam.fy, cam.height, &c.y,
                &c.height)) {
    crop_ = Crop();
    cam_ = CameraIntrinsics();
    *error = "training FOV " + std::to_string(p_.hfov_deg) + " x " +
             std::to_string(VfovDeg()) + " deg does not fit in the camera (" +
             std::to_string(cam.width) + "x" + std::to_string(cam.height) +
             ", about " + std::to_string(Fov(0.5 * cam.width, cam.fx)) + " x " +
             std::to_string(Fov(0.5 * cam.height, cam.fy)) + " deg)";
    return false;
  }
  cam_ = cam;
  crop_ = c;
  return true;
}

cv::Rect DepthProcessor::CropRect() const {
  return cv::Rect(crop_.x, crop_.y, crop_.width, crop_.height);
}

bool DepthProcessor::CheckInput(int width, int height,
                                std::string* error) const {
  if (crop_.width == 0) {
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
  // 1: crop + nearest resize, already meters.
  const cv::Mat src(height, width, CV_32FC1, const_cast<float*>(data));
  cv::resize(src(CropRect()), img_, cv::Size(p_.out_width, p_.out_height), 0.0,
             0.0, cv::INTER_NEAREST);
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
  // 1: as the float overload on the raw values (nearest resize copies them
  // unchanged), so only the resized pixels are converted: raw * units.
  const cv::Mat src(height, width, CV_16UC1, const_cast<uint16_t*>(raw),
                    (size_t)stride * sizeof(uint16_t));
  cv::resize(src(CropRect()), raw_, cv::Size(p_.out_width, p_.out_height), 0.0,
             0.0, cv::INTER_NEAREST);
  raw_.convertTo(img_, CV_32F, units);
  Finish(out);
  return true;
}

void DepthProcessor::Finish(std::vector<float>* out) {
  // 1 (tail): depth_scale; invalid (no return: <= 0, NaN, +-inf) -> 0, so
  // step 2 clips it to near_clip like any reading closer than near_clip.
  if (p_.depth_scale != 1.0f)
    cv::multiply(img_, cv::Scalar(p_.depth_scale), img_);
  cv::patchNaNs(img_, 0.0);  // NaN -> 0
  cv::compare(img_, cv::Scalar(std::numeric_limits<float>::max()), invalid_,
              cv::CMP_GT);  // +inf
  img_.setTo(cv::Scalar(0.0), invalid_);

  // 2-4 straight into *out (o wraps it; same size and type, so the OpenCV
  // calls write in place without reallocating).
  out->resize(OutputSize());
  cv::Mat o(p_.out_height, p_.out_width, CV_32FC1, out->data());
  cv::max(img_, cv::Scalar(p_.near_clip), o);  // 2: clip
  cv::min(o, cv::Scalar(p_.far_clip), o);
  cv::subtract(o, cv::Scalar(p_.near_clip), o);  // 3: normalize
  cv::divide(o, cv::Scalar(range_), o);          // far_clip -> exactly 1
  if (p_.blur_sigma > 0.0f)                      // 4: blur
    cv::GaussianBlur(o, o, cv::Size(3, 3), p_.blur_sigma, p_.blur_sigma,
                     cv::BORDER_REFLECT_101);
  CV_Assert(o.data == reinterpret_cast<uchar*>(out->data()));
}
