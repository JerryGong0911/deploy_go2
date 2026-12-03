#include "depth_filter.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace {

inline bool Valid(float d) {
  return std::isfinite(d) && d > 0.0f;
}

}  // namespace

void DepthFilter::Init(const Params& params) {
  if (params.hole_fill_iters < 0)
    throw std::runtime_error("depth.real.hole_fill_iters must be >= 0");
  if (params.median_kernel < 1 || params.median_kernel % 2 == 0)
    throw std::runtime_error("depth.real.median_kernel must be odd and >= 1");
  if (!(params.temporal_alpha > 0.0f && params.temporal_alpha <= 1.0f))
    throw std::runtime_error("depth.real.temporal_alpha must be in (0, 1]");
  if (!(params.temporal_delta > 0.0f))
    throw std::runtime_error("depth.real.temporal_delta must be > 0");
  p_ = params;
  Reset();
}

void DepthFilter::Init(const YAML::Node& node) {
  Params p;
  const auto mode = node["hole_fill"].as<std::string>("farthest");
  if (mode == "none")
    p.hole_fill = HoleFill::kNone;
  else if (mode == "farthest")
    p.hole_fill = HoleFill::kFarthest;
  else if (mode == "nearest")
    p.hole_fill = HoleFill::kNearest;
  else
    throw std::runtime_error(
        "depth.real.hole_fill must be none | farthest | nearest, got '" + mode +
        "'");
  p.hole_fill_iters = node["hole_fill_iters"].as<int>(p.hole_fill_iters);
  p.median_kernel = node["median_kernel"].as<int>(p.median_kernel);
  p.temporal_alpha = node["temporal_alpha"].as<float>(p.temporal_alpha);
  p.temporal_delta = node["temporal_delta"].as<float>(p.temporal_delta);
  Init(p);
}

std::string DepthFilter::Describe() const {
  std::ostringstream s;
  s << "hole fill ";
  switch (p_.hole_fill) {
    case HoleFill::kNone:
      s << "off";
      break;
    case HoleFill::kFarthest:
      s << "farthest x" << p_.hole_fill_iters;
      break;
    case HoleFill::kNearest:
      s << "nearest x" << p_.hole_fill_iters;
      break;
  }
  s << ", median ";
  if (p_.median_kernel > 1)
    s << p_.median_kernel << "x" << p_.median_kernel;
  else
    s << "off";
  s << ", temporal ";
  if (p_.temporal_alpha < 1.0f)
    s << "alpha " << p_.temporal_alpha << " delta " << p_.temporal_delta
      << " m";
  else
    s << "off";
  return s.str();
}

void DepthFilter::Apply(std::vector<float>* img, int width, int height) {
  if (p_.hole_fill != HoleFill::kNone)
    HoleFill(img, width, height);
  if (p_.median_kernel > 1)
    Median(img, width, height);
  if (p_.temporal_alpha < 1.0f)
    Temporal(img, width, height);
}

void DepthFilter::HoleFill(std::vector<float>* img, int width, int height) {
  const bool farthest = p_.hole_fill == HoleFill::kFarthest;
  for (int it = 0; it < p_.hole_fill_iters; ++it) {
    scratch_ = *img;  // read the previous pass, write *img
    const std::vector<float>& src = scratch_;
    bool changed = false;
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        if (Valid(src[(size_t)y * width + x]))
          continue;
        float best = 0.0f;
        for (int dy = -1; dy <= 1; ++dy) {
          const int ny = y + dy;
          if (ny < 0 || ny >= height)
            continue;
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx;
            if (nx < 0 || nx >= width)
              continue;
            const float d = src[(size_t)ny * width + nx];
            if (Valid(d) && (best == 0.0f || (farthest ? d > best : d < best)))
              best = d;
          }
        }
        if (best > 0.0f) {
          (*img)[(size_t)y * width + x] = best;
          changed = true;
        }
      }
    }
    if (!changed)
      break;
  }
}

void DepthFilter::Median(std::vector<float>* img, int width, int height) {
  const int r = p_.median_kernel / 2;
  scratch_ = *img;
  const std::vector<float>& src = scratch_;
  std::vector<float> win;
  win.reserve((size_t)p_.median_kernel * p_.median_kernel);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      if (!Valid(src[(size_t)y * width + x]))
        continue;  // holes left after filling stay holes
      win.clear();
      for (int ny = std::max(y - r, 0); ny <= std::min(y + r, height - 1); ++ny)
        for (int nx = std::max(x - r, 0); nx <= std::min(x + r, width - 1);
             ++nx) {
          const float d = src[(size_t)ny * width + nx];
          if (Valid(d))
            win.push_back(d);
        }
      auto mid = win.begin() + win.size() / 2;
      std::nth_element(win.begin(), mid, win.end());
      (*img)[(size_t)y * width + x] = *mid;
    }
  }
}

void DepthFilter::Temporal(std::vector<float>* img, int width, int height) {
  if (prev_.size() == img->size() && prev_width_ == width &&
      prev_height_ == height) {
    const float a = p_.temporal_alpha;
    for (size_t i = 0; i < img->size(); ++i) {
      float& d = (*img)[i];
      const float prev = prev_[i];
      if (Valid(d) && Valid(prev) && std::fabs(d - prev) < p_.temporal_delta)
        d = a * d + (1.0f - a) * prev;
    }
  }
  prev_ = *img;
  prev_width_ = width;
  prev_height_ = height;
}
