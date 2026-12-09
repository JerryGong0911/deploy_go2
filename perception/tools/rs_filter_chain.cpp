#include "rs_filter_chain.hpp"
#include <yaml-cpp/yaml.h>
#include <stdexcept>

namespace {

// librealsense hole_filling_filter modes (RS2_OPTION_HOLES_FILL).
int HoleFillMode(const std::string& mode) {
  if (mode == "left")
    return 0;
  if (mode == "farthest")
    return 1;
  if (mode == "nearest")
    return 2;
  throw std::runtime_error(
      "depth.real.rs_filters.hole_filling must be none | farthest | nearest | "
      "left, got '" +
      mode + "'");
}

}  // namespace

RsFilterChain::RsFilterChain(const YAML::Node& node) {
  const bool disparity = node && node["disparity"].as<bool>(false);
  const bool spatial = node && node["spatial"].as<bool>(false);
  const bool temporal = node && node["temporal"].as<bool>(false);
  const std::string hole =
      node ? node["hole_filling"].as<std::string>("none") : "none";
  const int hole_mode = hole == "none" ? -1 : HoleFillMode(hole);

  // realsense-ros setupFilters() order (decimation off).
  auto add = [this](std::shared_ptr<rs2::filter> f, const std::string& name) {
    chain_.push_back(std::move(f));
    describe_ += (describe_.empty() ? "" : " -> ") + name;
  };
  if (disparity)
    add(std::make_shared<rs2::disparity_transform>(true), "disparity");
  if (spatial)
    add(std::make_shared<rs2::spatial_filter>(), "spatial");
  if (temporal)
    add(std::make_shared<rs2::temporal_filter>(), "temporal");
  if (hole_mode >= 0)
    add(std::make_shared<rs2::hole_filling_filter>(hole_mode),
        "hole filling " + hole);
  if (disparity)
    add(std::make_shared<rs2::disparity_transform>(false), "depth");
}

rs2::depth_frame RsFilterChain::Process(const rs2::depth_frame& frame) {
  rs2::frame f = frame;
  for (auto& filter : chain_)
    f = filter->process(f);
  return f.as<rs2::depth_frame>();
}

std::string RsFilterChain::Describe() const {
  if (empty())
    return "librealsense filters off";
  return "librealsense filters (realsense-ros order, default options): " +
         describe_;
}
