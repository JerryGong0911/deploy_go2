#include "rs_filter_chain.hpp"

RsFilterChain::RsFilterChain(const RsFilterParams& p) {
  // realsense-ros setupFilters() order (decimation off).
  auto add = [this](std::shared_ptr<rs2::filter> f, const std::string& name) {
    chain_.push_back(std::move(f));
    describe_ += (describe_.empty() ? "" : " -> ") + name;
  };
  if (p.disparity)
    add(std::make_shared<rs2::disparity_transform>(true), "disparity");
  if (p.spatial)
    add(std::make_shared<rs2::spatial_filter>(), "spatial");
  if (p.temporal)
    add(std::make_shared<rs2::temporal_filter>(), "temporal");
  if (p.hole_filling >= 0)
    add(std::make_shared<rs2::hole_filling_filter>(p.hole_filling),
        "hole filling " + p.hole_filling_name);
  if (p.disparity)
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
