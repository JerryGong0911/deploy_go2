#ifndef PERCEPTION_COMMON_GRID_WRITER_HPP_
#define PERCEPTION_COMMON_GRID_WRITER_HPP_

#include <string>
#include <unitree/idl/go2/HeightMap_.hpp>
#include "topic_writer.hpp"

// Publishes 2D float images as unitree_go::msg::dds_::HeightMap_ used as a
// generic grid: width x height, data row-major (top row first), frame_id
// fixed per topic, stamp = capture time (wall clock, s); resolution / origin
// are unused (an image, not a map). Used for the network input on
// depth.topic (go2_deploy_cpp copies it; unitree_mujoco publishes the same
// message in simulation, frame_id "sim") and the debug images.
class GridWriter {
 public:
  using Msg = unitree_go::msg::dds_::HeightMap_;

  GridWriter(const std::string& topic, const std::string& frame_id)
      : writer_(topic) {
    msg_.frame_id(frame_id);
    msg_.resolution(0.0f);
    msg_.origin({0.0f, 0.0f});
  }

  void Write(int width, int height, const float* data, double stamp) {
    msg_.width(width);
    msg_.height(height);
    msg_.data().assign(data, data + (size_t)width * height);
    msg_.stamp(stamp);
    writer_.Write(msg_);
  }
  int Matched() { return writer_.Matched(); }
  const std::string& topic() const { return writer_.topic(); }

 private:
  TopicWriter<Msg> writer_;
  Msg msg_;
};

#endif  // PERCEPTION_COMMON_GRID_WRITER_HPP_
