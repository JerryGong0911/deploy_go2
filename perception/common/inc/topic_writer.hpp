#ifndef PERCEPTION_COMMON_TOPIC_WRITER_HPP_
#define PERCEPTION_COMMON_TOPIC_WRITER_HPP_

#include <cmath>
#include <cstdio>
#include <string>
#include <unitree/robot/channel/channel_factory.hpp>

// DDS writer on one topic (after ChannelFactory::Init) that also reports how
// many readers are matched, i.e. whether anybody subscribes (DebugNode wakes
// up on it; DDS discovery takes a moment, so a new subscriber shows up after
// some 100 ms).
template <typename MSG>
class TopicWriter {
 public:
  explicit TopicWriter(const std::string& topic)
      : topic_(topic),
        channel_(unitree::robot::ChannelFactory::Instance()
                     ->CreateSendChannel<MSG>(topic)),
        writer_(channel_->GetWriter()->GetNative()) {}

  void Write(const MSG& msg) { channel_->Write(msg, 0); }
  // Matched DataReaders (subscribers) right now.
  int Matched() { return writer_.publication_matched_status().current_count(); }
  const std::string& topic() const { return topic_; }

 private:
  std::string topic_;
  unitree::robot::ChannelPtr<MSG> channel_;
  // Handle copy of the channel's writer (publication_matched_status() is not
  // const).
  typename unitree::common::DdsWriter<MSG>::NATIVE_TYPE writer_;
};

// Flat JSON object for the info topics (std_msgs String_), e.g.
// {"blind":false,"raw_invalid":0.031}; go2_foxglove_bridge forwards it as is.
class InfoJson {
 public:
  InfoJson& Num(const char* key, double v) {
    Key(key);
    if (std::isfinite(v)) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.6g", v);
      s_ += buf;
    } else {
      s_ += "null";
    }
    return *this;
  }
  InfoJson& Bool(const char* key, bool v) {
    Key(key);
    s_ += v ? "true" : "false";
    return *this;
  }
  // Nested object: "key": {...}.
  InfoJson& Obj(const char* key, const InfoJson& inner) {
    Key(key);
    s_ += inner.str();
    return *this;
  }
  std::string str() const { return s_ + "}"; }

 private:
  void Key(const char* key) {
    s_ += s_.size() > 1 ? ",\"" : "\"";
    s_ += key;
    s_ += "\":";
  }
  std::string s_ = "{";
};

#endif  // PERCEPTION_COMMON_TOPIC_WRITER_HPP_
