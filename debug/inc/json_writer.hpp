#ifndef DEBUG_INC_JSON_WRITER_HPP_
#define DEBUG_INC_JSON_WRITER_HPP_

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace foxglove_bridge {

// Minimal JSON builder for the bridge's flat numeric messages. Keys are
// literals from the bridge (no escaping); non-finite numbers become null.
class JsonWriter {
 public:
  void Clear() {
    out_.clear();
    first_.clear();
    after_key_ = false;
  }
  JsonWriter& BeginObject() { return Open('{'); }
  JsonWriter& EndObject() { return Close('}'); }
  JsonWriter& BeginArray() { return Open('['); }
  JsonWriter& EndArray() { return Close(']'); }

  JsonWriter& Key(const char* key) {
    Separate();
    out_ += '"';
    out_ += key;
    out_ += "\":";
    after_key_ = true;
    return *this;
  }
  JsonWriter& Number(double v) {
    Separate();
    if (!std::isfinite(v)) {
      out_ += "null";
    } else {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.7g", v);
      out_ += buf;
    }
    return *this;
  }
  // Literal from the bridge (no escaping).
  JsonWriter& String(const char* v) {
    Separate();
    out_ += '"';
    out_ += v;
    out_ += '"';
    return *this;
  }
  JsonWriter& Bool(bool v) {
    Separate();
    out_ += v ? "true" : "false";
    return *this;
  }
  template <typename Array>
  JsonWriter& NumberArray(const Array& values) {
    BeginArray();
    for (const auto& v : values)
      Number(v);
    return EndArray();
  }

  const std::string& str() const { return out_; }

 private:
  JsonWriter& Open(char c) {
    Separate();
    out_ += c;
    first_.push_back(true);
    return *this;
  }
  JsonWriter& Close(char c) {
    out_ += c;
    first_.pop_back();
    return *this;
  }
  // Comma before every value / key except the first in its container.
  void Separate() {
    if (after_key_) {
      after_key_ = false;
      return;
    }
    if (first_.empty())
      return;
    if (!first_.back())
      out_ += ',';
    first_.back() = false;
  }

  std::string out_;
  std::vector<bool> first_;  // per open container: nothing written yet
  bool after_key_ = false;
};

}  // namespace foxglove_bridge

#endif  // DEBUG_INC_JSON_WRITER_HPP_
