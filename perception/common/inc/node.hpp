#ifndef PERCEPTION_COMMON_NODE_HPP_
#define PERCEPTION_COMMON_NODE_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include "runtime.hpp"

// Sub-node of go2_depth_pub_real. The process is the container (like a ROS 2
// component container): it reads the config, initialises DDS once and runs
// every node on its own thread; nodes pass frames through Mailboxes (in
// memory, no copy: rs2::frame is reference counted).
//
// Start() runs Run() on the node's thread, Stop() asks it to return (sets the
// flag, then OnStop() wakes blocking waits), Join() waits for it. The
// container must Stop() + Join() a node before destroying it (Run() uses the
// derived members). An exception out of Run() is fatal for the process: it is
// printed and failed() is set; the container polls failed(), then shuts
// every node down and exits with an error. A node only stops on Stop(), so
// the container decides the order (producer first).
class Node {
 public:
  explicit Node(std::string name) : name_(std::move(name)) {}
  virtual ~Node() { Join(); }
  Node(const Node&) = delete;
  Node& operator=(const Node&) = delete;

  void Start() {
    thread_ = std::thread([this] {
      try {
        Run();
      } catch (const std::exception& e) {
        depth_pub::Log(std::cerr) << "Fatal [" << name_ << "]: " << e.what();
        failed_ = true;
      }
    });
  }
  void Stop() {
    stop_ = true;
    OnStop();
  }
  void Join() {
    if (thread_.joinable())
      thread_.join();
  }
  bool failed() const { return failed_; }
  const std::string& name() const { return name_; }

 protected:
  virtual void Run() = 0;
  // Wakes Run() from blocking waits (e.g. closes its input Mailbox).
  virtual void OnStop() {}
  bool stopping() const { return stop_; }

 private:
  std::string name_;
  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> failed_{false};
};

// Latest-only hand-over between two nodes: Put() replaces an item the
// consumer has not taken yet (a slow consumer skips frames instead of
// queueing them up, so it always works on the newest frame).
template <typename T>
class Mailbox {
 public:
  // Returns true if an unread item was replaced (skipped).
  bool Put(T item) {
    bool replaced;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      replaced = full_;
      item_ = std::move(item);
      full_ = true;
    }
    cv_.notify_one();
    return replaced;
  }
  // Waits up to timeout for an item; false on timeout or after Close().
  template <typename Rep, typename Period>
  bool Take(T* out, std::chrono::duration<Rep, Period> timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_for(lock, timeout, [this] { return full_ || closed_; });
    if (!full_ || closed_)
      return false;
    *out = std::move(item_);
    item_ = T();  // drop what the move left behind (frame references)
    full_ = false;
    return true;
  }
  void Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    item_ = T();
    full_ = false;
  }
  void Close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      item_ = T();
      full_ = false;
    }
    cv_.notify_all();
  }

 private:
  std::mutex mutex_;
  std::condition_variable cv_;
  T item_{};
  bool full_ = false, closed_ = false;
};

#endif  // PERCEPTION_COMMON_NODE_HPP_
