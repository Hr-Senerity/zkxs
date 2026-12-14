#pragma once

#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <utility>
#include <vector>

namespace robosense
{
namespace lidar
{
// One consumer per queue. The empty check, wait predicate and shutdown share
// the same lock so a producer cannot signal between checking and sleeping.
template <typename T, std::size_t Capacity = 102400>
class EventQueue
{
  static_assert(Capacity > 1, "Ring requires a spare slot");

public:
  bool push(T item)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const auto next = (tail_ + 1) % Capacity;
    if (closed_ || next == head_)
    {
      return false;
    }
    const bool notify = head_ == tail_;
    slots_[tail_] = std::move(item);
    tail_ = next;
    lock.unlock();
    if (notify)
    {
      ready_.notify_one();
    }
    return true;
  }

  bool waitPop(T& item)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [this] { return closed_ || head_ != tail_; });
    if (closed_)
    {
      return false;
    }
    item = take();
    return true;
  }

  // Wait for one packet, never for a full batch. Process outside the lock.
  bool waitBatch(std::vector<T>& batch, std::size_t limit)
  {
    batch.clear();
    if (limit == 0)
    {
      return false;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [this] { return closed_ || head_ != tail_; });
    if (closed_)
    {
      return false;
    }
    while (head_ != tail_ && batch.size() < limit)
    {
      batch.emplace_back(take());
    }
    return true;
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    discard();
  }

  void close()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      discard();
    }
    ready_.notify_all();
  }

  // Only called after the old consumer has joined, before restarting input.
  void reopen()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = false;
  }

private:
  T take()
  {
    T item = std::move(slots_[head_]);
    head_ = (head_ + 1) % Capacity;
    return item;
  }

  void discard()
  {
    while (head_ != tail_)
    {
      take();
    }
  }

  std::vector<T> slots_ = std::vector<T>(Capacity);
  std::size_t head_ = 0;
  std::size_t tail_ = 0;
  bool closed_ = false;
  std::mutex mutex_;
  std::condition_variable ready_;
};
}  // namespace lidar
}  // namespace robosense
