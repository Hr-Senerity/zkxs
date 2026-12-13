#include <gtest/gtest.h>
#include <rs_driver/utility/event_queue.hpp>

#include <chrono>
#include <future>
#include <thread>

using robosense::lidar::EventQueue;

TEST(EventQueue, BurstWrapOverflowAndRestart)
{
  EventQueue<int, 5> queue;
  std::vector<int> batch;
  for (int i = 0; i < 4; ++i) ASSERT_TRUE(queue.push(i));
  EXPECT_FALSE(queue.push(4));
  ASSERT_TRUE(queue.waitBatch(batch, 2));
  EXPECT_EQ(batch, (std::vector<int>{0, 1}));
  ASSERT_TRUE(queue.push(4));
  ASSERT_TRUE(queue.waitBatch(batch, 50));
  EXPECT_EQ(batch, (std::vector<int>{2, 3, 4}));
  ASSERT_TRUE(queue.push(5));
  queue.clear();
  ASSERT_TRUE(queue.push(6));
  queue.close();
  queue.close();
  EXPECT_FALSE(queue.push(7));
  EXPECT_FALSE(queue.waitBatch(batch, 50));
  EXPECT_TRUE(batch.empty());
  queue.reopen();
  ASSERT_TRUE(queue.push(8));
  int value = 0;
  ASSERT_TRUE(queue.waitPop(value));
  EXPECT_EQ(value, 8);
}

TEST(EventQueue, ShutdownWakesBothKindsOfWaiter)
{
  for (bool use_batch : {false, true})
  {
    EventQueue<int, 8> queue;
    std::promise<void> entered;
    auto result = std::async(std::launch::async, [&] {
      std::vector<int> batch;
      int x = 0;
      entered.set_value();
      return use_batch ? queue.waitBatch(batch, 50) : queue.waitPop(x);
    });
    entered.get_future().wait();
    EXPECT_EQ(result.wait_for(std::chrono::milliseconds(10)), std::future_status::timeout);
    queue.close();
    EXPECT_FALSE(result.get());
  }
}

TEST(EventQueue, ConcurrentFifoAcrossEmptyTransitions)
{
  for (bool use_batch : {false, true})
  {
    EventQueue<int, 17> queue;
    constexpr int count = 100000;
    std::thread producer([&] {
      for (int i = 0; i < count; ++i)
      {
        while (!queue.push(i)) std::this_thread::yield();
      }
    });
    std::vector<int> batch;
    int expected = 0;
    while (expected < count)
    {
      if (use_batch)
      {
        EXPECT_TRUE(queue.waitBatch(batch, 7));
        EXPECT_LE(batch.size(), 7u);
        for (int x : batch) EXPECT_EQ(x, expected++);
      }
      else
      {
        int x = 0;
        EXPECT_TRUE(queue.waitPop(x));
        EXPECT_EQ(x, expected++);
      }
    }
    producer.join();
  }
}
