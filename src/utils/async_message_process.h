//
// Created by xiang on 2022/2/9.
//

#pragma once

#include <glog/logging.h>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <limits>
#include <mutex>
#include <queue>
#include <thread>
#include <utility>

#include "common/eigen_types.h"
#include "common/std_types.h"

namespace lightning {

/**
 * 异步消息处理类
 * 内部有线程和队列机制，保证回调是串行的
 * 主要用于分离各模块线程，避免写一堆锁或者条件变量
 *
 * @tparam T
 *
 * NOTE skip设为1的时候实际不会跳帧。。设为2的时候实际走一帧跳一帧
 */
template <typename T>
class AsyncMessageProcess {
   public:
    using ProcFunc = std::function<void(const T&)>;  // 消息回调函数
    AsyncMessageProcess() = default;
    AsyncMessageProcess(ProcFunc proc_func, std::string name = "");
    ~AsyncMessageProcess() { Quit(); }

    /// 设置处理函数
    void SetProcFunc(ProcFunc proc_func) { custom_func_ = proc_func; }

    /// 设置队列最大长度
    void SetMaxSize(size_t size) { max_size_ = size; }
    /// Optional bound on queued payload; configure before Start().
    void SetMaxBytes(size_t bytes) { max_bytes_ = bytes; }

    /// 开始处理消息
    void Start();

    bool Backlogged() {
        UL lock(mutex_);
        // Include age: a modest backlog of low-rate, large scans can
        // be late even when both size limits have ample headroom.
        const auto age = msg_buffer_.empty() ? Clock::duration::zero() : Clock::now() - msg_buffer_.front().queued;
        if (msg_buffer_.size() >= 42 || queued_bytes_ >= 16 * 1024 * 1024 ||
            age >= std::chrono::milliseconds(100)) {
            delayed_ = true;
        } else if (msg_buffer_.size() <= 16 && queued_bytes_ <= 8 * 1024 * 1024 &&
                   age < std::chrono::milliseconds(40)) {
            delayed_ = false;
        }
        return delayed_;
    }

    bool HasPending(size_t count) {
        UL lock(mutex_);
        return msg_buffer_.size() >= count;
    }

    // Graph vertex IDs must remain contiguous. Only a dedicated producer
    // with a live, distinct consumer can use this blocking overload.
    void AddOrdered(const T& msg) { Push(msg, sizeof(T), true); }

    /// 添加一条消息
    void AddMessage(const T& msg, size_t bytes = sizeof(T)) { Push(msg, bytes, false); }

    /// 退出
    void Quit();
    void WaitUntilIdle();

    /// 清空跳帧计数器，下一个数据会立即执行
    void CleanSkipCnt();

    void SetName(std::string name) { name_ = std::move(name); }
    void SetSkipParam(bool enable_skip, int skip_num) { enable_skip_ = enable_skip, skip_num_ = skip_num; }

    AsyncMessageProcess(const AsyncMessageProcess&) = delete;
    void operator=(const AsyncMessageProcess&) = delete;

   private:
    void ProcLoop();
    void Push(const T& msg, size_t bytes, bool ordered);

    std::thread proc_;
    std::mutex mutex_;
    std::condition_variable cv_msg_;
    std::condition_variable cv_idle_;
    bool processing_ = false;
    bool delayed_ = false;
    using Clock = std::chrono::steady_clock;
    struct Entry { T message; size_t bytes; Clock::time_point queued; };
    size_t peak_pending_ = 0;
    size_t peak_bytes_ = 0;
    size_t evicted_ = 0;
    Clock::duration peak_wait_{};
    std::deque<Entry> msg_buffer_;
    size_t queued_bytes_ = 0;
    size_t max_bytes_ = std::numeric_limits<size_t>::max();
    bool exit_flag_ = false;
    size_t max_size_ = 40;
    std::string name_;

    /// 跳帧
    bool enable_skip_ = false;
    int skip_num_ = 0;
    int skip_cnt_ = 0;

    ProcFunc custom_func_;
};

template <typename T>
void AsyncMessageProcess<T>::CleanSkipCnt() {
    UL lock(mutex_);
    skip_cnt_ = 0;
}

template <typename T>
AsyncMessageProcess<T>::AsyncMessageProcess(AsyncMessageProcess::ProcFunc proc_func, std::string name) {
    custom_func_ = std::move(proc_func);
    name_ = name;
}

template <typename T>
void AsyncMessageProcess<T>::Start() {
    exit_flag_ = false;
    proc_ = std::thread([this]() { ProcLoop(); });
}

template <typename T>
void AsyncMessageProcess<T>::ProcLoop() {
    while (true) {
        UL lock(mutex_);
        cv_msg_.wait(lock, [this]() { return exit_flag_ || !msg_buffer_.empty(); });
        if (exit_flag_ && msg_buffer_.empty()) break;

        // Retain only one in-flight message, so completed clouds are released
        // immediately instead of remaining alive for a whole queued batch.
        auto entry = std::move(msg_buffer_.front());
        msg_buffer_.pop_front();
        queued_bytes_ -= entry.bytes;
        peak_wait_ = std::max(peak_wait_, Clock::now() - entry.queued);
        processing_ = true;
        lock.unlock();

        custom_func_(entry.message);
        lock.lock();
        processing_ = false;
        cv_idle_.notify_all();
    }
}

template <typename T>
void AsyncMessageProcess<T>::Push(const T& msg, size_t bytes, bool ordered) {
    UL lock(mutex_);
    if (exit_flag_) return;
    if (!ordered && enable_skip_) {
        if (skip_cnt_ != 0) {
            skip_cnt_++;
            skip_cnt_ = skip_cnt_ % skip_num_;
            return;
        }

        skip_cnt_++;
        skip_cnt_ = skip_cnt_ % skip_num_;
    }

    if (bytes > max_bytes_ || max_size_ == 0) {
        ++evicted_;
        LOG(ERROR) << name_ << " queue overflow: message exceeds queue limit";
        return;
    }
    if (ordered) {
        // The consumer notifies after each completed item. Quit also wakes
        // producers, including one waiting on a completely full queue.
        cv_idle_.wait(lock, [this, bytes]() {
            return exit_flag_ || (msg_buffer_.size() < max_size_ && queued_bytes_ <= max_bytes_ - bytes);
        });
        if (exit_flag_) return;
    }
    size_t dropped = 0;
    while (!msg_buffer_.empty() &&
           (msg_buffer_.size() >= max_size_ || queued_bytes_ > max_bytes_ - bytes)) {
        queued_bytes_ -= msg_buffer_.front().bytes;
        msg_buffer_.pop_front();
        ++dropped;
    }
    if (dropped) LOG(ERROR) << name_ << " queue overflow: dropped " << dropped
                            << " oldest messages; reduce input rate or processing load";
    evicted_ += dropped;
    msg_buffer_.push_back({msg, bytes, Clock::now()});
    queued_bytes_ += bytes;
    peak_pending_ = std::max(peak_pending_, msg_buffer_.size());
    peak_bytes_ = std::max(peak_bytes_, queued_bytes_);
    cv_msg_.notify_one();
}

template <typename T>
void AsyncMessageProcess<T>::Quit() {
    {
        UL lock(mutex_);
        exit_flag_ = true;
    }
    cv_msg_.notify_one();
    cv_idle_.notify_all();

    if (proc_.joinable()) {
        proc_.join();
        // Queue-only counts, excluding the executing entry and DDS buffers.
        LOG(INFO) << name_ << " queue peaks: pending=" << peak_pending_ << " bytes=" << peak_bytes_
                  << " wait_ms=" << std::chrono::duration<double, std::milli>(peak_wait_).count()
                  << " dropped=" << evicted_;
    }
}

template <typename T>
void AsyncMessageProcess<T>::WaitUntilIdle() {
    if (!proc_.joinable()) return;
    UL lock(mutex_);
    cv_idle_.wait(lock, [this]() { return msg_buffer_.empty() && !processing_; });
}

}  // namespace lightning
