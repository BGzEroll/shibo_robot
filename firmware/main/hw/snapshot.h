#pragma once
#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

// 单写者。双槽避免读者与正在发布的一帧争用；槽内也用原子字，
// 写者连续发布两次时依然没有数据竞争。读者失败时不修改自己的上一帧。
template<class T> class snapshot
{
    static_assert(std::is_trivially_copyable_v<T> && sizeof(T) % 4 == 0);
    static_assert(std::atomic<uint32_t>::is_always_lock_free);
    static constexpr unsigned N = sizeof(T) / 4;
    std::atomic<uint32_t> seq{0}, slot[2][N]{};

public:
    __attribute__((always_inline)) void publish(const T &data)
    {
        uint32_t next = seq.load(std::memory_order_relaxed) + 1;
        auto &dst = slot[next & 1];
        uint32_t words[N];
        __builtin_memcpy(words, &data, sizeof data);
        std::atomic_thread_fence(std::memory_order_release);
        for(unsigned i=0; i<N; ++i){dst[i].store(words[i], std::memory_order_relaxed);}
        seq.store(next, std::memory_order_release);
    }

    __attribute__((always_inline)) bool read(T &out, uint32_t *version=nullptr) const
    {
        uint32_t temp[N];
        const auto before = seq.load(std::memory_order_acquire);
        if(version && *version==before){return true;}
        auto &src = slot[before & 1];
        for(unsigned i=0; i<N; ++i){temp[i] = src[i].load(std::memory_order_relaxed);}
        std::atomic_thread_fence(std::memory_order_acquire);
        if(before != seq.load(std::memory_order_relaxed)){return false;}
        __builtin_memcpy(static_cast<void *>(&out), temp, sizeof(T));
        if(version){*version=before;}
        return true;
    }
};
