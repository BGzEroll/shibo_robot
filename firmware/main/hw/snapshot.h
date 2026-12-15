#pragma once
#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

// 单写者。发布序号指向最后完成的槽，其后一槽可能正在改写。
// 读到初始槽期间最多允许发布 Slots-2 次，超过时保留读者的上一帧。
template<class T, unsigned Slots=2> class snapshot
{
    static_assert(Slots >= 2 && (Slots & (Slots-1)) == 0);
    static_assert(std::is_trivially_copyable_v<T> && sizeof(T) % 4 == 0);
    static_assert(std::atomic<uint32_t>::is_always_lock_free);
    static constexpr unsigned N = sizeof(T) / 4;
    std::atomic<uint32_t> seq{0}, slot[Slots][N]{};

public:
    __attribute__((always_inline)) void publish(const T &data)
    {
        uint32_t next = seq.load(std::memory_order_relaxed) + 1;
        auto &dst = slot[next & (Slots-1)];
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
        auto &src = slot[before & (Slots-1)];
        for(unsigned i=0; i<N; ++i){temp[i] = src[i].load(std::memory_order_relaxed);}
        std::atomic_thread_fence(std::memory_order_acquire);
        if(seq.load(std::memory_order_relaxed)-before > Slots-2){return false;}
        __builtin_memcpy(static_cast<void *>(&out), temp, sizeof(T));
        if(version){*version=before;}
        return true;
    }
};
