#include "hw/rotor.h"
#include "hw/snapshot.h"
#include <cassert>
#include <thread>
#include <cstdio>

int main()
{
    sensor::encoder_data x{10000, -1, 10000, 1000, 140};
    assert(!sensor::predict({}, 0).valid);
    auto state = sensor::predict(x, 9999);
    assert(!state.valid && state.age_us == 0 && state.phase == 65520);
    state = sensor::predict(x, 11000);
    assert(state.valid && state.phase == 94 && state.speed_mrad_s == 11000);
    assert(sensor::predict(x, 15000).phase == state.phase);
    assert(!sensor::predict(x, 15001).valid);

    struct frame { uint32_t words[24]; };
    auto check = [](auto &mailbox) {
        std::thread writer([&] {
            frame f;
            for(unsigned i=1; i<=100000; ++i)
            {
                for(auto &word : f.words){word=i;}
                mailbox.publish(f);
            }
        });
        frame f{};
        do
        {
            auto previous = f;
            if(!mailbox.read(f)){assert(!std::memcmp(&previous, &f, sizeof f));}
            for(auto word : f.words){assert(word==f.words[0]);}
        } while(f.words[0]!=100000);
        writer.join();
        uint32_t seq=0;
        assert(mailbox.read(f,&seq) && seq==100000);
        assert(mailbox.read(f,&seq) && f.words[0]==100000);
        frame next{};
        mailbox.publish(next);
        assert(mailbox.read(f,&seq) && seq==100001 && !f.words[0]);
    };
    snapshot<frame> pair;
    snapshot<frame,4> ring;
    check(pair);
    check(ring);
    puts("rotor tests passed: prediction horizon, timestamps, concurrent publication");
}
