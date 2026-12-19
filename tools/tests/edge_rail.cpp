#include "../../csgo-sdk/hacks/movement/edge_rail.h"
#include <iostream>
using namespace n_es;

struct Replay {
    float dt = 1.f / 64, pin = -6.25f, k_acc = 12.f / 64;
    st_t initial{};
    int step = 0;
    st_t start() const { return initial; }
    hull_t hull(bool) const { return {}; }
    int sims_left() const { return 64; }
    void reset() { step = 0; }
    bool trace(v3 a, v3 b, v3, v3, hit_t& h) {
        std::cout << "trace " << a.x << ' ' << a.y << ' ' << a.z << ' ' << b.x << ' ' << b.y << ' ' << b.z << std::endl;
        std::cin >> h.frac >> h.end.x >> h.end.y >> h.end.z >> h.n.x >> h.n.y >> h.n.z >> h.start_solid;
        h.moves = false;
        return h.frac < 1.f || h.start_solid;
    }
    st_t sim(const mv_t& m) {
        std::cout << "sim " << step++ << ' ' << m.wish << ' ' << m.yaw << std::endl;
        st_t s{};
        std::cin >> s.o.x >> s.o.y >> s.o.z >> s.v.x >> s.v.y >> s.v.z >> s.ground;
        s.walk = true;
        return s;
    }
};

int main(int argc, char**) {
    Replay w;
    std::cout.precision(10);
    auto& s = w.initial;
    s.walk = true;
    int cmd = 10;
    while (std::cin >> s.o.x >> s.o.y >> s.o.z >> s.v.x >> s.v.y >> s.v.z) {
        if (argc > 1)
            std::cin >> s.duck >> w.k_acc;
        out_t r{};
        w.reset();
        descend_rail(w, in_t{}, cmd++, r);
        std::cout << "choice " << r.own << ' ' << r.mv.wish << ' ' << r.mv.yaw << std::endl;
        if (argc == 1)
            break;
    }
}
