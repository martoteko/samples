#include "wmx3lv.h"
#include <chrono>
#include <cstdio>
#include <limits>
#include <thread>
#include <vector>
#include <cstring>
#include <utility>

using namespace std::chrono;
static void require(int rc) { if (rc) throw rc; }
static void expect(bool ok) { if (!ok) throw -999; }

int main(int argc, char **argv) {
    int id = 0, state;
    double position, velocity;
    try {
        expect(lv_move(0, 200, 1000) == -102);
        expect(lv_move(0, 201, 1000) == -101);
        expect(lv_move(0, 1, std::numeric_limits<double>::quiet_NaN()) == -101);
        expect(lv_sample(0, nullptr, &position, &velocity) == -101);
        expect(lv_close(0) == -102);
        if (argc == 1) { puts("PASS contract"); return 0; }
        if (argc != 3 || std::strcmp(argv[2], "--simulation-axis-1")) return 2;
        require(lv_connect(argv[1], &id));
        int other = 0;
        expect(lv_connect(argv[1], &other) == -103);
        expect(lv_home(id) == -102);
        int rc = -1;
        std::thread caller([&] { rc = lv_servo(id, 1); });
        caller.join();
        require(rc);
        expect(lv_move(id, 1, 1) == -102);
        require(lv_home(id));
        auto start = steady_clock::now();
        auto await = [&](int goal) {
            do {
                std::this_thread::sleep_for(milliseconds(20));
                require(lv_sample(id, &state, &position, &velocity));
                auto ms = duration_cast<milliseconds>(steady_clock::now() - start).count();
                std::printf("LV,%lld,%d,%.12g,%.12g\n", (long long)ms, state, position, velocity);
                expect(ms < 10000);
            } while (state != goal);
        };
        await(3);
        start = steady_clock::now();
        puts("MOVE");
        require(lv_move(id, 200, 1000));
        expect(lv_move(id, 1, 1) == -102);
        await(3);
        puts("STOP TEST");
        require(lv_move(id, -200, 500));
        await(4);
        require(lv_stop(id));
        await(1);
        expect(lv_move(id, 1, 1) == -102);
        require(lv_servo(id, 0));
        int stale = std::exchange(id, 0);
        require(lv_close(stale));
        expect(lv_close(stale) == -102);
        puts("PASS Simulation");
        return 0;
    } catch (int code) {
        std::fprintf(stderr, "failure %d, cleanup %d\n", code, id ? lv_close(id) : 0);
        return 1;
    }
}
