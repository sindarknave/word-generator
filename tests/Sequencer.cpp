#include "../src/WordGenerator.hpp"
#include <cstdio>
#include <stdexcept>

using WG = WordGenerator;

#define CHECK(condition) do { \
    if (!(condition)) throw std::runtime_error(string::f("line %d: %s", __LINE__, #condition)); \
} while (false)

// Drive the real Rack module sample by sample. A channel count of 1 simulates
// a patched cable (setChannels() cannot connect an unpatched port).
struct Patch : WG {
    ProcessArgs args;

    explicit Patch(int length, float rate = 48000.f) : args{rate, 1.f / rate, 0} {
        params[CLOCK_MODE_PARAM].setValue(1.f);
        params[WORD_LENGTH_PARAM].setValue(length);
    }

    void input(int id, float volts) {
        inputs[id].channels = 1;
        inputs[id].setVoltage(volts);
    }

    float out(int id) {
        return outputs[id].getVoltage();
    }

    void processSamples(int count = 1) {
        for (int i = 0; i < count; ++i) {
            process(args);
            ++args.frame;
        }
    }

    // Leave enough space for the previous 1 ms pulses to end.
    void tick(float low = 0.f) {
        input(CLOCK_INPUT, low);
        processSamples(100);
        input(CLOCK_INPUT, 10.f);
        processSamples();
    }

    void expectStep(bool a, bool b, bool first, bool last) {
        CHECK(out(WORD_A_GATE_OUTPUT) == (a ? 10.f : 0.f));
        CHECK(out(WORD_B_GATE_OUTPUT) == (b ? 10.f : 0.f));
        CHECK(out(WORD_A_CV_OUTPUT) == (a ? 10.f : 0.f));
        CHECK(out(WORD_B_CV_OUTPUT) == (b ? 10.f : 0.f));
        CHECK(out(FIRST_BIT_OUTPUT) == (first ? 10.f : 0.f));
        CHECK(out(LAST_BIT_OUTPUT) == (last ? 10.f : 0.f));
        processSamples(24); // Halfway through a 1 ms pulse at 48 kHz.
        CHECK(out(WORD_A_GATE_OUTPUT) == (a ? 10.f : 0.f));
        CHECK(out(WORD_B_GATE_OUTPUT) == (b ? 10.f : 0.f));
        processSamples(36);
        CHECK(out(WORD_A_GATE_OUTPUT) == 0.f && out(WORD_B_GATE_OUTPUT) == 0.f);
        CHECK(out(FIRST_BIT_OUTPUT) == 0.f && out(LAST_BIT_OUTPUT) == 0.f);
        CHECK(out(WORD_A_CV_OUTPUT) == (a ? 10.f : 0.f));
        CHECK(out(WORD_B_CV_OUTPUT) == (b ? 10.f : 0.f));
    }
};

static void bitOrder() {
    for (int length = 1; length <= 16; ++length) {
        for (int mode : {0, 1}) {
            Patch p(length);
            p.params[WG::MODE_PARAM].setValue(mode);
            p.params[WG::INVERT_B_PARAM].setValue(1);
            for (int i = 0; i < 16; ++i) {
                p.params[WG::BIT_A_PARAMS + i].setValue(i % 3 == 0);
                p.params[WG::BIT_B_PARAMS + i].setValue(i % 2 == 0);
            }
            const int count = length * (mode + 1);
            for (int i = 0; i < 2 * count; ++i) {
                p.tick();
                const int bit = i % length;
                bool a = bit % 3 == 0, b = bit % 2 != 0;
                if (i % count >= length) std::swap(a, b);
                p.expectStep(a, b, i % count == 0, i % count == count - 1);
            }
        }
    }
}

static void lengthCV() {
    for (int mode : {0, 1}) {
        struct Case { int knob; float volts; int length; };
        for (Case c : {Case{4, 2.f, 7}, Case{7, -2.f, 4}, Case{4, 10.f, 16}, Case{4, -10.f, 1}}) {
            Patch p(c.knob);
            p.params[WG::MODE_PARAM].setValue(mode);
            p.input(WG::WORD_LENGTH_CV_INPUT, c.volts);
            const int count = c.length * (mode + 1);
            for (int n = 0; n < 2 * count; ++n) {
                p.tick();
                CHECK(p.out(WG::FIRST_BIT_OUTPUT) == (n % count == 0 ? 10.f : 0.f));
                CHECK(p.out(WG::LAST_BIT_OUTPUT) == (n % count == count - 1 ? 10.f : 0.f));
            }
        }
    }
}

static void singleCycle() {
    for (int length : {1, 3}) {
        for (bool simultaneousClock : {false, true}) {
            Patch p(length);
            p.params[WG::RUN_MODE_PARAM].setValue(1);
            p.params[WG::BIT_A_PARAMS].setValue(1);
            p.params[WG::BIT_B_PARAMS + length - 1].setValue(1);
            p.processSamples();
            p.input(WG::MANUAL_TRIGGER_INPUT, 10.f);
            if (simultaneousClock) p.input(WG::CLOCK_INPUT, 10.f);
            p.processSamples();
            p.expectStep(true, length == 1, true, length == 1);
            for (int i = 1; i < length; ++i) {
                p.tick();
                p.expectStep(false, i == length - 1, false, i == length - 1);
            }
            // A held start signal must not restart a completed cycle.
            p.tick();
            CHECK(p.out(WG::FIRST_BIT_OUTPUT) == 0.f && p.out(WG::LAST_BIT_OUTPUT) == 0.f);
            CHECK(p.out(WG::WORD_B_CV_OUTPUT) == 10.f);
            p.params[WG::SINGLE_CYCLE_BUTTON_PARAM].setValue(1);
            p.processSamples();
            p.expectStep(true, length == 1, true, length == 1);
        }
    }
}

static void autoRestart() {
    Patch p(2);
    p.processSamples();
    p.params[WG::SINGLE_CYCLE_BUTTON_PARAM].setValue(1);
    p.processSamples();
    p.expectStep(false, false, true, false);
    p.tick();
    p.expectStep(false, false, false, true);
    p.tick();
    p.expectStep(false, false, true, false);
}

static void reset() {
    Patch p(2);
    p.params[WG::BIT_A_PARAMS].setValue(1);
    p.tick();
    CHECK(p.out(WG::WORD_A_GATE_OUTPUT) == 10.f);
    p.input(WG::RESET_INPUT, 10.f);
    p.processSamples();
    CHECK(p.out(WG::FIRST_BIT_OUTPUT) == 0.f && p.out(WG::WORD_A_GATE_OUTPUT) == 0.f);
    p.tick();
    p.expectStep(true, false, true, false);
}

static void externalClock() {
    Patch p(2);
    for (int i = 0; i < 4; ++i) {
        p.tick(0.05f);
        CHECK(p.out(WG::CLOCK_OUTPUT) == 10.f);
        p.expectStep(false, false, i % 2 == 0, i % 2 == 1);
    }
}

static void slowClock() {
    for (float sr : {44100.f, 48000.f, 96000.f, 192000.f}) {
        Patch p(2, sr);
        p.params[WG::CLOCK_MODE_PARAM].setValue(0);
        p.params[WG::CLOCK_RATE_PARAM].setValue(std::log2(0.1f));
        int period = int(sr * 10);
        while (p.args.frame <= period && !p.out(WG::FIRST_BIT_OUTPUT)) p.processSamples();
        CHECK(p.out(WG::FIRST_BIT_OUTPUT) == 10.f);
        CHECK(std::abs(p.args.frame - period) <= 1);
    }
}

static void liveChanges() {
    Patch p(3);
    p.params[WG::BIT_A_PARAMS + 1].setValue(1);
    p.params[WG::BIT_B_PARAMS].setValue(1);
    p.tick();
    p.tick();
    p.expectStep(true, false, false, false);
    p.input(WG::MODE_FLIP_TRIGGER_INPUT, 10.f);
    p.input(WG::WORD_LENGTH_CV_INPUT, -1.f); // 3 -> 1, two steps in 32-bit mode
    p.processSamples();
    CHECK(p.out(WG::WORD_A_CV_OUTPUT) == 10.f); // Hold bit 2 until the edge.
    p.tick();
    p.expectStep(false, true, true, false);
    p.tick();
    p.expectStep(true, false, false, true);
    p.input(WG::INVERT_B_FLIP_TRIGGER_INPUT, 10.f);
    p.processSamples();
    CHECK(p.out(WG::WORD_A_CV_OUTPUT) == 0.f); // Live inversion of swapped B.
    CHECK(p.out(WG::WORD_A_GATE_OUTPUT) == 0.f);
}

static void singleLengthCV() {
    Patch p(2);
    p.params[WG::RUN_MODE_PARAM].setValue(1);
    p.input(WG::WORD_LENGTH_CV_INPUT, 2.f); // Extend to five steps.
    p.processSamples();
    p.input(WG::MANUAL_TRIGGER_INPUT, 10.f);
    p.processSamples();
    p.expectStep(false, false, true, false);
    for (int i = 1; i < 5; ++i) {
        p.tick();
        p.expectStep(false, false, false, i == 4);
    }
    p.tick();
    p.expectStep(false, false, false, false);

    p.params[WG::SINGLE_CYCLE_BUTTON_PARAM].setValue(1);
    p.processSamples();
    p.tick();
    p.input(WG::WORD_LENGTH_CV_INPUT, -10.f); // Shorten to one bit mid-cycle.
    p.tick();
    p.expectStep(false, false, false, true);
    p.tick();
    p.expectStep(false, false, false, false);
}

static void internalSingle() {
    Patch p(2);
    p.params[WG::CLOCK_MODE_PARAM].setValue(0);
    p.params[WG::RUN_MODE_PARAM].setValue(1);
    p.params[WG::CLOCK_RATE_PARAM].setValue(std::log2(125.f));
    p.params[WG::RATE_ATTEN_PARAM].setValue(1);
    p.input(WG::RATE_CV_INPUT, 5.f); // 250 Hz, 192 samples per tick
    p.params[WG::BIT_A_PARAMS].setValue(1);
    p.processSamples();
    p.input(WG::MANUAL_TRIGGER_INPUT, 10.f);
    for (int n = 1; n <= 3; ++n) {
        while (p.out(WG::CLOCK_OUTPUT) == 0.f) {
            CHECK(p.args.frame < n * 192 + 1);
            CHECK(p.out(WG::FIRST_BIT_OUTPUT) == 0.f);
            p.processSamples();
        }
        CHECK(std::abs(p.args.frame - n * 192) <= 1);
        p.expectStep(n == 1, false, n == 1, n == 2);
        p.processSamples(60); // Low half of the clock.
        CHECK(p.out(WG::CLOCK_OUTPUT) == 0.f);
    }
}

static void audioRate() {
    for (float sr : {44100.f, 48000.f, 96000.f}) {
        Patch p(2, sr);
        p.params[WG::CLOCK_MODE_PARAM].setValue(0);
        p.params[WG::CLOCK_RATE_PARAM].setValue(std::log2(1000.f));
        p.params[WG::BIT_A_PARAMS].setValue(1);
        int edges = 0;
        bool high = false;
        for (int i = 0; i < int(sr) + 2; ++i) {
            p.processSamples();
            const bool clock = p.out(WG::CLOCK_OUTPUT) > 0.f;
            if (clock && !high) ++edges;
            high = clock;
            const float expected = edges % 2 ? 10.f : 0.f;
            CHECK(p.out(WG::WORD_A_CV_OUTPUT) == expected);
            CHECK(p.out(WG::WORD_A_GATE_OUTPUT) == expected);
        }
        CHECK(edges == 1000);
    }
}

static void switchClockSource() {
    Patch p(2);
    p.processSamples();
    p.params[WG::CLOCK_MODE_PARAM].setValue(0);
    p.input(WG::CLOCK_INPUT, 5.f);
    p.processSamples();
    p.params[WG::CLOCK_MODE_PARAM].setValue(1);
    p.processSamples();
    CHECK(p.out(WG::CLOCK_OUTPUT) == 5.f);
    CHECK(p.out(WG::FIRST_BIT_OUTPUT) == 0.f);
    p.tick();
    p.expectStep(false, false, true, false);
}

static void prn() {
    Patch p(16);
    p.params[WG::MODE_PARAM].setValue(1);
    p.params[WG::PRN_PROB_PARAM].setValue(0.5f);
    for (float cv : {-10.f, 0.f, 10.f}) {
        p.input(WG::PRN_PROBABILITY_INPUT, cv);
        bool anySet = false;
        for (int i = 0; i < 32; ++i) {
            p.tick();
            bool a = p.lights[WG::BIT_A_LIGHTS + i % 16].getBrightness() == 1.f;
            bool b = p.lights[WG::BIT_B_LIGHTS + i % 16].getBrightness() == 1.f;
            anySet |= a || b;
            if (i >= 16) std::swap(a, b);
            p.expectStep(a, b, i == 0, i == 31);
        }
        CHECK(anySet == (cv >= 0.f));
    }
}

int main() {
    rack::random::init();
    rack::random::local().seed(12345, 67890);
    int failed = 0;
    auto run = [&](const char* name, void (*test)()) {
        try {
            test();
            std::printf("PASS %s\n", name);
        } catch (const std::exception& error) {
            std::fprintf(stderr, "FAIL %s: %s\n", name, error.what());
            ++failed;
        }
    };
    run("bit order, inversion and CV hold", bitOrder);
    run("word length CV and wrap", lengthCV);
    run("single cycle and simultaneous clock", singleCycle);
    run("auto restart", autoRestart);
    run("reset during gate", reset);
    run("external clock with DC offset", externalClock);
    run("0.1 Hz clock precision", slowClock);
    run("live changes in length, mode and inversion", liveChanges);
    run("modulated single cycle", singleLengthCV);
    run("internal start and rate CV", internalSingle);
    run("1 kHz alternating pattern", audioRate);
    run("switching to a held external clock", switchClockSource);
    run("random bits on gates, CV and lights", prn);
    return failed ? 1 : 0;
}
