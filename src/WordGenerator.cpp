#include "WordGenerator.hpp"
#include "PanelControls.hpp"

using namespace rack;

WordGenerator::WordGenerator() {
    config(NUM_PARAMS, NUM_INPUTS, NUM_OUTPUTS, NUM_LIGHTS);

    auto clockRateParamQuantity = configParam(CLOCK_RATE_PARAM, log2f(0.1f), log2f(1000.f), log2f(10.f), "Clock Rate", " Hz");
    clockRateParamQuantity->displayBase = 2.f;

    configSwitch(CLOCK_MODE_PARAM, 0, 1, 0, "Clock Mode", {"Internal", "External"});

    auto wordLengthParamQuantity = configParam(WORD_LENGTH_PARAM, 1.f, 16.f, 16.f, "Word Length", " bits");
    wordLengthParamQuantity->snapEnabled = true;

    configSwitch(MODE_PARAM, 0, 1, 0, "Mode", {"16-bit", "32-bit"});
    configSwitch(RUN_MODE_PARAM, 0, 1, 0, "Run Mode", {"Auto", "Single"});
    configParam(PRN_PROB_PARAM, 0.f, 1.f, 0.f, "PRN Probability", "");
    configButton(SINGLE_CYCLE_BUTTON_PARAM, "Single Cycle Trigger");
    configSwitch(INVERT_A_PARAM, 0, 1, 0, "Invert Word A");
    configSwitch(INVERT_B_PARAM, 0, 1, 0, "Invert Word B");
    configParam(RATE_ATTEN_PARAM, -1.f, 1.f, 0.f, "Clock Rate Attenuverter");

    for (int i = 0; i < 16; i++) {
        configSwitch(BIT_A_PARAMS + i, 0, 1, 0, string::f("Word A Bit %d", i + 1));
        configSwitch(BIT_B_PARAMS + i, 0, 1, 0, string::f("Word B Bit %d", i + 1));
    }

    configInput(CLOCK_INPUT, "Clock");
    configInput(RESET_INPUT, "Reset");
    configInput(MANUAL_TRIGGER_INPUT, "Single Cycle Ext. Trigger");
    configInput(PRN_PROBABILITY_INPUT, "PRN Probability CV");
    configInput(INVERT_A_FLIP_TRIGGER_INPUT, "Flip Invert A Trigger");
    configInput(INVERT_B_FLIP_TRIGGER_INPUT, "Flip Invert B Trigger");
    configInput(WORD_LENGTH_CV_INPUT, "Word Length CV");
    configInput(MODE_FLIP_TRIGGER_INPUT, "Flip 16/32 Mode Trigger");
    configInput(RATE_CV_INPUT, "Clock Rate CV");

    configOutput(WORD_A_GATE_OUTPUT, "Word A Gate");
    configOutput(WORD_B_GATE_OUTPUT, "Word B Gate");
    configOutput(WORD_A_CV_OUTPUT, "Word A CV");
    configOutput(WORD_B_CV_OUTPUT, "Word B CV");
    configOutput(FIRST_BIT_OUTPUT, "First Bit");
    configOutput(LAST_BIT_OUTPUT, "Last Bit");
    configOutput(CLOCK_OUTPUT, "Clock");

    resetSequence();
}

void WordGenerator::clearPulses() {
    firstBitPulse.reset();
    lastBitPulse.reset();
    wordAGatePulse.reset();
    wordBGatePulse.reset();
}

void WordGenerator::resetSequence() {
    nextStep = 0;
    bitMask = 1;
    swapWords = false;
    singleCycleActive = false;
    clockPhase = 0.0;
    internalClockHigh = false;
    clearPulses();

    prnState = random::u32();
    if (prnState == 0) prnState = 0xabcdef12;
    latchWords(0.f);
}

void WordGenerator::onReset(const ResetEvent& e) {
    Module::onReset(e);
    resetSequence();
}

void WordGenerator::latchWords(float probability) {
    wordA = 0;
    wordB = 0;
    for (int i = 0; i < 16; ++i) {
        const uint16_t mask = 1u << i;
        bool a = params[BIT_A_PARAMS + i].getValue() > 0.5f;
        bool b = params[BIT_B_PARAMS + i].getValue() > 0.5f;
        if (probability > 0.f) {
            if (random::uniform() < probability) a = (prnState & mask) != 0;
            if (random::uniform() < probability) b = ((prnState >> 16) & mask) != 0;
        }
        if (a) wordA |= mask;
        if (b) wordB |= mask;
    }
}

bool WordGenerator::processClock(const ProcessArgs& args, bool external) {
    const float voltage = inputs[CLOCK_INPUT].getVoltage();
    // Track the jack even in internal mode so selecting a held high isn't an edge.
    const bool edge = clockTrigger.process(voltage, 0.1f, 1.f);
    if (external) {
        internalClockHigh = false;
        outputs[CLOCK_OUTPUT].setVoltage(voltage);
        return edge;
    }

    const float rate = params[CLOCK_RATE_PARAM].getValue()
        + inputs[RATE_CV_INPUT].getVoltage() / 5.f * params[RATE_ATTEN_PARAM].getValue();
    const float hz = std::exp2(clamp(rate, std::log2(0.1f), std::log2(1000.f)));
    clockPhase += double(hz) * args.sampleTime;
    const bool tick = clockPhase >= 1.0;
    if (tick) {
        clockPhase -= 1.0;
        internalClockHigh = true;
    } else if (clockPhase >= 0.5) {
        internalClockHigh = false;
    }
    outputs[CLOCK_OUTPUT].setVoltage(internalClockHigh ? 10.f : 0.f);
    return tick;
}

void WordGenerator::process(const ProcessArgs& args) {
    auto flip = [&](dsp::SchmittTrigger& trigger, InputIds input, ParamIds param) {
        if (trigger.process(inputs[input].getVoltage(), 0.1f, 1.f))
            params[param].setValue(1.f - params[param].getValue());
    };
    flip(modeFlipTrigger, MODE_FLIP_TRIGGER_INPUT, MODE_PARAM);
    flip(invertAFlipTrigger, INVERT_A_FLIP_TRIGGER_INPUT, INVERT_A_PARAM);
    flip(invertBFlipTrigger, INVERT_B_FLIP_TRIGGER_INPUT, INVERT_B_PARAM);

    if (resetTrigger.process(inputs[RESET_INPUT].getVoltage(), 0.1f, 1.f))
        resetSequence();

    const bool button = singleCycleButtonTrigger.process(params[SINGLE_CYCLE_BUTTON_PARAM].getValue());
    const bool trigger = manualExtTrigger.process(inputs[MANUAL_TRIGGER_INPUT].getVoltage(), 0.1f, 1.f);
    const bool start = button || trigger;
    if (start) {
        nextStep = 0;
        singleCycleActive = true;
    }

    const bool external = params[CLOCK_MODE_PARAM].getValue() >= 0.5f;
    const bool tick = processClock(args, external);
    const bool autoRun = params[RUN_MODE_PARAM].getValue() < 0.5f;
    // An external start plays bit 1 immediately, even if the clock rises too.
    // Internal starts stay quantized to the next internal clock edge.
    const bool play = (autoRun || singleCycleActive) && (tick || (external && start));
    const float lengthCV = inputs[WORD_LENGTH_CV_INPUT].getVoltage();
    const int length = int(clamp(std::round(params[WORD_LENGTH_PARAM].getValue())
        + std::round(lengthCV * 1.5f), 1.f, 16.f));

    if (play) {
        const bool chained = params[MODE_PARAM].getValue() >= 0.5f;
        const int steps = chained ? 2 * length : length;
        // When a live edit shortens the sequence past the cursor, wrap in Auto
        // or finish the current single cycle on its new final bit.
        const bool finishEarly = nextStep >= steps && !autoRun;
        if (nextStep >= steps) nextStep = finishEarly ? steps - 1 : 0;

        prnState = generatePRN(prnState);
        const float probability = params[PRN_PROB_PARAM].getValue()
            + inputs[PRN_PROBABILITY_INPUT].getVoltage() / 10.f;
        latchWords(clamp(probability, 0.f, 1.f));

        // Keep the sounding bit separate from the cursor for the next edge.
        bitMask = 1u << (nextStep % length);
        swapWords = nextStep >= length;

        // A retrigger or an audio-rate clock can arrive before 1 ms elapses.
        // Never carry a pulse from the previous bit into a rest.
        clearPulses();
        if (nextStep == 0 && !finishEarly) firstBitPulse.trigger();
        ++nextStep;
        if (nextStep == steps) {
            lastBitPulse.trigger();
            nextStep = 0;
            singleCycleActive = false;
        }
    }

    // Inversion is live. Both outputs read the same latched bit and word.
    const uint16_t displayA = params[INVERT_A_PARAM].getValue() > 0.5f ? ~wordA : wordA;
    const uint16_t displayB = params[INVERT_B_PARAM].getValue() > 0.5f ? ~wordB : wordB;
    const bool a = ((swapWords ? displayB : displayA) & bitMask) != 0;
    const bool b = ((swapWords ? displayA : displayB) & bitMask) != 0;
    if (play && a) wordAGatePulse.trigger();
    if (play && b) wordBGatePulse.trigger();
    outputs[WORD_A_CV_OUTPUT].setVoltage(a ? 10.f : 0.f);
    outputs[WORD_B_CV_OUTPUT].setVoltage(b ? 10.f : 0.f);
    outputs[WORD_A_GATE_OUTPUT].setVoltage(wordAGatePulse.process(args.sampleTime) ? 10.f : 0.f);
    outputs[WORD_B_GATE_OUTPUT].setVoltage(wordBGatePulse.process(args.sampleTime) ? 10.f : 0.f);
    outputs[FIRST_BIT_OUTPUT].setVoltage(firstBitPulse.process(args.sampleTime) ? 10.f : 0.f);
    outputs[LAST_BIT_OUTPUT].setVoltage(lastBitPulse.process(args.sampleTime) ? 10.f : 0.f);

    for (int i = 0; i < 16; ++i) {
        lights[BIT_A_LIGHTS + i].setBrightness(i >= length ? 0.1f : float((displayA >> i) & 1));
        lights[BIT_B_LIGHTS + i].setBrightness(i >= length ? 0.1f : float((displayB >> i) & 1));
    }
}

uint32_t WordGenerator::generatePRN(uint32_t state) {
    uint32_t bit = ((state >> 0) ^ (state >> 1) ^ (state >> 21) ^ (state >> 31)) & 1;
    return (state >> 1) | (bit << 31);
}

struct WordGeneratorWidget : ModuleWidget {
    using WG = WordGenerator;

    WordGeneratorWidget(WG* module) {
        setModule(module);
        setPanel(createPanel(asset::plugin(pluginInstance, "res/WordGenerator.svg")));
        for (float x : {RACK_GRID_WIDTH, box.size.x - 2 * RACK_GRID_WIDTH}) {
            for (float y : {0.f, RACK_GRID_HEIGHT - RACK_GRID_WIDTH})
                addChild(createWidget<ScrewSilver>(Vec(x, y)));
        }

        // All control centers are in millimeters from the top left of the panel.
        auto pos = [](float x, float y) { return mm2px(Vec(x, y)); };
        addParam(createParamCentered<instrument::Source>(pos(101.35f, 13.16f), module, WG::CLOCK_MODE_PARAM));
        addParam(createParamCentered<instrument::Cycle>(pos(128.65f, 13.16f), module, WG::RUN_MODE_PARAM));
        addParam(createParamCentered<instrument::Dial>(pos(16.76f, 34.05f), module, WG::CLOCK_RATE_PARAM));
        addParam(createParamCentered<instrument::WordLength>(pos(101.6f, 31.98f), module, WG::WORD_LENGTH_PARAM));
        addParam(createParamCentered<instrument::Start>(pos(186.43f, 34.06f), module, WG::SINGLE_CYCLE_BUTTON_PARAM));

        addParam(createParamCentered<instrument::Rocker>(pos(16.76f, 55.31f), module, WG::INVERT_A_PARAM));
        addParam(createParamCentered<instrument::Rocker>(pos(16.76f, 73.68f), module, WG::INVERT_B_PARAM));
        addParam(createParamCentered<instrument::Paddle>(pos(186.43f, 64.48f), module, WG::MODE_PARAM));

        // The 16 columns coincide with the slider stops. Lamps sit outside the rows.
        using Lamp = SmallLight<instrument::Amber>;
        for (int i = 0; i < 16; ++i) {
            const float x = 35.6 + 8.8 * i;
            addParam(createParamCentered<instrument::Paddle>(pos(x, 55.31f), module, WG::BIT_A_PARAMS + i));
            addChild(createLightCentered<Lamp>(pos(x, 48.39f), module, WG::BIT_A_LIGHTS + i));
            addParam(createParamCentered<instrument::Paddle>(pos(x, 73.68f), module, WG::BIT_B_PARAMS + i));
            addChild(createLightCentered<Lamp>(pos(x, 80.67f), module, WG::BIT_B_LIGHTS + i));
        }

        auto input = [&](float x, int id) {
            addInput(createInputCentered<instrument::Jack>(pos(x, 96.71f), module, id));
        };
        addParam(createParamCentered<instrument::Trim>(pos(14.66f, 96.79f), module, WG::RATE_ATTEN_PARAM));
        input(32.04f, WG::RATE_CV_INPUT);
        input(49.42f, WG::WORD_LENGTH_CV_INPUT);
        addParam(createParamCentered<instrument::Trim>(pos(66.8f, 96.79f), module, WG::PRN_PROB_PARAM));
        input(84.18f, WG::PRN_PROBABILITY_INPUT);
        input(101.56f, WG::MODE_FLIP_TRIGGER_INPUT);
        input(118.94f, WG::INVERT_A_FLIP_TRIGGER_INPUT);
        input(136.32f, WG::INVERT_B_FLIP_TRIGGER_INPUT);
        input(153.7f, WG::CLOCK_INPUT);
        input(171.08f, WG::RESET_INPUT);
        input(188.46f, WG::MANUAL_TRIGGER_INPUT);

        auto output = [&](float x, int id) {
            addOutput(createOutputCentered<instrument::Jack>(pos(x, 113.35f), module, id));
        };
        output(16.91f, WG::CLOCK_OUTPUT);
        output(42.98f, WG::FIRST_BIT_OUTPUT);
        output(69.18f, WG::LAST_BIT_OUTPUT);
        output(96.82f, WG::WORD_A_CV_OUTPUT);
        output(123.23f, WG::WORD_A_GATE_OUTPUT);
        output(155.42f, WG::WORD_B_CV_OUTPUT);
        output(181.82f, WG::WORD_B_GATE_OUTPUT);
    }
};

Model* modelWordGenerator = createModel<WordGenerator, WordGeneratorWidget>("WordGenerator");
