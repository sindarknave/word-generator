#include "WordGenerator.hpp"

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
    WordGeneratorWidget(WordGenerator* module) {
        setModule(module);
        setPanel(createPanel(asset::plugin(pluginInstance, "res/WordGenerator.svg")));
        
        addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, 0)));
        addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));
        addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));
        addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));
        
        // TOP SECTION - REGROUPED
        // Area 1: Clock Control (Rate Knob, Mode Switch, Rate Attenuverter, Rate CV)
        addParam(createParamCentered<RoundLargeBlackKnob>(mm2px(Vec(20, 20)), module, WordGenerator::CLOCK_RATE_PARAM));
        addParam(createParamCentered<Trimpot>(mm2px(Vec(35, 20)), module, WordGenerator::RATE_ATTEN_PARAM)); // Use a smaller knob (trimpot)
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(50, 20)), module, WordGenerator::RATE_CV_INPUT));      // Moved to y=20
        addParam(createParamCentered<CKSS>(mm2px(Vec(65, 20)), module, WordGenerator::CLOCK_MODE_PARAM));

        // Area 2: Sequence Control (Single Cycle Button + Trig In, Run Mode Switch)
        addParam(createParamCentered<BefacoPush>(mm2px(Vec(20, 40)), module, WordGenerator::SINGLE_CYCLE_BUTTON_PARAM));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(35, 40)), module, WordGenerator::MANUAL_TRIGGER_INPUT));
        addParam(createParamCentered<CKSS>(mm2px(Vec(50, 40)), module, WordGenerator::RUN_MODE_PARAM));

        // Area 3: Word Param Control (Word Length Knob + CV, Mode Switch + Trig In)
        auto wordLengthKnob = createParamCentered<RoundBlackKnob>(mm2px(Vec(105, 20)), module, WordGenerator::WORD_LENGTH_PARAM);
        wordLengthKnob->snap = true;
        addParam(wordLengthKnob);
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(120, 20)), module, WordGenerator::WORD_LENGTH_CV_INPUT));
        addParam(createParamCentered<CKSS>(mm2px(Vec(105, 40)), module, WordGenerator::MODE_PARAM)); // 16/32 bit mode
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(120, 40)), module, WordGenerator::MODE_FLIP_TRIGGER_INPUT));

        // Area 4: PRN Control (PRN Prob Knob + CV)
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(20, 60)), module, WordGenerator::PRN_PROB_PARAM));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(35, 60)), module, WordGenerator::PRN_PROBABILITY_INPUT));
        
        // Area 5 & 6: General Inputs & Outputs (CLK IN, RESET, CLK OUT, FIRST, LAST) - Reverted to previous layout
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(65, 60)), module, WordGenerator::CLOCK_INPUT));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(85, 60)), module, WordGenerator::RESET_INPUT));
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(105, 60)), module, WordGenerator::CLOCK_OUTPUT));
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(125, 60)), module, WordGenerator::FIRST_BIT_OUTPUT));
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(145, 60)), module, WordGenerator::LAST_BIT_OUTPUT));
        
        // Area 7: Main Outputs (Word A CV/Gate, Word B CV/Gate) - Right Column
        // Word A Outputs
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(160, 30)), module, WordGenerator::WORD_A_CV_OUTPUT));
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(175, 30)), module, WordGenerator::WORD_A_GATE_OUTPUT));
        // Word B Outputs
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(160, 50)), module, WordGenerator::WORD_B_CV_OUTPUT));
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(175, 50)), module, WordGenerator::WORD_B_GATE_OUTPUT));

        // BOTTOM SECTION: WORD A (Controls and Bits)
        // Invert A Switch & Flip Trigger Jack
        addParam(createParamCentered<CKSS>(mm2px(Vec(15, 93)), module, WordGenerator::INVERT_A_PARAM));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(40, 93)), module, WordGenerator::INVERT_A_FLIP_TRIGGER_INPUT));
        
        float bitSwitchStartX_A = 60.f;
        float bitSwitchY_A = 96.f;     // Adjusted Y 
        float bitLightY_A = 98.5f;     // Adjusted Y for lights (2.5mm below switch center, moved up by 2)
        float bitSwitchSpacingX = 8.f;
        for (int i = 0; i < 16; i++) {
            addParam(createParamCentered<CKSS>(mm2px(Vec(bitSwitchStartX_A + i * bitSwitchSpacingX, bitSwitchY_A)), module, WordGenerator::BIT_A_PARAMS + i));
            addChild(createLightCentered<SmallLight<GreenLight>>(mm2px(Vec(bitSwitchStartX_A + i * bitSwitchSpacingX, bitLightY_A)), module, WordGenerator::BIT_A_LIGHTS + i));
        }
        
        // BOTTOM SECTION: WORD B (Controls and Bits)
        // Invert B Switch & Flip Trigger Jack
        addParam(createParamCentered<CKSS>(mm2px(Vec(15, 115)), module, WordGenerator::INVERT_B_PARAM)); // Adjusted Y
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(40, 115)), module, WordGenerator::INVERT_B_FLIP_TRIGGER_INPUT)); // Adjusted Y

        float bitSwitchStartX_B = 60.f;
        float bitSwitchY_B = 118.f;     // Adjusted Y 
        float bitLightY_B = 120.5f;     // Adjusted Y for lights (2.5mm below switch center)
        for (int i = 0; i < 16; i++) {
            addParam(createParamCentered<CKSS>(mm2px(Vec(bitSwitchStartX_B + i * bitSwitchSpacingX, bitSwitchY_B)), module, WordGenerator::BIT_B_PARAMS + i));
            addChild(createLightCentered<SmallLight<GreenLight>>(mm2px(Vec(bitSwitchStartX_B + i * bitSwitchSpacingX, bitLightY_B)), module, WordGenerator::BIT_B_LIGHTS + i));
        }
    }
};

Model* modelWordGenerator = createModel<WordGenerator, WordGeneratorWidget>("WordGenerator"); 