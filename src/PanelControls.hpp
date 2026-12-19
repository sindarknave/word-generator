#pragma once
#include "plugin.hpp"

namespace instrument {

inline std::shared_ptr<Svg> art(const std::string& name) {
    return Svg::load(asset::plugin(pluginInstance, "res/" + name + ".svg"));
}

struct Jack : app::SvgPort {
    Jack() { setSvg(art("Jack")); }
};

struct TwoPosition : app::SvgSwitch {
    explicit TwoPosition(const std::string& name) {
        shadow->opacity = 0.f;
        addFrame(art(name + "0"));
        addFrame(art(name + "1"));
    }
};

struct Paddle : TwoPosition { Paddle() : TwoPosition("Paddle") {} };
struct Rocker : TwoPosition { Rocker() : TwoPosition("Rocker") {} };
struct Start : TwoPosition {
    Start() : TwoPosition("Start") { momentary = true; }
};

// Each pair of mutually exclusive keys represents a single binary parameter.
// Let Rack handle the toggle and its undo action only for the other key.
struct KeyPair : TwoPosition {
    using TwoPosition::TwoPosition;
    bool change = false;

    void onButton(const ButtonEvent& e) override {
        if (e.button == GLFW_MOUSE_BUTTON_LEFT && e.action == GLFW_PRESS) {
            auto* q = getParamQuantity();
            const bool right = e.pos.x >= box.size.x * 0.5f;
            change = q && (q->isMax() != right);
        }
        TwoPosition::onButton(e);
    }

    void onDragStart(const DragStartEvent& e) override {
        if (change)
            TwoPosition::onDragStart(e);
    }
};

struct Source : KeyPair { Source() : KeyPair("Source") {} };
struct Cycle : KeyPair { Cycle() : KeyPair("Cycle") {} };

struct WordLength : app::SvgSlider {
    float pointerX = 0.f;
    float lastLength = 0.f;
    bool sameColumn = false;
    bool direct = false;

    WordLength() {
        horizontal = true;
        snap = true;
        smooth = false;
        setBackgroundSvg(art("LengthRail"));
        setHandleSvg(art("Thumb"));
        const float inset = mm2px(4.f);
        const float y = box.size.y * 0.5f;
        setHandlePosCentered(Vec(inset, y), Vec(box.size.x - inset, y));
    }

    // Use the actual thumb travel so the pointer, switch and value line up.
    void selectLength() {
        if (auto* q = getParamQuantity()) {
            const float start = minHandlePos.x + handle->box.size.x * 0.5f;
            const float travel = maxHandlePos.x - minHandlePos.x;
            q->setScaledValue((pointerX - start) / travel);
        }
    }

    void onButton(const ButtonEvent& e) override {
        if (e.button == GLFW_MOUSE_BUTTON_LEFT && e.action == GLFW_PRESS) {
            direct = (e.mods & RACK_MOD_MASK) == 0;
            pointerX = e.pos.x;
        }
        SvgSlider::onButton(e);
    }

    void onDragStart(const DragStartEvent& e) override {
        // Capture the original value for Rack's undo history before jumping.
        SvgSlider::onDragStart(e);
        if (direct && e.button == GLFW_MOUSE_BUTTON_LEFT) {
            selectLength();
            if (auto* q = getParamQuantity()) {
                sameColumn = q->getValue() == lastLength;
                lastLength = q->getValue();
            }
        }
    }

    void onDragMove(const DragMoveEvent& e) override {
        if (!direct)
            return SvgSlider::onDragMove(e);
        if (e.button == GLFW_MOUSE_BUTTON_LEFT) {
            pointerX += e.mouseDelta.x / getAbsoluteZoom();
            selectLength();
        }
    }

    void onDoubleClick(const DoubleClickEvent& e) override {
        // Two quick clicks on different columns should not reset the length.
        if (!direct || sameColumn)
            SvgSlider::onDoubleClick(e);
    }
};

struct FaceKnob : app::SvgKnob {
    explicit FaceKnob(const std::string& name) {
        minAngle = -0.8f * M_PI;
        maxAngle = 0.8f * M_PI;
        setSvg(art(name));
    }
};

struct Dial : FaceKnob { Dial() : FaceKnob("Dial") {} };
struct Trim : FaceKnob { Trim() : FaceKnob("Trim") {} };
struct Amber : GrayModuleLightWidget {
    Amber() { addBaseColor(nvgRGB(255, 152, 40)); }
};

} // namespace instrument
