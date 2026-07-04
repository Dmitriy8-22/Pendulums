#include <SFML/Graphics.hpp>
#include <SFML/Window.hpp>
#include <SFML/System.hpp>
#include <cmath>
#include <vector>
#include <memory>
#include <string>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <iostream>

#ifdef _WIN32
#include <windows.h>
#endif

const sf::Color BACKGROUND_COLOR(64, 64, 64);
const sf::Color BEAM_COLOR(254, 159, 77);
const sf::Color THREAD_COLOR(25, 178, 183);
const sf::Color BOB_COLOR(254, 159, 77);
const sf::Color BUTTON_COLOR(254, 159, 77);
const sf::Color PANEL_BORDER_COLOR(25, 178, 183);
const sf::Color INPUT_COLOR(200, 200, 200);
const sf::Color INPUT_ACTIVE_COLOR(255, 255, 255);
const sf::Color INPUT_ERROR_COLOR(255, 200, 200);
const sf::Color DRIVER_ENABLED_COLOR(100, 255, 100);
const sf::Color APPLY_HIGHLIGHT_COLOR(255, 200, 100);

class Pendulum {
private:
    sf::CircleShape bob;
    sf::RectangleShape thread;
    float naturalFrequency;
    float phase;
    float currentAmplitude;
    float targetAmplitude;
    float driverInfluence;
    float topY;
    float bottomY;
    float beamY;
    float beamHeight;
    float xPosition;
    float centerY;
    float maxScreenAmplitude;
    static float globalSpeedMultiplier;
    static float beta;
    static float fm;
    static constexpr float VISUAL_FORCE_MULTIPLIER = 400.0f;
    static constexpr float G = 9.81f;

public:
    static constexpr float TWO_PI = 6.283185307179586f;
    static constexpr float PI = 3.141592653589793f;

    static void setGlobalSpeedMultiplier(float mult) {
        globalSpeedMultiplier = mult;
    }
    static float getGlobalSpeedMultiplier() {
        return globalSpeedMultiplier;
    }
    static void setBeta(float b) { beta = b; }
    static float getBeta() { return beta; }
    static void setFm(float f) { fm = f; }
    static float getFm() { return fm; }
    static float getVisualFm() { return fm * VISUAL_FORCE_MULTIPLIER; }

    Pendulum(float freq, float xPos, float beamYPos, float beamH, float topBound, float bottomBound)
        : naturalFrequency(freq)
        , phase(0.0f)
        , currentAmplitude(0.0f)
        , targetAmplitude(0.0f)
        , driverInfluence(0.0f)
        , topY(topBound)
        , bottomY(bottomBound)
        , beamY(beamYPos)
        , beamHeight(beamH)
        , xPosition(xPos)
        , centerY((topBound + bottomBound) / 2.0f)
        , maxScreenAmplitude((bottomBound - topBound) / 2.0f - 15.0f) {

        bob.setRadius(12.0f);
        bob.setFillColor(BOB_COLOR);
        bob.setOutlineColor(sf::Color::Black);
        bob.setOutlineThickness(1.0f);
        bob.setOrigin(sf::Vector2f(12.0f, 12.0f));

        thread.setSize(sf::Vector2f(4.0f, 1.0f));
        thread.setFillColor(THREAD_COLOR);
        thread.setOrigin(sf::Vector2f(2.0f, 0.0f));

        float defaultAmplitude = maxScreenAmplitude * 0.7f;
        currentAmplitude = defaultAmplitude;
        targetAmplitude = defaultAmplitude;
    }

    float computeTheoreticalAmplitude(float driverOmega) {
        float omega0 = TWO_PI * naturalFrequency;
        float omega = driverOmega;

        float omega0_sq = omega0 * omega0;
        float omega_sq = omega * omega;
        float damping_term = 2.0f * beta * omega;

        float denominator = std::sqrt(
            (omega0_sq - omega_sq) * (omega0_sq - omega_sq) +
            damping_term * damping_term
        );

        float visualFm = getVisualFm();

        if (denominator > 0.0001f) {
            return visualFm / denominator;
        }

        if (std::abs(omega - omega0) < 0.001f) {
            if (beta > 0.0001f) {
                return visualFm / (2.0f * beta * omega0);
            }
            return maxScreenAmplitude;
        }
        return maxScreenAmplitude / 30.0f;
    }

    float getCouplingStrength() const {
        float omega0 = TWO_PI * naturalFrequency;
        float L = G / (omega0 * omega0);
        float maxAngle = 20.0f * PI / 180.0f;
        float A_metres = L * std::sin(maxAngle);
        float K = fm / (2.0f * omega0 * A_metres);
        return K;
    }

    void updateTargetAmplitude(float driverOmega, bool driverEnabled) {
        if (driverEnabled) {
            float theoretical = computeTheoreticalAmplitude(driverOmega);

            float omega0 = TWO_PI * naturalFrequency;
            float resonanceAmp;
            if (beta > 0.0001f) {
                resonanceAmp = getVisualFm() / (2.0f * beta * omega0);
            } else {
                resonanceAmp = maxScreenAmplitude;
            }

            float scaleFactor;
            if (resonanceAmp > 0.001f) {
                scaleFactor = (maxScreenAmplitude * 0.85f) / resonanceAmp;
            } else {
                scaleFactor = 30.0f;
            }

            float scaledAmplitude = theoretical * scaleFactor;

            if (scaledAmplitude < maxScreenAmplitude * 0.2f) {
                scaledAmplitude = maxScreenAmplitude * 0.2f;
            }

            if (scaledAmplitude > maxScreenAmplitude) {
                scaledAmplitude = maxScreenAmplitude * 0.95f;
            }

            targetAmplitude = scaledAmplitude;
        } else {
            targetAmplitude = maxScreenAmplitude * 0.7f;
        }
    }

    void update(float deltaTime, bool isRunning, bool driverEnabled,
                float driverFrequency, float driverPhase) {

        if (!isRunning) {
            float bobY = calculateBobY();
            updateVisuals(bobY);
            return;
        }

        float phaseDt = deltaTime * globalSpeedMultiplier;
        float smoothDt = deltaTime;

        float omega0 = TWO_PI * naturalFrequency;
        float omega_d = TWO_PI * driverFrequency;

        float influenceTarget = driverEnabled ? 1.0f : 0.0f;
        float influenceTau = 1.0f;
        float influenceAlpha = 1.0f - std::exp(-smoothDt / influenceTau);
        influenceAlpha = std::min(influenceAlpha, 0.2f);
        driverInfluence += (influenceTarget - driverInfluence) * influenceAlpha;

        float amplitudeTau = 0.8f;
        float alpha = 1.0f - std::exp(-smoothDt / amplitudeTau);
        alpha = std::min(alpha, 0.15f);
        currentAmplitude += (targetAmplitude - currentAmplitude) * alpha;

        if (driverInfluence > 0.001f) {
            float phaseDiff = phase - driverPhase;

            while (phaseDiff > PI) phaseDiff -= TWO_PI;
            while (phaseDiff < -PI) phaseDiff += TWO_PI;

            float detuning = omega0 - omega_d;
            float K = getCouplingStrength();

            float dPhase;

            if (std::abs(detuning) < K) {
                float driverPhaseVelocity = omega_d - K * std::sin(phaseDiff);
                dPhase = omega0 * (1.0f - driverInfluence) + driverPhaseVelocity * driverInfluence;
            } else {
                float weakInfluence = K * 0.1f * std::sin(phaseDiff);
                dPhase = omega0 - weakInfluence * driverInfluence;
            }

            phase += dPhase * phaseDt;

        } else {
            phase += omega0 * phaseDt;
        }

        while (phase >= TWO_PI) phase -= TWO_PI;
        while (phase < 0.0f) phase += TWO_PI;

        float bobY = calculateBobY();
        updateVisuals(bobY);
    }

private:
    float calculateBobY() {
        float displacement = -std::cos(phase) * currentAmplitude;
        float bobY = centerY + displacement;

        float margin = 10.0f;
        if (bobY < topY + margin) {
            float t = (bobY - (topY + margin)) / margin;
            bobY = topY + margin + margin * std::tanh(t);
        }
        if (bobY > bottomY - margin) {
            float t = (bobY - (bottomY - margin)) / margin;
            bobY = bottomY - margin + margin * std::tanh(t);
        }

        bobY = std::max(topY + 5.0f, std::min(bottomY - 5.0f, bobY));

        return bobY;
    }

    void updateVisuals(float bobY) {
        float currentLength = std::abs(bobY - beamY);
        thread.setSize(sf::Vector2f(4.0f, currentLength));
        thread.setPosition(sf::Vector2f(xPosition, std::min(beamY, bobY)));
        bob.setPosition(sf::Vector2f(xPosition, bobY));

        if (bobY > beamY && bobY < beamY + beamHeight) {
            bob.setFillColor(sf::Color(BOB_COLOR.r, BOB_COLOR.g, BOB_COLOR.b, 30));
            thread.setFillColor(sf::Color(THREAD_COLOR.r, THREAD_COLOR.g, THREAD_COLOR.b, 30));
        } else {
            bob.setFillColor(BOB_COLOR);
            thread.setFillColor(THREAD_COLOR);
        }
    }

public:
    void draw(sf::RenderWindow& window) const {
        window.draw(thread);
        window.draw(bob);
    }

    void start() {
        phase = 0.0f;
        driverInfluence = 0.0f;
        float defaultAmplitude = maxScreenAmplitude * 0.7f;
        currentAmplitude = defaultAmplitude;
        targetAmplitude = defaultAmplitude;
    }

    float getNaturalFrequency() const { return naturalFrequency; }
    float getPhase() const { return phase; }
};

float Pendulum::globalSpeedMultiplier = 1.0f;
float Pendulum::beta = 0.5f;
float Pendulum::fm = 0.2f;

class Button {
private:
    sf::RectangleShape shape;
    sf::Text text;
    bool isPressed;
    sf::Color normalColor;
    sf::Color pressedColor;
    sf::Color activeColor;
    bool isToggled;

public:
    Button(sf::Font& font, const std::wstring& buttonText, sf::Vector2f position,
           sf::Vector2f size, sf::Color color)
        : text(font, buttonText, 18)
        , isPressed(false)
        , normalColor(color)
        , pressedColor(sf::Color(
            std::min(255, (int)color.r + 50),
            std::min(255, (int)color.g + 50),
            std::min(255, (int)color.b + 50)))
        , activeColor(color)
        , isToggled(false) {

        shape.setSize(size);
        shape.setFillColor(normalColor);
        shape.setOutlineColor(sf::Color::Black);
        shape.setOutlineThickness(2.0f);
        shape.setPosition(position);

        text.setFillColor(sf::Color::Black);
        text.setCharacterSize(16);

        sf::FloatRect textBounds = text.getLocalBounds();
        text.setOrigin(sf::Vector2f(textBounds.size.x / 2.0f, textBounds.size.y / 2.0f));
        text.setPosition(sf::Vector2f(position.x + size.x / 2.0f,
                                      position.y + size.y / 2.0f - 2.0f));
    }

    Button(sf::Font& font, const std::wstring& buttonText, sf::Vector2f position,
           sf::Vector2f size, sf::Color color, sf::Color activeCol)
        : text(font, buttonText, 18)
        , isPressed(false)
        , normalColor(color)
        , pressedColor(sf::Color(
            std::min(255, (int)color.r + 50),
            std::min(255, (int)color.g + 50),
            std::min(255, (int)color.b + 50)))
        , activeColor(activeCol)
        , isToggled(false) {

        shape.setSize(size);
        shape.setFillColor(normalColor);
        shape.setOutlineColor(sf::Color::Black);
        shape.setOutlineThickness(2.0f);
        shape.setPosition(position);

        text.setFillColor(sf::Color::Black);
        text.setCharacterSize(16);

        sf::FloatRect textBounds = text.getLocalBounds();
        text.setOrigin(sf::Vector2f(textBounds.size.x / 2.0f, textBounds.size.y / 2.0f));
        text.setPosition(sf::Vector2f(position.x + size.x / 2.0f,
                                      position.y + size.y / 2.0f - 2.0f));
    }

    bool checkClick(sf::Vector2f mousePos) const {
        return shape.getGlobalBounds().contains(mousePos);
    }

    void press() {
        isPressed = true;
        if (!isToggled) {
            shape.setFillColor(pressedColor);
        }
    }

    void release() {
        isPressed = false;
        if (!isToggled) {
            shape.setFillColor(normalColor);
        }
    }

    void toggle() {
        isToggled = !isToggled;
        if (isToggled) {
            shape.setFillColor(activeColor);
        } else {
            shape.setFillColor(normalColor);
        }
    }

    bool isActive() const { return isToggled; }

    void setActive(bool active) {
        isToggled = active;
        shape.setFillColor(active ? activeColor : normalColor);
    }

    void setFillColor(sf::Color color) {
        normalColor = color;
        if (!isToggled && !isPressed) {
            shape.setFillColor(normalColor);
        }
    }

    void draw(sf::RenderWindow& window) const {
        window.draw(shape);
        window.draw(text);
    }
};

class IntInputField {
private:
    sf::RectangleShape box;
    sf::Text text;
    sf::Text label;
    sf::Text errorHint;
    std::wstring input;
    bool isActive;
    bool isFirstInput;
    bool hasError;
    sf::Color normalColor;
    sf::Color activeColor;
    sf::Color errorColor;
    int minValue;
    int maxValue;
    int defaultValue;
    int lastValidValue;

public:
    IntInputField(sf::Font& font, const std::wstring& labelText, sf::Vector2f position,
                  sf::Vector2f size, int minVal, int maxVal, int defaultVal)
        : text(font, std::to_wstring(defaultVal), 16)
        , label(font, labelText, 14)
        , errorHint(font, L"", 12)
        , input(std::to_wstring(defaultVal))
        , isActive(false)
        , isFirstInput(true)
        , hasError(false)
        , normalColor(INPUT_COLOR)
        , activeColor(INPUT_ACTIVE_COLOR)
        , errorColor(INPUT_ERROR_COLOR)
        , minValue(minVal)
        , maxValue(maxVal)
        , defaultValue(defaultVal)
        , lastValidValue(defaultVal) {

        box.setSize(size);
        box.setFillColor(normalColor);
        box.setOutlineColor(sf::Color::Black);
        box.setOutlineThickness(2.0f);
        box.setPosition(position);

        text.setFillColor(sf::Color::Black);
        centerText();

        label.setFillColor(sf::Color(200, 200, 200));
        label.setPosition(sf::Vector2f(position.x, position.y - 18.0f));

        errorHint.setFillColor(sf::Color(255, 100, 100));
        errorHint.setPosition(sf::Vector2f(position.x, position.y + size.y + 3.0f));
    }

    void centerText() {
        sf::FloatRect textBounds = text.getLocalBounds();
        text.setOrigin(sf::Vector2f(textBounds.size.x / 2.0f, textBounds.size.y / 2.0f));
        text.setPosition(sf::Vector2f(box.getPosition().x + box.getSize().x / 2.0f,
                                      box.getPosition().y + box.getSize().y / 2.0f));
    }

    void validateAndCorrect() {
        int currentValue = getValue();
        int correctedValue = std::max(minValue, std::min(maxValue, currentValue));

        if (currentValue != correctedValue) {
            hasError = true;
            setValue(correctedValue);
            lastValidValue = correctedValue;

            std::wstringstream ss;
            ss << L"Скорректировано до " << correctedValue;
            errorHint.setString(ss.str());
        } else {
            hasError = false;
            errorHint.setString(L"");
            lastValidValue = currentValue;
        }

        if (!isActive) {
            box.setFillColor(hasError ? errorColor : normalColor);
        }
    }

    void handleEvent(const sf::Event& event, const sf::RenderWindow& window) {
        if (event.is<sf::Event::MouseButtonPressed>()) {
            sf::Vector2i mousePosPixel = sf::Mouse::getPosition(window);
            sf::Vector2f mousePosF = window.mapPixelToCoords(mousePosPixel);

            bool clickedOnBox = box.getGlobalBounds().contains(mousePosF);

            if (clickedOnBox) {
                isActive = true;
                isFirstInput = true;
                box.setFillColor(activeColor);
                hasError = false;
                errorHint.setString(L"");
            } else {
                if (isActive) {
                    validateAndCorrect();
                }
                isActive = false;
                if (!hasError) {
                    box.setFillColor(normalColor);
                }
            }
        }

        if (isActive && event.is<sf::Event::TextEntered>()) {
            auto textEvent = event.getIf<sf::Event::TextEntered>();

            bool isDigit = (textEvent->unicode >= L'0' && textEvent->unicode <= L'9');
            bool isBackspace = (textEvent->unicode == 8);
            bool isEnter = (textEvent->unicode == 13);
            bool isEscape = (textEvent->unicode == 27);

            if (isEnter || isEscape) {
                validateAndCorrect();
                isActive = false;
                box.setFillColor(hasError ? errorColor : normalColor);
                return;
            }

            if (isFirstInput && isDigit) {
                input = L"";
                isFirstInput = false;
            }

            if (isDigit) {
                if (input.length() < 3) {
                    input += static_cast<wchar_t>(textEvent->unicode);
                    text.setString(input);
                    centerText();

                    int tempValue = getValue();
                    if (tempValue < minValue || tempValue > maxValue) {
                        box.setFillColor(errorColor);
                    } else {
                        box.setFillColor(activeColor);
                    }
                }
            }
            else if (isBackspace) {
                if (!input.empty()) {
                    input.pop_back();
                    if (input.empty()) {
                        input = std::to_wstring(lastValidValue);
                        isFirstInput = true;
                    }
                    text.setString(input);
                    centerText();

                    int tempValue = getValue();
                    if (tempValue < minValue || tempValue > maxValue) {
                        box.setFillColor(errorColor);
                    } else {
                        box.setFillColor(activeColor);
                    }
                }
            }
        }
    }

    int getValue() const {
        try {
            if (input.empty()) return lastValidValue;
            int val = std::stoi(input);
            return val;
        } catch (...) {
            return lastValidValue;
        }
    }

    void setValue(int val) {
        input = std::to_wstring(val);
        text.setString(input);
        centerText();
        lastValidValue = val;
        hasError = false;
        errorHint.setString(L"");
        if (!isActive) {
            box.setFillColor(normalColor);
        }
    }

    void draw(sf::RenderWindow& window) const {
        window.draw(box);
        window.draw(text);
        window.draw(label);
        if (hasError) {
            window.draw(errorHint);
        }
    }
};

class FloatInputField {
private:
    sf::RectangleShape box;
    sf::Text text;
    sf::Text label;
    sf::Text errorHint;
    std::wstring input;
    bool isActive;
    bool isFirstInput;
    bool hasError;
    sf::Color normalColor;
    sf::Color activeColor;
    sf::Color errorColor;
    float minValue;
    float maxValue;
    float defaultValue;
    int decimalPlaces;
    float lastValidValue;

public:
    FloatInputField(sf::Font& font, const std::wstring& labelText, sf::Vector2f position,
                    sf::Vector2f size, float minVal, float maxVal, float defaultVal, int decimals = 5)
        : text(font, L"", 16)
        , label(font, labelText, 14)
        , errorHint(font, L"", 12)
        , isActive(false)
        , isFirstInput(true)
        , hasError(false)
        , normalColor(INPUT_COLOR)
        , activeColor(INPUT_ACTIVE_COLOR)
        , errorColor(INPUT_ERROR_COLOR)
        , minValue(minVal)
        , maxValue(maxVal)
        , defaultValue(defaultVal)
        , decimalPlaces(decimals)
        , lastValidValue(defaultVal) {

        setValue(defaultVal);

        box.setSize(size);
        box.setFillColor(normalColor);
        box.setOutlineColor(sf::Color::Black);
        box.setOutlineThickness(2.0f);
        box.setPosition(position);

        text.setFillColor(sf::Color::Black);
        centerText();

        label.setFillColor(sf::Color(200, 200, 200));
        label.setPosition(sf::Vector2f(position.x, position.y - 18.0f));

        errorHint.setFillColor(sf::Color(255, 100, 100));
        errorHint.setPosition(sf::Vector2f(position.x, position.y + size.y + 3.0f));
    }

    void centerText() {
        sf::FloatRect textBounds = text.getLocalBounds();
        text.setOrigin(sf::Vector2f(textBounds.size.x / 2.0f, textBounds.size.y / 2.0f));
        text.setPosition(sf::Vector2f(box.getPosition().x + box.getSize().x / 2.0f,
                                      box.getPosition().y + box.getSize().y / 2.0f));
    }

    void validateAndCorrect() {
        float currentValue = getValue();
        float correctedValue = std::max(minValue, std::min(maxValue, currentValue));

        if (std::abs(currentValue - correctedValue) > 0.00001f) {
            hasError = true;
            setValue(correctedValue);
            lastValidValue = correctedValue;

            std::wstringstream ss;
            ss << std::fixed << std::setprecision(3) << L"Скорректировано до " << correctedValue;
            errorHint.setString(ss.str());
        } else {
            hasError = false;
            errorHint.setString(L"");
            lastValidValue = currentValue;
        }

        if (!isActive) {
            box.setFillColor(hasError ? errorColor : normalColor);
        }
    }

    void handleEvent(const sf::Event& event, const sf::RenderWindow& window) {
        if (event.is<sf::Event::MouseButtonPressed>()) {
            sf::Vector2i mousePosPixel = sf::Mouse::getPosition(window);
            sf::Vector2f mousePosF = window.mapPixelToCoords(mousePosPixel);

            bool clickedOnBox = box.getGlobalBounds().contains(mousePosF);

            if (clickedOnBox) {
                isActive = true;
                isFirstInput = true;
                box.setFillColor(activeColor);
                hasError = false;
                errorHint.setString(L"");
            } else {
                if (isActive) {
                    validateAndCorrect();
                }
                isActive = false;
                if (!hasError) {
                    box.setFillColor(normalColor);
                }
            }
        }

        if (isActive && event.is<sf::Event::TextEntered>()) {
            auto textEvent = event.getIf<sf::Event::TextEntered>();

            bool isDigit = (textEvent->unicode >= L'0' && textEvent->unicode <= L'9');
            bool isDot = (textEvent->unicode == L'.');
            bool isBackspace = (textEvent->unicode == 8);
            bool isEnter = (textEvent->unicode == 13);
            bool isEscape = (textEvent->unicode == 27);

            if (isEnter || isEscape) {
                validateAndCorrect();
                isActive = false;
                box.setFillColor(hasError ? errorColor : normalColor);
                return;
            }

            if (isFirstInput && (isDigit || isDot)) {
                input = L"";
                isFirstInput = false;
            }

            if (isDigit) {
                size_t dotPos = input.find(L'.');
                if (dotPos != std::wstring::npos) {
                    if (input.length() - dotPos - 1 < decimalPlaces) {
                        input += static_cast<wchar_t>(textEvent->unicode);
                    }
                } else {
                    if (input.length() < 8) {
                        input += static_cast<wchar_t>(textEvent->unicode);
                    }
                }
                text.setString(input);
                centerText();

                float tempValue = getValue();
                if (tempValue < minValue || tempValue > maxValue) {
                    box.setFillColor(errorColor);
                } else {
                    box.setFillColor(activeColor);
                }
            }
            else if (isDot && input.find(L'.') == std::wstring::npos && !input.empty()) {
                input += L'.';
                text.setString(input);
                centerText();
            }
            else if (isBackspace) {
                if (!input.empty()) {
                    input.pop_back();
                    if (input.empty()) {
                        std::wstringstream ss;
                        ss << std::fixed << std::setprecision(decimalPlaces) << lastValidValue;
                        input = ss.str();
                        isFirstInput = true;
                    }
                    text.setString(input);
                    centerText();

                    float tempValue = getValue();
                    if (tempValue < minValue || tempValue > maxValue) {
                        box.setFillColor(errorColor);
                    } else {
                        box.setFillColor(activeColor);
                    }
                }
            }
        }
    }

    float getValue() const {
        try {
            if (input.empty() || input == L"." || input == L"-" || input == L"-.")
                return lastValidValue;

            float val = std::stof(input);
            return val;
        } catch (...) {
            return lastValidValue;
        }
    }

    void setValue(float val) {
        std::wstringstream ss;
        ss << std::fixed << std::setprecision(decimalPlaces) << val;
        input = ss.str();

        while (input.back() == L'0' && input.find(L'.') != std::wstring::npos) {
            input.pop_back();
        }
        if (input.back() == L'.') {
            input.pop_back();
        }

        text.setString(input);
        centerText();
        lastValidValue = val;
        hasError = false;
        errorHint.setString(L"");
        if (!isActive) {
            box.setFillColor(normalColor);
        }
    }

    void draw(sf::RenderWindow& window) const {
        window.draw(box);
        window.draw(text);
        window.draw(label);
        if (hasError) {
            window.draw(errorHint);
        }
    }
};

class Stopwatch {
private:
    sf::Text text;
    float virtualTime;
    bool isRunning;
    float currentMultiplier;
    sf::Vector2f position;

public:
    Stopwatch(sf::Font& font)
        : text(font, L"0.00 с", 28)
        , virtualTime(0.0f)
        , isRunning(false)
        , currentMultiplier(1.0f) {

        text.setFillColor(sf::Color(200, 200, 200));
        text.setOutlineColor(sf::Color::Black);
        text.setOutlineThickness(1.0f);
    }

    void setPosition(sf::Vector2f pos) {
        position = pos;
        text.setPosition(pos);
    }

    void start() {
        isRunning = true;
    }

    void stop() {
        isRunning = false;
    }

    void reset() {
        virtualTime = 0.0f;
        isRunning = false;
        std::wstringstream ss;
        ss << std::fixed << std::setprecision(2) << 0.0f << L" с";
        text.setString(ss.str());
        text.setPosition(position);
    }

    void setSpeedMultiplier(float multiplier) {
        currentMultiplier = multiplier;
    }

    void update() {
        if (isRunning) {
            virtualTime += (1.0f / 60.0f) * currentMultiplier;

            std::wstringstream ss;
            ss << std::fixed << std::setprecision(2) << virtualTime << L" с";
            text.setString(ss.str());

            sf::FloatRect textBounds = text.getLocalBounds();
            text.setOrigin(sf::Vector2f(textBounds.size.x / 2.0f, textBounds.size.y / 2.0f));
            text.setPosition(position);
        }
    }

    void draw(sf::RenderWindow& window) const {
        window.draw(text);
    }
};

int main() {
    constexpr float VIRTUAL_WIDTH = 1600.0f;
    constexpr float VIRTUAL_HEIGHT = 800.0f;

    sf::RenderWindow window(sf::VideoMode(sf::Vector2u(1600, 800)),
                           L"Маятники: вынужденные колебания (модель Адлера)",
                           sf::Style::Titlebar | sf::Style::Close | sf::Style::Resize);
    window.setFramerateLimit(60);

    sf::View view(sf::FloatRect(sf::Vector2f(0, 0), sf::Vector2f(VIRTUAL_WIDTH, VIRTUAL_HEIGHT)));
    window.setView(view);

    sf::Font font;
    if (!font.openFromFile("C:\\Windows\\Fonts\\arial.ttf")) {
#ifdef _WIN32
        MessageBoxA(NULL, "Шрифт не загружен!", "Ошибка", MB_OK);
#else
        std::cerr << "Шрифт не загружен!" << std::endl;
#endif
        return -1;
    }

    float panelWidth = 300.0f;
    float panelX = 1280.0f;
    float panelY = 20.0f;
    float panelHeight = 760.0f;

    float leftMargin = 60.0f;
    float rightMargin = panelX - 30.0f;
    float pendulumsStartX = leftMargin;
    float pendulumsEndX = rightMargin;

    float topBound = 150.0f;
    float bottomBound = 650.0f;
    float beamY = (topBound + bottomBound) / 2.0f;
    float beamHeight = 20.0f;

    int pendulumCount = 7;
    float baseFrequency = 1.0f;
    float frequencyStep = 0.2f;
    float driverFrequency = 1.4f;
    bool driverEnabled = false;
    float driverPhase = 0.0f;

    auto createPendulums = [&](int count, float baseFreq, float freqStep) {
        std::vector<std::unique_ptr<Pendulum>> p;
        float xStep = (pendulumsEndX - pendulumsStartX) / (count - 1);

        for (int i = 0; i < count; i++) {
            float frequency = baseFreq + i * freqStep;
            float xPos = pendulumsStartX + i * xStep;
            p.push_back(std::make_unique<Pendulum>(frequency, xPos, beamY, beamHeight,
                                                   topBound, bottomBound));
        }
        return p;
    };

    auto createAttachments = [&](int count) {
        std::vector<sf::CircleShape> att;
        float xStep = (pendulumsEndX - pendulumsStartX) / (count - 1);

        for (int i = 0; i < count; i++) {
            sf::CircleShape attachment(6.0f);
            attachment.setFillColor(BEAM_COLOR);
            attachment.setOutlineColor(sf::Color::Black);
            attachment.setOutlineThickness(1.0f);
            attachment.setOrigin(sf::Vector2f(6.0f, 6.0f));
            attachment.setPosition(sf::Vector2f(pendulumsStartX + i * xStep, beamY));
            att.push_back(attachment);
        }
        return att;
    };

    std::vector<std::unique_ptr<Pendulum>> pendulums = createPendulums(pendulumCount, baseFrequency, frequencyStep);
    std::vector<sf::CircleShape> attachments = createAttachments(pendulumCount);

    sf::RectangleShape panel;
    panel.setSize(sf::Vector2f(panelWidth, panelHeight));
    panel.setFillColor(sf::Color::Transparent);
    panel.setOutlineColor(PANEL_BORDER_COLOR);
    panel.setOutlineThickness(2.0f);
    panel.setPosition(sf::Vector2f(panelX, panelY));

    sf::RectangleShape beam;
    beam.setSize(sf::Vector2f(rightMargin - leftMargin + 20.0f, beamHeight));
    beam.setFillColor(BEAM_COLOR);
    beam.setOutlineColor(sf::Color::Black);
    beam.setOutlineThickness(2.0f);
    beam.setPosition(sf::Vector2f(leftMargin - 10.0f, beamY - beamHeight/2));

    float buttonX = panelX + 20.0f;
    float buttonWidth = panelWidth - 40.0f;
    float buttonHeight = 32.0f;
    float startY = 30.0f;
    float spacing = 48.0f;

    Button startButton(font, L"СТАРТ", sf::Vector2f(buttonX, startY),
                       sf::Vector2f(buttonWidth, buttonHeight), BUTTON_COLOR);
    Button stopButton(font, L"СТОП", sf::Vector2f(buttonX, startY + spacing),
                      sf::Vector2f(buttonWidth, buttonHeight), BUTTON_COLOR);
    Button resetButton(font, L"СБРОС", sf::Vector2f(buttonX, startY + 2 * spacing),
                       sf::Vector2f(buttonWidth, buttonHeight), BUTTON_COLOR);
    Button speedButton(font, L"x10", sf::Vector2f(buttonX, startY + 3 * spacing),
                       sf::Vector2f(buttonWidth, buttonHeight), BUTTON_COLOR,
                       sf::Color(255, 180, 100));

    IntInputField countField(font, L"Количество (5-15):",
                             sf::Vector2f(buttonX, startY + 4 * spacing + 5.0f),
                             sf::Vector2f(buttonWidth, buttonHeight),
                             5, 15, pendulumCount);

    FloatInputField baseFreqField(font, L"Частота 1-го (Гц):",
                                  sf::Vector2f(buttonX, startY + 5 * spacing + 10.0f),
                                  sf::Vector2f(buttonWidth, buttonHeight),
                                  0.001f, 5.0f, baseFrequency, 5);

    FloatInputField freqStepField(font, L"Разница частот (Гц):",
                                  sf::Vector2f(buttonX, startY + 6 * spacing + 15.0f),
                                  sf::Vector2f(buttonWidth, buttonHeight),
                                  0.001f, 1.0f, frequencyStep, 5);

    Button driverToggleButton(font, L"ИСТОЧНИК", sf::Vector2f(buttonX, startY + 7 * spacing + 20.0f),
                              sf::Vector2f(buttonWidth, buttonHeight), BUTTON_COLOR,
                              DRIVER_ENABLED_COLOR);

    FloatInputField driverFreqField(font, L"Частота источника (Гц):",
                                    sf::Vector2f(buttonX, startY + 8 * spacing + 25.0f),
                                    sf::Vector2f(buttonWidth, buttonHeight),
                                    0.001f, 5.0f, driverFrequency, 5);

    FloatInputField betaField(font, L"Затухание β (1/с):",
                              sf::Vector2f(buttonX, startY + 9 * spacing + 30.0f),
                              sf::Vector2f(buttonWidth, buttonHeight),
                              0.1f, 2.0f, Pendulum::getBeta(), 3);

    FloatInputField fmField(font, L"Сила возд. F/m (м/с²):",
                            sf::Vector2f(buttonX, startY + 10 * spacing + 35.0f),
                            sf::Vector2f(buttonWidth, buttonHeight),
                            0.01f, 2.0f, Pendulum::getFm(), 3);

    Button applyButton(font, L"ПРИМЕНИТЬ", sf::Vector2f(buttonX, startY + 11 * spacing + 40.0f),
                       sf::Vector2f(buttonWidth, buttonHeight), BUTTON_COLOR);

    Stopwatch stopwatch(font);
    stopwatch.setPosition(sf::Vector2f(panelX + panelWidth/2, startY + 12 * spacing + 45.0f));

    driverToggleButton.setActive(false);

    bool isRunning = false;
    float speedMultiplier = 1.0f;
    bool parametersChanged = false;

    int lastAppliedCount = pendulumCount;
    float lastAppliedBaseFreq = baseFrequency;
    float lastAppliedFreqStep = frequencyStep;
    float lastAppliedDriverFreq = driverFrequency;
    float lastAppliedBeta = Pendulum::getBeta();
    float lastAppliedFm = Pendulum::getFm();

    while (window.isOpen()) {
        while (std::optional<sf::Event> event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) {
                window.close();
            }

            if (event->is<sf::Event::Resized>()) {
                auto resizeEvent = event->getIf<sf::Event::Resized>();

                float windowRatio = static_cast<float>(resizeEvent->size.x) / resizeEvent->size.y;
                float virtualRatio = VIRTUAL_WIDTH / VIRTUAL_HEIGHT;

                float viewX = 0, viewY = 0;
                float viewW = VIRTUAL_WIDTH;
                float viewH = VIRTUAL_HEIGHT;

                if (windowRatio > virtualRatio) {
                    viewW = VIRTUAL_HEIGHT * windowRatio;
                    viewX = (VIRTUAL_WIDTH - viewW) / 2.0f;
                } else {
                    viewH = VIRTUAL_WIDTH / windowRatio;
                    viewY = (VIRTUAL_HEIGHT - viewH) / 2.0f;
                }

                sf::View newView(sf::FloatRect(sf::Vector2f(viewX, viewY), sf::Vector2f(viewW, viewH)));
                window.setView(newView);
            }

            if (event->is<sf::Event::MouseButtonPressed>()) {
                sf::Vector2i mousePosPixel = sf::Mouse::getPosition(window);
                sf::Vector2f mousePos = window.mapPixelToCoords(mousePosPixel);

                if (startButton.checkClick(mousePos)) {
                    startButton.press();
                    if (!isRunning) {
                        stopwatch.start();
                        isRunning = true;
                    }
                }
                else if (stopButton.checkClick(mousePos)) {
                    stopButton.press();
                    if (isRunning) {
                        stopwatch.stop();
                        isRunning = false;
                    }
                }
                else if (resetButton.checkClick(mousePos)) {
                    resetButton.press();
                    isRunning = false;
                    driverPhase = 0.0f;
                    for (auto& p : pendulums) p->start();
                    stopwatch.reset();
                }
                else if (speedButton.checkClick(mousePos)) {
                    speedButton.press();
                    speedButton.toggle();
                    speedMultiplier = speedButton.isActive() ? 10.0f : 1.0f;
                    Pendulum::setGlobalSpeedMultiplier(speedMultiplier);
                    stopwatch.setSpeedMultiplier(speedMultiplier);
                }
                else if (driverToggleButton.checkClick(mousePos)) {
                    driverToggleButton.press();
                    driverEnabled = !driverEnabled;
                    driverToggleButton.setActive(driverEnabled);
                    if (driverEnabled) {
                        driverPhase = 0.0f;
                    }
                    if (!isRunning) {
                        for (auto& p : pendulums) p->start();
                    }
                }
                else if (applyButton.checkClick(mousePos)) {
                    applyButton.press();

                    countField.validateAndCorrect();
                    baseFreqField.validateAndCorrect();
                    freqStepField.validateAndCorrect();
                    driverFreqField.validateAndCorrect();
                    betaField.validateAndCorrect();
                    fmField.validateAndCorrect();

                    int newCount = countField.getValue();
                    float newBaseFreq = baseFreqField.getValue();
                    float newFreqStep = freqStepField.getValue();
                    float newDriverFreq = driverFreqField.getValue();
                    float newBeta = betaField.getValue();
                    float newFm = fmField.getValue();

                    bool needRecreate = (newCount != pendulumCount ||
                        std::abs(newBaseFreq - baseFrequency) > 0.00001f ||
                        std::abs(newFreqStep - frequencyStep) > 0.00001f);

                    if (needRecreate) {
                        pendulumCount = newCount;
                        baseFrequency = newBaseFreq;
                        frequencyStep = newFreqStep;

                        pendulums = createPendulums(pendulumCount, baseFrequency, frequencyStep);
                        attachments = createAttachments(pendulumCount);

                        countField.setValue(pendulumCount);
                        baseFreqField.setValue(baseFrequency);
                        freqStepField.setValue(frequencyStep);
                    }

                    driverFrequency = newDriverFreq;
                    float driverOmega = Pendulum::TWO_PI * driverFrequency;
                    Pendulum::setBeta(newBeta);
                    Pendulum::setFm(newFm);

                    driverFreqField.setValue(driverFrequency);
                    betaField.setValue(newBeta);
                    fmField.setValue(newFm);

                    for (auto& p : pendulums) {
                        p->updateTargetAmplitude(driverOmega, driverEnabled);
                    }

                    if (!isRunning) {
                        for (auto& p : pendulums) p->start();
                        for (auto& p : pendulums) {
                            p->updateTargetAmplitude(driverOmega, driverEnabled);
                        }
                    }

                    lastAppliedCount = pendulumCount;
                    lastAppliedBaseFreq = baseFrequency;
                    lastAppliedFreqStep = frequencyStep;
                    lastAppliedDriverFreq = driverFrequency;
                    lastAppliedBeta = Pendulum::getBeta();
                    lastAppliedFm = Pendulum::getFm();

                    parametersChanged = false;
                }

                countField.handleEvent(*event, window);
                baseFreqField.handleEvent(*event, window);
                freqStepField.handleEvent(*event, window);
                driverFreqField.handleEvent(*event, window);
                betaField.handleEvent(*event, window);
                fmField.handleEvent(*event, window);

                if (countField.getValue() != lastAppliedCount ||
                    std::abs(baseFreqField.getValue() - lastAppliedBaseFreq) > 0.00001f ||
                    std::abs(freqStepField.getValue() - lastAppliedFreqStep) > 0.00001f ||
                    std::abs(driverFreqField.getValue() - lastAppliedDriverFreq) > 0.00001f ||
                    std::abs(betaField.getValue() - lastAppliedBeta) > 0.00001f ||
                    std::abs(fmField.getValue() - lastAppliedFm) > 0.00001f) {
                    parametersChanged = true;
                }
            }

            if (event->is<sf::Event::MouseButtonReleased>()) {
                startButton.release();
                stopButton.release();
                resetButton.release();
                speedButton.release();
                driverToggleButton.release();
                applyButton.release();
            }

            if (event->is<sf::Event::TextEntered>()) {
                countField.handleEvent(*event, window);
                baseFreqField.handleEvent(*event, window);
                freqStepField.handleEvent(*event, window);
                driverFreqField.handleEvent(*event, window);
                betaField.handleEvent(*event, window);
                fmField.handleEvent(*event, window);

                if (countField.getValue() != lastAppliedCount ||
                    std::abs(baseFreqField.getValue() - lastAppliedBaseFreq) > 0.00001f ||
                    std::abs(freqStepField.getValue() - lastAppliedFreqStep) > 0.00001f ||
                    std::abs(driverFreqField.getValue() - lastAppliedDriverFreq) > 0.00001f ||
                    std::abs(betaField.getValue() - lastAppliedBeta) > 0.00001f ||
                    std::abs(fmField.getValue() - lastAppliedFm) > 0.00001f) {
                    parametersChanged = true;
                }
            }
        }

        float deltaTime = 1.0f / 60.0f;
        float driverOmega = Pendulum::TWO_PI * driverFrequency;

        if (isRunning && driverEnabled) {
            driverPhase += driverOmega * deltaTime * Pendulum::getGlobalSpeedMultiplier();
            while (driverPhase >= Pendulum::TWO_PI) driverPhase -= Pendulum::TWO_PI;
            while (driverPhase < 0.0f) driverPhase += Pendulum::TWO_PI;
        }

        for (auto& p : pendulums) {
            p->updateTargetAmplitude(driverOmega, driverEnabled);
        }

        for (auto& p : pendulums) {
            p->update(deltaTime, isRunning, driverEnabled, driverFrequency, driverPhase);
        }

        stopwatch.update();

        if (parametersChanged) {
            applyButton.setFillColor(APPLY_HIGHLIGHT_COLOR);
        } else {
            applyButton.setFillColor(BUTTON_COLOR);
        }

        window.clear(BACKGROUND_COLOR);
        window.draw(panel);
        window.draw(beam);

        for (const auto& attachment : attachments) {
            window.draw(attachment);
        }

        for (const auto& p : pendulums) {
            p->draw(window);
        }

        startButton.draw(window);
        stopButton.draw(window);
        resetButton.draw(window);
        speedButton.draw(window);
        countField.draw(window);
        baseFreqField.draw(window);
        freqStepField.draw(window);
        driverToggleButton.draw(window);
        driverFreqField.draw(window);
        betaField.draw(window);
        fmField.draw(window);
        applyButton.draw(window);
        stopwatch.draw(window);

        window.display();
    }

    return 0;
}
