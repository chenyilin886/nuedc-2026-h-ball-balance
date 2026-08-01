#include "BoardKey.hpp"
#include "main.h"

namespace
{
constexpr uint8_t DEBOUNCE_TICKS = 5U;
constexpr uint8_t BOARD_KEY_MODE_COUNT = 3U;
constexpr uint32_t DOUBLE_CLICK_WINDOW_MS = 666U;

uint8_t to_u8(bool value)
{
    return value ? 1U : 0U;
}
} // namespace

extern "C" {
volatile uint8_t board_key_pressed = 0U;
volatile uint8_t board_key_click = 0U;
volatile uint8_t board_key_long_press = 0U;
volatile uint8_t board_key_toggle = 0U;
volatile uint8_t board_key_rising_edge = 0U;
volatile uint8_t board_key_falling_edge = 0U;
volatile uint32_t board_key_click_count = 0U;
volatile uint32_t board_key_long_press_count = 0U;

volatile uint8_t board_key_run_enable = 0U;
volatile uint8_t board_key_mode = 0U;
volatile uint8_t board_key_single_click_event = 0U;
volatile uint8_t board_key_double_click_event = 0U;
volatile uint32_t board_key_start_stop_count = 0U;
volatile uint32_t board_key_mode_switch_count = 0U;
}

namespace BSP
{
namespace Key
{

BoardKey &BoardKey::Instance()
{
    static BoardKey instance;
    return instance;
}

void BoardKey::Update()
{
    const bool rawPressed = readRawPressed();
    if(rawPressed == lastRawPressed_)
    {
        if(stableTicks_ < DEBOUNCE_TICKS)
        {
            ++stableTicks_;
        }
    }
    else
    {
        lastRawPressed_ = rawPressed;
        stableTicks_ = 0U;
    }

    if(stableTicks_ >= DEBOUNCE_TICKS)
    {
        debouncedPressed_ = lastRawPressed_;
    }

    key_.update(debouncedPressed_ ? 1U : 0U);

    const bool click = key_.getClick();
    const bool longPress = getLongPress();

    board_key_pressed = to_u8(isPressed());
    board_key_click = to_u8(click);
    board_key_long_press = to_u8(longPress);
    board_key_toggle = to_u8(getToggleState());
    board_key_rising_edge = to_u8(getRisingEdge());
    board_key_falling_edge = to_u8(getFallingEdge());

    if(click)
    {
        ++board_key_click_count;
    }

    if(longPress && !lastLongPress_)
    {
        ++board_key_long_press_count;
    }
    lastLongPress_ = longPress;

    updateControlState(click);
}

bool BoardKey::isPressed() const
{
    return key_.getPress();
}

bool BoardKey::getClick() const
{
    return key_.getClick();
}

bool BoardKey::getLongPress() const
{
    return key_.getPress() && key_.getLongPress();
}

bool BoardKey::getToggleState() const
{
    return key_.getToggleState();
}

bool BoardKey::getRisingEdge() const
{
    return key_.getRisingEdge();
}

bool BoardKey::getFallingEdge() const
{
    return key_.getFallingEdge();
}

bool BoardKey::readRawPressed() const
{
    return HAL_GPIO_ReadPin(BOARD_KEY_GPIO_Port, BOARD_KEY_Pin) == GPIO_PIN_SET;
}

void BoardKey::updateControlState(bool click)
{
    const uint32_t now = HAL_GetTick();
    board_key_single_click_event = 0U;
    board_key_double_click_event = 0U;

    if(pendingSingleClick_ && (now - firstClickTick_ > DOUBLE_CLICK_WINDOW_MS))
    {
        pendingSingleClick_ = false;
        board_key_run_enable = board_key_run_enable ? 0U : 1U;
        board_key_single_click_event = 1U;
        ++board_key_start_stop_count;
    }

    if(!click)
    {
        return;
    }

    if(pendingSingleClick_ && (now - firstClickTick_ <= DOUBLE_CLICK_WINDOW_MS))
    {
        pendingSingleClick_ = false;
        board_key_mode = static_cast<uint8_t>((board_key_mode + 1U) % BOARD_KEY_MODE_COUNT);
        board_key_double_click_event = 1U;
        ++board_key_mode_switch_count;
        return;
    }

    pendingSingleClick_ = true;
    firstClickTick_ = now;
}

} // namespace Key
} // namespace BSP

extern "C" void BoardKeyTaskUpdate(void)
{
    BSP::Key::BoardKey::Instance().Update();
}