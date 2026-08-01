#pragma once

#include "../SimpleKey/SimpleKey.hpp"
#include <cstdint>

namespace BSP
{
namespace Key
{

class BoardKey
{
  public:
    static BoardKey &Instance();

    void Update();

    bool isPressed() const;
    bool getClick() const;
    bool getLongPress() const;
    bool getToggleState() const;
    bool getRisingEdge() const;
    bool getFallingEdge() const;

  private:
    BoardKey() = default;

    bool readRawPressed() const;
    void updateControlState(bool click);

    SimpleKey key_;
    bool lastRawPressed_ = false;
    bool debouncedPressed_ = false;
    bool lastLongPress_ = false;
    bool pendingSingleClick_ = false;
    uint8_t stableTicks_ = 0U;
    uint32_t firstClickTick_ = 0U;
};

} // namespace Key
} // namespace BSP

extern "C" {
extern volatile uint8_t board_key_pressed;
extern volatile uint8_t board_key_click;
extern volatile uint8_t board_key_long_press;
extern volatile uint8_t board_key_toggle;
extern volatile uint8_t board_key_rising_edge;
extern volatile uint8_t board_key_falling_edge;
extern volatile uint32_t board_key_click_count;
extern volatile uint32_t board_key_long_press_count;

extern volatile uint8_t board_key_run_enable;
extern volatile uint8_t board_key_mode;
extern volatile uint8_t board_key_single_click_event;
extern volatile uint8_t board_key_double_click_event;
extern volatile uint32_t board_key_start_stop_count;
extern volatile uint32_t board_key_mode_switch_count;

void BoardKeyTaskUpdate(void);
}