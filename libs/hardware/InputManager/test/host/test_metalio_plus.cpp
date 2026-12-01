#include <cassert>
#include <cstdio>
#include <Wire.h>
#include <BoardConfig.h>
#define private public
#include <InputManager.h>
#undef private
#include <MetalioEInk4PlusBoard.h>

int main() {
  namespace mp = freeink::metalio_plus;
  static_assert(FREEINK_MCU_S31 && FREEINK_DRIVER_EPDIY);
  static_assert(FREEINK_TOUCH_FT6336U);

  // Idle GPIOs read HIGH so the active-low digital blocks stay unpressed.
  std::fill(std::begin(gpioLevels), std::end(gpioLevels), HIGH);

  Wire.failTouch = true;  // the expander poller is the subject, not touch
  InputManager input;
  input.begin();
  assert(input.hasTouch() == false);  // failed probe is tolerated
  fakeNow += 25;
  assert(input.getState() == 0);  // released expander idles at all-high
  // The host stub cannot run the poller task, and begin() must tolerate the
  // failed xTaskCreate by keeping the safe direct-read fallback.
  assert(input._plusKeyPollerRunning == false);

  // Drive the poller exactly as the device task would, with the gate set.
  input._plusKeyPollerRunning = true;
  Wire.expander[1] = static_cast<uint8_t>(~(1u << (mp::PIN_VOLUME_UP - 8)));
  fakeNow += 25;  // defeat readInputs()'s 20 ms sample cache
  input.pollPlusExpanderKeys();
  const int readsBefore = Wire.expanderReads;
  // Debounce: the new state must hold past DEBOUNCE_DELAY before it applies.
  input.update();
  fakeNow += 25;
  input.update();
  assert(input.isPressed(InputManager::BTN_UP) && input.wasPressed(InputManager::BTN_UP));
  assert(Wire.expanderReads == readsBefore);  // update() read the mirror, not the bus

  Wire.expander[1] = 0xFF;
  fakeNow += 25;
  input.pollPlusExpanderKeys();
  input.update();
  fakeNow += 25;
  input.update();
  assert(input.wasReleased(InputManager::BTN_UP) && !input.isPressed(InputManager::BTN_UP));

  Wire.expander[1] = static_cast<uint8_t>(~(1u << (mp::PIN_POWER_KEY - 8)));
  fakeNow += 25;
  const int readsBeforePower = Wire.expanderReads;
  input.pollPlusExpanderKeys();
  input.update();
  fakeNow += 25;
  input.update();
  assert(input.isPressed(InputManager::BTN_POWER));
  assert(Wire.expanderReads == readsBeforePower + 1);  // the poll read the bus once

  // Without the poller, getDigitalState() falls back to a direct bus read.
  input._plusKeyPollerRunning = false;
  fakeNow += 25;
  const int readsBeforeFallback = Wire.expanderReads;
  input.update();
  fakeNow += 25;
  input.update();
  assert(input.isPressed(InputManager::BTN_POWER));
  assert(Wire.expanderReads > readsBeforeFallback);  // updates read the bus directly

  std::puts("Metalio Plus expander key poller passed");
}
