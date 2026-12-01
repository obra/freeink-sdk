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

  // --- Buffered touch capture: the Plus rides the CST816S sampler -------------
  Wire.expander[1] = 0xFF;  // idle the expander; touch is the subject now
  Wire.failTouch = false;
  InputManager touchInput;
  touchInput.begin();
  assert(touchInput.hasTouch());
  // Task creation refused: buffered begin fails cleanly and polling remains usable.
  assert(!touchInput.beginBufferedTouch());
  // Drive the producer deterministically, as the sampler task would.
  touchInput.touchQueue = xQueueCreate(InputManager::TOUCH_QUEUE_LENGTH, sizeof(InputManager::BufferedTouchSample));
  const auto capture = [&](bool down, unsigned x = 300, unsigned y = 100, unsigned ms = 10) {
    Wire.touch = {uint8_t(down), uint8_t(x >> 8), uint8_t(x), uint8_t(y >> 8), uint8_t(y), 0, 0, 0, 0, 0, 0};
    fakeNow += ms;
    touchInput.captureTouchSample();
  };
  const auto tick = [&]() { fakeNow += 10; touchInput.update(); };
  float nx, ny;

  // The failed begin leaves the transition guard set; an idle frame clears it.
  capture(false);
  tick();

  // A queued screen contact is decoded on the main thread, not by polling.
  capture(true, 300, 100); capture(true, 300, 100); capture(false);
  tick();
  assert(touchInput.wasTouchPressedAt(nx, ny));
  tick();
  assert(touchInput.wasTouchTap(nx, ny));

  // Buffered bezel keys decode through the same queue.
  constexpr unsigned homeY = 1600;  // vendor cover-key row (HOME x~100)
  capture(true, 100, homeY); capture(false);
  tick();
  assert(touchInput.wasHomeKeyPressed());
  tick();
  assert(touchInput.wasHomeKeyTapped());

  // A buffered two-contact spread classifies as a pinch through the snapshot.
  const auto two = [&](unsigned ax, unsigned ay, unsigned bx, unsigned by) {
    Wire.touch = {2, uint8_t(ax >> 8), uint8_t(ax), uint8_t(ay >> 8), uint8_t(ay), 0, 0,
                  uint8_t(bx >> 8), uint8_t(bx), uint8_t(0x10 | (by >> 8)), uint8_t(by)};
    fakeNow += 10;
    touchInput.captureTouchSample();
  };
  unsigned long held;
  two(120, 200, 300, 200); two(120, 200, 300, 200); two(60, 200, 360, 200);
  capture(false);
  fakeNow += 1200;
  tick();
  tick();
  float value;
  assert(touchInput.wasMultiTouchPinch(value, nx, ny, held) && value > 1.6f);

  // A screen transition discards queued input and ignores the inherited contact.
  capture(true, 300, 100); capture(true, 300, 100);
  tick();
  assert(touchInput.wasTouchPressed());
  touchInput.discardBufferedTouch();
  capture(true, 300, 100); capture(true, 300, 100); capture(false);  // the inherited contact's tail
  for (int i = 0; i < 4; ++i) {
    tick();
    assert(!touchInput.wasTouchTap(nx, ny) && !touchInput.wasTouchPressed());
  }
  // A fresh tap after the release is delivered normally.
  capture(true, 300, 100); capture(true, 300, 100); capture(false);
  tick();
  tick();
  assert(touchInput.wasTouchTap(nx, ny));

  // Real task creation: the Plus accepts the sampler and the queue drains.
  touchInput.endBufferedTouch();
  assert(!touchInput.touchQueue && !touchInput.touchWorkerRunning);
  Wire.touch = {};
  fakeTaskEnabled = true;
  assert(touchInput.beginBufferedTouch());
  for (unsigned i = 0; i < 100 && !uxQueueMessagesWaiting(touchInput.touchQueue); ++i) vTaskDelay(1);
  assert(uxQueueMessagesWaiting(touchInput.touchQueue));
  touchInput.endBufferedTouch();
  fakeTaskEnabled = false;

  std::puts("Metalio Plus buffered touch passed");
  std::puts("Metalio Plus expander key poller passed");
}
