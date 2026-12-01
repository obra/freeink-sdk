#include "EpdiyDriver.h"

#if FREEINK_DRIVER_EPDIY

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>

// Use the firmware serial logger when available; IDF logs may use another console.
#if __has_include(<Logging.h>)
#include <Logging.h>
#else
#define LOG_INF ESP_LOGI
#define LOG_ERR ESP_LOGE
#endif

#include <cstring>

#ifndef FREEINK_EPDIY_CONFIG
#error \
    "FREEINK_DRIVER_EPDIY requires a board config: define `const EpdiyConfig& yourConfig();` in namespace freeink and build with -DFREEINK_EPDIY_CONFIG=yourConfig"
#endif

extern "C" {
#include <epd_display.h>
#include <epd_highlevel.h>
#include <epdiy.h>
#include <waveforms/my_waveform.h>
}

namespace freeink {

const EpdiyConfig& FREEINK_EPDIY_CONFIG();

#if FREEINK_DEVICE_METALIO_EINK4_PLUS
#ifndef FREEINK_METALIO_EINK4_PLUS_DU_BURST
#define FREEINK_METALIO_EINK4_PLUS_DU_BURST 0
#endif
#else
#define FREEINK_METALIO_EINK4_PLUS_DU_BURST 0
#endif

namespace {

constexpr const char* TAG = "epdiy_drv";

// False until a clear has put the glass in a known state, and after any draw or
// teardown that leaves the optical state unknown. The next pass then clears
// and draws every pixel from white (the vendor firmware's first-draw sequence).
bool g_panelKnown = false;
bool g_resyncPending = false;
// False after a failed draw: the glass then differs from the front buffer, so
// an unchanged next frame must still be drawn.
bool g_glassMatchesFront = false;
// True while the glass holds a Du frame's snapped black/white approximation
// of grey targets (the short DU table has no intermediate levels). The next
// 16-level request must then converge instead of skipping as "already shown";
// any successful whole-panel pass clears it, and with it the strict
// g_glassMatchesFront mismatch below.
bool g_grayApprox = false;
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
// Rails held for a burst of interactive DU passes: the ~85 ms TPS65185
// power-up ramp is skipped while the window is hot, and the pass worker
// drops the rails when it lapses. Opt-in per build, like the X4's fast-DU
// shortcut: holding VCOM between frames is what EPDiy advises against, so the
// hold is bounded to this window. CrossPoint enables the flag in the
// metalio_eink4_plus env pending on-glass ghosting validation.
constexpr int64_t kDuBurstWindowUs = 1500 * 1000;
std::atomic<int64_t> g_railsHotUntilUs{0};
// True while any drawFront is mid-pass (worker or inline caller); the worker
// never drops the held rails under a live scan, even if its wait snapshot
// was computed from a window that an inline pass has since re-armed.
std::atomic<bool> g_passActive{false};
#endif

// EPDiy 4 bpp: two pixels per byte, even pixel in the low nibble, 0 = black,
// 15 = white.
constexpr uint8_t kBlack = 0x0, kDark = 0x5, kLight = 0xA, kWhite = 0xF;

// One 1 bpp byte (MSB = leftmost pixel, set = white) -> four 4 bpp bytes.
uint32_t gExpand[256];
bool gExpandReady = false;

void buildExpand() {
  if (gExpandReady) return;
  for (int b = 0; b < 256; ++b) {
    uint32_t out = 0;
    for (int pair = 0; pair < 4; ++pair) {
      const uint8_t even = (b & (0x80 >> (pair * 2))) ? kWhite : kBlack;
      const uint8_t odd = (b & (0x40 >> (pair * 2))) ? kWhite : kBlack;
      out |= static_cast<uint32_t>(even | (odd << 4)) << (pair * 8);
    }
    gExpand[b] = out;
  }
  gExpandReady = true;
}

enum EpdDrawMode modeFor(RefreshMode mode) {
  switch (mode) {
    case RefreshMode::Full:
    case RefreshMode::Half:
      return MODE_GC16;
    case RefreshMode::Fast:
      break;
  }
  return MODE_DU;
}

// The highlevel state is shared with the deferred pass worker below.
EpdiyHighlevelState g_hl{};

// Returns how many 8-pixel groups differ from the frame EPDiy last drew. The
// front buffer still holds that frame until it is overwritten here.
uint32_t expandFrame(const uint8_t* fb) {
  const PanelGeometry geom = epdiyDriver().geometry();
  auto* front = reinterpret_cast<uint32_t*>(epd_hl_get_framebuffer(&g_hl));
  const uint32_t total = geom.bufferSize;
  uint32_t changed = 0;
  for (uint32_t i = 0; i < total; ++i) {
    const uint32_t next = gExpand[fb[i]];
    changed += front[i] != next;
    front[i] = next;
  }
  return changed;
}

// A 16-level image's ink (0 white .. 15 darkest, even steps) to the waveform
// level that shows it, interpolated from a flatbed scan of a 16-level ramp
// drawn with MY_WAVEFORM's GC16 (levels 3/5/7/10 at 22/40/62/86% of the way
// from black to the paper).
constexpr uint8_t kInkLevel[16] = {15, 13, 10, 9, 8, 8, 7, 6, 6, 5, 4, 4, 3, 2, 1, 0};

// Changed 8-pixel groups at or below this fraction of the panel take the DU
// small-change pass; larger changes keep the whole-panel passes, where DU
// left ghosts.
constexpr uint32_t kLargeChangeDivisor = 4;

// A windowed gray16 pass takes the exact Tuned table only when grey bytes are
// more than this ratio of the changed bytes. A mostly black/white edit with a
// handful of grey anti-aliasing bytes (a key flash clearing back to rest)
// keeps the Du: the tuned window would mostly exist to converge the big
// black/white part, which Du converges faster and better, and the few grey
// bytes rest where the next whole-panel pass finds them.
constexpr uint32_t kWindowTunedGrayRatio = 8;

// 16-level images are drawn with the calibration table (setGray16Levels),
// built from these numbers.
bool g_tuned = false;
uint8_t g_tunedPaths[16][3] = {};
// The glass holds ink from an every-pixel pass of the built-in table (the boot
// image, a Half or Full frame). It is driven deeper than the calibration
// table's clearing reaches, so the next calibrated frame starts from a clear.
bool g_deepInk = false;

// Map a 16-level image into EPDiy's front buffer (see displayGray16Image),
// counting changed 2-pixel bytes and whether any changed pixel holds a
// non-endpoint level, which a Du pass would snap to black or white.
uint32_t mapGray16Image(const uint8_t* levels, bool& approx) {
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize * 4;
  uint32_t changed = 0;
  approx = false;
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t left = levels[i] >> 4, right = levels[i] & 0x0F;
    // The calibration table defines every level itself: ink i is level 15 - i.
    const uint8_t next = g_tuned ? static_cast<uint8_t>((15 - left) | ((15 - right) << 4))
                                 : static_cast<uint8_t>(kInkLevel[left] | (kInkLevel[right] << 4));
    if (front[i] != next) {
      changed++;
      approx = approx || (left > 0 && left < 15) || (right > 0 && right < 15);
    }
    front[i] = next;
  }
  return changed;
}

// mapGray16Image for one window: the window's rows are mapped across the full
// line width (the scan's column masking honors the window's x extent), so the
// caller must pass image rows that are current for the whole width of those
// rows. Rows outside the window are left untouched in the front buffer.
uint32_t mapGray16ImageWindow(const uint8_t* levels, const uint16_t winY, const uint16_t winH, bool& approx,
                              uint32_t& grayChanged) {
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const PanelGeometry geo = epdiyDriver().geometry();
  const uint32_t rowBytes = geo.width / 2;  // two 4-bit pixels per byte
  uint32_t changed = 0;
  uint32_t gray = 0;
  approx = false;
  for (uint16_t r = 0; r < winH; ++r) {
    uint8_t* frontRow = front + (static_cast<uint32_t>(winY) + r) * rowBytes;
    const uint8_t* levelsRow = levels + (static_cast<uint32_t>(winY) + r) * rowBytes;
    for (uint32_t i = 0; i < rowBytes; ++i) {
      const uint8_t left = levelsRow[i] >> 4, right = levelsRow[i] & 0x0F;
      const uint8_t next = g_tuned ? static_cast<uint8_t>((15 - left) | ((15 - right) << 4))
                                   : static_cast<uint8_t>(kInkLevel[left] | (kInkLevel[right] << 4));
      if (frontRow[i] != next) {
        changed++;
        const bool grayTarget = (left > 0 && left < 15) || (right > 0 && right < 15);
        approx = approx || grayTarget;
        if (grayTarget) ++gray;
      }
      frontRow[i] = next;
    }
  }
  grayChanged = gray;
  return changed;
}

// How a frame reaches the glass. Overlay drives only the pixels the gray masks
// changed with the mode displayGray() chose.
enum class Draw : uint8_t {
  Gc16Reinforced,  // trimmed transitions with gentle black/white same-color reinforcement
  Gc16All,      // every pixel, unchanged ones included: cleans residue, flashes
  Clean,        // black/white clear cycles, then every pixel from white (vendor's deep clean)
  Tuned,        // calibration table: changed pixels cleared to white, then driven to their level
  TunedClean,   // clear cycles, then every pixel from white with the calibration table
  Du,           // changed pixels driven straight to black/white: a few frames, grey lands as its nearest tone
  Overlay,      // the gray masks' pixels with the mode displayGray() chose (GC16 or GL16)
};

// Which pass a B/W request wants. `changed` counts 8-pixel groups of `total`;
// false when the glass already shows the frame and nothing needs driving.
bool planDraw(const RefreshMode mode, const uint32_t changed, const uint32_t total, Draw& how) {
  how = mode == RefreshMode::Full ? Draw::Clean : mode == RefreshMode::Half ? Draw::Gc16All : Draw::Gc16Reinforced;
  if (g_resyncPending) {
    how = Draw::Gc16All;
    g_resyncPending = false;
    return true;
  }
  if (mode != RefreshMode::Fast) return true;
  // CrossPoint's Half is its periodic and screen-change cleanup, so it drives
  // every pixel (the vendor firmware draws its GC16 that way too); driving only
  // the changed ones left traces of earlier DU frames in areas that stayed white.
  if (changed == 0 && g_glassMatchesFront) return false;  // nothing to drive
  if (changed <= total / kLargeChangeDivisor) {
    // A keypress or a list move changes a sliver of the screen; DU drives
    // those pixels in a few frames instead of sweeping the whole panel.
    how = Draw::Du;
  }
  return true;
}

// Which pass a 16-level image wants. `changed` counts 2-pixel bytes of
// `total`; false when the glass already shows the image. An approximated Du
// frame does not count: a zero-change request over one falls through to the
// initial whole-panel pass, which redraws the snapped grey edges exactly.
bool planGray16(const bool fast, const uint32_t changed, const uint32_t total, Draw& how) {
  how = g_tuned ? (fast ? Draw::Tuned : Draw::TunedClean) : (fast ? Draw::Gc16Reinforced : Draw::Gc16All);
  if (g_resyncPending) {
    how = Draw::Gc16All;
    g_resyncPending = false;
  } else if (g_tuned && g_deepInk) {
    how = Draw::TunedClean;
  } else if (fast && changed == 0 && g_glassMatchesFront && !g_grayApprox) {
    return false;  // already on the glass
  } else if (fast && changed > 0 && changed <= total / kLargeChangeDivisor) {
    // Same small-change rule as planDraw(): interactive edits take DU on the
    // changed pixels, and grey targets snap to their nearest tone until a
    // whole-panel pass redraws them.
    how = Draw::Du;
  }
  return true;
}

// Deferred refresh (see the member displayStart/displayFinish): wait out a
// pass in flight; queuePass (below) stages the next one for the worker task.
void waitPass();

bool drawFront(Draw how, const bool grayApprox = false, const EpdRect* window = nullptr,
               const EpdDrawMode overlayMode = MODE_GC16) {
  const int64_t startUs = esp_timer_get_time();
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
  const bool railsHot = g_railsHotUntilUs.load() > startUs;
  if (!railsHot) epd_poweron();
  g_passActive.store(true);
#else
  epd_poweron();
#endif
  const float ambient = epd_ambient_temperature();
  const int temperature =
      (ambient > 0.0f && ambient < 50.0f) ? static_cast<int>(ambient) : FREEINK_EPDIY_CONFIG().temperatureC;
  // An unknown panel needs the clear-and-from-white sequence whatever the
  // planner picked: the built-in table drives every pixel to a known state,
  // and the Clean bookkeeping then records the converged glass exactly.
  // Window entries refuse unknown panels up front and every display entry
  // waits out the previous pass before staging, so a window pass can never
  // run against this branch; a future entry that stages without waiting
  // must keep that invariant or re-check g_panelKnown itself.
  if (!g_panelKnown) how = Draw::Clean;
  // The trimmed table reinforces same-color endpoints; cleanup keeps the full erase/redraw table.
  const EpdWaveform* fast = my_waveform_fast();
  // The stock DU mode sweeps 20 phases (~420 ms measured); the short DU table
  // drives the same black/white endpoints in 8, which interactive edits need.
  const EpdWaveform* shortDu = my_waveform_short_du();
  const EpdWaveform* waveform = how == Draw::Du && shortDu
                                     ? shortDu
                                     : how == Draw::Gc16Reinforced && fast ? fast : &MY_WAVEFORM;
#ifdef MY_WAVEFORM_HAS_TUNED
  if ((how == Draw::Tuned || how == Draw::TunedClean) && my_waveform_tuned()) waveform = my_waveform_tuned();
#endif
  epd_hl_waveform(&g_hl, waveform);
  const auto run = [&]() -> enum EpdDrawError {
    switch (how) {
      case Draw::Tuned:
        return window != nullptr ? epd_hl_update_window(&g_hl, MODE_GC16, temperature, *window)
                                 : epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::TunedClean: {
        const enum EpdDrawError cleared = epd_clear_checked();
        return cleared == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : cleared;
      }
      case Draw::Du:
        return window != nullptr ? epd_hl_update_window(&g_hl, MODE_DU, temperature, *window)
                                  : epd_hl_update_screen(&g_hl, MODE_DU, temperature);
      case Draw::Gc16Reinforced:
        // Only the trimmed table has gentle diagonals; retain differential fallback on allocation failure.
        return fast ? epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature)
                    : epd_hl_update_screen(&g_hl, MODE_GC16, temperature);
      case Draw::Gc16All:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::Clean: {
        const enum EpdDrawError cleared = epd_clear_checked();
        return cleared == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : cleared;
      }
      case Draw::Overlay:
        return epd_hl_update_screen(&g_hl, overlayMode, temperature);
    }
    return EPD_DRAW_SUCCESS;
  };
  enum EpdDrawError err = run();
  if (err & EPD_DRAW_EMPTY_LINE_QUEUE) {
    // A line-stream fault aborts the waveform partway, leaving pixels half
    // driven. EPDiy only records a frame as drawn when it succeeds, so running
    // it again drives the same pixels from their recorded level to the target.
    LOG_ERR(TAG, "line stream fault; redrawing frame");
    err = run();
    // Still failing: drive every pixel on the next frame.
    if (err != EPD_DRAW_SUCCESS) g_resyncPending = true;
  }
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
  // A successful DU pass holds the rails for the burst window (skip the next
  // interactive pass's power-up ramp); every other outcome drops them now.
  if (how == Draw::Du && err == EPD_DRAW_SUCCESS) {
    g_railsHotUntilUs.store(esp_timer_get_time() + kDuBurstWindowUs);
  } else {
    epd_poweroff();
    g_railsHotUntilUs.store(0);
  }
  g_passActive.store(false);
#else
  // Leaving the TPS65185 rails up between frames holds VCOM on the glass, which
  // EPDiy advises against, so they are dropped after every frame.
  epd_poweroff();
#endif
  static const char* const kDrawNames[] = {"GC16 reinforced", "GC16 all", "clean", "tuned", "tuned clean", "DU",
                                           "overlay"};
  const char* waveName = how == Draw::Du ? "short" : how == Draw::Gc16Reinforced && fast ? "trimmed" : "full";
  LOG_INF(TAG, "%s%s frame: %lld ms waveform=%s skipped=%d result=0x%x", kDrawNames[static_cast<uint8_t>(how)],
          window != nullptr ? " window" : "",
          static_cast<long long>((esp_timer_get_time() - startUs) / 1000),
          waveName, epd_last_leading_skip(),
          static_cast<unsigned>(err));
  if (window == nullptr) {
    // Panel-wide bookkeeping: only a full pass speaks for the whole glass.
    // A window pass drove just its rows, so it neither re-establishes a
    // panel-wide match nor clears a panel-wide approximation.
    g_glassMatchesFront = err == EPD_DRAW_SUCCESS;
    // A Du frame that snapped grey targets to their nearest tone left the
    // glass approximating the front buffer; record that (a later unchanged
    // request then converges instead of skipping) and keep the match false.
    if (err == EPD_DRAW_SUCCESS) g_grayApprox = how == Draw::Du && grayApprox;
    if (g_grayApprox) g_glassMatchesFront = false;
    if (err == EPD_DRAW_SUCCESS) g_deepInk = how == Draw::Gc16All || how == Draw::Clean;
  }
  // An interrupted waveform leaves the optical state unknown: clear again next time.
  g_panelKnown = err == EPD_DRAW_SUCCESS;
  if (err != EPD_DRAW_SUCCESS) LOG_ERR(TAG, "EPDiy update failed: 0x%x", static_cast<unsigned>(err));
  return err == EPD_DRAW_SUCCESS;
}

// One pass in flight at a time: the displayStart()/displayGray16ImageStart()
// entries stage the frame into EPDiy's front buffer inline and hand the
// waveform to this pinned worker, so the UI loop keeps polling input while the
// panel scans; displayFinish() drains the flight. The facade serializes
// display calls, so this task's queue has a single producer.
constexpr int kPassStackSize = 4096;
constexpr int kPassTimeoutMs = 10000;
TaskHandle_t g_passTask = nullptr;
SemaphoreHandle_t g_passDone = nullptr;
volatile bool g_passInFlight = false;
Draw g_queuedDraw = Draw::Gc16All;
bool g_queuedGrayApprox = false;
EpdRect g_queuedWindow = {0, 0, 0, 0};
bool g_queuedWindowed = false;

void epdiyPassTask(void*) {
  for (;;) {
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
    // While the rails are held for a burst, wait only the rest of the window:
    // if no follow-up pass arrives, drop them here (drawFront only arms). The
    // deadline is re-read at wake — an inline caller may have re-armed it — and
    // a live pass (g_passActive) always wins over the drop.
    const int64_t nowUs = esp_timer_get_time();
    const int64_t deadlineUs = g_railsHotUntilUs.load();
    const TickType_t wait = deadlineUs > nowUs ? pdMS_TO_TICKS((deadlineUs - nowUs) / 1000 + 1) : portMAX_DELAY;
    if (ulTaskNotifyTake(pdTRUE, wait) == 0) {
      if (!g_passActive.load() && esp_timer_get_time() >= g_railsHotUntilUs.load()) {
        epd_poweroff();
        g_railsHotUntilUs.store(0);
      }
      continue;
    }
#else
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#endif
    drawFront(g_queuedDraw, g_queuedGrayApprox, g_queuedWindowed ? &g_queuedWindow : nullptr);
    g_passInFlight = false;  // before the give, so the next queue waits on the semaphore
    xSemaphoreGive(g_passDone);
  }
}

bool ensurePassTask() {
  if (g_passTask) return true;
  g_passDone = xSemaphoreCreateBinary();
  if (!g_passDone) return false;
  if (xTaskCreatePinnedToCore(epdiyPassTask, "epdiy_pass", kPassStackSize, nullptr, 2, &g_passTask, 0) != pdPASS) {
    vSemaphoreDelete(g_passDone);
    g_passDone = nullptr;
    return false;
  }
  return true;
}

// Block until an in-flight pass finishes. The worker gives a token after
// every pass, waited or not; the loop drains a stale one so a completed
// pass can't satisfy the wait for a live one. On timeout the flight stays
// pending (later waits retry) and a resync is forced once the hardware
// recovers, rather than corrupting a scan that may still be running.
void waitPass() {
  while (g_passInFlight) {
    if (xSemaphoreTake(g_passDone, pdMS_TO_TICKS(kPassTimeoutMs)) != pdTRUE) {
      LOG_ERR(TAG, "deferred pass timed out; forcing a resync");
      g_resyncPending = true;
      g_glassMatchesFront = false;
      return;
    }
  }
}

// Hand a planned pass to the worker. False (and nothing drawn) when the task
// could not be created; callers then fall back to the blocking path.
bool queuePass(Draw how, bool grayApprox, const EpdRect* window = nullptr) {
  waitPass();
  if (!ensurePassTask()) return false;
  g_queuedDraw = how;
  g_queuedGrayApprox = grayApprox;
  g_queuedWindowed = window != nullptr;
  if (window != nullptr) g_queuedWindow = *window;
  g_passInFlight = true;
  xTaskNotifyGive(g_passTask);
  return true;
}

}  // namespace

EpdiyDriver::EpdiyDriver(const EpdiyConfig& cfg) : _cfg(cfg) {}

PanelGeometry EpdiyDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

int EpdiyDriver::temperature() const {
  const float t = epd_ambient_temperature();
  return (t > 0.0f && t < 50.0f) ? static_cast<int>(t) : _cfg.temperatureC;
}

void EpdiyDriver::begin(EpdBus& bus) {
  (void)bus;
  if (_ready) return;
  buildExpand();
  epd_init(_cfg.board, _cfg.display, _cfg.initOptions);
  if (_cfg.vcomMv > 0) epd_set_vcom(static_cast<uint16_t>(_cfg.vcomMv));
  // Native scan order; the host renders in the panel's own 1216x684 frame.
  epd_set_rotation(EPD_ROT_LANDSCAPE);
  if (g_hl.front_fb == nullptr) {
    g_hl = epd_hl_init(_cfg.waveform ? _cfg.waveform : _cfg.display->default_waveform);
  }
  // Skip leading phases only when none of the selected transitions drive a pixel.
  epd_set_leading_skip(true);
  const uint32_t planeBytes = geometry().bufferSize;
  if (_lsb == nullptr) _lsb = static_cast<uint8_t*>(heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM));
  if (_msb == nullptr) _msb = static_cast<uint8_t*>(heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM));
  if (_lsb) memset(_lsb, 0, planeBytes);
  if (_msb) memset(_msb, 0, planeBytes);
  if (!ensurePassTask()) LOG_ERR(TAG, "pass task unavailable; refreshes stay blocking");
  _ready = g_hl.front_fb != nullptr;
}

void EpdiyDriver::deepSleep(EpdBus& bus) {
  (void)bus;
  waitPass();
  if (!_ready) return;
  epd_poweroff();
  epd_deinit();
  _ready = false;
  // epd_hl_init() hands the next begin() a white front buffer while the glass
  // still holds the sleep image, so the optical baseline is unknown again.
  g_panelKnown = false;
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
  g_railsHotUntilUs = 0;
#endif
}

void EpdiyDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;  // EPDiy's highlevel state keeps the previous frame
  (void)turnOff;  // always powered off after the waveform
  waitPass();
  if (!_ready || fb == nullptr) return;
  const uint32_t changed = expandFrame(fb);
  _lastBaseMode = modeFor(mode);
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return;
  drawFront(how);
}

bool EpdiyDriver::supportsAsyncDisplay() const { return g_passTask != nullptr; }

bool EpdiyDriver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
  // Power-down sequencing stays on the caller: it has to complete before the
  // caller's next step, so deferring it buys nothing.
  if (turnOff) {
    display(bus, fb, prev, mode, turnOff);
    return false;
  }
  waitPass();
  if (!_ready || fb == nullptr) return false;
  const uint32_t changed = expandFrame(fb);
  _lastBaseMode = modeFor(mode);
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return false;
  if (queuePass(how, /*grayApprox=*/false)) return true;
  drawFront(how);  // no worker: complete inline, as a false return promises
  return false;
}

void EpdiyDriver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  (void)bus;
  (void)fb;  // EPDiy keeps its own front buffer; the host frame is not re-read
  waitPass();
}

void EpdiyDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
  if (_lsb && lsb) memcpy(_lsb, lsb, geometry().bufferSize);
}

void EpdiyDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
  if (_msb && msb) memcpy(_msb, msb, geometry().bufferSize);
}

void EpdiyDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                           uint16_t numRows) {
  (void)bus;
  uint8_t* dst = plane == GrayPlane::Lsb ? _lsb : _msb;
  if (!dst || !rows) return;
  const PanelGeometry g = geometry();
  if (yStart >= g.height) return;
  if (numRows > g.height - yStart) numRows = g.height - yStart;
  memcpy(dst + static_cast<uint32_t>(yStart) * g.widthBytes, rows, static_cast<size_t>(numRows) * g.widthBytes);
}

void EpdiyDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                              bool factoryMode) {
  (void)bus;
  (void)fb;  // the base page is already in EPDiy's framebuffer from display()
  (void)turnOff;
  (void)lut;
  (void)factoryMode;
  waitPass();
  if (!_ready || !_lsb || !_msb) return;
  const PanelGeometry g = geometry();
  uint8_t* dst = epd_hl_get_framebuffer(&g_hl);
  for (uint32_t i = 0; i < g.bufferSize; ++i) {
    const uint8_t l = _lsb[i], m = _msb[i];
    if ((l | m) == 0) continue;
    for (int bit = 0; bit < 8; ++bit) {
      const uint8_t mask = 0x80 >> bit;
      if (!((l | m) & mask)) continue;
      const uint8_t level = (l & mask) ? kDark : kLight;
      const uint32_t px = i * 8 + bit;
      uint8_t& cell = dst[px / 2];
      cell = (px & 1) ? static_cast<uint8_t>((cell & 0x0F) | (level << 4)) : static_cast<uint8_t>((cell & 0xF0) | level);
    }
  }
  // A clean (GC16) base keeps its mode; otherwise GL16 moves only the gray pixels.
  drawFront(Draw::Overlay, /*grayApprox=*/false, nullptr,
            _lastBaseMode == MODE_GC16 ? MODE_GC16 : MODE_GL16);
}

bool EpdiyDriver::setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) {
  (void)bus;
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!_ready) return false;
  waitPass();  // never rebuild a table a queued pass may read
  if (!paths) {
    g_tuned = false;
    return true;
  }
  // The image's level l is EPDiy level 15 - l.
  my_tuned_level_t levels[16];
  for (int ink = 0; ink < 16; ++ink) levels[15 - ink] = {paths[ink][0], paths[ink][1], paths[ink][2]};
  if (my_waveform_tuned_set(levels) == 0) return false;
  memcpy(g_tunedPaths, paths, sizeof(g_tunedPaths));
  g_tuned = true;
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::getGray16Levels(uint8_t (*paths)[3]) const {
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!_ready || !paths) return false;
  if (!g_tuned) {
    my_tuned_level_t levels[16];
    my_waveform_tuned_defaults(levels);
    for (int ink = 0; ink < 16; ++ink) {
      paths[ink][0] = levels[15 - ink].black;
      paths[ink][1] = levels[15 - ink].pull;
      paths[ink][2] = levels[15 - ink].clear;
    }
    return true;
  }
  memcpy(paths, g_tunedPaths, sizeof(g_tunedPaths));
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::displayGray16Image(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast) {
  (void)bus;
  (void)turnOff;  // the rails are always dropped after a frame
  waitPass();
  if (!_ready || !levels) return false;
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx);
  Draw how;
  if (!planGray16(fast, changed, geometry().bufferSize * 4, how)) return true;
  const bool duApprox = how == Draw::Du && approx;
  // The renderer falls back to its B/W frame on false, which would draw over a
  // gray image the glass already shows exactly or as an accepted approximation.
  const bool shown = drawFront(how, duApprox);
  return shown && (g_glassMatchesFront || duApprox);
}

bool EpdiyDriver::displayGray16ImageStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool* consumed) {
  (void)bus;
  // The rails are always dropped inside the pass (see the blocking variant), so
  // turnOff needs no caller-side sequencing here and never blocks deferral.
  (void)turnOff;
  waitPass();
  if (!_ready || !levels) {
    if (consumed) *consumed = false;
    return false;
  }
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx);
  Draw how;
  if (!planGray16(fast, changed, geometry().bufferSize * 4, how)) {
    if (consumed) *consumed = true;  // the glass already shows it
    return false;
  }
  const bool duApprox = how == Draw::Du && approx;
  if (queuePass(how, duApprox)) {
    if (consumed) *consumed = true;
    return true;
  }
  const bool shown = drawFront(how, duApprox);  // no worker: complete inline, as a false return promises
  if (consumed) *consumed = shown && (g_glassMatchesFront || duApprox);
  return false;
}

bool EpdiyDriver::supportsGray16ImageWindow() const {
  return _ready;
}

bool EpdiyDriver::displayGray16ImageWindowStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast,
                                                uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool* consumed) {
  (void)bus;
  (void)turnOff;  // the rails drop inside the pass, as in the blocking variant
  (void)fast;     // a window request is by construction a fast interactive edit
  waitPass();
  const PanelGeometry geo = geometry();
  if (x >= geo.width || y >= geo.height || w == 0 || h == 0) {
    if (consumed) *consumed = false;
    return false;
  }
  if (x + w > geo.width) w = geo.width - x;
  if (y + h > geo.height) h = geo.height - y;
  if (!_ready || !levels || !g_panelKnown || g_resyncPending || (g_tuned && g_deepInk)) {
    // An unknown panel state, a pending resync or deep-ink cleanup wants a
    // whole-panel pass; let the caller take the full path that handles it.
    if (consumed) *consumed = false;
    return false;
  }
  bool approx = false;
  uint32_t grayChanged = 0;
  const uint32_t changed = mapGray16ImageWindow(levels, y, h, approx, grayChanged);
  if (changed == 0 && g_glassMatchesFront && !g_grayApprox) {
    if (consumed) *consumed = true;  // the glass already shows the window
    return false;
  }
  const EpdRect window = {x, y, w, h};
  // Du has only black/white endpoints, so it snaps the window's true grey
  // chrome to black/white and leaves it there — no whole-panel pass runs
  // mid-typing to converge the approximation — so grey-heavy window diffs
  // (see kWindowTunedGrayRatio) drive the exact Tuned pass on their rows.
  const Draw how = g_tuned && approx && grayChanged * kWindowTunedGrayRatio > changed ? Draw::Tuned : Draw::Du;
  const bool duApprox = how == Draw::Du && approx;
  if (queuePass(how, duApprox, &window)) {
    if (consumed) *consumed = true;
    return true;
  }
  const bool shown = drawFront(how, duApprox, &window);
  // The inline draw already put the window on the glass; the panel-wide
  // match flag may legitimately still be false (an earlier approximation), so
  // success here speaks only for the window.
  if (consumed) *consumed = shown;
  return false;
}

void EpdiyDriver::requestResync(uint8_t settlePasses) {
  // One full GC16 pass already drives every pixel to its target here.
  (void)settlePasses;
  g_resyncPending = true;
}

void EpdiyDriver::skipInitialResync() { g_resyncPending = false; }

PanelDriver& epdiyDriver() {
  static EpdiyDriver driver(FREEINK_EPDIY_CONFIG());
  return driver;
}

}  // namespace freeink

#endif  // FREEINK_DRIVER_EPDIY
