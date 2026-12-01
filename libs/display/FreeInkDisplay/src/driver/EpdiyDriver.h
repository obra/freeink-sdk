#pragma once

// Raw-parallel EPD driver over EPDiy (libs/display/epdiy, LGPL-3.0 submodule).
//
// Same panel class as LgfxEpdDriver (no on-glass controller; the MCU clocks
// every row through its LCD peripheral and an external PMIC makes the rails),
// for chips LovyanGFX does not drive, such as the ESP32-S31.
//
// Selection: compiled when FREEINK_DRIVER_EPDIY=1 (derived from the device).
// The board must supply `const EpdiyConfig& yourConfig();` in namespace freeink
// and build with -DFREEINK_EPDIY_CONFIG=yourConfig.
//
// The board config owns the EPDiy board definition (power sequencing, bus pins,
// pixel clock), the panel descriptor, VCOM and the base waveform (the epdiy
// module's my_waveform family). The driver owns the framebuffer conversion and
// the refresh policy:
//  - a differential update only drives pixels EPDiy's previous frame says
//    changed, so the first draw clears the glass and draws from white, and
//    full refreshes drive every pixel (the vendor firmware's sequence);
//  - a Fast frame that changes a sliver of the screen takes a short DU pass
//    on the changed pixels; larger changes keep the whole-panel GC16 tables,
//    where DU left ghosts;
//  - displayStart()/displayFinish() hand the waveform pass to a worker task so
//    the caller stays responsive (see supportsAsyncDisplay);
//  - 16-level images (displayGray16Image) are mapped into the front buffer and
//    drawn with GC16, or with a caller-calibrated table (setGray16Levels);
//    interactive edits can refresh just a window (displayGray16ImageWindowStart).

#include <EpdiyConfig.h>

#include "PanelDriver.h"

#if FREEINK_DRIVER_EPDIY

namespace freeink {

class EpdiyDriver : public PanelDriver {
 public:
  explicit EpdiyDriver(const EpdiyConfig& cfg);

  const char* controllerName() const override { return "EPDiy"; }
  uint32_t spiHz() const override { return 0; }  // EPDiy owns the LCD bus
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  bool usesExternalBus() const override { return true; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;

  // Deferred split: the frame is expanded into EPDiy's own front buffer inline
  // and the waveform pass runs on a pinned worker task, so the caller stays
  // responsive; displayFinish() drains it. True while a pass is in flight.
  bool supportsAsyncDisplay() const override;
  bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  void displayFinish(EpdBus& bus, const uint8_t* fb) override;

  // Overlay masks onto the B/W base the host displays first: LSB = dark gray,
  // MSB-only = light gray. Whole planes or strips.
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Separate, true, false, false};
  }
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;

  // Absolute 16-level images: fast drives the changed pixels; otherwise every
  // pixel (as Half). Window refresh drives only a rectangle of the last image.
  bool supportsGray16Image() const override { return true; }
  bool displayGray16Image(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast = false) override;
  bool displayGray16ImageStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool* consumed) override;
  bool supportsGray16ImageWindow() const override;
  bool displayGray16ImageWindowStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, uint16_t x,
                                      uint16_t y, uint16_t w, uint16_t h, bool* consumed) override;
  // Calibration. paths[l] = {frames toward black from white, frames back
  // toward white after them, frames toward white that clear the level};
  // paths[0] (white) holds the top-up for unchanged pixels instead: its first
  // number is the black frames a pixel that stays black gets, its second the
  // white frames one that stays white gets, and its third chooses the timing
  // (0: a level is drawn only after the clearing has ended; nonzero: a pixel
  // that was white is drawn while the others clear). While set, 16-level images are
  // drawn with a table built from these: a changed pixel is cleared to white,
  // then driven to its level. A clean (not fast) image, and the first one after
  // an every-pixel frame of the built-in table (the boot image, a Half or Full
  // B/W frame), is drawn from a cleared white screen.
  bool setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) override;
  bool getGray16Levels(uint8_t (*paths)[3]) const override;

  // The next B/W frame drives every pixel with GC16 (as Half).
  void requestResync(uint8_t settlePasses) override;
  void skipInitialResync() override;

 private:
  int temperature() const;

  const EpdiyConfig& _cfg;
  bool _ready = false;
  uint8_t* _lsb = nullptr;
  uint8_t* _msb = nullptr;
  enum EpdDrawMode _lastBaseMode = MODE_GL16;
};

PanelDriver& epdiyDriver();

}  // namespace freeink

#endif  // FREEINK_DRIVER_EPDIY
