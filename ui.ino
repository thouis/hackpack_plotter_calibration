#pragma region UI

#define UI_MENU_FILES 0
#define UI_MENU_SIZE  1
#define UI_MENU_STYLE 2

void applyCanvasPreset(uint8_t sizePreset) {
  switch (sizePreset) {
  case 0:
    Canvas.canvasWidth = SMALL_WIDTH - 80;
    Canvas.drawWidth = SMALL_DRAW_SIZE;
    Canvas.drawHeight = SMALL_DRAW_SIZE;
    Canvas.drawCenterY = SMALL_CENTER_Y;
    Plotter.initStringLengths[0] = SMALL_INIT;
    Plotter.initStringLengths[1] = SMALL_INIT;
    break;
  case 1:
    Canvas.canvasWidth = MED_WIDTH - 80;
    Canvas.drawWidth = MED_DRAW_SIZE;
    Canvas.drawHeight = MED_DRAW_SIZE;
    Canvas.drawCenterY = MED_CENTER_Y;
    Plotter.initStringLengths[0] = MED_INIT;
    Plotter.initStringLengths[1] = MED_INIT;
    break;
  case 2:
    Canvas.canvasWidth = LARGE_WIDTH - 80;
    Canvas.drawWidth = LARGE_DRAW_SIZE;
    Canvas.drawHeight = LARGE_DRAW_SIZE;
    Canvas.drawCenterY = LARGE_CENTER_Y;
    Plotter.initStringLengths[0] = LARGE_INIT;
    Plotter.initStringLengths[1] = LARGE_INIT;
    break;
  default:
    break;
  }
}

uint32_t colorForCanvasPreset(uint8_t sizePreset, uint8_t intensity) {
  switch (sizePreset) {
  case 0:
    return pixels.Color(0, intensity, 0);
  case 1:
    return pixels.Color(intensity, 180, 0);
  case 2:
    return pixels.Color(intensity, 0, 0);
  default:
    return pixels.Color(0, 0, 0);
  }
}

uint8_t getUiMenuMode() {
  if (UI.cursorPos < FILE_NUM) return UI_MENU_FILES;
  if (UI.cursorPos == FILE_NUM) return UI_MENU_SIZE;
  return UI_MENU_STYLE;
}

void commitInitialStringLengthsFromPreset() {
  // Size preset is locked after the first file selection; it does not change
  // on restart(). The robot is expected to be powered off between drawings.
  if (stringLengthsSet) return;
  stringLengthsSet = true;
  applyCanvasPreset(Canvas.setSize);
}

void flashSelectedFileLed(uint8_t fileIndex) {
  for (uint8_t i = 0; i < 3; i++) {
    clearPixels();
    pixels.setPixelColor(fileIndex + LED_FILE_OFFSET,
                         pixels.Color(LED_SELECT_FLASH_R, LED_SELECT_FLASH_G, LED_SELECT_FLASH_B));
    pixels.show();
    delay(UI_SELECT_FLASH_MS);
    pixels.setPixelColor(fileIndex + LED_FILE_OFFSET, pixels.Color(0, 0, 0));
    pixels.show();
    delay(UI_SELECT_FLASH_MS);
  }
}

void renderUiCursor() {
  uint8_t mode = getUiMenuMode();
  pixels.clear();

  if (mode == UI_MENU_FILES) {
    int col = 255 * (0.5 + 0.5 * sin(millis() / 300.0));
    pixels.setPixelColor(UI.cursorPos + LED_FILE_OFFSET, pixels.Color(col, 0, col));
  } else if (mode == UI_MENU_SIZE) {
    int col = 255;
    pixels.setPixelColor(LED_SIZE_ICON, colorForCanvasPreset(Canvas.setSize, col));
  } else {
    int col = 255;
    switch (penStyle) {
    case 0:
      pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(col, 0, 0));
      break;
    case 1:
      pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(0, col, 0));
      break;
    case 2:
      pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(0, 0, col));
      break;
    case 3:
      pixels.setPixelColor(LED_STYLE_ICON, pixels.Color(col, col, col));
      break;
    default:
      break;
    }
  }
  pixels.show();
}

void handleUiSelection() {
  uint8_t mode = getUiMenuMode();

  if (mode == UI_MENU_SIZE) {
    Canvas.setSize = (Canvas.setSize + 1) % 3;
    return;
  }

  if (mode == UI_MENU_STYLE) {
    penStyle = (penStyle + 1) % 4;
    return;
  }

  UI.pWasPressed = false;
  UI.selectMode = false;
  flashSelectedFileLed(UI.cursorPos);
  commitInitialStringLengthsFromPreset();
}

// Enters this loop first. Prompts users to the use buttons to select a file, or
// edit settings before running the plotter.
void runUI() {
  uint32_t lastLedUpdate = 0;
  redHoldFired = false;

  while (UI.selectMode) {
    redButton.loop();
    greenButton.loop();

    if (calibrationTick()) continue;

    if (redButton.isPressed()) {
      UI.sWasPressed = true;
      redPressStart = millis();
      redHoldFired = false;
    }

    if (UI.sWasPressed && !redHoldFired && (millis() - redPressStart >= calibrationHoldMs)) {
      redHoldFired = true;
      UI.sWasPressed = false; // suppress cursor-advance on release
      beginManualCalibration();
      continue;
    }

    if (buttonReleasedEvent(redButton, UI.sWasPressed)) {
      UI.cursorPos += 1;
      UI.cursorPos %= FILE_NUM + 2;
    }

    if (buttonReleasedEvent(greenButton, UI.pWasPressed)) {
      handleUiSelection();
    }

    if (millis() - lastLedUpdate >= UI_CURSOR_FPS_MS) {
      lastLedUpdate = millis();
      renderUiCursor();
    }
  }
}

#pragma endregion UI
