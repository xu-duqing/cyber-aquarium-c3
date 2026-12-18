// ===========================================================================
// Aquarium_Espresso_C3 — ESP32-C3 + ST7789 (240x240) port of Aquarium_Espresso
// (the ESP32-S3 build in the folder next to this one).
//
// What the C3 gives up to fit, and why:
//
//   lighting   light.cpp is gone: no LED flicker, no surface caustics, no
//              shimmer. It touched all 76800 pixels every frame and the C3
//              (single core, 160MHz, no PSRAM) has no CPU or RAM to spare
//              for it. The backdrop is copied out of flash as-is; the fish
//              keep the depth-based water haze, which never needed the
//              lighting pass.
//   backdrop   REMOVED for the prism build. The baked tank photos (bg565.cpp,
//              ~1MB of RGB565 in flash) are gone; the tank is drawn on black.
//              Inside a beam-splitter cube a photo backdrop lights the whole
//              panel, and the fish stop reading as floating. See fbBackdrop()
//              in gfx.cpp and maskBorder() below.
//   SD card    the card fish (fish.png) needed a PSRAM decode buffer the
//              size of the source picture. Compiled out; the card slot in
//              the stocking stays empty.
//   second core  the S3 split every band across two cores; the C3 has one,
//              so the frame is drawn whole and a second task feeds it to
//              the panel while the next frame is simulated (see pusher()).
//   stocking   cut down to 16 fish from 28 (sim.h) - every fish costs
//              simulation and drawing time.
//   float      the C3 has no FPU, and a soft-float multiply-add measured
//              about 34 times an integer one, so everything that runs per
//              pixel, per sprite row or column, per bubble or per trail
//              point is fixed point. About 23 fps, against the S3's ~30.
//   REC        the serial screen-recorder went with it (it rode on the
//              camera library, which is not there for the C3).
//
// What is unchanged: all fish species and behaviour, the stocking console
// (SET/SHOW/RESET over serial, kept in NVS), bubbles, the surface
// reflections, and the ebi-fry secret.
//
// Wiring / panel options: lgfx_setup.h
// ===========================================================================
#include <esp_heap_caps.h>
#include "lgfx_setup.h"
#include "gfx.h"
#include "rig.h"
#include "sim.h"
#include "renderer.h"
#include "bubbles.h"
#include "plants.h"
#include "clione.h"
#include "critters.h"
#include "visitors.h"
#include "vortex.h"
#include "fastmath.h"
#include <Preferences.h>

extern uint32_t tRestore[2], tSeg[2], tExtra[2];

static LGFX tft;
static Sim  sim;

#define PERF_LOG 0     // 1: print frame timings every 5 s
#define FB_DUMP 0      // debug: DUMP sends the last frame over serial, BENCH times drawing
                       // one frame 30 times over, REC <n> streams the next n frames at a
                       // fixed 1/23 s step (0 for normal use)
#define VORTEX_PERF 0   // debug: print the effect's frame time to the console

// ---------------------------------------------------------------------------
// Serial console: choosing what goes in each of the five places (sim.h).
//
//   SET <1-5> <CODE>              one place, e.g. SET 1 GPY
//   SET ALL <C1> <C2> <C3> <C4> <C5>   all five, RND for "as usual"
//   SHOW                          what is set
//   RESET | CLEAR                 everything back to RND
//   HELP                          the codes
//   REBOOT                        restart, to see it
//   FX [TANK|VORTEX]              the whole-scene effect (saved, like SET)
//
// A set place takes any kind at all. Settings are kept in NVS and take effect
// at the next boot - the tank is never restocked under the viewer.
// ---------------------------------------------------------------------------
static Preferences prefs;
static SemaphoreHandle_t semFrame, semDone, semBand;   // see pusher()
static const char* PREF_NS = "aqesp";
static const char* PREF_KEY = "places";

// The whole-scene effect sits beside the stocking in NVS:
//   FX_TANK    the community aquarium (default)
//   FX_VORTEX  the Milkdrop Vortex toy (no fish, no sim: see vortex.cpp)
enum TankEffect : uint8_t { FX_TANK = 0, FX_VORTEX = 1 };
static uint8_t gEffect = FX_TANK;
static const char* effectName(uint8_t e) { return e == FX_VORTEX ? "VORTEX" : "TANK"; }

static void loadPlaces() {
  if (!prefs.begin(PREF_NS, true)) return;       // nothing saved yet
  uint8_t b[N_PLACES];
  if (prefs.getBytes(PREF_KEY, b, N_PLACES) == N_PLACES)
    for (int p = 0; p < N_PLACES; p++) gForce[p] = (b[p] < FC_COUNT) ? b[p] : FC_RND;
  prefs.end();
}

static void savePlaces() {
  prefs.begin(PREF_NS, false);
  prefs.putBytes(PREF_KEY, gForce, N_PLACES);
  prefs.end();
}

static void loadEffect() {
  if (!prefs.begin(PREF_NS, true)) return;
  uint8_t v = prefs.getUChar("fx", FX_TANK);
  prefs.end();
  gEffect = (v == FX_VORTEX) ? FX_VORTEX : FX_TANK;
}

static void saveEffect(uint8_t v) {
  prefs.begin(PREF_NS, false);
  prefs.putUChar("fx", v);
  prefs.end();
}

static void showPlaces() {
  static const char* const PLACE[N_PLACES] = {
    "neon tetra 3", "guppy 3", "guppy 2", "black tetra 2", "corydoras 1" };
  for (int p = 0; p < N_PLACES; p++)
    Serial.printf("  %d (%s): %s  %s\n", p + 1, PLACE[p], fishCodeName(gForce[p]),
                  fishCodeLabel(gForce[p]));
}

// EBI works but is not listed: it is the secret
static void showHelp() {
  Serial.print(R"(Aquarium Espresso (ESP32-C3)

Command:
 SET [SlotNum 1-5] [Species]

 e.g.
  SET 1 GPY

SET ALL [Slot1-Species] [Slot2-Species] [Slot3-Species] [Slot3-Species] [Slot4-Species] [Slot5-Species]

 e.g.
  SET ALL NEO GPY GPY BLK COR

Species:
 NEO:Neon Tetra
 GPY:Guppy
 EBI:Ebi-fry (drawn as a guppy strain)
 PUF:Green Puffer
 PLA:Platy
 PAN:Striped Panchax
 NOT:Nothobranchius
 LOA:Clown Loach
 CLO:Ocellaris Clown
 BET:Betta
 GOU:Blue Gourami
 RND:random (any of the above)

Stocking (16 fish, dealt at boot, never the same kind twice):
 Slot1:3  Slot2:3  Slot3:2  Slot4:2  Slot5:1
 Fixed:5 neons, the school at the back

Visitors (not stocked; they come and go on their own)
 VIS        call a random one now
 VIS SEA    the seahorse
 VIS OCT    the octopus
 VIS JEL    the jellyfish
 VIS OFF    send the current one away

Effects (whole scene, saved and take effect at the next boot)
 FX                 show the current effect
 FX TANK            the community tank (default)
 FX VORTEX          Milkdrop Vortex: LUT feedback rings, synthetic 128 BPM
)");
}

#if FB_DUMP
// REC <n>: the next n frames go out over serial as they are drawn, and the
// tank steps a fixed 1/23 s per frame while it does - sending a frame takes
// far longer than drawing one, so played back at 23 fps it moves as it does
// on the panel.
static int recLeft = 0;
static const float REC_DT = 1.0f / 23.0f;
#endif

static void runCommand(char* line) {
  char* tok[8];
  int n = 0;
  for (char* t = strtok(line, " \t\r"); t && n < 8; t = strtok(nullptr, " \t\r")) tok[n++] = t;
  if (n == 0) return;
  if (!strcasecmp(tok[0], "SET")) {
    if (n >= 2 && !strcasecmp(tok[1], "ALL")) {
      if (n != 2 + N_PLACES) {
        Serial.printf("ERROR: SET ALL needs %d codes, got %d\n", N_PLACES, n - 2);
        return;
      }
      uint8_t v[N_PLACES];
      for (int p = 0; p < N_PLACES; p++) {
        int c = fishCodeParse(tok[2 + p]);
        if (c < 0) { Serial.printf("ERROR: unknown code '%s' (HELP)\n", tok[2 + p]); return; }
        v[p] = (uint8_t)c;
      }
      memcpy(gForce, v, N_PLACES);
    } else {
      if (n != 3) { Serial.println("ERROR: SET <1-5> <CODE>"); return; }
      int p = atoi(tok[1]);
      if (p < 1 || p > N_PLACES) { Serial.println("ERROR: place must be 1-5"); return; }
      int c = fishCodeParse(tok[2]);
      if (c < 0) { Serial.printf("ERROR: unknown code '%s' (HELP)\n", tok[2]); return; }
      gForce[p - 1] = (uint8_t)c;
    }
    savePlaces();
    Serial.println("SET OK, REBOOT NOW...");
    Serial.flush();
    delay(200);
    ESP.restart();
  } else if (!strcasecmp(tok[0], "RESET") || !strcasecmp(tok[0], "CLEAR")) {
    for (int p = 0; p < N_PLACES; p++) gForce[p] = FC_RND;
    prefs.begin(PREF_NS, false);
    prefs.clear();
    prefs.end();
    Serial.println("RESET OK, REBOOT NOW...");
    Serial.flush();
    delay(200);
    ESP.restart();
  } else if (!strcasecmp(tok[0], "VIS")) {
    // the visitors are on a timer, and the first one is ten seconds after boot;
    // this is for looking at one without waiting out the interval
    if (n >= 2 && !strcasecmp(tok[1], "OFF")) visitorsSummon(-1);
    else if (n >= 2 && (!strcasecmp(tok[1], "OCT") || !strcasecmp(tok[1], "OCTOPUS"))) visitorsSummon(2);
    else if (n >= 2 && (!strcasecmp(tok[1], "JEL") || !strcasecmp(tok[1], "JELLY")
                        || !strcasecmp(tok[1], "JELLYFISH"))) visitorsSummon(3);
    else if (n >= 2 && (!strcasecmp(tok[1], "SEA") || !strcasecmp(tok[1], "SEAHORSE"))) visitorsSummon(1);
    else visitorsSummon(0);
    Serial.printf("VISITOR %s st=%d\n", visitorName(), visitorState());
  } else if (!strcasecmp(tok[0], "FX")) {
    if (n < 2) {
      Serial.printf("EFFECT %s\n", effectName(gEffect));
    } else {
      uint8_t v;
      if (!strcasecmp(tok[1], "TANK") || !strcasecmp(tok[1], "0")) v = FX_TANK;
      else if (!strcasecmp(tok[1], "VORTEX") || !strcasecmp(tok[1], "1")) v = FX_VORTEX;
      else { Serial.println("ERROR: FX TANK | FX VORTEX"); return; }
      saveEffect(v);
      Serial.println("FX OK, REBOOT NOW...");
      Serial.flush();
      delay(200);
      ESP.restart();
    }
  } else if (!strcasecmp(tok[0], "SHOW")) {
    showPlaces();
    Serial.printf("EFFECT %s\n", effectName(gEffect));
    // the visitors are not part of the stocking, so they get their own line
    Serial.printf("VISITOR %s st=%d wait=%.1f\n",
                  visitorName(), visitorState(), visitorWait());
  } else if (!strcasecmp(tok[0], "HELP")) {
    showHelp();
#if FB_DUMP
  } else if (!strcasecmp(tok[0], "DUMP")) {
    // the frame last sent, in panel byte order (FB always is)
    xSemaphoreTake(semDone, portMAX_DELAY);
    Serial.print("FBDUMP\n");
    Serial.write((const uint8_t*)FB, (size_t)FB_W * FB_H * 2);
    Serial.flush();
    xSemaphoreGive(semDone);
  } else if (!strcasecmp(tok[0], "REC")) {
    recLeft = (n >= 2) ? atoi(tok[1]) : 690;
    Serial.printf("REC %d\n", recLeft);
  } else if (!strcasecmp(tok[0], "BENCH")) {
    // the same frame drawn 30 times over, for comparing drawing changes
    // without the tank's own variation in the way
    xSemaphoreTake(semDone, portMAX_DELAY);
    tSeg[0] = tSeg[1] = tExtra[0] = tExtra[1] = 0; tRestore[0] = 0;
    const uint32_t t0 = micros();
    for (int i = 0; i < 30; i++) renderBand(sim, 0, SCR_H);
    const uint32_t t1 = micros();
    Serial.printf("BENCH draw %.2f ms (bg %.2f seg %.2f fin %.2f)\n",
                  (t1 - t0) / 30000.0f, tRestore[0] / 30000.0f,
                  (tSeg[0] + tSeg[1]) / 30000.0f, (tExtra[0] + tExtra[1]) / 30000.0f);
    xSemaphoreGive(semDone);
#endif
  } else if (!strcasecmp(tok[0], "REBOOT")) {
    Serial.println("rebooting");
    Serial.flush();
    ESP.restart();
  } else {
    Serial.printf("ERROR: unknown command '%s' (HELP)\n", tok[0]);
  }
}

static void pollConsole() {
  static char buf[96];
  static int len = 0;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) { buf[len] = 0; runCommand(buf); len = 0; }
    } else if (len < (int)sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }
}

// On an ebi-fry boot the tank says so, once, as it comes up: the screen goes
// black with a title card for a few seconds, then the tank fades in. The text
// is drawn straight into the frame buffer through a sprite that wraps it,
// after each band has been byte-swapped for the panel - the sprite keeps its
// pixels in that same order.
static LGFX_Sprite secretText;
static float secretT = -1.0f;                  // seconds shown so far; <0: none
static const float SECRET_HOLD = 2.0f;         // the card
static const float SECRET_FADE = 0.5f;         // then the tank comes up out of black

// the fade back in from black
static void fadeSecret(int y0, int y1) {
  if (secretT < SECRET_HOLD) return;
  const int keep = (int)(32.0f * (secretT - SECRET_HOLD) / SECRET_FADE);
  if (keep >= 32) return;
  uint16_t* p = FB + (size_t)y0 * FB_W;
  for (size_t i = 0, n = (size_t)(y1 - y0) * FB_W; i < n; i++)
    p[i] = sw16(blend565(0, sw16(p[i]), keep));
}

// then the black card and its two lines, straight into FB through a sprite
// that keeps panel byte order, as FB does
static void drawSecret(int y0, int y1) {
  if (secretT >= SECRET_HOLD) return;
  secretText.setClipRect(0, y0, FB_W, y1 - y0);
  secretText.fillRect(0, y0, FB_W, y1 - y0, TFT_BLACK);
  secretText.setTextDatum(middle_center);
  // anti-aliased fonts, at their own sizes - a scaled-up bitmap font is all
  // stair-steps
  secretText.setTextColor(TFT_WHITE, TFT_BLACK);
  secretText.setTextSize(1);
  secretText.setFont(&fonts::DejaVu24);
  secretText.drawString("Secrets Appeared", FB_W / 2, FB_H / 2 - 36);
  secretText.setFont(&fonts::DejaVu56);
  const int w = secretText.textWidth("EBI-FRY");
  if (w > FB_W - 16) secretText.setTextSize((float)(FB_W - 16) / w);
  secretText.drawString("EBI-FRY", FB_W / 2, FB_H / 2 + 20);
  secretText.setTextSize(1);
  secretText.clearClipRect();
}

// There is no tap input on this build, so the tank startles itself now and
// then to keep the dart / turn / flare behaviour visible.
static float autoTap = 4.0f;

// The frame goes out in bands. The SPI peripheral only starts a transfer
// asynchronously when it fits one hardware descriptor run (32KB); a larger one
// falls back to a blocking chunk loop. 240x48x2 = 23040 B stays under that.
static const int BANDS = 5;

// ---------------------------------------------------------------------------
// One core, so the frame is drawn whole and then handed to this task, which
// feeds it to the panel a band at a time and sleeps while each one is on the
// wire. The sketch's loop simulates the next frame meanwhile - the simulation
// never touches FB - so the ~15ms the frame takes to shift out at 80MHz hides
// behind it, and no fish has to be set up twice for straddling a band seam
// (which the old draw-a-band-while-the-last-one-transfers scheme did to
// almost every fish). And as each band leaves, the sketch can already start
// on those rows of the next frame (semBand) - the backdrop and the bubbles,
// which go behind everything else.
// ---------------------------------------------------------------------------

static void pusher(void*) {
  for (;;) {
    xSemaphoreTake(semFrame, portMAX_DELAY);
    tft.startWrite();
    for (int b = 0; b < BANDS; b++) {
      const int y0 = b * SCR_H / BANDS;
      const int y1 = (b + 1) * SCR_H / BANDS;
      tft.pushImageDMA(0, y0, FB_W, y1 - y0,
                       (lgfx::swap565_t*)(FB + (size_t)y0 * FB_W));
      while (tft.dmaBusy()) vTaskDelay(1);
      xSemaphoreGive(semBand);                 // these rows are free again
    }
    tft.endWrite();
    xSemaphoreGive(semDone);
  }
}

// --- prism mask: keep the outer 10 px black ---------------------------------
// The 1.54" panel lights 27.72 mm across; the beam-splitter cube is 25.4 mm.
// The 1.16 mm rim that sticks out past the glass is watched directly, and a lit
// border around the cube is what gives the trick away. Forcing those rows and
// columns to black keeps every lit pixel inside the prism footprint - 220x220
// instead of 240x240 - at the cost of one memset pass over the border.
static const int MASK_INSET = 10;    // (240 - 220) / 2

static void maskBorder() {
  const size_t rowBytes = (size_t)FB_W * sizeof(uint16_t);
  for (int y = 0; y < MASK_INSET; y++)
    memset(FB + (size_t)y * FB_W, 0, rowBytes);
  for (int y = FB_H - MASK_INSET; y < FB_H; y++)
    memset(FB + (size_t)y * FB_W, 0, rowBytes);
  const size_t sideBytes = (size_t)MASK_INSET * sizeof(uint16_t);
  for (int y = MASK_INSET; y < FB_H - MASK_INSET; y++) {
    uint16_t* r = FB + (size_t)y * FB_W;
    memset(r, 0, sideBytes);
    memset(r + FB_W - MASK_INSET, 0, sideBytes);
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\npixel-aquarium / ESP32-C3 + ST7789");

  fastMathInit();

  const bool artRam = allocArtRam();
  Serial.printf("sprite RAM: %s\n", artRam ? "ok" : "flash fallback");

  tft.init();
  tft.setRotation(0);              // 1.54" square panel: 240x240, no rotation
  tft.setColorDepth(16);
  tft.fillScreen(0);
#if PIN_TFT_BLK >= 0
  pinMode(PIN_TFT_BLK, OUTPUT);
  digitalWrite(PIN_TFT_BLK, HIGH);
#endif

  // FB lives in .bss (gfx.cpp) - the runtime heap cannot hold it, see there.
  fbDirtyAll();                    // the first frame puts the whole backdrop in
  Serial.printf("framebuffer %ux%u (%u B, static), free internal %u\n",
                FB_W, FB_H, (unsigned)((size_t)FB_W * FB_H * sizeof(uint16_t)),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

  // No backdrop photo. The tank is drawn on black (fbBackdrop in gfx.cpp), so
  // the only thing that lights up inside the prism is the fish itself.
  Serial.printf("backdrop: black\n");

  bubblesInit();
  plantsInit();                // the floor bed: procedural, not a photo
  clioneInit();                // the sea angel: eight baked frames, no spine
  crittersInit();              // the shrimp and the crab, on the bed
  visitorsInit();              // the seahorse and the octopus: they come and go

  uint32_t t0 = millis();
  if (!buildRigs()) {
    Serial.println("FATAL: sprite bake failed");
    while (true) delay(1000);
  }
  Serial.printf("sprites baked in %lu ms\n", (unsigned long)(millis() - t0));

  loadPlaces();
  loadEffect();
  if (gEffect == FX_VORTEX) {
    vortexInit();
  } else {
    makeSim(sim);
    if (sim.ebiDay) {
      secretText.setColorDepth(16);
      secretText.setBuffer(FB, FB_W, FB_H, 16);
      secretT = 0.0f;
    }
  }
  Serial.printf("effect: %s\n", effectName(gEffect));

  semFrame = xSemaphoreCreateBinary();
  semDone = xSemaphoreCreateBinary();
  semBand = xSemaphoreCreateCounting(BANDS, BANDS);
  xSemaphoreGive(semDone);                   // FB starts out free
  xTaskCreate(pusher, "push", 3072, nullptr, 2, nullptr);

  Serial.printf("free heap %u B, drawing on core %d\n",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                xPortGetCoreID());
}

void loop() {
  static uint32_t last = micros();
  static uint32_t fpsT = millis();
  static int frames = 0;

  uint32_t now = micros();
  float dt = (now - last) / 1000000.0f;
  last = now;
  // C3 build: capped at 1/15 s rather than the S3's 1/30. The cap is what
  // keeps a stall from throwing the tank forward; at 1/30 it also turned the
  // C3's ~20 fps into slow motion (the fish swam at two thirds of their speed).
  if (dt > 1.0f / 15) dt = 1.0f / 15;
#if FB_DUMP
  if (recLeft > 0) dt = REC_DT;
#endif

  // -------------------------------------------------------------------------
  // FX VORTEX: the Milkdrop toy owns the framebuffer.  No sim, no fish, no
  // scene layers at all; the frame is filled by vortexFrame() and then sent
  // through the ordinary 5-band DMA pusher.  Wait for the previous frame to
  // leave before touching FB, exactly like the community path does.
  // -------------------------------------------------------------------------
  if (gEffect == FX_VORTEX) {
    xSemaphoreTake(semDone, portMAX_DELAY);
    clipBand(0, FB_H);
#if VORTEX_PERF
    uint32_t vT0 = micros();
#endif
    vortexFrame(dt);
#if VORTEX_PERF
    static uint32_t vpAt = 0, vpFrames = 0, vpUs = 0;
    vpUs += (uint32_t)(micros() - vT0);
    vpFrames++;
    if (millis() - vpAt >= 5000) {
      uint32_t el = millis() - vpAt;
      Serial.printf("vortex %.1f fps, frame %.2f ms\n",
                    vpFrames * 1000.0f / el, vpUs / 1000.0f / vpFrames);
      vpAt = millis(); vpFrames = 0; vpUs = 0;
    }
#endif
    maskBorder();
#if FB_DUMP
    if (recLeft > 0) {
      Serial.print("FBDUMP\n");
      Serial.write((const uint8_t*)FB, (size_t)FB_W * FB_H * 2);
      if (--recLeft == 0) Serial.flush();
    }
#endif
    xSemaphoreGive(semFrame);

    pollConsole();
    return;
  }

  autoTap -= dt;
  if (autoTap <= 0) {
    autoTap = 12.0f + (float)esp_random() / 4294967296.0f * 20.0f;
    float tx = 20 + (float)esp_random() / 4294967296.0f * 200.0f;
    float ty = VIEW::y0 + (float)esp_random() / 4294967296.0f * (VIEW::y1 - VIEW::y0);
    tapWater(sim, tx, ty);
  }

  static uint32_t accDraw = 0, accWait = 0, accStep = 0;

  // The card and its fade touch every pixel, so the backdrop goes back
  // everywhere while it is up, and once more as it goes.
  static bool secretWas = false;
  if (secretT >= 0.0f || secretWas) fbDirtyAll();
  secretWas = secretT >= 0.0f;

  // What the anemones lean towards goes in before the bands, because the bed is
  // painted inside them: with a clownfish in a crown the tentacles turn to it
  // for that frame, and with none they breathe as they always did.
  clownfishLure(sim);

  // The pusher still has the previous frame on the wire. Each band's rows
  // are free once that band has gone, and the backdrop and the bubbles go
  // back into them then; nothing else may touch FB before the whole frame
  // is out.
  uint32_t m0 = micros();
  for (int b = 0; b < BANDS; b++) {
    xSemaphoreTake(semBand, portMAX_DELAY);
    renderBack(b * SCR_H / BANDS, (b + 1) * SCR_H / BANDS);
  }
  xSemaphoreTake(semDone, portMAX_DELAY);
  uint32_t m1 = micros();

  // The whole frame is out, so FB is ours again. The sea angel goes down first:
  // it drifts through the far water, behind every fish and in front of the bed.
  clioneDraw();

  // Then the bed's own tenants: they stand on the blades, so they go over them,
  // but they are below every fish and the fish pass in front.
  crittersDraw();

  // Rare visitors are big and pale, so they sit behind the fish: when one
  // crosses the school the school is what you see first, which is right.
  visitorsDraw();

  // the fish, the whole frame in one go: every fish is set up and drawn once
  renderBand(sim, 0, SCR_H, false);
  uint32_t m2 = micros();
  if (secretT >= 0.0f) {
    fadeSecret(0, SCR_H);
    drawSecret(0, SCR_H);
  }
  maskBorder();                                // nothing lit outside the prism
  uint32_t m3 = micros();
#if FB_DUMP
  if (recLeft > 0) {                          // the frame as it goes to the panel
    Serial.print("FBDUMP\n");
    Serial.write((const uint8_t*)FB, (size_t)FB_W * FB_H * 2);
    if (--recLeft == 0) Serial.flush();
  }
#endif
  xSemaphoreGive(semFrame);

  // ... and while it goes out, the next frame's simulation
  pollConsole();
  if (secretT >= 0.0f) {
    secretT += dt;
    if (secretT > SECRET_HOLD + SECRET_FADE) secretT = -1.0f;
  }
  bubblesStep(dt);
  plantsStep(dt);
  clioneStep(dt);
  crittersStep(dt);
  visitorsStep(dt);
  stepSim(sim, dt);
  uint32_t m4 = micros();
  accWait += m1 - m0;
  accDraw += m2 - m1;
  accStep += m4 - m3;

  frames++;
  // The 5-second timing line. Off in normal use: it only gets in the way of
  // the console.
  if (PERF_LOG && millis() - fpsT >= 5000) {
    uint32_t el = millis() - fpsT;
    // step: simulation | back: backdrop + bubbles as the bands come free,
    // plus any wait for the last one | draw: the fish (seg: bodies, fin:
    // fins, eyes and glow)
    Serial.printf("%.1f fps step %.2f back %.2f (bg %.2f) draw %.2f (seg %.2f fin %.2f)\n",
                  frames * 1000.0f / el,
                  accStep / 1000.0f / frames,
                  accWait / 1000.0f / frames,
                  (tRestore[0] + tRestore[1]) / 1000.0f / frames,
                  accDraw / 1000.0f / frames,
                  (tSeg[0] + tSeg[1]) / 1000.0f / frames,
                  (tExtra[0] + tExtra[1]) / 1000.0f / frames);
    tRestore[0] = tRestore[1] = 0;
    tSeg[0] = tSeg[1] = tExtra[0] = tExtra[1] = 0;
    fpsT = millis();
    frames = 0;
    accDraw = accWait = accStep = 0;
  }
}
