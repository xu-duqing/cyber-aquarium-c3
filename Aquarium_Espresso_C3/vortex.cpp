#include "vortex.h"
#include "gfx.h"
#include <math.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Milkdrop Vortex, for the 240x240 C3 build.
//
// What the browser version does with a full-screen feedback canvas and a
// shader, this does with the two things the C3 is good at: table lookups and
// integer arithmetic on a much smaller picture.
//
//   * an 80x80 RGB565 feedback buffer (two of them, 12.8 KB each);
//   * a source-index map, computed ONCE in vortexInit(): every destination
//     pixel samples the previous frame from a little farther out and turned
//     by a radius-dependent angle, so old light is carried toward the centre.
//     Per frame that is one uint16 table read per low-res pixel - no atan2,
//     no hypot, no multiplication;
//   * non-uniform RGB565 decay: (c>>1)&0x7BEF plus (c>>2)&0x39E7 is 3/4
//     brightness, while the 8 px tunnel throat around the centre keeps only
//     the half - it stays a dark hole instead of piling up to white.  A few
//     LUT-rasterised neon rings are added on top, so old positions remain
//     as a spiral trail;
//   * the rings live at different DEPTHS in a tunnel: each one travels from
//     the vanishing point toward the viewer (z = 1.0..0.15, radius is
//     scale/z, depth hue and brightness), and the ten depth steps are joined
//     by four spiral rails.  The vanishing point itself is off-centre: it
//     drifts on a slow two-axis Lissajous and near layers follow it farther
//     than far ones (parallax).  Together these make the tunnel a 3D funnel,
//     not ten flat concentric circles;
//   * 80 -> 240 is an exact 3x nearest-neighbour blit into the existing
//     framebuffer.  The existing five-band DMA pusher sends it to the panel;
//     this module allocates no second full-size framebuffer;
//   * all trig is a 256-entry Q8 sin table (cos is the same table +64); the
//     hue palette is a 256-entry RGB565 LUT.  The per-frame path is integer;
//     the only floats are the one-time map build and the dt hand-off.
//
// The beat is synthetic (128 BPM) because this build has no audio input
// wired.  Three scalars are all the visuals consume:
//   bass   -> the spin rate of the rings / their brightness
//   mid    -> the shared radius "breath"
//   energy -> the hue step (a transient at each kick)
// A future I2S or ADC front end only needs to produce these three 0..255
// values in place of the LUTs below.
// ---------------------------------------------------------------------------

static constexpr int VW = 80, VH = 80, VSIZE = VW * VH;
static constexpr int RING_COUNT = 10;
static constexpr int RING_SEGS = 40;
static constexpr int RAIL_COUNT = 4;        // spring rails through the depth
static constexpr int RAIL_STEP = RING_SEGS / RAIL_COUNT;
static constexpr int TILT_Q8 = 190;         // y foreshortening (0.74): the tunnel is seen off-axis
static constexpr int DUST_COUNT = 28;       // speed streaks flying down the funnel
static constexpr uint32_t BEAT_MS = 469;   // 128 BPM, rounded to whole ms
static constexpr uint16_t MAP_NONE = 0xFFFF;

// 38.4 KB in .bss.  The C3 build keeps the big frame buffer static for the
// same reason: a failed malloc at this point would leave a black panel.
static uint16_t vBufA[VSIZE], vBufB[VSIZE];
static uint16_t vMap[VSIZE];               // previous-frame source index
static uint16_t *vCur, *vOther;

static int16_t vSin[256];                  // Q8: 256 = 1.0
static uint16_t vHue[256];                 // HSV(h, 230, 255) -> RGB565
static uint8_t vKick[64], vMid[64];        // synthetic envelopes, 0..255
static uint8_t vSegAng[RING_SEGS + 1];     // 0, 256/40, ... 256 (wraps to 0)
static uint8_t vRadiusLut[256];            // depth 0..255 -> perspective radius
static uint16_t vRingPos[RING_COUNT];      // each ring's depth, Q16 (65536=one trip)
static uint8_t vFastDecay[(VSIZE + 7) / 8]; // funnel throat: 1/2 instead of 3/4
static int16_t vDriftXQ8, vDriftYQ8;       // slow Lissajous camera drift, Q8 px
static uint16_t vDustZ[DUST_COUNT];
static uint8_t vDustA[DUST_COUNT], vDustS[DUST_COUNT], vDustH[DUST_COUNT];

static uint8_t vSpin, vHueBase, vHueTick, vPrevBass, vEnergy;

static inline int vSinQ(uint8_t a) { return vSin[a]; }
static inline int vCosQ(uint8_t a) { return vSin[(uint8_t)(a + 64)]; }

// ---------------------------------------------------------------------------
// colour helpers (used only while drawing the ten rings / one-time palette)
static uint16_t hsvToRgb565(uint8_t h, uint8_t s, uint8_t v) {
  uint8_t region = h / 43;
  uint8_t remainder = (uint8_t)((h - region * 43) * 6);
  uint8_t p = (uint8_t)((v * (255 - s)) >> 8);
  uint8_t q = (uint8_t)((v * (255 - ((s * remainder) >> 8))) >> 8);
  uint8_t t = (uint8_t)((v * (255 - ((s * (255 - remainder)) >> 8))) >> 8);
  uint8_t r = 0, g = 0, b = 0;
  switch (region) {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    case 4: r = t; g = p; b = v; break;
    default: r = v; g = p; b = q; break;
  }
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static inline uint16_t scale565(uint16_t c, int v) {
  uint32_t r = ((uint32_t)((c >> 11) & 31) * v + 128) >> 8;
  uint32_t g = ((uint32_t)((c >> 5) & 63) * v + 128) >> 8;
  uint32_t b = ((uint32_t)(c & 31) * v + 128) >> 8;
  if (r > 31) r = 31;
  if (g > 63) g = 63;
  if (b > 31) b = 31;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

// Saturating channel-wise add, so crossing rings go white-hot instead of
// carrying a bit from blue into the green channel.
static inline uint16_t add565(uint16_t a, uint16_t b) {
  int r = ((a >> 11) & 31) + ((b >> 11) & 31);
  int g = ((a >> 5) & 63) + ((b >> 5) & 63);
  int bl = (a & 31) + (b & 31);
  if (r > 31) r = 31;
  if (g > 63) g = 63;
  if (bl > 31) bl = 31;
  return (uint16_t)((r << 11) | (g << 5) | bl);
}

// Integer Bresenham into the low-res buffer, accumulating brightness.
static void lineAdd(uint16_t* buf, int x0, int y0, int x1, int y1, uint16_t c) {
  int dx = x1 - x0; if (dx < 0) dx = -dx;
  int dy = y1 - y0; if (dy < 0) dy = -dy;
  dy = -dy;
  int sx = (x0 < x1) ? 1 : -1, sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    if ((unsigned)x0 < (unsigned)VW && (unsigned)y0 < (unsigned)VH) {
      int i = y0 * VW + x0;
      buf[i] = add565(buf[i], c);
    }
    if (x0 == x1 && y0 == y1) break;
    int e2 = err << 1;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

// ---------------------------------------------------------------------------
// One-time LUT / map construction.

static void buildWarpMap() {
  const float c = (VW - 1) * 0.5f;
  for (int y = 0; y < VH; y++) {
    for (int x = 0; x < VW; x++) {
      const float dx = (float)x - c, dy = (float)y - c;
      const float r = sqrtf(dx * dx + dy * dy);
      float u = r * (1.0f / (VW * 0.5f));
      if (u > 1.0f) u = 1.0f;
      // Inner water turns faster than the rim.  Sample a little *outside* the
      // rim so old light is carried toward the centre: the leftover image
      // falls down the funnel even while the new rings travel out at you.
      const float twist = 0.115f + (0.030f - 0.115f) * u;
      const float zoom = 1.0f + 0.011f * (1.0f - 0.5f * u);
      const float cs = cosf(twist), sn = sinf(twist);
      const float rx = (dx * cs + dy * sn) * zoom;
      const float ry = (-dx * sn + dy * cs) * zoom;
      const int ix = (int)lroundf(c + rx);
      const int iy = (int)lroundf(c + ry);
      vMap[y * VW + x] = ((unsigned)ix < (unsigned)VW && (unsigned)iy < (unsigned)VH)
                       ? (uint16_t)(iy * VW + ix) : MAP_NONE;
    }
  }
}

void vortexInit() {
  for (int i = 0; i < 256; i++) {
    vSin[i] = (int16_t)lroundf(sinf((float)i * (2.0f * (float)M_PI) / 256.0f) * 256.0f);
    vHue[i] = hsvToRgb565((uint8_t)i, 230, 255);
  }
  for (int i = 0; i < 64; i++) {
    const float p = (float)i / 64.0f;
    vKick[i] = (uint8_t)(255.0f * expf(-p * 7.5f));
    vMid[i] = (uint8_t)(128.0f + 127.0f * sinf(p * 2.0f * (float)M_PI));
  }
  for (int s = 0; s <= RING_SEGS; s++)
    vSegAng[s] = (uint8_t)((s * 256) / RING_SEGS);
  for (int d = 0; d < 256; d++) {
    const float q = (float)d / 255.0f;
    // The walls are at z = 1.0 .. 0.15; radius = scale / z.  That gives 5 px
    // at the vanishing point and 36 px as the ring sweeps past the glass.
    const float z = 1.0f - 0.85f * q;
    vRadiusLut[d] = (uint8_t)(5.4f / z + 0.5f);
  }
  for (int i = 0; i < RING_COUNT; i++)
    vRingPos[i] = (uint16_t)((uint32_t)i * 65536u / RING_COUNT);
  uint32_t seed = 0x9E3779B9u;
  for (int i = 0; i < DUST_COUNT; i++) {
    seed = seed * 1664525u + 1013904223u;
    vDustZ[i] = (uint16_t)(seed >> 16);
    vDustA[i] = (uint8_t)(seed >> 8);
    vDustH[i] = (uint8_t)(i * 11 + 60);
    seed = seed * 1664525u + 1013904223u;
    vDustS[i] = (uint8_t)(96 + (((seed >> 24) * 160u) >> 8));
  }
  memset(vFastDecay, 0, sizeof(vFastDecay));
  for (int y = 0; y < VH; y++)
    for (int x = 0; x < VW; x++) {
      const int dx = x - VW / 2, dy = y - VH / 2;
      if (dx * dx + dy * dy < 8 * 8) {
        const int i = y * VW + x;
        vFastDecay[i >> 3] |= (uint8_t)(1u << (i & 7));
      }
    }

  buildWarpMap();
  memset(vBufA, 0, sizeof(vBufA));
  memset(vBufB, 0, sizeof(vBufB));
  vCur = vBufA;
  vOther = vBufB;
  vSpin = vHueBase = vHueTick = vPrevBass = vEnergy = 0;
  vDriftXQ8 = vDriftYQ8 = 0;
}

// ---------------------------------------------------------------------------
// Ten neon rings at ten different depths in a tunnel.  The depth is a uint16
// per ring, advanced every frame so a ring leaves the vanishing point, grows
// through vRadiusLut[] and sweeps out past the viewer; wrapping takes it back
// to the far end.  Radius breathes with `mid`, the whole tunnel turns with
// `spin` (whose speed follows bass), and a per-angle warp turns the rings into
// petals.  Depth also picks the hue (far cold/red to near...) and brightness.
// Four longitudinal rails connect the ten depths - those spiral sides are
// what makes the tunnel a volume instead of a stack of 2D rings.

static void drawRings(uint16_t* dst, uint8_t spin, uint8_t hueBase,
                      uint8_t bass, uint8_t mid) {
  const int factor = 230 + (((int)mid * 41) >> 8);      // 0.90 .. 1.06 in Q8
  const int wobble = 26 + (((int)bass * 20) >> 8);      // Q16 fraction of radius
  const int baseVal = 35 + (((int)bass * 100) >> 8);

  // Draw far to near.  vRingPos values are all shifted by the same amount
  // each frame, so a ten-element insertion sort keeps the depth order and
  // gives the rails a neighbour to reach for.
  int order[RING_COUNT];
  for (int i = 0; i < RING_COUNT; i++) order[i] = i;
  for (int i = 1; i < RING_COUNT; i++) {
    const int k = order[i];
    int j = i - 1;
    while (j >= 0 && vRingPos[order[j]] > vRingPos[k]) {
      order[j + 1] = order[j];
      j--;
    }
    order[j + 1] = k;
  }

  int16_t pxArr[RING_SEGS], pyArr[RING_SEGS];
  int16_t prevRailX[RAIL_COUNT], prevRailY[RAIL_COUNT];
  uint16_t prevRailCol = 0;
  bool havePrev = false;

  for (int k = 0; k < RING_COUNT; k++) {
    const int ring = order[k];
    const uint16_t p = vRingPos[ring];
    const int depth = p >> 8;                           // 0 far .. 255 near
    // Parallax: the vanishing point wanders on a slow Lissajous (vDriftX/Y,
    // set per frame) and far rings follow only a quarter as far as near
    // ones, so the depth layers have different apparent offsets.
    const int parallax = 64 + ((depth * 192) >> 8);      // 0.25 .. 1.0
    const int cxq = (VW / 2) * 256 + (((int)vDriftXQ8 * parallax) >> 8);
    const int cyq = (VH / 2) * 256 + (((int)vDriftYQ8 * parallax) >> 8);

    int radius = (vRadiusLut[depth] * factor + 128) >> 8;
    const uint8_t twist = (uint8_t)(spin + depth * 2);
    const uint8_t hue = (uint8_t)(hueBase + depth + ring * 18);
    int val = baseVal + ((depth * 190) >> 8);
    if (val > 255) val = 255;
    const uint16_t col = scale565(vHue[hue], val);
    const uint16_t railCol = scale565(vHue[hue], 70 + ((depth * 60) >> 8));

    for (int s = 0; s < RING_SEGS; s++) {
      const uint8_t ang = (uint8_t)(twist + vSegAng[s]);
      const int warp = (vSinQ((uint8_t)(ang * 3 + spin)) * radius * wobble) >> 16;
      const int rad = radius + warp;
      pxArr[s] = (int16_t)((cxq + vCosQ(ang) * rad) >> 8);
      pyArr[s] = (int16_t)((cyq + ((vSinQ(ang) * rad * TILT_Q8) >> 8)) >> 8);
    }
    for (int s = 0; s < RING_SEGS; s++) {
      const int ns = (s + 1 == RING_SEGS) ? 0 : s + 1;
      lineAdd(dst, pxArr[s], pyArr[s], pxArr[ns], pyArr[ns], col);
    }

    if (havePrev) {
      for (int a = 0; a < RAIL_COUNT; a++)
        lineAdd(dst, prevRailX[a], prevRailY[a],
                pxArr[a * RAIL_STEP], pyArr[a * RAIL_STEP], prevRailCol);
    }
    for (int a = 0; a < RAIL_COUNT; a++) {
      prevRailX[a] = pxArr[a * RAIL_STEP];
      prevRailY[a] = pyArr[a * RAIL_STEP];
    }
    prevRailCol = railCol;
    havePrev = true;
  }
}

// 28 dust motes with real depth, projected through the same radius LUT and
// the same off-centre parallax as the rings.  Each one draws the line from
// last frame's projected point to this frame's - a short radial streak that
// stretches as it comes near the glass.  These are what make the funnel read
// as motion toward the viewer even when a ring is between beats.
static void drawDust(uint16_t* dst, uint8_t spin, uint8_t hueBase,
                     uint8_t mid, uint32_t advance) {
  const int factor = 230 + (((int)mid * 41) >> 8);
  for (int i = 0; i < DUST_COUNT; i++) {
    const uint16_t z0 = vDustZ[i];
    const uint32_t step = ((uint32_t)advance * vDustS[i]) >> 8;
    const uint32_t sum = (uint32_t)z0 + step;
    const bool wrapped = sum > 0xFFFFu;     // re-entered at the far end
    const uint16_t z1 = (uint16_t)sum;
    vDustZ[i] = z1;
    const uint8_t a = (uint8_t)(spin + vDustA[i]);
    int x[2], y[2];
    const uint16_t zs[2] = { z0, z1 };
    for (int j = 0; j < 2; j++) {
      const int depth = zs[j] >> 8;
      const int rad = (vRadiusLut[depth] * factor + 128) >> 8;
      const int par = 64 + ((depth * 192) >> 8);
      const int cxq = (VW / 2) * 256 + (((int)vDriftXQ8 * par) >> 8);
      const int cyq = (VH / 2) * 256 + (((int)vDriftYQ8 * par) >> 8);
      x[j] = (cxq + vCosQ(a) * rad) >> 8;
      y[j] = (cyq + ((vSinQ(a) * rad * TILT_Q8) >> 8)) >> 8;
    }
    if (wrapped) { x[0] = x[1]; y[0] = y[1]; }   // don't draw a streak across the tunnel
    const int val = 120 + (((z1 >> 8) * 100) >> 8);
    const uint16_t col = scale565(vHue[(uint8_t)(hueBase + vDustH[i])], val);
    lineAdd(dst, x[0], y[0], x[1], y[1], col);
  }
}

// 80x80 -> 240x240, exactly 3x, nearest neighbour.  FB is kept in panel byte
// order, hence sw16() around each source sample.  (An integer bilinear
// upscale was tried and cost 59.7 ms/frame on the C3, against 3.3 ms for
// this: the blocks are the price of keeping the vortex at video rate.)
static void blitUpscaled(const uint16_t* low) {
  for (int y = 0; y < FB_H; y++) {
    const uint16_t* s = low + (y / 3) * VW;
    uint16_t* d = FB + y * FB_W;
    for (int x = 0; x < VW; x++) {
      const uint16_t c = sw16(s[x]);
      d[x * 3]     = c;
      d[x * 3 + 1] = c;
      d[x * 3 + 2] = c;
    }
  }
}

void vortexFrame(float dt) {
  // --- synthetic 128 BPM: kick decays, a slow mid wave breathes, the first
  //     frame of each kick is the transient that bumps the hue ---------------
  const uint32_t now = millis();
  const int phase = (int)((uint32_t)((uint64_t)(now % BEAT_MS) * 64u / BEAT_MS));
  const uint8_t bass = vKick[phase];
  const uint8_t mid  = vMid[phase];

  if (bass > vPrevBass + 16) vEnergy = 255;
  else vEnergy = (uint8_t)(((uint16_t)vEnergy * 225u) >> 8);
  vPrevBass = bass;

  uint32_t dms = (uint32_t)(dt * 1000.0f + 0.5f);
  if (dms > 100) dms = 100;
  // Slow mode: the spin and the depth flow are both half of the previous
  // build, and hue changes on every other frame.  The beat still breathes.
  vSpin = (uint8_t)(vSpin + (uint16_t)((dms * (45u + ((uint32_t)bass >> 1))) / 1000u));
  if ((++vHueTick & 1) == 0)
    vHueBase = (uint8_t)(vHueBase + 1u + (vEnergy >> 6));
  // A two-axis Lissajous pan of the tunnel's vanishing point.  The two phases
  // run at ~8.2 s and ~10.9 s per cycle (different periods, so it never loops).
  vDriftXQ8 = (int16_t)((int)vSin[(uint8_t)(now >> 5)] * 5);        // +-5 px, Q8
  vDriftYQ8 = (int16_t)((int)vSin[(uint8_t)((now * 3u) >> 7)] * 4); // +-4 px, Q8
  // Depth travel: ~6.2 s from the vanishing point to past the glass at rest,
  // ~3.5 s at a kick.  0..65536 is the ring depth range.
  const uint32_t ringAdvance = (dms * (10600u + (uint32_t)bass * 32u)) / 1000u;

  // --- feedback step: one table lookup and integer decay per pixel.  Most
  //     of the funnel loses 1/4 per frame; its throat (8 px around the centre)
  //     loses 1/2, so the far end stays a dark tunnel instead of a white
  //     pile-up.  vMap was built once; no sin/atan/hypot is called here. ----
  uint16_t* dst = vOther;
  const uint16_t* src = vCur;
  for (int i = 0; i < VSIZE; i++) {
    const uint16_t si = vMap[i];
    uint16_t c = (si == MAP_NONE) ? 0 : src[si];
    const uint16_t half = (uint16_t)((c >> 1) & 0x7BEF);
    c = (vFastDecay[i >> 3] & (1u << (i & 7)))
      ? half
      : (uint16_t)(half + ((c >> 2) & 0x39E7));
    dst[i] = c;
  }

  drawRings(dst, vSpin, vHueBase, bass, mid);
  drawDust(dst, vSpin, vHueBase, mid, ringAdvance);
  for (int i = 0; i < RING_COUNT; i++)
    vRingPos[i] = (uint16_t)(vRingPos[i] + ringAdvance);

  vCur = dst;
  vOther = (uint16_t*)src;
  blitUpscaled(vCur);
}
