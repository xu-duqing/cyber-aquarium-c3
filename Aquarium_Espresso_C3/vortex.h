#ifndef PIXAQ_VORTEX_H
#define PIXAQ_VORTEX_H
// ---------------------------------------------------------------------------
// vortex.h — the Milkdrop Vortex effect.
//
// Not a fish and not a sim: a full-screen feedback toy.  An 80x80 RGB565
// persistence buffer is twisted toward the centre by a pre-computed map,
// decayed with integer bit tricks, and has a handful of LUT-drawn neon rings
// added on top.  The buffer is then enlarged 3x into the 240x240 framebuffer.
//
// Memory: two 80x80 buffers (2 x 12.8 KB) + one uint16 source map (12.8 KB).
// No extra full-size framebuffer; the existing FB and its banded SPI DMA
// pusher are reused.  There is no floating point in the per-frame path and
// no atan2/hypot per pixel: that work is done once in vortexInit().
// ---------------------------------------------------------------------------
#include <Arduino.h>

void vortexInit();                 // once, before the first vortexFrame()
void vortexFrame(float dt);        // advance one step and fill FB (240x240)

#endif // PIXAQ_VORTEX_H
