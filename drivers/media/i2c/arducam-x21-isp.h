/* SPDX-License-Identifier: GPL-2.0 */
#ifndef ARDUCAM_X21_ISP_H
#define ARDUCAM_X21_ISP_H
#include "arducam-x21-timing.h"
/* ISP image controls and ARDUCAM_OPENHD manual exposure/gain through ISP SIP-DMA.
 * No flash, geometry, PLL, stream-enable or sensor-mode writes occur here.
 */
enum x21_isp_control { X21_EXPOSURE_US, X21_GAIN, X21_WB_AUTO, X21_WB_K,
 X21_BRIGHTNESS, X21_CONTRAST, X21_SATURATION, X21_GAMMA, X21_AE_AUTO,
 X21_AE_SCENE, X21_AE_BIAS,
 X21_ISP_COUNT };

#define X21_AP1302_AWB_CTRL 0x5100
#define X21_AP1302_AWB_SPEED 0x5116
#define X21_AP1302_AWB_IMM 0x0020
#define X21_AP1302_AWB_SPEED_LIMIT 0x0333

static int x21_isp_auto_wb(const struct x21_timing_ops *ops, unsigned int ctrl)
{
 unsigned int release, speed, desired;
 int ret, speed_changed;

 ret = ops->read(ops->context, 0x004e, &release);
 if (ret) return ret;
 desired = (ctrl & ~0x000fU) | 15;
 if (release != 443)
  return ops->write(ops->context, X21_AP1302_AWB_CTRL,
                    desired | X21_AP1302_AWB_IMM);

 /* AR0822 release 443 hunts in continuous immediate convergence.
  * Keep native Auto and the bootdata's initial convergence behavior. */
 desired &= ~X21_AP1302_AWB_IMM;
 ret = ops->read(ops->context, X21_AP1302_AWB_SPEED, &speed);
 if (ret) return ret;
 /* AWB_SPEED is signed Q12. Limit only faster positive rates. */
 speed_changed = !(speed & 0x8000) && speed > X21_AP1302_AWB_SPEED_LIMIT;
 if (speed_changed) {
  ret = ops->write(ops->context, X21_AP1302_AWB_SPEED,
                   X21_AP1302_AWB_SPEED_LIMIT);
  if (ret) goto restore_speed;
 }
 if (ctrl == desired) return 0;
 ret = ops->write(ops->context, X21_AP1302_AWB_CTRL, desired);
 if (!ret) return 0;
 ops->write(ops->context, X21_AP1302_AWB_CTRL, ctrl);

restore_speed:
 if (speed_changed) ops->write(ops->context, X21_AP1302_AWB_SPEED, speed);
 return ret;
}

static int x21_isp_apply(const struct x21_timing_ops *ops, unsigned int id, int v)
{
 unsigned int value; int ret;
 switch (id) {
 case X21_AE_BIAS:
  /* Standard V4L2 bias menu: -2..+2 EV in quarter-stop steps, neutral 8.
   * ISP AE_BV_OFF is signed Q8.8. This changes the native AE target,
   * without rewriting AE_CTRL or reloading the sensor timing. */
  if (v < 0 || v > 16) return -ERANGE;
  return ops->write(ops->context, 0x5014, ((v - 8) * 64) & 0xffff);
 case X21_AE_AUTO:
  if (v != 0 && v != 1) return -ERANGE;
  ret = ops->read(ops->context, 0x5002, &value);
  if (ret) return ret;
  /* An unchanged-mode write can still reload this bootdata's sensor mode. */
  if ((value & 15) == (v ? 12 : 0)) return 0;
  /* IMM and IMM1 can reload the vendor sensor timing when switching modes.
   * The native automatic loop runs with both clear; manual shutter/gain are
   * written directly through SIP-DMA and need neither immediate flag. */
  {
   unsigned int desired = (value & ~0x041fU) | (v ? 12 : 0);
   return ops->write(ops->context, 0x5002, desired);
  }
 case X21_EXPOSURE_US:
 case X21_GAIN:
  /* AE IMM causes this bootdata to restore its vendor sensor readout.
   * Use the sensor helpers below for manual control, even at lower FPS. */
  return -EOPNOTSUPP;
 case X21_WB_AUTO:
 case X21_WB_K:
  if (id == X21_WB_K) {
   if (v < 2000 || v > 10000) return -ERANGE;
   ret = ops->write(ops->context, 0x510a, v);
   if (ret) return ret;
  } else if (v != 0 && v != 1) return -ERANGE;
  ret = ops->read(ops->context, X21_AP1302_AWB_CTRL, &value);
  if (ret) return ret;
  if (id == X21_WB_AUTO && v) return x21_isp_auto_wb(ops, value);
  /* Mode 7 applies the manual temperature immediately. */
  value = (value & ~0x000fU) | 7 | X21_AP1302_AWB_IMM;
  return ops->write(ops->context, X21_AP1302_AWB_CTRL, value);
 case X21_BRIGHTNESS:
  if (v < -4096 || v > 4096) return -ERANGE;
  return ops->write(ops->context, 0x7000, v & 0xffff);
 case X21_CONTRAST:
 case X21_SATURATION:
  if (v < 0 || v > 8192) return -ERANGE;
  return ops->write(ops->context, id == X21_CONTRAST ? 0x7002 : 0x7006, v);
 case X21_GAMMA:
  if (v < 0 || v > 8192) return -ERANGE;
  return ops->write(ops->context, 0x700a, v);
 default: return -EINVAL;
 }
}

#define X21_AP1302_ATOMIC 0x1184
#define X21_AP1302_PREVIEW_MODE 0x2014
#define X21_AP1302_PREVIEW_MAX_FPS 0x2020
#define X21_AP1302_AE_CTRL 0x5002
#define X21_AP1302_AE_MAX_SENSOR_GAIN 0x5032
#define X21_AP1302_EHDR_CTRL 0x71ea
#define X21_NATIVE_120_MAX_SENSOR_GAIN (32U << 8) /* Q8.8 */

/* The released ARDUCAM_OPENHD bootdata supports linear readout in the
 * existing binned preview mode when eHDR is limited to one exposure. */
static int x21_native_120_ae_supported(const struct x21_timing_ops *ops)
{
 unsigned int value;
 int ret;

 ret = ops->read(ops->context, 0x004e, &value);
 if (ret || value != 443)
  return ret;
 ret = ops->read(ops->context, 0x0052, &value);
 if (ret || !(value & 4))
  return ret;
 ret = ops->read(ops->context, X21_AP1302_PREVIEW_MODE, &value);
 return ret ? ret : (value & 15) == 2;
}

/* Preserve the bootdata's ordinary limits when leaving the fixed-rate mode. */
struct x21_ae_scene_state {
 unsigned int baseline[6];
 unsigned int baseline_ehdr;
 unsigned int baseline_max_sensor_gain;
 int valid;
 int fixed_rate;
};
static int x21_ae_scene_apply(const struct x21_timing_ops *ops,
                            struct x21_ae_scene_state *state,
                            unsigned int scene, unsigned int fps,
                            int fixed_rate)
{
 static const unsigned short regs[] = {
  0x5454, 0x2024, 0x2026, 0x2028, 0x202a, 0x5440, X21_AP1302_EHDR_CTRL,
  X21_AP1302_AE_MAX_SENSOR_GAIN, X21_AP1302_AE_CTRL, X21_AP1302_PREVIEW_MAX_FPS,
 };
 enum { SCENE_REGS = 6, TIMING_REGS = 8, ENABLE_AE = TIMING_REGS, MAX_FPS };
 unsigned int old[sizeof(regs) / sizeof(regs[0])], desired[sizeof(regs) / sizeof(regs[0])];
 unsigned int i, j, cap, limit, mode, count = SCENE_REGS;
 int update_format = fixed_rate != state->fixed_rate;
 int ret;
 /* Standard V4L2 scenes NONE=0, BACKLIGHT=1, SPORTS=11. OpenHD's Fly
  * profile uses BACKLIGHT plus image-based lower-region AE compensation. */
 if ((scene != 0 && scene != 1 && scene != 11) || !fps || fps > 120 ||
     (fixed_rate && fps != 120))
  return -ERANGE;
 if (update_format)
  count = fixed_rate ? MAX_FPS + 1 : TIMING_REGS;
 for (i = 0; i < count; i++) {
  ret = ops->read(ops->context, regs[i], &old[i]);
  if (ret) return ret;
 }
 for (i = 0; i < SCENE_REGS; i++)
  desired[i] = state->valid ? state->baseline[i] : old[i];
 desired[0] = (old[0] & ~255U) | (scene == 11 ? 3 : scene == 1 ? 7 : desired[0] & 255U);
 /* When exiting the fast path, restore the original flicker policy. */
 if (!state->fixed_rate)
  desired[5] = (old[5] & ~0x18U) | (desired[5] & 0x18U);
 if (scene || fixed_rate) {
  limit = scene == 11 ? 2000 : 4000;
  /* Normal 120 fps leaves over 2 ms of each 8.33 ms frame outside exposure. */
  if (fixed_rate && !scene)
   limit = 6000;
  cap = 1000000U / fps;
  if (cap > limit) cap = limit;
  desired[1] = desired[3] = 0;
  desired[2] = desired[4] = cap;
  desired[5] |= 0x18;
 }
 if (fps > 60)
  desired[5] &= ~7U;
 if (fixed_rate)
  desired[5] = (desired[5] & ~0x3fU) | 0x20; /* Disable flicker shutter quantization. */
 if (update_format) {
  ret = ops->read(ops->context, X21_AP1302_PREVIEW_MODE, &mode);
  if (ret) return ret;
  /* EHDR_CTRL encodes the minimum in bits 2:0 and maximum in bits 5:3. */
  desired[6] = fixed_rate ? (old[6] & ~0x3fU) | 9 : state->baseline_ehdr;
  desired[7] = state->baseline_max_sensor_gain;
  if (fixed_rate) {
   desired[7] = old[7];
   if (desired[7] > X21_NATIVE_120_MAX_SENSOR_GAIN)
    desired[7] = X21_NATIVE_120_MAX_SENSOR_GAIN;
   /* Switch to full native AE with the short shutter and linear readout
    * already staged. Immediate convergence can load the slower readout. */
   desired[ENABLE_AE] = (old[ENABLE_AE] & ~0x041fU) | 12U;
   desired[MAX_FPS] = fps << 8;
  }
  ret = ops->write(ops->context, X21_AP1302_ATOMIC, 1); /* Record writes. */
  if (ret) {
   ops->write(ops->context, X21_AP1302_ATOMIC, 11);
   return ret;
  }
  /* Latch the new eHDR timing through the existing binned preview mode. */
  ret = ops->write(ops->context, X21_AP1302_PREVIEW_MODE, mode);
  if (ret) {
   ops->write(ops->context, X21_AP1302_ATOMIC, 11);
   return ret;
  }
 }
 for (i = 0; i < count; i++) {
  if (old[i] == desired[i] && (!update_format || i == 0 || i >= TIMING_REGS)) continue;
  ret = ops->write(ops->context, regs[i], desired[i]);
  if (ret) goto rollback;
 }
 if (update_format) {
  /* Finish atomically and let the ISP recalculate the sensor readout. */
  ret = ops->write(ops->context, X21_AP1302_ATOMIC, 11);
  if (ret) {
   ops->write(ops->context, X21_AP1302_ATOMIC, 1);
   goto rollback;
  }
  if (fixed_rate) {
   state->baseline_ehdr = old[6];
   state->baseline_max_sensor_gain = old[7];
  }
 }
 if (!state->valid)
  for (i = 0; i < SCENE_REGS; i++)
   state->baseline[i] = old[i];
 state->valid = 1;
 state->fixed_rate = fixed_rate;
 return 0;

rollback:
 /* Include a failed write because the ISP may have accepted the data. */
 for (j = 0; j < count && j <= i; j++)
  if (old[j] != desired[j]) ops->write(ops->context, regs[j], old[j]);
 if (update_format)
  ops->write(ops->context, X21_AP1302_ATOMIC, 11);
 return ret;
}

/* This module's measured PLL is 24 MHz * 192 / (2 * 2 * 7).
 * Verify the dividers rather than applying an exposure conversion to an
 * unknown clock. 1164 * 1180 clocks then predicts 119.816 fps on the bench.
 * The camera's ISP oscillator is a separate 48 MHz clock.
 */
static int x21_sensor_manual_exposure(const struct x21_timing_ops *ops,
                                      unsigned int us, int hdr)
{
 static const unsigned short pll[][2] = {
  {0x302a,7},{0x302c,2},{0x302e,2},{0x3030,192},
 };
 unsigned int i, value, line, frame, coarse;
 int ret;
 if (us < 100 || us > 4000) return -ERANGE;
 for (i=0; i<sizeof(pll)/sizeof(pll[0]); i++) {
  ret=x21_timing_sensor(ops,pll[i][0],&value,0,0);
  if (ret) return ret;
  /* The MCU may report output geometry before sensor initialization finishes.
   * An uninitialized divider is transient; an unknown nonzero PLL is not. */
  if (!value) return -EAGAIN;
  if (value != pll[i][1]) return -EOPNOTSUPP;
 }
 ret=x21_timing_sensor(ops,0x300c,&line,0,0);
 if (ret) return ret;
 ret=x21_timing_sensor(ops,0x300a,&frame,0,0);
 if (ret) return ret;
 if (!line || line > 65535 || frame < 5) return -ERANGE;
 coarse=(us*164571U+line*500U)/(line*1000U);
 if (!coarse) coarse=1;
 if (coarse > frame-4) return -ERANGE;
 ret=x21_timing_sensor(ops,0x3012,&coarse,1,0);
 if (ret || !hdr) return ret;
 /* Retain the qualified 16:1:1/16 three-exposure ratios and frame length. */
 value=coarse/16; if (!value) value=1;
 ret=x21_timing_sensor(ops,0x3212,&value,1,0);
 if (ret) return ret;
 value=coarse/256; if (!value) value=1;
 return x21_timing_sensor(ops,0x3216,&value,1,0);
}

static int x21_sensor_manual_gain(const struct x21_timing_ops *ops,
                                  unsigned int gain)
{
 /* Nearest ARDUCAM_OPENHD 0.375 dB gain-table step to the requested U8.8 gain.
  * Midpoints between 256 * 10^(code * 0.375 / 20), codes 0..48.
  */
 static const unsigned short thresholds[] = {
  262,273,285,298,311,325,339,354,370,386,403,421,
  440,459,479,500,522,545,569,595,621,648,677,707,
  738,770,804,840,877,916,956,998,1042,1088,1136,1186,
  1239,1293,1350,1410,1472,1537,1605,1676,1750,1827,1907,1992,
 };
 unsigned int code=0;
 if (gain < 256 || gain > 2048) return -ERANGE;
 while (code < sizeof(thresholds)/sizeof(thresholds[0]) &&
        gain > thresholds[code]) code++;
 return x21_timing_sensor(ops,0x5900,&code,1,0);
}
#endif
