/* SPDX-License-Identifier: GPL-2.0 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../../drivers/media/i2c/arducam-x21-isp.h"
static unsigned int regs[65536], writes;
static int fail;
static unsigned int fail_once_reg;
static int expect_atomic_ae;
static int rd(void *c,unsigned short a,unsigned int *v){(void)c;if(fail)return -EIO;*v=regs[a];return 0;}
static int wr(void *c, unsigned short a, unsigned int v)
{
 (void)c;
 if (expect_atomic_ae && (a == X21_AP1302_AE_CTRL || a == X21_AP1302_PREVIEW_MAX_FPS))
  assert(regs[X21_AP1302_ATOMIC] == 1);
 if (fail) return -EIO;
 if (fail_once_reg == a) {
  fail_once_reg = 0;
  return -EIO;
 }
 regs[a] = v;
 writes++;
 return 0;
}
static void delay(void *c,unsigned int ms){(void)c;(void)ms;}
int main(void){
 struct x21_timing_ops ops={NULL,rd,wr,delay};
 regs[0x5002]=0x0290;
 assert(x21_isp_apply(&ops,X21_EXPOSURE_US,1000)==-EOPNOTSUPP && !writes);
 assert(x21_isp_apply(&ops,X21_GAIN,256)==-EOPNOTSUPP && !writes);
 assert(!x21_isp_apply(&ops,X21_AE_AUTO,1) && regs[0x5002]==0x028c);
 assert(!x21_isp_apply(&ops,X21_AE_AUTO,0) && regs[0x5002]==0x0280);
 /* Preserve unrelated flags on a transition, but never rewrite an unchanged
  * AE mode: this bootdata can reload its sensor readout even without IMM. */
 regs[0x5002]=0xa5d0;
 assert(!x21_isp_apply(&ops,X21_AE_AUTO,1) && regs[0x5002]==0xa1cc);
 unsigned int unchanged=writes;
 assert(!x21_isp_apply(&ops,X21_AE_AUTO,1) && writes==unchanged);
 regs[0x5002]=0xa5dc;
 assert(!x21_isp_apply(&ops,X21_AE_AUTO,1) && writes==unchanged && regs[0x5002]==0xa5dc);
 regs[0x5100]=0x115f;assert(!x21_isp_apply(&ops,X21_WB_K,4500));
 assert(regs[0x510a] == 4500 && regs[0x5100] == 0x1177);
 regs[0x004e] = 443;
 regs[0x5116] = 0x0a00;
 assert(!x21_isp_apply(&ops, X21_WB_AUTO, 1));
 assert(regs[0x5100] == 0x115f && regs[0x5116] == 0x0333);
 unchanged = writes;
 assert(!x21_isp_apply(&ops, X21_WB_AUTO, 1) && writes == unchanged);
 regs[0x5116] = 0x0280;
 assert(!x21_isp_apply(&ops, X21_WB_AUTO, 1));
 assert(regs[0x5116] == 0x0280 && writes == unchanged);
 regs[0x5116] = 0xff00;
 assert(!x21_isp_apply(&ops, X21_WB_AUTO, 1));
 assert(regs[0x5116] == 0xff00 && writes == unchanged);
 regs[0x5100] = 0x1177;
 regs[0x5116] = 0x0a00;
 fail_once_reg = 0x5100;
 assert(x21_isp_apply(&ops, X21_WB_AUTO, 1) == -EIO);
 assert(regs[0x5100] == 0x1177 && regs[0x5116] == 0x0a00);
 regs[0x004e] = 426;
 assert(!x21_isp_apply(&ops, X21_WB_AUTO, 1));
 assert(regs[0x5100] == 0x117f && regs[0x5116] == 0x0a00);
 assert(!x21_isp_apply(&ops,X21_BRIGHTNESS,-4096) && regs[0x7000]==0xf000);
 assert(!x21_isp_apply(&ops,X21_CONTRAST,4096) && regs[0x7002]==4096);
 assert(!x21_isp_apply(&ops,X21_SATURATION,2048) && regs[0x7006]==2048);
 unsigned int before=writes;
 assert(x21_isp_apply(&ops,X21_WB_K,10001)==-ERANGE);assert(writes==before);
 assert(x21_isp_apply(&ops,X21_AE_AUTO,2)==-ERANGE);assert(writes==before);
 assert(!x21_isp_apply(&ops,X21_AE_BIAS,12) && regs[0x5014]==256);
 assert(!x21_isp_apply(&ops,X21_AE_BIAS,4) && regs[0x5014]==0xff00);
 assert(!x21_isp_apply(&ops,X21_AE_BIAS,8) && regs[0x5014]==0);
 assert(x21_isp_apply(&ops,X21_AE_BIAS,17)==-ERANGE);
 {
  struct x21_ae_scene_state state={0};
  regs[0x5454]=0xab00;regs[0x2024]=0;regs[0x2026]=32910;
  regs[0x2028]=0;regs[0x202a]=8333;regs[0x5440]=0x3c08;
  before=writes;
  assert(!x21_ae_scene_apply(&ops,&state,0,120,0) && writes==before);
  assert(!x21_ae_scene_apply(&ops,&state,11,120,0));
  assert(regs[0x5454]==0xab03 && regs[0x2026]==2000 && regs[0x202a]==2000);
  assert(regs[0x5440]==0x3c18 && regs[0x5002]==0xa5dc);
  assert(!x21_ae_scene_apply(&ops,&state,1,120,0));
  assert(regs[0x5454]==0xab07 && regs[0x202a]==4000);
  assert(!x21_ae_scene_apply(&ops,&state,0,120,0));
  assert(regs[0x5454]==0xab00 && regs[0x2026]==32910 && regs[0x202a]==8333);
  assert(regs[0x5440]==0x3c08);
  before=writes;
  assert(x21_ae_scene_apply(&ops,&state,7,120,0)==-ERANGE && writes==before);
  fail_once_reg=0x2026;
  assert(x21_ae_scene_apply(&ops,&state,11,120,0)==-EIO);
  assert(regs[0x5454]==0xab00 && regs[0x2026]==32910 && regs[0x202a]==8333);
  assert(regs[0x5440]==0x3c08);

  regs[0x004e] = 443;
  regs[0x0052] = 7;
  regs[0x2014] = 3;
  assert(x21_native_120_ae_supported(&ops) == 0);
  regs[0x2014] = 2;
  assert(x21_native_120_ae_supported(&ops) == 1);
  regs[0x004e] = 426;
  assert(x21_native_120_ae_supported(&ops) == 0);

  regs[X21_AP1302_EHDR_CTRL] = 0x119;
  regs[X21_AP1302_AE_MAX_SENSOR_GAIN] = 0xffff;
  regs[X21_AP1302_PREVIEW_MAX_FPS] = 60 << 8;
  expect_atomic_ae = 1;
  fail_once_reg = X21_AP1302_EHDR_CTRL;
  assert(x21_ae_scene_apply(&ops, &state, 0, 120, 1) == -EIO);
  assert(!state.fixed_rate && regs[X21_AP1302_EHDR_CTRL] == 0x119);
  assert(regs[0x2026] == 32910 && regs[0x202a] == 8333 && regs[0x5440] == 0x3c08);

  fail_once_reg = X21_AP1302_AE_MAX_SENSOR_GAIN;
  assert(x21_ae_scene_apply(&ops, &state, 0, 120, 1) == -EIO);
  assert(!state.fixed_rate && regs[X21_AP1302_EHDR_CTRL] == 0x119);
  assert(regs[X21_AP1302_AE_MAX_SENSOR_GAIN] == 0xffff);
  assert(regs[0x2026] == 32910 && regs[0x202a] == 8333 && regs[0x5440] == 0x3c08);

  fail_once_reg = X21_AP1302_PREVIEW_MAX_FPS;
  assert(x21_ae_scene_apply(&ops, &state, 0, 120, 1) == -EIO);
  assert(!state.fixed_rate && regs[X21_AP1302_EHDR_CTRL] == 0x119);
  assert(regs[X21_AP1302_AE_CTRL] == 0xa5dc);
  assert(regs[X21_AP1302_PREVIEW_MAX_FPS] == (60 << 8));

  assert(!x21_ae_scene_apply(&ops, &state, 0, 120, 1));
  assert(state.fixed_rate && regs[X21_AP1302_EHDR_CTRL] == 0x109);
  assert(regs[X21_AP1302_AE_MAX_SENSOR_GAIN] == 0x2000);
  assert(regs[0x2026] == 6000 && regs[0x202a] == 6000 && regs[0x5440] == 0x3c20);
  assert(regs[X21_AP1302_AE_CTRL] == 0xa1cc && regs[0x2014] == 2);
  assert(regs[X21_AP1302_PREVIEW_MAX_FPS] == (120 << 8));
  assert(!x21_ae_scene_apply(&ops, &state, 11, 120, 1));
  assert(regs[0x2026] == 2000 && regs[0x202a] == 2000);
  assert(regs[X21_AP1302_AE_MAX_SENSOR_GAIN] == 0x2000);

  fail_once_reg = X21_AP1302_AE_MAX_SENSOR_GAIN;
  assert(x21_ae_scene_apply(&ops, &state, 0, 60, 0) == -EIO);
  assert(state.fixed_rate && regs[X21_AP1302_EHDR_CTRL] == 0x109);
  assert(regs[X21_AP1302_AE_MAX_SENSOR_GAIN] == 0x2000);
  assert(!x21_ae_scene_apply(&ops, &state, 0, 60, 0));
  assert(!state.fixed_rate && regs[X21_AP1302_EHDR_CTRL] == 0x119);
  assert(regs[X21_AP1302_AE_MAX_SENSOR_GAIN] == 0xffff);
  assert(regs[0x2026] == 32910 && regs[0x202a] == 8333 && regs[0x5440] == 0x3c08);

  regs[X21_AP1302_AE_MAX_SENSOR_GAIN] = 0x0600;
  assert(!x21_ae_scene_apply(&ops, &state, 0, 120, 1));
  assert(regs[X21_AP1302_AE_MAX_SENSOR_GAIN] == 0x0600);
  assert(!x21_ae_scene_apply(&ops, &state, 0, 60, 0));
  assert(regs[X21_AP1302_AE_MAX_SENSOR_GAIN] == 0x0600);
  expect_atomic_ae = 0;
 }
 fail=1;assert(x21_isp_apply(&ops,X21_AE_AUTO,1)==-EIO);
 puts("ISP units, AE/AWB bit preservation, ranges and I2C fault checks passed");return 0;
}
