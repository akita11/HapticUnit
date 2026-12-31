/*
 * stc8g.h - minimal SFR definitions for STC8G1K08A / STC8G2K32S4 (SDCC)
 * Only the registers used by this firmware are defined.
 */
#ifndef STC8G_H
#define STC8G_H

#include <stdint.h>

/* ---- core / ports ---- */
__sfr __at(0x80) P0;
__sfr __at(0x87) PCON;
__sfr __at(0x88) TCON;
__sfr __at(0x89) TMOD;
__sfr __at(0x8A) TL0;
__sfr __at(0x8C) TH0;
__sfr __at(0x8E) AUXR;
__sfr __at(0xA2) P_SW1;
__sfr __at(0xA8) IE;
__sfr __at(0xB0) P3;
__sfr __at(0xB1) P3M1;
__sfr __at(0xB2) P3M0;
__sfr __at(0xB5) IP2;
__sfr __at(0xB6) IP2H;
__sfr __at(0xB7) IPH;
__sfr __at(0xB8) IP;
__sfr __at(0xBA) P_SW2;
__sfr __at(0xC8) P5;
__sfr __at(0xC9) P5M1;
__sfr __at(0xCA) P5M0;

__sbit __at(0x8C) TR0;
__sbit __at(0xA9) ET0;
__sbit __at(0xAF) EA;
__sbit __at(0xB9) PT0;
__sbit __at(0xCD) P55;
__sbit __at(0xB1) P31;
__sbit __at(0xB4) P34;

/* ---- PCA ---- */
__sfr __at(0xD8) CCON;
__sfr __at(0xD9) CMOD;
__sfr __at(0xDA) CCAPM0;
__sfr __at(0xDB) CCAPM1;
__sfr __at(0xDC) CCAPM2;
__sfr __at(0xE9) CL;
__sfr __at(0xEA) CCAP0L;
__sfr __at(0xEC) CCAP2L;
__sfr __at(0xF2) PCA_PWM0;
__sfr __at(0xF4) PCA_PWM2;
__sfr __at(0xF9) CH;
__sfr __at(0xFA) CCAP0H;
__sfr __at(0xFC) CCAP2H;
__sbit __at(0xDE) CR;
__sbit __at(0xDF) CF;

/* ---- IAP / EEPROM ---- */
__sfr __at(0xC2) IAP_DATA;
__sfr __at(0xC3) IAP_ADDRH;
__sfr __at(0xC4) IAP_ADDRL;
__sfr __at(0xC5) IAP_CMD;
__sfr __at(0xC6) IAP_TRIG;
__sfr __at(0xC7) IAP_CONTR;
__sfr __at(0xF5) IAP_TPS;

/* ---- I2C (extended SFR, requires P_SW2.EAXFR = 1) ---- */
#define XSFR(a)   (*(volatile __xdata uint8_t *)(a))
#define I2CCFG    XSFR(0xFE80)
#define I2CMSCR   XSFR(0xFE81)
#define I2CMSST   XSFR(0xFE82)
#define I2CSLCR   XSFR(0xFE83)
#define I2CSLST   XSFR(0xFE84)
#define I2CSLADR  XSFR(0xFE85)
#define I2CTXD    XSFR(0xFE86)
#define I2CRXD    XSFR(0xFE87)

/* internal ~4.1k pull-up enable (1 = on), extended SFR */
#define P3PU      XSFR(0xFE13)

#ifdef MCU_STC8G2K
/* ---- 15-bit enhanced PWM (STC8G2K64S4/32S4), group 3 ---- */
__sfr __at(0xF1) PWMSET;
__sfr __at(0xF7) PWMCFG23;
#define PWM3CH    XSFR(0xFC00)
#define PWM3CL    XSFR(0xFC01)
#define PWM3CKS   XSFR(0xFC02)
#define PWM3IF    XSFR(0xFC05)
#define PWM31T1H  XSFR(0xFC18)
#define PWM31T1L  XSFR(0xFC19)
#define PWM31T2H  XSFR(0xFC1A)
#define PWM31T2L  XSFR(0xFC1B)
#define PWM31CR   XSFR(0xFC1C)
#define PWM31HLD  XSFR(0xFC1D)
#endif

/* interrupt vector numbers */
#define INT_TIMER0  1
#define INT_I2C     24

#define NOP() __asm nop __endasm

#endif
