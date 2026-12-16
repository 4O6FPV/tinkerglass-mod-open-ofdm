/* SPDX-License-Identifier: MIT */
/*
 * s2_vfp_aeabi.h — Hardware FPv5-SP ARM EABI float runtime shims for Cortex-M7.
 *
 * Allows single-TU bare-metal images compiled with `-mfloat-abi=soft -nostdlib`
 * (matching tinkerglass's mod-build image toolchain) to execute single-precision
 * float arithmetic directly on Sparrow2 AP's Cortex-M7 FPv5-SP hardware FPU
 * (enabled in s2_crt0.h via SCB->CPACR |= 0x00f00000) with zero libgcc dependency.
 */
#ifndef S2_VFP_AEABI_H
#define S2_VFP_AEABI_H

#if defined(__arm__) && (defined(__SOFTFP__) || !defined(__VFP_FP__)) && !defined(__linux__)
__asm__(
    ".syntax unified\n"
    ".thumb\n"
    ".fpu fpv5-sp-d16\n"

    ".section .text.__aeabi_fadd, \"ax\", %progbits\n"
    ".global __aeabi_fadd\n.thumb_func\n__aeabi_fadd:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vadd.f32 s0, s0, s1\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_fsub, \"ax\", %progbits\n"
    ".global __aeabi_fsub\n.thumb_func\n__aeabi_fsub:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vsub.f32 s0, s0, s1\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_frsub, \"ax\", %progbits\n"
    ".global __aeabi_frsub\n.thumb_func\n__aeabi_frsub:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vsub.f32 s0, s1, s0\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_fmul, \"ax\", %progbits\n"
    ".global __aeabi_fmul\n.thumb_func\n__aeabi_fmul:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vmul.f32 s0, s0, s1\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_fdiv, \"ax\", %progbits\n"
    ".global __aeabi_fdiv\n.thumb_func\n__aeabi_fdiv:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vdiv.f32 s0, s0, s1\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_i2f, \"ax\", %progbits\n"
    ".global __aeabi_i2f\n.thumb_func\n__aeabi_i2f:\n"
    "  vmov s0, r0\n  vcvt.f32.s32 s0, s0\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_ui2f, \"ax\", %progbits\n"
    ".global __aeabi_ui2f\n.thumb_func\n__aeabi_ui2f:\n"
    "  vmov s0, r0\n  vcvt.f32.u32 s0, s0\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_f2iz, \"ax\", %progbits\n"
    ".global __aeabi_f2iz\n.thumb_func\n__aeabi_f2iz:\n"
    "  vmov s0, r0\n  vcvt.s32.f32 s0, s0\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_f2uiz, \"ax\", %progbits\n"
    ".global __aeabi_f2uiz\n.thumb_func\n__aeabi_f2uiz:\n"
    "  vmov s0, r0\n  vcvt.u32.f32 s0, s0\n  vmov r0, s0\n  bx lr\n"

    ".section .text.__aeabi_fcmpeq, \"ax\", %progbits\n"
    ".global __aeabi_fcmpeq\n.thumb_func\n__aeabi_fcmpeq:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n"
    "  ite eq\n  moveq r0, #1\n  movne r0, #0\n  bx lr\n"

    ".section .text.__aeabi_fcmplt, \"ax\", %progbits\n"
    ".global __aeabi_fcmplt\n.thumb_func\n__aeabi_fcmplt:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n"
    "  ite mi\n  movmi r0, #1\n  movpl r0, #0\n  bx lr\n"

    ".section .text.__aeabi_fcmple, \"ax\", %progbits\n"
    ".global __aeabi_fcmple\n.thumb_func\n__aeabi_fcmple:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n"
    "  ite ls\n  movls r0, #1\n  movhi r0, #0\n  bx lr\n"

    ".section .text.__aeabi_fcmpge, \"ax\", %progbits\n"
    ".global __aeabi_fcmpge\n.thumb_func\n__aeabi_fcmpge:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n"
    "  ite ge\n  movge r0, #1\n  movlt r0, #0\n  bx lr\n"

    ".section .text.__aeabi_fcmpgt, \"ax\", %progbits\n"
    ".global __aeabi_fcmpgt\n.thumb_func\n__aeabi_fcmpgt:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n"
    "  ite gt\n  movgt r0, #1\n  movle r0, #0\n  bx lr\n"

    ".section .text.__aeabi_fcmpun, \"ax\", %progbits\n"
    ".global __aeabi_fcmpun\n.thumb_func\n__aeabi_fcmpun:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n"
    "  ite vs\n  movvs r0, #1\n  movvc r0, #0\n  bx lr\n"

    ".section .text.__aeabi_cfcmple, \"ax\", %progbits\n"
    ".global __aeabi_cfcmple\n.thumb_func\n__aeabi_cfcmple:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n  bx lr\n"

    ".section .text.__aeabi_cfrcmple, \"ax\", %progbits\n"
    ".global __aeabi_cfrcmple\n.thumb_func\n__aeabi_cfrcmple:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s1, s0\n  vmrs APSR_nzcv, FPSCR\n  bx lr\n"

    ".section .text.__aeabi_cfcmpeq, \"ax\", %progbits\n"
    ".global __aeabi_cfcmpeq\n.thumb_func\n__aeabi_cfcmpeq:\n"
    "  vmov s0, r0\n  vmov s1, r1\n  vcmp.f32 s0, s1\n  vmrs APSR_nzcv, FPSCR\n  bx lr\n"
);
#endif

#endif /* S2_VFP_AEABI_H */
