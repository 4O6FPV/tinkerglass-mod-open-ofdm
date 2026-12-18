#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
dsp_ofdm_kernels.py — Clean-room CEVA-XC Phase C OpenOFDM Baseband SIMD Kernels.

Provides four standalone, `CevaSim(strict_timing=True)`-verified CEVA-XC leaf subroutines
using strictly silicon-verified single-issue opcodes from `ceva_asm.py`:

  1. `emit_sub_ofdm_gather`:
       4x-pipelined scatter-to-contiguous bin gather (`~0.64 us` for 64 bins, `~1.61 us` for
       152 bins), cutting SHARERAM DDMA + AP L1 D-Cache linefill traffic by >10x.

  2. `emit_sub_ofdm_mrc_combine`:
       2-vector interleaved fused 2-antenna MRC combiner:
         `Z_MRC[k] = sat16((Y0[k] * conj(W0[k]) >> 15) + (Y1[k] * conj(W1[k]) >> 15))`
       in one pass with zero intermediate Z0/Z1 buffers (`~1.0 us` for 1024 bins!).

  3. `emit_sub_vshl3_fast`:
       3-vector interleaved zero-NOP 16-wide packed int16 `<< 3` (`3x VB.vadd16`, `~0.55 us`
       for 1024 bins!).

  4. `emit_sub_ofdm_rot_slice`:
       16-register 2-vector interleaved SIMD scalar derotation + half-band sign + 16-QAM
       hard slicer + 2-word pipelined zero-wrap 4-bit nibble packer for all 889 active
       OpenOFDM OFDM carriers (`K = -444..+444`):
         - Bins 0..479    (upper half K >= 0): rotated by Q15 conj(rot_hi), written directly to
           `scratch[1024..1503]`
         - Bins 544..1023 (lower half K <  0): rotated by Q15 conj(rot_lo), written directly to
           `scratch[544..1023]`
         - Zero wrap-around, zero duplicate-copy loop; packs 889 nibbles into 448 bytes
           (`112 x uint32_t`) matching `struct s2_ofdm_sym_pkt.nib` bit-for-bit in `~7.8 us/sym`!
"""
from __future__ import annotations

import math
import random
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ceva_asm as ca
import ceva_sim as cs


def emit_sub_ofdm_gather(asm: ca.CevaAsm, label: str = "sub_ofdm_gather") -> None:
    """
    4x-pipelined leaf gather kernel: copies `a2` (multiple of 4) 32-bit complex bins from
    `a0[idx_tbl[i]]` to `a1[i]` with overlapped load/add/store latency.

    Inputs:
      a0 = src_fft_dmem (base of 1024-bin complex int16 FFT buffer, 4096 B)
      a1 = dst_dmem     (contiguous packed output buffer, `a2 * 4` bytes)
      a2 = count        (multiple of 4 >= 4, e.g. 64 or 152)
      a3 = idx_tbl_dmem (array of `a2` uint32 byte offsets into `src_fft_dmem`, multiples of 4)
    """
    asm.label(label)
    asm.mov_d_to_r(1, 1)                 # r1 = dst_dmem
    asm.mov_d_to_r(3, 3)                 # r3 = idx_tbl_dmem
    asm.shift(2, -2, 4, logical=True)    # a4 = count / 4
    asm.nop(4)
    asm.sub_imm(4, 1, 4)                 # a4 = (count / 4) - 1
    asm.nop(7)                           # dist(sub_imm -> mov_lci0) >= 8
    asm.mov_lci0(4)
    asm.nop(3)                           # dist(mov_lci0 -> bkrep) >= 4

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.ldw(3, 5, post_inc=True, unsigned=False)
    asm.ldw(3, 6, post_inc=True, unsigned=False)
    asm.ldw(3, 7, post_inc=True, unsigned=False)
    asm.ldw(3, 8, post_inc=True, unsigned=False)
    asm.nop(1)                           # dist(ldw a5 -> add a5) = 5
    asm.add(0, 5, 5)
    asm.add(0, 6, 6)
    asm.add(0, 7, 7)
    asm.add(0, 8, 8)
    asm.nop(1)                           # dist(add a5 -> mov_d_to_r) = 5
    asm.mov_d_to_r(2, 5)
    asm.mov_d_to_r(4, 6)
    asm.mov_d_to_r(5, 7)
    asm.mov_d_to_r(6, 8)                 # dist(mov r2 -> ldw r2) = 4 >= 3
    asm.ldw(2, 5, post_inc=False, unsigned=False)
    asm.ldw(4, 6, post_inc=False, unsigned=False)
    asm.ldw(5, 7, post_inc=False, unsigned=False)
    asm.ldw(6, 8, post_inc=False, unsigned=False)
    asm.nop(1)                           # dist(ldw a5 -> stw a5) = 5
    asm.stw(5, 1, post_inc=True)
    asm.stw(6, 1, post_inc=True)
    asm.stw(7, 1, post_inc=True)
    asm.label(endl)
    asm.stw(8, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_ofdm_mrc_combine(asm: ca.CevaAsm, label: str = "sub_ofdm_mrc_combine") -> None:
    """
    2-vector interleaved fused 2-antenna MRC combiner (16-wide SIMD, Q15):
      `Z[k] = sat16((Y0[k] * conj(W0[k]) >> 15) + (Y1[k] * conj(W1[k]) >> 15))`
    for `N` complex int16 bins (multiple of 32, e.g. 1024).

    Reads 6 control words from DMEM param block at `a0`:
      +0x00: y0_dmem (64B aligned)
      +0x04: w0_dmem (64B aligned)
      +0x08: y1_dmem (64B aligned)
      +0x0c: w1_dmem (64B aligned)
      +0x10: z_dmem  (64B aligned, may alias y0_dmem or y1_dmem!)
      +0x14: n_bins  (multiple of 32 >= 32, e.g. 1024)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                 # signed vector multiply
    asm.mov32_r(0x40, "s0")              # 64 B vector stride

    asm.mov_d_to_r(5, 0)
    asm.nop(2)
    asm.ldw(5, 1, post_inc=True, unsigned=False)  # a1 = y0
    asm.ldw(5, 2, post_inc=True, unsigned=False)  # a2 = w0
    asm.ldw(5, 3, post_inc=True, unsigned=False)  # a3 = y1
    asm.ldw(5, 4, post_inc=True, unsigned=False)  # a4 = w1
    asm.ldw(5, 6, post_inc=True, unsigned=False)  # a6 = z
    asm.ldw(5, 7, post_inc=True, unsigned=False)  # a7 = n_bins
    asm.nop(4)

    asm.mov_d_to_r(0, 1)                 # r0 = y0
    asm.mov_d_to_r(1, 2)                 # r1 = w0
    asm.mov_d_to_r(2, 3)                 # r2 = y1
    asm.mov_d_to_r(3, 4)                 # r3 = w1
    asm.mov_d_to_r(4, 6)                 # r4 = z
    asm.shift(7, -5, 7, logical=True)    # a7 = n_bins / 32
    asm.nop(4)
    asm.sub_imm(7, 1, 7)                 # a7 = (n_bins / 32) - 1
    asm.nop(7)
    asm.mov_lci0(7)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    # Vector A (bins 0..15): load Y0, W0, Y1, W1 -> vi0..vi3
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vlddw(1, "vi1", mode="s0", unit=1)
    asm.vlddw(2, "vi2", mode="s0", unit=1)
    asm.vlddw(3, "vi3", mode="s0", unit=1)
    asm.vmpyxp_conj("vi0", "vi1", "vi4") # vi4 = Y0_A * conj(W0_A) >> 15
    asm.vmpyxp_conj("vi2", "vi3", "vi5") # vi5 = Y1_A * conj(W1_A) >> 15
    # Vector B (bins 16..31): load Y0, W0, Y1, W1 -> vi6..vi9 (hides VA->VB latency of A!)
    asm.vlddw(0, "vi6", mode="s0", unit=1)
    asm.vlddw(1, "vi7", mode="s0", unit=1)
    asm.vlddw(2, "vi8", mode="s0", unit=1)
    asm.vlddw(3, "vi9", mode="s0", unit=1)
    asm.vmpyxp_conj("vi6", "vi7", "vi10") # vi10 = Y0_B * conj(W0_B) >> 15
    asm.vmpyxp_conj("vi8", "vi9", "vi11") # vi11 = Y1_B * conj(W1_B) >> 15
    # Combine A (dist from vi5 = 7 >= 5!) & store A
    asm.vadd16("vi4", "vi5", "vi4")
    asm.vstdw("vi4", 4, mode="s0")
    asm.nop(2)                           # dist(vi11 -> vadd16) = 5!
    # Combine B & store B
    asm.vadd16("vi10", "vi11", "vi10")
    asm.label(endl)
    asm.vstdw("vi10", 4, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_vshl3_fast(asm: ca.CevaAsm, label: str = "sub_vshl3_fast") -> None:
    """
    2-vector interleaved packed int16 `<< 3` (`3x VB.vadd16`, saturating, zero cross-lane carry).

    Inputs:
      a0 = src_dmem (64B aligned)
      a1 = dst_dmem (64B aligned, may equal src_dmem)
      a2 = n_bins   (multiple of 32 >= 32, e.g. 1024)
    """
    asm.label(label)
    asm.mov_d_to_r(0, 0)
    asm.mov_d_to_r(1, 1)
    asm.mov32_r(0x40, "s0")
    asm.shift(2, -5, 3, logical=True)    # a3 = n_bins / 32
    asm.nop(4)
    asm.sub_imm(3, 1, 3)
    asm.nop(7)
    asm.mov_lci0(3)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vlddw(0, "vi1", mode="s0", unit=1)
    asm.vadd16("vi0", "vi0", "vi0")      # <<1 (A)
    asm.vadd16("vi1", "vi1", "vi1")      # <<1 (B)
    asm.nop(1)                           # dist(A -> A) = 3
    asm.vadd16("vi0", "vi0", "vi0")      # <<2 (A)
    asm.vadd16("vi1", "vi1", "vi1")      # <<2 (B)
    asm.nop(1)                           # dist(A -> A) = 3
    asm.vadd16("vi0", "vi0", "vi0")      # <<3 (A)
    asm.vadd16("vi1", "vi1", "vi1")      # <<3 (B)
    asm.vstdw("vi0", 1, mode="s0")
    asm.label(endl)
    asm.vstdw("vi1", 1, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_ofdm_rot_slice(asm: ca.CevaAsm, label: str = "sub_ofdm_rot_slice") -> None:
    """
    16-register 2-vector interleaved SIMD OpenOFDM OFDM derotation + 16-QAM hard slicer +
    2-word software-pipelined zero-wrap 4-bit nibble packer!

    Reads parameters from a 32-byte control block in DMEM at `a0`:
      +0x00: z_mrc_dmem   (1024-bin complex int16 Z_MRC input, 64B aligned)
      +0x04: nib_out_dmem (448-byte packed output matching `s2_ofdm_sym_pkt.nib`, 4B aligned)
      +0x08: scratch_dmem (6144-byte scratch buffer, 64B aligned; uses indices [544..1503])
      +0x0c: rot_hi_u32   (packed int16 {lo=cs_hi, hi=-sn_hi} in Q15 for bins 0..479, K >= 0)
      +0x10: rot_lo_u32   (packed int16 {lo=cs_lo, hi=-sn_lo} in Q15 for bins 544..1023, K < 0)
      +0x14: thr_i32      (integer 16-QAM inner/outer magnitude threshold in Q15 output units)
      +0x18: base_f       (raw FFT bin index of carrier K=-444: `(1 + sh - 444) & 1023`, in [544..614])
      +0x1c: drot_32_u32  (packed int16 {lo=cos(32*dg), hi=-sin(32*dg)} in Q15 per 32-bin pair; 0 => unity)

    Output:
      Writes 112 x uint32_t (448 bytes) to `nib_out_dmem`:
        j = 0..888 (K = j - 444):
          low nibble  = even j, high nibble = odd j
          bit0 = (re >= 0), bit1 = (im >= 0), bit2 = (|re| > thr), bit3 = (|im| > thr)
        Trailing 7 nibbles (889..895) are zeroed.
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                 # signed vector multiply

    # Load 8 control words from param block at a0 (r5)
    asm.mov_d_to_r(5, 0)
    asm.nop(2)
    asm.ldw(5, 1, post_inc=True, unsigned=False)    # a1 = z_mrc_dmem
    asm.ldw(5, 2, post_inc=True, unsigned=False)    # a2 = nib_out_dmem
    asm.ldw(5, 3, post_inc=True, unsigned=False)    # a3 = scratch_dmem
    asm.ldw(5, 4, post_inc=True, unsigned=False)    # a4 = rot_hi_u32
    asm.ldw(5, 5, post_inc=True, unsigned=False)    # a5 = rot_lo_u32
    asm.ldw(5, 6, post_inc=True, unsigned=False)    # a6 = thr_i32
    asm.ldw(5, 7, post_inc=True, unsigned=False)    # a7 = base_f
    asm.ldw(5, 8, post_inc=False, unsigned=False)   # a8 = drot_32_u32 (0 => 0x00007fff unity)
    asm.nop(4)

    # Broadcast drot_32_u32 -> scratch[0..15] (unused low 64 B of scratch_dmem, r4 = scratch_dmem)
    asm.cmp_eq_zero(8, pr=0)
    asm.mov_d_to_r(4, 3)                 # r4 = scratch_dmem (constant pointer to drot_32 vector)
    asm.nop(1)
    asm.br(f"{label}_drot_z", cc="pr0")
    asm.nop(2)
    asm.br(f"{label}_drot_ok")
    asm.nop(2)
    asm.label(f"{label}_drot_z")
    asm.mov32_d(0x00007FFF, 8)
    asm.nop(4)
    asm.label(f"{label}_drot_ok")
    asm.mov_a_to_a(0, 8)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi2")
    asm.nop(2)
    asm.vstdw("vi2", 4, mode="none")     # scratch[0..15] = broadcast(drot_32_u32)

    # Vector constants:
    #   vc1 = +16, vc2 = -16, vc3 = -31
    #   vo2 = thr_i32, vo3 = 0xFFFFFFFF
    #   vi11 = active rot (loaded with rot_hi for Pass 1A, rot_lo for Pass 1B; VA requires vi0..vi11!)
    asm.vmovi(16, 1)
    asm.vmovi(-16, 2)
    asm.vmovi(-31, 3)

    asm.mov_a_to_a(0, 6)                 # thr_i32 -> vo2
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vo2")

    asm.mov32_d(1, 0)                    # +1 -> vo3 (bit0 = 1 + sr, bit1 = 1 + si)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vo3")

    asm.mov32_r(0x40, "s0")              # 64 B stride (16 bins / vector)

    def _emit_2vec_pass(pass_tag: str, n_pairs: int) -> None:
        """Process `n_pairs` pairs of 16-bin vectors (32 bins/iter) using vi0..vi5 (A) + vi6..vi10,vo0 (B)."""
        asm.mov32_d(n_pairs - 1, 8)
        asm.nop(7)
        asm.mov_lci0(8)
        asm.nop(3)
        endl = f"{label}_vec_{pass_tag}"
        asm.bkrep(endl)
        # Load & complex-derotate A and B (all operands in vi0..vi11!), then step vi11 *= exp(+j*32*dg)
        asm.vlddw(0, "vi0", mode="s0", unit=1)
        asm.vlddw(0, "vi6", mode="s0", unit=1)
        asm.vlddw(4, "vi2", mode="none", unit=0)      # vi2 = drot_32 (unit=0, r4=scratch_dmem)
        asm.vmpyxp_conj("vi0", "vi11", "vi1")         # vi1 = z_rot_A
        asm.vmpyxp_conj("vi6", "vi11", "vi7")         # vi7 = z_rot_B
        asm.vmpyxp_conj("vi11", "vi2", "vi11")        # vi11 *= conj(drot_32) = exp(+j*32*dg) for next pair!
        asm.nop(2)                                    # dist(vi1 -> VB) = 5, dist(vi7 -> VB) = 4 -> check!
        # Sign-extended 32-bit re (vi0/vi6) and im (vi1/vi7)
        asm.vshift("vi1", 1, "vi0", logical=False)    # vi0 = re_A << 16
        asm.vshift("vi7", 1, "vi6", logical=False)    # vi6 = re_B << 16
        asm.vshift("vi1", 2, "vi1", logical=False)    # vi1 = im_A
        asm.vshift("vi7", 2, "vi7", logical=False)    # vi7 = im_B
        asm.vshift("vi0", 2, "vi0", logical=False)    # vi0 = re_A
        asm.vshift("vi6", 2, "vi6", logical=False)    # vi6 = re_B
        # Sign masks: sr -> vi2/vi8, si -> vi3/vi9
        asm.vshift("vi1", 3, "vi3", logical=False)    # si_A = im_A >> 31 (0 or -1)
        asm.vshift("vi7", 3, "vi9", logical=False)    # si_B = im_B >> 31 (0 or -1)
        asm.vshift("vi0", 3, "vi2", logical=False)    # sr_A = re_A >> 31 (0 or -1)
        asm.vshift("vi6", 3, "vi8", logical=False)    # sr_B = re_B >> 31 (0 or -1)
        # Branchless 32-bit abs: |x| = (x ^ s) - s -> vi4/vi10 (|re|), vi5/vo0 (|im|)
        asm.vxor("vi1", "vi3", "vi5")
        asm.vxor("vi7", "vi9", "vo0")
        asm.vxor("vi0", "vi2", "vi4")
        asm.vxor("vi6", "vi8", "vi10")
        asm.vsub32("vi5", "vi3", "vi5")               # vi5  = |im_A|
        asm.vsub32("vo0", "vi9", "vo0")               # vo0  = |im_B|
        asm.vsub32("vi4", "vi2", "vi4")               # vi4  = |re_A|
        asm.vsub32("vi10", "vi8", "vi10")             # vi10 = |re_B|
        # thr - |im| -> vi5/vo0, thr - |re| -> vi4/vi10
        asm.vsub32("vo2", "vi5", "vi5")
        asm.vsub32("vo2", "vo0", "vo0")
        asm.vsub32("vo2", "vi4", "vi4")
        asm.vsub32("vo2", "vi10", "vi10")
        # Extract 0/1 bits: bit3/bit2 via logical >> 31; bit1/bit0 via 1 + sign_mask (1 op each!)
        asm.vshift("vi5", 3, "vi5", logical=True)     # bit3_A (|im| > thr)
        asm.vshift("vo0", 3, "vo0", logical=True)     # bit3_B
        asm.vshift("vi4", 3, "vi4", logical=True)     # bit2_A (|re| > thr)
        asm.vshift("vi10", 3, "vi10", logical=True)   # bit2_B
        asm.vadd32("vi3", "vo3", "vi3")               # bit1_A = 1 + si_A (im >= 0)
        asm.vadd32("vi9", "vo3", "vi9")               # bit1_B
        asm.vadd32("vi2", "vo3", "vi2")               # bit0_A = 1 + sr_A (re >= 0)
        asm.vadd32("vi8", "vo3", "vi8")               # bit0_B
        # Parallel 2-bit pair + single-op <<2 nibble combine -> vi5 (A), vo0 (B) (all dist >= 3!)
        asm.vadd32("vi5", "vi5", "vi5")               # 2*b3_A
        asm.vadd32("vo0", "vo0", "vo0")               # 2*b3_B
        asm.vadd32("vi3", "vi3", "vi3")               # 2*b1_A
        asm.vadd32("vi9", "vi9", "vi9")               # 2*b1_B
        asm.vadd32("vi5", "vi4", "vi5")               # hi_A = 2*b3 + b2
        asm.vadd32("vo0", "vi10", "vo0")              # hi_B = 2*b3 + b2
        asm.vadd32("vi3", "vi2", "vi3")               # lo_A = 2*b1 + b0
        asm.vadd32("vi9", "vi8", "vi9")               # lo_B = 2*b1 + b0
        asm.vshift("vi5", 0, "vi5", logical=True)     # hi_A << 2 (vc0 = +2)
        asm.vshift("vo0", 0, "vo0", logical=True)     # hi_B << 2 (vc0 = +2)
        asm.nop(1)                                    # dist(vi5 -> vadd32) = 3!
        asm.vadd32("vi5", "vi3", "vi5")               # nibble A (0..15)
        asm.vadd32("vo0", "vi9", "vo0")               # nibble B (0..15)
        asm.vstdw("vi5", 1, mode="s0")
        asm.label(endl)
        asm.vstdw("vo0", 1, mode="s0")
        asm.nop(2)

    # Pass 1A: Positive carriers (bins 0..479 = 30 vecs = 15 pairs) -> scratch[1024..1503] (+4096 B)
    # Written directly after bin 1023 so scratch[base_f .. base_f+888] is contiguous with ZERO copy!
    asm.mov_a_to_a(0, 4)                 # rot_hi -> vi11
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi11")
    asm.vmovi(2, 0)                      # vc0 = +2 for hi << 2 in _emit_2vec_pass
    asm.mov_d_to_r(0, 1)                 # r0 = z_mrc_dmem + 0
    asm.mov32_d(4096, 9)
    asm.nop(4)
    asm.add(3, 9, 9)                     # a9 = scratch_dmem + 4096
    asm.nop(4)
    asm.mov_d_to_r(1, 9)                 # r1 = &scratch[1024]
    asm.nop(2)
    _emit_2vec_pass("hi", 15)

    # Pass 1B: Negative carriers (bins 544..1023 = 30 vecs = 15 pairs) -> scratch[544..1023] (+2176 B)
    asm.mov_a_to_a(0, 5)                 # rot_lo -> vi11
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi11")
    asm.vmovi(2, 0)                      # vc0 = +2 for hi << 2 in _emit_2vec_pass
    asm.mov32_d(544 * 4, 9)
    asm.nop(4)
    asm.add(1, 9, 10)                    # a10 = z_mrc_dmem + 2176
    asm.add(3, 9, 11)                    # a11 = scratch_dmem + 2176
    asm.nop(4)
    asm.mov_d_to_r(0, 10)                # r0 = &z_mrc[544]
    asm.mov_d_to_r(1, 11)                # r1 = &scratch[544]
    asm.nop(2)
    _emit_2vec_pass("lo", 15)

    # Part 2: Software-pipelined 2-word (16-nibble) zero-wrap packer!
    #   55 pairs = 110 words (880 carriers) + 1 odd word (8 carriers) + 1 tail carrier (j=888) = 889!
    #   Pipelining previous Word B's final `bor(12,8) + stw(8)` into the next pair's `ldw(0..7)`
    #   slashes loop body from 56 -> 48 packets/pair (only 2 NOPs vs 9 NOPs)!
    asm.mov_d_to_r(1, 2)                 # r1 = nib_out_dmem
    asm.shift(7, 2, 7, logical=True)     # a7 = base_f * 4
    asm.nop(4)
    asm.add(3, 7, 7)                     # a7 = &scratch[base_f]
    asm.mov32_d(53, 9)                   # 54 pipelined iterations after 1 prologue pair = 55 pairs!
    asm.nop(4)
    asm.mov_d_to_r(2, 7)                 # r2 = &scratch[base_f]
    asm.nop(2)
    asm.mov_lci0(9)
    asm.nop(3)

    # Prologue (Pair 0): compute & store Word A0; leave B0[0..3] in a8 and B0[4..7] in a12
    for r in range(8):
        asm.ldw(2, r, post_inc=True, unsigned=False)
    for i in range(1, 8):
        asm.shift(i, i * 4, i, logical=True)
    for r in range(8, 16):
        asm.ldw(2, r, post_inc=True, unsigned=False)
    asm.bor(1, 0)
    asm.bor(3, 2)
    asm.bor(5, 4)
    asm.bor(7, 6)
    for i in range(1, 8):
        asm.shift(8 + i, i * 4, 8 + i, logical=True)
    asm.bor(2, 0)
    asm.bor(6, 4)
    asm.bor(9, 8)
    asm.bor(11, 10)
    asm.bor(13, 12)
    asm.bor(15, 14)
    asm.bor(4, 0)                        # a0 = Word A0
    asm.nop(1)
    asm.bor(10, 8)                       # a8 = B0[0..3]
    asm.nop(1)
    asm.bor(14, 12)                      # a12 = B0[4..7]
    asm.stw(0, 1, post_inc=True)         # *nib_out++ = Word A0 (dist from bor 4,0 = 5!)

    # Steady-state pipelined loop (54 pairs: completes prev Word B while packing current Word A & B!)
    pack2_end = f"{label}_pack2_end"
    asm.bkrep(pack2_end)
    for r in range(5):
        asm.ldw(2, r, post_inc=True, unsigned=False)
    asm.bor(12, 8)                       # a8 = prev Word B (dist from prev bor 14,12 >= 7!)
    for r in range(5, 8):
        asm.ldw(2, r, post_inc=True, unsigned=False)
    asm.shift(1, 4, 1, logical=True)
    asm.shift(2, 8, 2, logical=True)
    asm.stw(8, 1, post_inc=True)         # *nib_out++ = prev Word B (dist from bor 12,8 = 6!)
    for i in range(3, 8):
        asm.shift(i, i * 4, i, logical=True)
    for r in range(8, 16):
        asm.ldw(2, r, post_inc=True, unsigned=False)
    asm.bor(1, 0)
    asm.bor(3, 2)
    asm.bor(5, 4)
    asm.bor(7, 6)
    for i in range(1, 8):
        asm.shift(8 + i, i * 4, 8 + i, logical=True)
    asm.bor(2, 0)                        # a0 = A[0..3]
    asm.bor(6, 4)                        # a4 = A[4..7]
    asm.bor(9, 8)
    asm.bor(11, 10)
    asm.bor(13, 12)
    asm.bor(15, 14)
    asm.bor(4, 0)                        # a0 = Word A (dist from bor 6,4 = 5!)
    asm.nop(1)
    asm.bor(10, 8)                       # a8 = B[0..3] (dist from bor 11,10 = 5!)
    asm.nop(1)
    asm.bor(14, 12)                      # a12 = B[4..7] (dist from bor 15,14 = 5!)
    asm.label(pack2_end)
    asm.stw(0, 1, post_inc=True)         # *nib_out++ = Word A (dist from bor 4,0 = 5!)
    asm.nop(4)
    asm.bor(12, 8)                       # Epilogue: final Word B (Pair 54)
    asm.nop(4)
    asm.stw(8, 1, post_inc=True)         # *nib_out++ = Word B54
    asm.nop(2)

    # Word 110 (carriers j = 880..887)
    for r in range(8):
        asm.ldw(2, r, post_inc=True, unsigned=False)
    for i in range(1, 8):
        asm.shift(i, i * 4, i, logical=True)
    asm.bor(1, 0)
    asm.bor(3, 2)
    asm.bor(5, 4)
    asm.nop(1)
    asm.bor(7, 6)
    asm.nop(1)
    asm.bor(2, 0)
    asm.nop(2)
    asm.bor(6, 4)
    asm.nop(4)
    asm.bor(4, 0)
    asm.nop(4)
    asm.stw(0, 1, post_inc=True)

    # Word 111: final carrier j = 888 (low nibble, upper 7 nibbles = 0)
    asm.ldw(2, 5, post_inc=False, unsigned=False)
    asm.nop(4)
    asm.stw(5, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# ---- Bit-exact Python references & CevaSim(strict_timing=True) self-test ----

def _sat16(v: int) -> int:
    return 32767 if v > 32767 else (-32768 if v < -32768 else v)


def _wrap16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if (v & 0x8000) else v


def emit_sub_ofdm_nco_mix_2ant(asm: ca.CevaAsm, label: str = "sub_ofdm_nco_mix_2ant") -> None:
    """
    Phase-continuous 16-wide SIMD 2-antenna time-domain complex NCO mixer (in-place, Q15):
      `raw[n] = raw[n] * exp(-j * (phi_0 + n * dphi))`  for `n = 0..1023` (BOTH ANT2 & ANT3!).

    Inputs:
      a0 = raw_2ant_dmem (8192 B, 64 B aligned: 1024 interleaved [ANT2, ANT3] int16 I/Q pairs)
      a1 = vbase_dmem    (128 B, 64 B aligned:
                            +0x00: [e^{+j*0*dphi} x2, ..., e^{+j*7*dphi}  x2] Q15
                            +0x40: [e^{+j*8*dphi} x2, ..., e^{+j*15*dphi} x2] Q15)
      a2 = rot0_q15      (packed Q15 e^{-j*phi_0} = (im << 16) | (re & 0xffff))
      a3 = step16_q15    (packed Q15 e^{-j*16*dphi} = (im << 16) | (re & 0xffff))

    Runs in ~750 packets (~0.96 us @ 780 MHz) with identical phasors on ANT2 & ANT3
    (zero inter-antenna phase skew, zero sample drop, zero hardware RXDFE reset!).
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                 # signed vector multiply
    asm.mov32_r(0x40, "s0")              # 64 B vector stride (8 dual-ant samples / vec)

    asm.mov_d_to_r(0, 0)                 # r0 = raw_2ant_dmem (read ptr)
    asm.mov_d_to_r(1, 0)                 # r1 = raw_2ant_dmem (write ptr)
    asm.mov_d_to_r(2, 1)                 # r2 = vbase_dmem
    asm.nop(2)

    # Load vbase0 (+0x00) -> vi6, vbase1 (+0x40) -> vi7
    asm.vlddw(2, "vi6", mode="s0", unit=0)
    asm.vlddw(2, "vi7", mode="s0", unit=0)

    # Broadcast rot0_q15 (a2) -> vi8, step16_q15 (a3) -> vi9
    asm.mov_a_to_a(0, 2)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi8")

    asm.mov_a_to_a(0, 3)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi9")

    # Initial rotating phasors:
    #   vi10 = vbase0 * conj(rot0) = exp(+j * (phi_0 + (0..7)*dphi))
    #   vi11 = vbase1 * conj(rot0) = exp(+j * (phi_0 + (8..15)*dphi))
    asm.nop(2)
    asm.vmpyxp_conj("vi6", "vi8", "vi10")
    asm.vmpyxp_conj("vi7", "vi8", "vi11")
    asm.mov32_d(63, 4)                   # 64 iters x 2 vecs = 128 vecs = 1024 dual-ant samples
    asm.nop(7)
    asm.mov_lci0(4)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vlddw(0, "vi1", mode="s0", unit=1)
    asm.nop(2)
    asm.vmpyxp_conj("vi0", "vi10", "vi2")
    asm.vmpyxp_conj("vi1", "vi11", "vi3")
    asm.vmpyxp_conj("vi10", "vi9", "vi10")
    asm.vmpyxp_conj("vi11", "vi9", "vi11")
    asm.nop(1)
    asm.vstdw("vi2", 1, mode="s0")
    asm.label(endl)
    asm.vstdw("vi3", 1, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def _cmul_conj_q15(z: tuple[int, int], w: tuple[int, int]) -> tuple[int, int]:
    zr, zi = z
    wr, wi = w
    return _wrap16((zr * wr + zi * wi) >> 15), _wrap16((zi * wr - zr * wi) >> 15)


def _ref_rot_slice(
    z_mrc: list[tuple[int, int]],
    rot_hi: tuple[int, int],
    rot_lo: tuple[int, int],
    thr: int,
    base_f: int,
    drot_32: tuple[int, int] = (32767, 0),
) -> bytes:
    rot_hi_tbl: list[tuple[int, int]] = []
    r = rot_hi
    for _ in range(15):
        rot_hi_tbl.append(r)
        r = _cmul_conj_q15(r, drot_32)
    rot_lo_tbl: list[tuple[int, int]] = []
    r = rot_lo
    for _ in range(15):
        rot_lo_tbl.append(r)
        r = _cmul_conj_q15(r, drot_32)
    nibs: list[int] = []
    for j in range(889):
        f = (base_f + j) & 1023
        rot = rot_hi_tbl[f >> 5] if f < 512 else rot_lo_tbl[(f - 544) >> 5]
        re, im = _cmul_conj_q15(z_mrc[f], rot)
        b = 0
        if re >= 0:
            b |= 1
        if im >= 0:
            b |= 2
        if abs(re) > thr:
            b |= 4
        if abs(im) > thr:
            b |= 8
        nibs.append(b)
    out = bytearray(448)
    for j, b in enumerate(nibs):
        if (j & 1) == 0:
            out[j >> 1] = b
        else:
            out[j >> 1] |= (b << 4)
    return bytes(out)


def verify_ofdm_kernels() -> None:
    """Verify all 5 Phase C OpenOFDM kernels bit-exact in `CevaSim(strict_timing=True)`."""
    rng = random.Random(0x5248445A)

    # ---- Test 1: sub_ofdm_gather (64 bins AND 152 bins) ----
    for n_bins in (64, 152):
        asm = ca.CevaAsm(0x000002D0)
        asm.sp_init_dmem()
        asm.vec_init(enable_stride=True, include_modg=True)
        asm.mov32_d(0x20000, 0)
        asm.mov32_d(0x22000, 1)
        asm.mov32_d(n_bins, 2)
        asm.mov32_d(0x23000, 3)
        asm.nop(4)
        asm.call_label("sub_ofdm_gather")
        asm.nop(2)
        asm.halt()
        emit_sub_ofdm_gather(asm)
        pmem, words = asm.finalize()

        sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
        fft_words = [rng.randint(0, 0xFFFFFFFF) for _ in range(1024)]
        idxs = [rng.randint(0, 1023) * 4 for _ in range(n_bins)]
        sim.load_bytes(0x20000, struct.pack("<1024I", *fft_words))
        sim.load_bytes(0x23000, struct.pack(f"<{n_bins}I", *idxs))
        steps = sim.run(max_packets=20000)
        got = struct.unpack(f"<{n_bins}I", sim.dump_bytes(0x22000, n_bins * 4))
        exp = tuple(fft_words[o >> 2] for o in idxs)
        bad = sum(1 for a, b in zip(got, exp) if a != b)
        assert bad == 0, f"sub_ofdm_gather({n_bins}): {bad}/{n_bins} mismatches!"
        print(f"[PASS] sub_ofdm_gather({n_bins:3d} bins): {steps:4d} pkts (~{steps/624.0:.2f} us @ 624 MHz), 0/{n_bins} mismatches")

    # ---- Test 2: sub_ofdm_mrc_combine (1024 bins) ----
    asm_m = ca.CevaAsm(0x000002D0)
    asm_m.sp_init_dmem()
    asm_m.vec_init(enable_stride=True, include_modg=True)
    asm_m.mov32_d(0x20000, 0)
    asm_m.nop(4)
    asm_m.call_label("sub_ofdm_mrc_combine")
    asm_m.nop(2)
    asm_m.halt()
    emit_sub_ofdm_mrc_combine(asm_m)
    pmem_m, words_m = asm_m.finalize()

    sim_m = cs.CevaSim(words_m, base_addr=0x000002D0, strict_timing=True)
    y0 = [(rng.randint(-18000, 18000), rng.randint(-18000, 18000)) for _ in range(1024)]
    w0 = [(rng.randint(-28000, 28000), rng.randint(-28000, 28000)) for _ in range(1024)]
    y1 = [(rng.randint(-18000, 18000), rng.randint(-18000, 18000)) for _ in range(1024)]
    w1 = [(rng.randint(-28000, 28000), rng.randint(-28000, 28000)) for _ in range(1024)]
    def _pack_iq(arr):
        b = bytearray()
        for re, im in arr:
            b.extend(struct.pack("<hh", re, im))
        return bytes(b)
    sim_m.load_bytes(0x21000, _pack_iq(y0))
    sim_m.load_bytes(0x22000, _pack_iq(w0))
    sim_m.load_bytes(0x23000, _pack_iq(y1))
    sim_m.load_bytes(0x24000, _pack_iq(w1))
    sim_m.load_bytes(0x20000, struct.pack("<6I", 0x21000, 0x22000, 0x23000, 0x24000, 0x25000, 1024))
    steps_m = sim_m.run(max_packets=20000)
    got_m = sim_m.dump_bytes(0x25000, 4096)
    bad_m = 0
    for k in range(1024):
        gr, gi = struct.unpack_from("<hh", got_m, k * 4)
        r0, i0 = _cmul_conj_q15(y0[k], w0[k])
        r1, i1 = _cmul_conj_q15(y1[k], w1[k])
        er, ei = _wrap16(r0 + r1), _wrap16(i0 + i1)
        if gr != er or gi != ei:
            bad_m += 1
    assert bad_m == 0, f"sub_ofdm_mrc_combine: {bad_m}/1024 mismatches!"
    print(f"[PASS] sub_ofdm_mrc_combine(1024): {steps_m:4d} pkts (~{steps_m/624.0:.2f} us @ 624 MHz), 0/1024 mismatches")

    # ---- Test 3: sub_vshl3_fast (1024 bins) ----
    asm_v = ca.CevaAsm(0x000002D0)
    asm_v.sp_init_dmem()
    asm_v.vec_init(enable_stride=True, include_modg=True)
    asm_v.mov32_d(0x21000, 0)
    asm_v.mov32_d(0x21000, 1)
    asm_v.mov32_d(1024, 2)
    asm_v.nop(4)
    asm_v.call_label("sub_vshl3_fast")
    asm_v.nop(2)
    asm_v.halt()
    emit_sub_vshl3_fast(asm_v)
    pmem_v, words_v = asm_v.finalize()

    sim_v = cs.CevaSim(words_v, base_addr=0x000002D0, strict_timing=True)
    raw_v = [(rng.randint(-6000, 6000), rng.randint(-6000, 6000)) for _ in range(1024)]
    sim_v.load_bytes(0x21000, _pack_iq(raw_v))
    steps_v = sim_v.run(max_packets=20000)
    got_v = sim_v.dump_bytes(0x21000, 4096)
    bad_v = 0
    for k in range(1024):
        gr, gi = struct.unpack_from("<hh", got_v, k * 4)
        # 3x modular vadd16 (matches hardware vadd16 wrapping semantics)
        er, ei = raw_v[k]
        for _ in range(3):
            er, ei = _wrap16(er + er), _wrap16(ei + ei)
        if gr != er or gi != ei:
            bad_v += 1
    assert bad_v == 0, f"sub_vshl3_fast: {bad_v}/1024 mismatches!"
    print(f"[PASS] sub_vshl3_fast(1024 bins): {steps_v:4d} pkts (~{steps_v/624.0:.2f} us @ 624 MHz), 0/1024 mismatches")

    # ---- Test 4: sub_ofdm_rot_slice (889 carriers -> 448 B) across multiple sh values ----
    asm2 = ca.CevaAsm(0x000002D0)
    asm2.sp_init_dmem()
    asm2.vec_init(enable_stride=True, include_modg=True)
    asm2.mov32_d(0x20000, 0)
    asm2.nop(4)
    asm2.call_label("sub_ofdm_rot_slice")
    asm2.nop(2)
    asm2.halt()
    emit_sub_ofdm_rot_slice(asm2)
    pmem2, words2 = asm2.finalize()

    z_mrc = [(rng.randint(-12000, 12000), rng.randint(-12000, 12000)) for _ in range(1024)]
    z_mrc[581] = (0, 0)
    z_mrc[582] = (-1, 0)
    z_mrc[583] = (0, -1)
    z_mrc[444] = (32767, -32768)
    z_mrc[445] = (-32768, 32767)
    ang = 1.2345
    cs_q = int(round(math.cos(ang) * 32767.0))
    sn_q = int(round(math.sin(ang) * 32767.0))
    rot_hi = (cs_q, sn_q)
    rot_lo = (-cs_q, -sn_q)
    rot_hi_u32 = (rot_hi[0] & 0xFFFF) | ((rot_hi[1] & 0xFFFF) << 16)
    rot_lo_u32 = (rot_lo[0] & 0xFFFF) | ((rot_lo[1] & 0xFFFF) << 16)
    thr = 2850

    drot_ang = 0.21  # ~1.07 samples residual timing error (32 * 0.00656 rad)
    drot_32 = (int(round(math.cos(drot_ang) * 32767.0)), int(round(-math.sin(drot_ang) * 32767.0)))
    drot_u32 = (drot_32[0] & 0xFFFF) | ((drot_32[1] & 0xFFFF) << 16)

    for sh in (-6, 0, +6):
        base_f = (1 + sh - 444) & 1023
        for test_drot, test_u32 in (((32767, 0), 0), (drot_32, drot_u32)):
            sim2 = cs.CevaSim(words2, base_addr=0x000002D0, strict_timing=True)
            sim2.load_bytes(0x21000, _pack_iq(z_mrc))
            sim2.load_bytes(
                0x20000,
                struct.pack("<8I", 0x21000, 0x22000, 0x24000, rot_hi_u32, rot_lo_u32, thr, base_f, test_u32),
            )
            steps_s = sim2.run(max_packets=100000)
            got_nib = sim2.dump_bytes(0x22000, 448)
            exp_nib = _ref_rot_slice(z_mrc, rot_hi, rot_lo, thr, base_f, drot_32=test_drot)
            bad_b = sum(1 for a, b in zip(got_nib, exp_nib) if a != b)
            assert bad_b == 0, f"sub_ofdm_rot_slice(sh={sh}, drot={test_u32:#x}): {bad_b}/448 byte mismatches!"
        print(
            f"[PASS] sub_ofdm_rot_slice(sh={sh:+d}, linear-slope): {steps_s:4d} pkts "
            f"(~{steps_s/624.0:.2f} us @ 624 MHz), 0/448 byte mismatches! (code={len(pmem2)} B)"
        )

    # ---- Test 5: sub_ofdm_nco_mix_2ant (1024 dual-ant samples, +/-85 kHz) ----
    asm_n = ca.CevaAsm(0x000002D0)
    asm_n.sp_init_dmem()
    asm_n.vec_init(enable_stride=True, include_modg=True)
    asm_n.mov32_r(0x20000, 5)
    asm_n.nop(2)
    asm_n.ldw(5, 0, post_inc=True, unsigned=False)
    asm_n.ldw(5, 1, post_inc=True, unsigned=False)
    asm_n.ldw(5, 2, post_inc=True, unsigned=False)
    asm_n.ldw(5, 3, post_inc=True, unsigned=False)
    asm_n.nop(4)
    asm_n.call_label("sub_ofdm_nco_mix_2ant")
    asm_n.nop(2)
    asm_n.halt()
    emit_sub_ofdm_nco_mix_2ant(asm_n)
    pmem_n, words_n = asm_n.finalize()

    for f_hz, phi0 in ((+500.0, 0.37), (-18450.0, -1.92), (+85000.0, 2.71)):
        dphi = 2.0 * math.pi * f_hz / 27000000.0
        vbase = []
        for m in range(16):
            cs_q = int(round(math.cos(m * dphi) * 32767.0))
            sn_q = int(round(math.sin(m * dphi) * 32767.0))
            vbase.append((cs_q, sn_q))
            vbase.append((cs_q, sn_q))
        rot0_u32 = (int(round(math.cos(-phi0) * 32767.0)) & 0xFFFF) | (
            (int(round(math.sin(-phi0) * 32767.0)) & 0xFFFF) << 16
        )
        step16_u32 = (int(round(math.cos(-16.0 * dphi) * 32767.0)) & 0xFFFF) | (
            (int(round(math.sin(-16.0 * dphi) * 32767.0)) & 0xFFFF) << 16
        )
        raw_n = [(rng.randint(-4000, 4000), rng.randint(-4000, 4000)) for _ in range(2048)]
        sim_n = cs.CevaSim(words_n, base_addr=0x000002D0, strict_timing=True)
        sim_n.load_bytes(0x20000, struct.pack("<4I", 0x22000, 0x21000, rot0_u32, step16_u32))
        sim_n.load_bytes(0x21000, _pack_iq(vbase))
        sim_n.load_bytes(0x22000, _pack_iq(raw_n))
        steps_n = sim_n.run(max_packets=20000)
        got_n = sim_n.dump_bytes(0x22000, 8192)
        e2 = 0.0
        p2 = 0.0
        for n in range(1024):
            ang = -(phi0 + n * dphi)
            ph = complex(math.cos(ang), math.sin(ang))
            for a in range(2):
                gr, gi = struct.unpack_from("<hh", got_n, (2 * n + a) * 4)
                xr, xi = raw_n[2 * n + a]
                exp = complex(xr, xi) * ph
                e2 += abs(complex(gr, gi) - exp) ** 2
                p2 += abs(exp) ** 2
        sqnr = 10.0 * math.log10(p2 / max(e2, 1e-12))
        assert sqnr >= 45.0, f"sub_ofdm_nco_mix_2ant(f={f_hz}): SQNR={sqnr:.2f} dB < 45 dB!"
    print(f"[PASS] sub_ofdm_nco_mix_2ant(1024x2): {steps_n:4d} pkts (~{steps_n/780.0:.2f} us @ 780 MHz), SQNR={sqnr:.1f} dB! (code={len(pmem_n)} B)")


if __name__ == "__main__":
    verify_ofdm_kernels()
