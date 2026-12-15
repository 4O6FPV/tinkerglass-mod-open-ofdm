#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
ceva_sim.py — Clean-room timing-checked CEVA-XC simulator & pipeline hazard
verifier for DJI Sparrow2's Radio DSP.

Executes execution-order 16-bit instruction halfwords emitted by `ceva_asm.py`
(`CevaAsm`), enforcing device-measured non-interlocked pipeline latencies, scalar
`modg` store-saturation rules, `SQ.bkrep` hardware-loop silicon rules, and 16-wide
dual-unit vector/SIMD semantics (`LS0`/`LS1`, `VB`, `VA`).

Usage:
  python sparrow2_sdk/tools/ceva_sim.py selftest
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import struct
import sys
from typing import Callable

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
import ceva_asm as asm_mod

M32 = 0xFFFFFFFF


class SimError(RuntimeError):
    """Raised on illegal instruction, unsupported encoding, or silicon rule violation."""


class TimingHazard(SimError):
    """Raised when an instruction reads a register before its pipeline latency has elapsed."""


def _s32(v: int) -> int:
    v &= M32
    return v - 0x100000000 if (v & 0x80000000) else v


def _s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if (v & 0x8000) else v


def _s8(v: int) -> int:
    v &= 0xFF
    return v - 0x100 if (v & 0x80) else v


@dataclass
class WriteInfo:
    pkt: int
    pc: int
    kind: str


@dataclass
class LoopFrame:
    start_idx: int
    end_idx: int
    remaining: int  # remaining extra iterations after current pass
    tail_idx: int


@dataclass
class HazardRecord:
    pkt: int
    pc: int
    reg: str
    consumer: str
    producer: str
    producer_pc: int
    actual_dist: int
    required_dist: int

    def __str__(self) -> str:
        extra = " [hardware returns 0!]" if self.producer == "vb_alu" and self.consumer == "vb" else ""
        return (
            f"PC={self.pc:#010x} (pkt {self.pkt}): {self.consumer} reads {self.reg} "
            f"{self.actual_dist} pkt(s) after {self.producer} @ {self.producer_pc:#010x} "
            f"(need >= {self.required_dist}){extra}"
        )


def required_distance(producer: str, consumer: str, strict: bool = True) -> int:
    """
    Device-measured packet distance from `producer` to `consumer` (1 = immediately next packet).
    `strict=True` enforces safe rules; `strict=False` enforces observed minimums.
    """
    # Sequencer reads `aN` 3 packets earlier than normal units for `SQ.mov aN,lci0`!
    if consumer == "sq_lci0":
        return required_distance(producer, "generic", strict=strict) + 3
    if producer == "sq_mov_lci0" and consumer == "sq_bkrep":
        return 4
    if producer == "sq_modlci" and consumer == "sq_bkrep":
        return 3

    # Vector paths
    if producer == "vb_alu":
        if consumer == "vstdw":
            return 1
        return 3
    if producer == "vb_vxor":
        if consumer == "vstdw":
            return 1
        return 2
    if producer == "vlddw":
        return 1
    if producer == "va":
        if consumer == "vstdw":
            return 4 if strict else 3
        return 5 if strict else 4
    if producer == "cpm_in":
        return 7 if strict else 6
    if producer == "vb_vmovi":
        return 3
    if producer == "vb_vmova_vc":
        return 2

    # Scalar paths
    if producer == "post_inc":
        if consumer == "sc_adds":
            return 2
        return 1
    if producer == "m_add":
        if consumer == "ls0_st_val":
            return 1
        if consumer == "sc_mov_ar":
            return 4
        return 5
    if producer in ("m_alu", "s_alu"):
        return 5
    if producer == "s_and":
        if consumer == "sc_mov_ar":
            return 3
        return 5
    if producer == "s_mov_imm":
        return 4
    if producer == "ls0_ld":
        return 5 if strict else 4
    if producer == "sc_mov_imm":
        return 3
    if producer == "sc_adds":
        if consumer == "ls0_addr":
            return 2
        return 3
    if producer in ("sc_mov_ar", "sc_mov_rr"):
        if consumer in ("sc_cmpzs", "sc_adds", "sc_mov_rr"):
            return 2
        return 3 if strict else 2
    if producer == "sc_cmpzs":
        return 2 if strict else 1
    if producer == "cmp_eq":
        return 2
    return 1


class CevaSim:
    """
    Instruction-level timing-checked simulator for Sparrow2 CEVA-XC code.
    Operates directly on execution-order 16-bit halfwords (`words`).
    """

    def __init__(
        self,
        words: list[int],
        base_addr: int = 0x00000000,
        dmem: dict[int, int] | None = None,
        strict_timing: bool = True,
        collect_hazards: bool = False,
        allow_loop_tail: bool = False,
        check_vps0: bool = True,
        call_hooks: dict[int, Callable[["CevaSim"], None]] | None = None,
        cpm_regs: dict[int, int] | None = None,
    ) -> None:
        self.words = list(words)
        self.base_addr = base_addr
        self.strict_timing = strict_timing
        self.collect_hazards = collect_hazards
        self.allow_loop_tail = allow_loop_tail
        self.check_vps0 = check_vps0
        self.call_hooks: dict[int, Callable[["CevaSim"], None]] = dict(call_hooks or {})
        self.cpm: dict[int, int] = dict(cpm_regs or {})

        # Byte-addressed sparse memory (word-aligned helpers below)
        self.mem: dict[int, int] = {}
        if dmem:
            for addr, val in dmem.items():
                self.write_u32(addr, val)

        # Architectural state (matches hardware reset state)
        self.sc: list[int] = [0] * 32
        self.a: list[int] = [0] * 16
        self.a_unsigned: list[bool] = [False] * 16
        self.preds: dict[str, bool] = {
            **{f"pr{i}": False for i in range(4)},
            **{f"prs{i}": False for i in range(4)},
            **{f"prg{i}": False for i in range(3)},
        }
        self.lci0: int = 0
        self.modg: int = 0  # 0 at reset -> store saturation ON! 0x1B -> OFF
        self.vux: int = 0
        self.stride0: int = 0
        self.stride1: int = 0
        self.vlbf: dict[str, int] = {
            "vps0": 0,
            "vmsn0": 0,
            "vsatmod": 0,
            "vrndx": 0,
            "vrndv": 0,
        }
        # 16 vector registers (vi0..vi11, vo0..vo3), each 16 x u32 (unit 0 = 0..7, unit 1 = 8..15)
        self.vreg: list[list[int]] = [[0] * 16 for _ in range(16)]
        self.vc: list[int] = [0] * 4
        self.imask: int = 0
        self.ipendt: int = 0
        self.irq_enabled: bool = False

        # Pipeline write scoreboard: reg_key -> WriteInfo
        self._writes: dict[str, WriteInfo] = {}
        self.hazards: list[HazardRecord] = []
        self.pkt: int = 0
        self.halted: bool = False
        self._loops: list[LoopFrame] = []
        self._ret_stack: list[int] = []

    # ---- Memory helpers ----
    def read_u8(self, addr: int) -> int:
        return self.mem.get(addr & M32, 0)

    def write_u8(self, addr: int, val: int) -> None:
        self.mem[addr & M32] = val & 0xFF

    def read_u32(self, addr: int) -> int:
        a = addr & M32
        return (
            self.read_u8(a)
            | (self.read_u8(a + 1) << 8)
            | (self.read_u8(a + 2) << 16)
            | (self.read_u8(a + 3) << 24)
        )

    def write_u32(self, addr: int, val: int) -> None:
        a = addr & M32
        v = val & M32
        self.write_u8(a, v & 0xFF)
        self.write_u8(a + 1, (v >> 8) & 0xFF)
        self.write_u8(a + 2, (v >> 16) & 0xFF)
        self.write_u8(a + 3, (v >> 24) & 0xFF)

    def load_bytes(self, addr: int, data: bytes) -> None:
        a = addr & M32
        for k, b in enumerate(data):
            self.mem[(a + k) & M32] = b

    def dump_bytes(self, addr: int, length: int) -> bytes:
        a = addr & M32
        return bytes(self.mem.get((a + k) & M32, 0) for k in range(length))

    # ---- Scoreboard helpers ----
    def _record_write(self, reg: str, pc: int, kind: str) -> None:
        self._writes[reg] = WriteInfo(pkt=self.pkt, pc=pc, kind=kind)

    def _check_read(self, reg: str, pc: int, consumer: str) -> None:
        info = self._writes.get(reg)
        if info is None:
            return
        dist = self.pkt - info.pkt
        req = required_distance(info.kind, consumer, strict=self.strict_timing)
        if dist < req:
            rec = HazardRecord(
                pkt=self.pkt,
                pc=pc,
                reg=reg,
                consumer=consumer,
                producer=info.kind,
                producer_pc=info.pc,
                actual_dist=dist,
                required_dist=req,
            )
            self.hazards.append(rec)
            if not self.collect_hazards:
                raise TimingHazard(str(rec))

    def _store_acc_word(self, areg: int, addr: int) -> None:
        val = self.a[areg] & M32
        # Model hardware post-reset scalar store saturation when modg != 0x1B:
        # positive unsigned 32-bit values with bit31=1 clamp to 0x7FFFFFFF!
        if self.modg != 0x001B and self.a_unsigned[areg] and (val & 0x80000000):
            val = 0x7FFFFFFF
        self.write_u32(addr, val)

    def _eval_br_pred(self, pred_code: int, pc: int) -> bool:
        if pred_code == 0x1F:
            return True
        name = asm_mod.BR_PRED_NAMES.get(pred_code)
        if name is None:
            raise SimError(f"Unsupported branch predicate {pred_code:#x} at PC={pc:#x}")
        self._check_read(name, pc, "branch")
        return self.preds[name]

    def _eval_sc_pred(self, pred_id: int, pc: int) -> bool:
        name = asm_mod.SC_PRED_NAMES.get(pred_id)
        if name is None:
            raise SimError(f"Unsupported SC predicate {pred_id} at PC={pc:#x}")
        self._check_read(name, pc, "st_pred")
        return self.preds[name]

    def _pc_to_idx(self, addr: int) -> int:
        off = addr - self.base_addr
        if off < 0 or (off & 1) or (off // 2) >= len(self.words):
            raise SimError(f"Branch target {addr:#010x} outside code range [{self.base_addr:#x}..{self.base_addr + len(self.words)*2:#x})")
        return off // 2

    def _check_branch_not_leaving_loop(self, target_idx: int, pc: int) -> None:
        for lf in self._loops:
            if not (lf.start_idx <= target_idx <= lf.end_idx):
                raise SimError(f"Branch at PC={pc:#x} exits active SQ.bkrep loop (untested on silicon)")

    # ---- Execution engine ----
    def run(
        self,
        start_addr: int | None = None,
        max_packets: int = 100_000,
        stop_at: set[int] | None = None,
    ) -> int:
        """
        Execute starting at `start_addr` (default `base_addr`) until `halt`, `BR .`,
        end-of-code, `stop_at` PC, or `max_packets`. Returns total executed packets.
        """
        idx = 0 if start_addr is None else self._pc_to_idx(start_addr)
        n = len(self.words)
        stops = stop_at or set()

        while idx < n and self.pkt < max_packets:
            pc = self.base_addr + idx * 2
            if pc in stops:
                break

            next_idx = self._exec_one(idx, pc)
            self.pkt += 1

            if self.halted:
                break

            # Hardware loop-back check (innermost active loop at its last instruction)
            if self._loops and idx == self._loops[-1].end_idx:
                lf = self._loops[-1]
                # Execute the two tail packets immediately after the loop end on EVERY pass!
                t_idx = lf.tail_idx
                for slot in range(2):
                    if t_idx >= n:
                        raise SimError(f"SQ.bkrep tail slot {slot} past end of program")
                    if not self.allow_loop_tail and self.words[t_idx] != 0x3CA0:
                        raise SimError(
                            f"SQ.bkrep tail violation at PC={self.base_addr + t_idx*2:#x}: "
                            f"expected NOP (0x3CA0), got {self.words[t_idx]:#06x}"
                        )
                    t_idx = self._exec_one(t_idx, self.base_addr + t_idx * 2)
                    self.pkt += 1
                if lf.remaining > 0:
                    lf.remaining -= 1
                    idx = lf.start_idx
                else:
                    self._loops.pop()
                    idx = t_idx
                continue

            idx = next_idx

        if self.pkt >= max_packets and not self.halted and (self.base_addr + idx * 2) not in stops:
            raise SimError(f"Simulation exceeded max_packets={max_packets} at PC={self.base_addr + idx * 2:#x}")
        return self.pkt

    def _exec_one(self, i: int, pc: int) -> int:
        words = self.words
        n = len(words)
        rest = n - i
        v = words[i]

        # ---- 64-bit extended (`f8XX YYYY | op0 op1`) ----
        if (v & 0xFF00) == 0xF800 and rest >= 4 and (words[i + 2] & 0xFF00) != 0xF800:
            e0, e1, op0, op1 = words[i], words[i + 1], words[i + 2], words[i + 3]
            ext24 = ((e0 & 0xFF) << 16) | e1

            # SC.mov #imm32, REG
            if (op0 & 0xBFFE) == 0xB3B4:
                val = ((ext24 << 12) | ((op0 & 1) << 11) | (op1 >> 5)) & M32
                reg = op1 & 0x1F
                self.sc[reg] = val
                self._record_write(f"sc{reg}", pc, "sc_mov_imm")
                return i + 4

            # S.mov[{u}] #imm32, aN
            if (op0 & 0xBFFE) == 0x8DEC:
                val = ((ext24 << 11) | ((op0 & 1) << 10) | (((op1 >> 14) & 3) << 8) | (op1 & 0xFF)) & M32
                areg = (op1 >> 8) & 0xF
                self.a[areg] = val
                self.a_unsigned[areg] = bool(op1 & 0x2000)
                self._record_write(f"a{areg}", pc, "s_mov_imm")
                return i + 4

            # SQ.br32 / SQ.call32 (PC-relative)
            if (op0 & 0xBF80) == 0x9A80:
                lo14 = ((op0 & 0x1F) << 9) | ((op1 >> 7) & 0x1FF)
                full = (ext24 << 14) | lo14
                if ext24 & 0x800000:
                    full -= 1 << 38
                tgt = (pc + full * 2) & M32
                sub = (op0 >> 5) & 3
                cc = op1 & 0x1F
                if self._eval_br_pred(cc, pc):
                    if sub == 3:
                        if tgt in self.call_hooks:
                            self.call_hooks[tgt](self)
                            return i + 4
                        self._ret_stack.append(i + 4)
                        return self._pc_to_idx(tgt)
                    if sub == 1:
                        if tgt == pc:
                            self.halted = True
                            return i + 4
                        tidx = self._pc_to_idx(tgt)
                        self._check_branch_not_leaving_loop(tidx, pc)
                        return tidx
                return i + 4

            # SQ.br_abs / SQ.call_abs
            if (op0 & 0xBF00) == 0x9B00:
                addr = ((ext24 << 15) | ((op0 & 0x1F) << 10) | ((op1 >> 7) << 1)) & M32
                sub = (op0 >> 5) & 3
                cc = op1 & 0x1F
                if self._eval_br_pred(cc, pc):
                    if sub == 3:
                        if addr in self.call_hooks:
                            self.call_hooks[addr](self)
                            return i + 4
                        self._ret_stack.append(i + 4)
                        return self._pc_to_idx(addr)
                    if sub in (0, 1):
                        if addr == pc:
                            self.halted = True
                            return i + 4
                        tidx = self._pc_to_idx(addr)
                        self._check_branch_not_leaving_loop(tidx, pc)
                        return tidx
                return i + 4

        # ---- 3-cell instructions ----
        if rest >= 3:
            w1, w2 = words[i + 1], words[i + 2]

            # VA.vmpyxp{8op,conj} viA, viB, viD
            if (v & 0xFFF8) == 0xD6A8 and w2 == 0x38E0 and (w1 & 0x00F0) == 0x0010:
                va = ((v & 7) << 1) | ((w1 >> 15) & 1)
                vb = (w1 >> 8) & 0xF
                vd = w1 & 0xF
                self._check_read(f"v{va}", pc, "va")
                self._check_read(f"v{vb}", pc, "va")
                vps0 = self.vlbf["vps0"]
                shift = asm_mod.VPS0_SHIFT_TABLE.get(vps0)
                if shift is None:
                    if self.check_vps0:
                        raise SimError(f"VA.vmpyxp{{8op,conj}} at PC={pc:#x} with vps0={vps0} zeroes all outputs on silicon!")
                    self.vreg[vd] = [0] * 16
                else:
                    res = [0] * 16
                    for j in range(16):
                        wa, wb = self.vreg[va][j], self.vreg[vb][j]
                        ra, ia = _s16(wa), _s16(wa >> 16)
                        rb, ib = _s16(wb), _s16(wb >> 16)
                        re = (ra * rb + ia * ib) >> shift
                        im = (ia * rb - ra * ib) >> shift
                        res[j] = ((im & 0xFFFF) << 16) | (re & 0xFFFF)
                    self.vreg[vd] = res
                self._record_write(f"v{vd}", pc, "va")
                return i + 3

            # VB ALU with B >= 8 (`FFE4`/`FFE5`/`FFE6` + `3808`)
            if v in (0xFFE4, 0xFFE5, 0xFFE6) and (w1 & 0x001C) == 0x001C and w2 == 0x3808:
                name = asm_mod.VB_ALU_NAMES.get((v & 0xBFFF, w1 & 0xC000))
                if name:
                    va = (w1 >> 5) & 0xF
                    vb = (w1 & 3) | (((w1 >> 13) & 1) << 2) | 8
                    vd = (w1 >> 9) & 0xF
                    self._exec_vb_alu(name, va, vb, vd, pc)
                    return i + 3

            # 3-cell LS0.vstdw{8dw}
            if (v & 0xFFFE) == 0xC7C0 and (w1 & 0x7F07) == 0x4000 and (w2 & 0xFFFC) == 0x3E00:
                ptr = (w1 >> 3) & 7
                use_s0 = (w1 & 0xC0) == 0xC0
                if v == 0xC7C1 and (w1 & 0x8000):
                    vk = 12 + (w2 & 3)
                else:
                    vk = ((v & 1) << 3) | (((w1 >> 15) & 1) << 2) | (w2 & 3)
                self._exec_vstdw(vk, ptr, use_s0, pc)
                return i + 3

        # ---- 1-cell instructions ----
        if v == 0x3CA0:
            return i + 1
        if v == 0x3007:
            self.halted = True
            return i + 1
        if v == 0x3C1F:
            if not self._ret_stack:
                self.halted = True
                return i + 1
            return self._ret_stack.pop()
        if v == 0x3C84:
            self.lci0 = ((self.lci0 << 1) + 1) & 0xFFFF
            self._record_write("lci0", pc, "sq_modlci")
            return i + 1
        if v == 0x5C90 or v == 0x5C10:
            return i + 1

        # 1-cell LS0.st{dw} aY,(rP)[+]
        if (v & 0xFE80) == 0x4800:
            dreg = ((v >> 8) & 1) << 3 | (v & 7)
            preg = (v >> 3) & 7
            self._check_read(f"a{dreg}", pc, "ls0_st_val")
            self._check_read(f"sc{preg}", pc, "ls0_addr")
            self._store_acc_word(dreg, self.sc[preg])
            if v & 0x40:
                self.sc[preg] = (self.sc[preg] + 4) & M32
                self._record_write(f"sc{preg}", pc, "post_inc")
            return i + 1

        # 1-cell LS0.ld{dw} (rP)[+],aD (signed)
        if (v & 0xFE80) == 0x4200:
            dreg = ((v >> 8) & 1) << 3 | (v & 7)
            preg = (v >> 3) & 7
            self._check_read(f"sc{preg}", pc, "ls0_addr")
            self.a[dreg] = self.read_u32(self.sc[preg])
            self.a_unsigned[dreg] = False
            self._record_write(f"a{dreg}", pc, "ls0_ld")
            if v & 0x40:
                self.sc[preg] = (self.sc[preg] + 4) & M32
                self._record_write(f"sc{preg}", pc, "post_inc")
            return i + 1

        # 1-cell LS0.st{dw} rY/gY,(rP)[+]
        if (v & 0xFE80) == 0x5E00:
            is_g = bool(v & 0x0100)
            src = (8 if is_g else 0) + (v & 7)
            preg = (v >> 3) & 7
            self._check_read(f"sc{src}", pc, "ls0_st_val")
            self._check_read(f"sc{preg}", pc, "ls0_addr")
            self.write_u32(self.sc[preg], self.sc[src])
            if v & 0x40:
                self.sc[preg] = (self.sc[preg] + 4) & M32
                self._record_write(f"sc{preg}", pc, "post_inc")
            return i + 1

        # 1-cell SC.mov r/g -> r/g
        if (v & 0xFF00) == 0x0E00:
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"sc{src}", pc, "sc_mov_rr")
            self.sc[dst] = self.sc[src]
            self._record_write(f"sc{dst}", pc, "sc_mov_rr")
            return i + 1

        # 1-cell SC.mov a -> r/g
        if (v & 0xFF00) == 0x0F00:
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"a{src}", pc, "sc_mov_ar")
            self.sc[dst] = self.a[src]
            self._record_write(f"sc{dst}", pc, "sc_mov_ar")
            return i + 1

        # 1-cell S.mov aS, aD
        if (v & 0xFF00) == 0x1300:
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"a{src}", pc, "s_alu")
            self.a[dst] = self.a[src]
            self.a_unsigned[dst] = self.a_unsigned[src]
            self._record_write(f"a{dst}", pc, "s_alu")
            return i + 1

        # 1-cell S.and / S.or / S.xor (dst is second operand!)
        if (v & 0xFF00) in (0x1700, 0x1900, 0x1E00):
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"a{src}", pc, "s_alu")
            self._check_read(f"a{dst}", pc, "s_alu")
            op = v & 0xFF00
            if op == 0x1700:
                self.a[dst] = (self.a[dst] & self.a[src]) & M32
                kind = "s_and"
            elif op == 0x1900:
                self.a[dst] = (self.a[dst] | self.a[src]) & M32
                kind = "s_alu"
            else:
                self.a[dst] = (self.a[dst] ^ self.a[src]) & M32
                kind = "s_alu"
            self.a_unsigned[dst] = False
            self._record_write(f"a{dst}", pc, kind)
            return i + 1

        # 1-cell S.shift{dw,ar|lg} aN, #imm4, aN
        if (v & 0xFE00) == 0x1A00:
            lg = bool(v & 0x0100)
            imm = (v >> 4) & 0xF
            if imm & 8:
                imm -= 16
            areg = v & 0xF
            self._exec_scalar_shift(areg, imm, areg, lg, pc)
            return i + 1

        # 1-cell SC.cmpzs{eq|neq} rN, PRED
        if (v & 0xFF08) == 0x0900 and ((v >> 4) & 7) in asm_mod.SC_PRED_NAMES:
            neq = bool(v & 0x80)
            reg = v & 7
            pname = asm_mod.SC_PRED_NAMES[(v >> 4) & 7]
            self._check_read(f"sc{reg}", pc, "sc_cmpzs")
            self.preds[pname] = (self.sc[reg] != 0) if neq else (self.sc[reg] == 0)
            self._record_write(pname, pc, "sc_cmpzs")
            return i + 1

        # 1-cell SC.adds rA, #imm3, rD
        if (v & 0xF888) == 0x0000 and v != 0x0000:
            imm = (v >> 8) & 7
            dst = (v >> 4) & 7
            src = v & 7
            self._check_read(f"sc{src}", pc, "sc_adds")
            self.sc[dst] = (self.sc[src] + imm) & M32
            self._record_write(f"sc{dst}", pc, "sc_adds")
            return i + 1

        # ---- 2-cell instructions ----
        if rest >= 2:
            w1 = words[i + 1]
            v_np = v & 0xBFFF

            # S.mov #imm16, modg
            if v_np == 0x8DE2:
                self.modg = w1
                return i + 2

            # SC.lbf vux/stride0/stride1
            if v_np == 0xB3E0 and (v_np, w1) in asm_mod.SC_LBF_REV:
                fld, val = asm_mod.SC_LBF_REV[(v_np, w1)]
                setattr(self, fld, val)
                return i + 2

            # VB.vlbf #imm8, field
            if v_np == 0xBFF5:
                fld = asm_mod.VLBF_NAMES.get(w1 >> 8)
                if fld:
                    self.vlbf[fld] = w1 & 0xFF
                return i + 2

            # SC.mov12 #imm12, REG
            if (v_np & 0xFFFE) == 0xB3B4:
                val = ((v & 1) << 11) | (w1 >> 5)
                reg = w1 & 0x1F
                self.sc[reg] = val
                self._record_write(f"sc{reg}", pc, "sc_mov_imm")
                return i + 2

            # SC.mov aN, SC_REG
            if v_np == 0xB3D8 and (w1 & 0xFC00) == 0:
                src_a = (w1 >> 5) & 0xF
                dst_sc = w1 & 0x1F
                self._check_read(f"a{src_a}", pc, "sc_mov_ar")
                self.sc[dst_sc] = self.a[src_a]
                self._record_write(f"sc{dst_sc}", pc, "sc_mov_ar")
                return i + 2

            # SC.out/in {dw,cpm}
            if v_np == 0xB3B9:
                src = w1 & 0xF
                ptr = (w1 >> 5) & 7
                self._check_read(f"sc{src}", pc, "generic")
                self._check_read(f"sc{ptr}", pc, "generic")
                self.cpm[self.sc[ptr]] = self.sc[src]
                return i + 2
            if v_np == 0xB3B8:
                dst = (((w1 >> 8) & 1) << 3) | (w1 & 7)
                ptr = (w1 >> 5) & 7
                self._check_read(f"sc{ptr}", pc, "generic")
                self.sc[dst] = self.cpm.get(self.sc[ptr], 0) & M32
                self._record_write(f"sc{dst}", pc, "cpm_in")
                return i + 2

            # SC.tsts{bit} gN, #bit, prs0
            if v_np == 0xB3D4 and (w1 & 0xFC18) == 0x0008:
                greg = 8 + (w1 & 7)
                bidx = (w1 >> 5) & 0x1F
                self._check_read(f"sc{greg}", pc, "sc_cmpzs")
                self.preds["prs0"] = bool((self.sc[greg] >> bidx) & 1)
                self._record_write("prs0", pc, "sc_cmpzs")
                return i + 2

            # SC.adds rA/gA, #imm6, rD/gD
            if v_np == 0xB390:
                src = w1 & 0x1F
                dst = (w1 >> 5) & 0x1F
                imm6 = (w1 >> 10) & 0x3F
                self._check_read(f"sc{src}", pc, "sc_adds")
                self.sc[dst] = (self.sc[src] + imm6) & M32
                self._record_write(f"sc{dst}", pc, "sc_adds")
                return i + 2

            # LS0.ld{dw[,u]} (rP)[+], aD
            if v_np == 0x8720 and (w1 & 0x6187) == 0x0006:
                dreg = (w1 >> 9) & 0xF
                preg = (w1 >> 3) & 7
                self._check_read(f"sc{preg}", pc, "ls0_addr")
                self.a[dreg] = self.read_u32(self.sc[preg])
                self.a_unsigned[dreg] = bool(w1 & 0x8000)
                self._record_write(f"a{dreg}", pc, "ls0_ld")
                if w1 & 0x40:
                    self.sc[preg] = (self.sc[preg] + 4) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                return i + 2

            # 2-cell LS0.st{dw} aY,(rP)[+][,?PRED]
            if (v_np & 0xF8FF) == 0x8038 and (w1 & 0x6187) == 0x0006:
                p = (v_np >> 8) & 7
                dreg = (w1 >> 9) & 0xF
                preg = (w1 >> 3) & 7
                take = True if p == 7 else self._eval_sc_pred(p, pc)
                self._check_read(f"a{dreg}", pc, "ls0_st_val")
                self._check_read(f"sc{preg}", pc, "ls0_addr")
                if take:
                    self._store_acc_word(dreg, self.sc[preg])
                    if w1 & 0x40:
                        self.sc[preg] = (self.sc[preg] + 4) & M32
                        self._record_write(f"sc{preg}", pc, "post_inc")
                return i + 2

            # M0/M1.add / M0/M1.sub
            if v_np in (0x89E6, 0x8BE6):
                a = w1 & 0xF
                b = (w1 >> 4) & 0xF
                d = (w1 >> 8) & 0xF
                self._check_read(f"a{a}", pc, "m_alu")
                self._check_read(f"a{b}", pc, "m_alu")
                if w1 & 0x4000:
                    self.a[d] = (self.a[a] + self.a[b]) & M32
                else:
                    self.a[d] = (self.a[a] - self.a[b]) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_add")
                return i + 2

            # M0.add/sub imm8
            if v_np in (0x89E8, 0x89E9):
                a = w1 & 0xF
                d = (w1 >> 8) & 0xF
                imm8 = (((w1 >> 12) & 0xF) << 4) | ((w1 >> 4) & 0xF)
                self._check_read(f"a{a}", pc, "m_alu")
                if v_np == 0x89E9:
                    self.a[d] = (self.a[a] + imm8) & M32
                else:
                    self.a[d] = (self.a[a] - imm8) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_add")
                return i + 2

            # M0.mac / M0.mpy / M0.mpy{2b}
            if v_np in (0x89CC, 0x89D8, 0x89E4):
                a = w1 & 0xF
                b = (w1 >> 4) & 0xF
                d = (w1 >> 8) & 0xF
                self._check_read(f"a{a}", pc, "m_alu")
                self._check_read(f"a{b}", pc, "m_alu")
                if v_np == 0x89CC:
                    self._check_read(f"a{d}", pc, "m_alu")
                va = (self.a[a] >> (0 if (w1 & 0x4000) else 16)) & 0xFFFF
                vb = (self.a[b] >> (0 if (w1 & 0x8000) else 16)) & 0xFFFF
                if v_np == 0x89E4:
                    lo = (_s8(va & 0xFF) * _s8(vb & 0xFF)) & 0xFFFF
                    hi = (_s8((va >> 8) & 0xFF) * _s8((vb >> 8) & 0xFF)) & 0xFFFF
                    self.a[d] = (hi << 16) | lo
                else:
                    prod = _s16(va) * _s16(vb)
                    self.a[d] = ((self.a[d] + prod) if v_np == 0x89CC else prod) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_alu")
                return i + 2

            # M0.abs{dw} / M0.neg
            if v_np == 0x89EA and (w1 & 0xF00F) in (0xC000, 0x6000):
                a = (w1 >> 4) & 0xF
                d = (w1 >> 8) & 0xF
                self._check_read(f"a{a}", pc, "m_alu")
                sv = _s32(self.a[a])
                self.a[d] = (abs(sv) if (w1 & 0xF000) == 0xC000 else -sv) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_alu")
                return i + 2

            # 2-cell S.shift{dw,ar|lg}
            if v_np == 0x8DCE:
                a = w1 & 0xF
                d = (w1 >> 8) & 0xF
                lg = bool(w1 & 0x8000)
                u7 = (((w1 >> 12) & 7) << 4) | ((w1 >> 4) & 0xF)
                imm = u7 - 128 if (u7 & 0x40) else u7
                self._exec_scalar_shift(a, imm, d, lg, pc)
                return i + 2

            # CMP_EQ aN, #imm4 -> prP
            if v_np == 0x8DC6 and (w1 & 0xFC00) == 0:
                areg = w1 & 0xF
                imm4 = (w1 >> 4) & 0xF
                pr = (w1 >> 8) & 3
                self._check_read(f"a{areg}", pc, "cmp_eq")
                self.preds[f"pr{pr}"] = (self.a[areg] == imm4)
                self._record_write(f"pr{pr}", pc, "cmp_eq")
                return i + 2

            # SQ.mov aN, lci0 (early sequencer read: LAT + 3!)
            if v_np == 0x9E80 and (w1 & 0x03E0) == 0x0080:
                areg = (w1 >> 10) & 0xF
                pred = w1 & 0x1F
                self._check_read(f"a{areg}", pc, "sq_lci0")
                if self._eval_br_pred(pred, pc):
                    self.lci0 = self.a[areg] & 0xFFFF
                    self._record_write("lci0", pc, "sq_mov_lci0")
                return i + 2

            # SQ.bkrep lci0, LABEL
            if (v_np & 0xFFF8) == 0x9C40 and (w1 & 0x007F) == 0x0007:
                self._check_read("lci0", pc, "sq_bkrep")
                disp = (((v_np & 7) << 9) | (w1 >> 7)) * 2
                end_idx = self._pc_to_idx(pc + disp)
                start_idx = i + 2
                if end_idx <= start_idx:
                    raise SimError(f"SQ.bkrep at PC={pc:#x} has 1-instruction body (does not loop on silicon!)")
                _, last_len = asm_mod.decode_one(self.words, end_idx, self.base_addr + end_idx * 2)
                self._loops.append(
                    LoopFrame(
                        start_idx=start_idx,
                        end_idx=end_idx,
                        remaining=self.lci0 & 0xFFFF,
                        tail_idx=end_idx + last_len,
                    )
                )
                return i + 2

            # SQ.dint / SQ.eint / SQ.set / SQ.rst
            if v_np == 0x9C80 and w1 in (0x0000, 0x0001):
                self.irq_enabled = bool(w1)
                return i + 2
            if v_np == 0x9E00 and (w1 & 0xFF00) == 0x0800:
                self.imask |= w1 & 0x3F
                return i + 2
            if v_np == 0x9E00 and (w1 & 0xFF00) == 0x6100:
                self.ipendt &= ~(w1 & 0x0F)
                return i + 2

            # LS0/LS1.vlddw{8dw}
            if (v_np & 0xDFF8) == 0x8760 and (w1 & 0x4004) == 0x4000:
                ptr = (w1 >> 3) & 7
                mb = w1 & 0xC0
                if (w1 & 3) == 3 and not (v_np & 0x2000):
                    vk = 12 + (((v_np & 1) << 1) | ((w1 >> 15) & 1))
                elif (w1 & 3) == 0:
                    vk = ((v_np & 7) << 1) | ((w1 >> 15) & 1)
                else:
                    raise SimError(f"Unsupported vlddw encoding {v:04x} {w1:04x} at PC={pc:#x}")
                self._exec_vlddw(vk, ptr, mb, pc)
                return i + 2

            # 2-cell LS0.vstdw{8dw[,concat]}
            if v_np == 0x87C2 and (w1 & 0xFFCF) == 0x40C0:
                self._exec_vstdw(0, (w1 >> 3) & 7, True, pc)
                return i + 2
            if (v_np & 0xFFFE) == 0x87C0 and (w1 & 0x7F07) == 0x4000:
                ptr = (w1 >> 3) & 7
                use_s0 = (w1 & 0xC0) == 0xC0
                if v_np == 0x87C1 and (w1 & 0x8000):
                    vk = 12
                else:
                    vk = ((v_np & 1) << 3) | (((w1 >> 15) & 1) << 2)
                self._exec_vstdw(vk, ptr, use_s0, pc)
                return i + 2

            # 2-cell VB ALU (B < 8)
            if v_np in (0xBFE4, 0xBFE5, 0xBFE6) and (w1 & 0x001C) == 0x001C:
                name = asm_mod.VB_ALU_NAMES.get((v_np, w1 & 0xC000))
                if name:
                    va = (w1 >> 5) & 0xF
                    vb = (w1 & 3) | (((w1 >> 13) & 1) << 2)
                    vd = (w1 >> 9) & 0xF
                    self._exec_vb_alu(name, va, vb, vd, pc)
                    return i + 2

            # VB.vshift{8op,ar|lg}
            if v_np == 0xBFD9 and (w1 & 0x801E) == 0x801C:
                va = (w1 >> 5) & 0xF
                vd = (w1 >> 9) & 0xF
                vc = (w1 >> 13) & 3
                lg = bool(w1 & 1)
                self._check_read(f"v{va}", pc, "vb")
                self._check_read(f"vc{vc}", pc, "vb")
                sh = _s32(self.vc[vc])
                res = [0] * 16
                for j in range(16):
                    x = self.vreg[va][j] & M32
                    if sh >= 0:
                        res[j] = (x << sh) & M32 if sh < 32 else 0
                    else:
                        r = -sh
                        if lg:
                            res[j] = (x >> r) & M32 if r < 32 else 0
                        else:
                            res[j] = (_s32(x) >> min(r, 31)) & M32
                self.vreg[vd] = res
                self._record_write(f"v{vd}", pc, "vb_alu")
                return i + 2

            # VB.vfill{8op,dw}
            if v_np == 0xBFF3 and (w1 & 0xF81F) == 0x201E:
                vc = (w1 >> 5) & 3
                vd = (w1 >> 7) & 0xF
                self._check_read(f"vc{vc}", pc, "vb")
                self.vreg[vd] = [self.vc[vc] & M32] * 16
                self._record_write(f"v{vd}", pc, "vb_alu")
                return i + 2

            # VB.vmovi / VB.vmova
            if v_np == 0xBFF4:
                if (w1 & 0xFF00) == 0x0000:
                    imm6 = w1 & 0x3F
                    if imm6 & 0x20:
                        imm6 -= 64
                    vc = (w1 >> 6) & 3
                    self.vc[vc] = imm6 & M32
                    self._record_write(f"vc{vc}", pc, "vb_vmovi")
                    return i + 2
                if w1 == 0x6E00:
                    self._check_read("a0", pc, "vb")
                    self.vc[0] = self.a[0] & M32
                    self._record_write("vc0", pc, "vb_vmova_vc")
                    return i + 2
                if w1 == 0x648C:
                    for k in range(4):
                        self._check_read(f"a{k}", pc, "vb")
                        self.vreg[4][k] = self.a[k] & M32
                    self._record_write("v4", pc, "vb_alu")
                    return i + 2
                if w1 == 0x688D:
                    for k in range(4):
                        self._check_read(f"a{8 + k}", pc, "vb")
                        self.vreg[4][8 + k] = self.a[8 + k] & M32
                    self._record_write("v4", pc, "vb_alu")
                    return i + 2

            # Short SQ.brr (e.g., `9AA0 001F` self-halt)
            if (v_np & 0xFF80) == 0x9A80:
                hi = v_np & 0x1F
                if hi & 0x10:
                    hi -= 0x20
                disp = ((hi << 9) | ((w1 >> 7) & 0x1FF)) * 2
                cc = w1 & 0x1F
                if self._eval_br_pred(cc, pc):
                    tgt = (pc + disp) & M32
                    if tgt == pc:
                        self.halted = True
                        return i + 2
                    tidx = self._pc_to_idx(tgt)
                    self._check_branch_not_leaving_loop(tidx, pc)
                    return tidx
                return i + 2

        mnem, _ = asm_mod.decode_one(words, i, pc)
        raise SimError(f"Unsupported instruction at PC={pc:#010x}: {v:#06x} ({mnem.strip()})")

    def _exec_scalar_shift(self, src: int, imm: int, dst: int, logical: bool, pc: int) -> None:
        self._check_read(f"a{src}", pc, "s_alu")
        x = self.a[src] & M32
        if imm >= 0:
            res = (x << imm) & M32 if imm < 32 else 0
        else:
            r = -imm
            if logical:
                res = (x >> r) & M32 if r < 32 else 0
            else:
                res = (_s32(x) >> min(r, 31)) & M32
        self.a[dst] = res
        self.a_unsigned[dst] = False
        self._record_write(f"a{dst}", pc, "s_alu")

    def _exec_vlddw(self, vk: int, ptr: int, mode_bits: int, pc: int) -> None:
        self._check_read(f"sc{ptr}", pc, "ls0_addr")
        if mode_bits == 0xC0:
            self._check_read("sc24", pc, "ls0_addr")  # s0
        addr = self.sc[ptr]
        u0 = [self.read_u32(addr + 4 * k) for k in range(8)]
        if self.stride0 == 0x0C and self.stride1 == 0:
            u1 = [self.read_u32(addr + 32 + 4 * k) for k in range(8)]
        else:
            u1 = list(u0)
        self.vreg[vk] = u0 + u1
        self._record_write(f"v{vk}", pc, "vlddw")
        if mode_bits == 0x40:
            self.sc[ptr] = (self.sc[ptr] + 32) & M32
            self._record_write(f"sc{ptr}", pc, "post_inc")
        elif mode_bits == 0xC0:
            self.sc[ptr] = (self.sc[ptr] + self.sc[24]) & M32
            self._record_write(f"sc{ptr}", pc, "post_inc")

    def _exec_vstdw(self, vk: int, ptr: int, use_s0: bool, pc: int) -> None:
        self._check_read(f"v{vk}", pc, "vstdw")
        self._check_read(f"sc{ptr}", pc, "ls0_addr")
        if use_s0:
            self._check_read("sc24", pc, "ls0_addr")  # s0
        addr = self.sc[ptr]
        for k in range(16):
            self.write_u32(addr + 4 * k, self.vreg[vk][k])
        if use_s0:
            self.sc[ptr] = (self.sc[ptr] + self.sc[24]) & M32
            self._record_write(f"sc{ptr}", pc, "post_inc")

    def _exec_vb_alu(self, name: str, va: int, vb: int, vd: int, pc: int) -> None:
        self._check_read(f"v{va}", pc, "vb")
        self._check_read(f"v{vb}", pc, "vb")
        a_v, b_v = self.vreg[va], self.vreg[vb]
        out = [0] * 16
        for j in range(16):
            x, y = a_v[j], b_v[j]
            if name == "vadd32":
                out[j] = (x + y) & M32
            elif name == "vsub32":
                out[j] = (x - y) & M32
            elif name == "vadd16":
                lo = ((x & 0xFFFF) + (y & 0xFFFF)) & 0xFFFF
                hi = (((x >> 16) & 0xFFFF) + ((y >> 16) & 0xFFFF)) & 0xFFFF
                out[j] = (hi << 16) | lo
            elif name == "vsub16":
                lo = ((x & 0xFFFF) - (y & 0xFFFF)) & 0xFFFF
                hi = (((x >> 16) & 0xFFFF) - ((y >> 16) & 0xFFFF)) & 0xFFFF
                out[j] = (hi << 16) | lo
            elif name == "vand":
                out[j] = (x & y) & M32
            elif name == "vxor":
                out[j] = (x ^ y) & M32
        self.vreg[vd] = out
        self._record_write(f"v{vd}", pc, "vb_vxor" if name == "vxor" else "vb_alu")


# ---- Comprehensive self-test ------------------------------------------------

def cmd_selftest() -> int:
    # 1. Store saturation ON vs OFF (`modg = 0` vs `modg = 0x1B`)
    a = asm_mod.CevaAsm(0x1000)
    a.mov32_r(0x0040, "r5")
    a.mov32_d(0xCAFEBABE, 1, unsigned=True)
    a.nop(3)
    a.stw(1, 5, post_inc=True)      # modg=0 -> saturates to 0x7FFFFFFF!
    a.modg_nosat()
    a.nop(2)
    a.stw(1, 5, post_inc=True)      # modg=0x1B -> stores 0xCAFEBABE cleanly!
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000)
    sim.run()
    assert sim.read_u32(0x40) == 0x7FFFFFFF, f"Expected reset sat 0x7fffffff, got {sim.read_u32(0x40):#x}"
    assert sim.read_u32(0x44) == 0xCAFEBABE, f"Expected nosat 0xcafebabe, got {sim.read_u32(0x44):#x}"

    # 2. Hardware loop (`SQ.bkrep`) + 16-bit lci0 width + `SQ.modlci` + `LAT+3` hazard detection
    a = asm_mod.CevaAsm(0x1000)
    a.modg_nosat()
    a.mov32_r(0x0100, "r0")
    a.mov32_d(0, 1)                 # sum = 0
    a.mov32_d(0x30003, 2)           # low 16 bits = 3 -> runs 4 passes (0x30000 ignored!)
    a.nop(6)                        # S.mov (4) + SQ early (3) = 7 packets (6 NOPs)
    a.mov_lci0(2)
    a.nop(3)                        # silicon: SQ.mov aN,lci0 -> SQ.bkrep needs >= 4 pkts (3 NOPs)
    a.bkrep("sum_end")
    a.ldw(0, 3, post_inc=True)
    a.nop(4)                        # LS0.ld -> M0.add safe = 5 packets
    a.label("sum_end")
    a.add(1, 3, 1)
    a.nop(2)                        # mandatory 2-NOP loop tail
    a.mov32_r(0x0200, "r1")
    a.nop(2)
    a.stw(1, 1)                     # M0.add -> LS0.st = 1 packet!
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000, dmem={0x100: 10, 0x104: 20, 0x108: 30, 0x10C: 40})
    sim.run()
    assert sim.read_u32(0x200) == 100, f"Loop sum expected 100, got {sim.read_u32(0x200)}"

    # Verify early `SQ.mov aN,lci0` raises TimingHazard
    bad_lci = asm_mod.CevaAsm(0x1000)
    bad_lci.mov32_d(3, 2)
    bad_lci.nop(3)                  # only 4 pkts, need 4+3=7!
    bad_lci.mov_lci0(2)
    bad_lci.halt()
    _, ws_bad = bad_lci.finalize(align_bytes=16)
    try:
        CevaSim(ws_bad, base_addr=0x1000).run()
        raise AssertionError("Expected TimingHazard for early SQ.mov a2,lci0!")
    except TimingHazard:
        pass

    # Verify early `SQ.bkrep` immediately after `SQ.mov aN,lci0` (missing 3 NOPs) raises TimingHazard
    bad_bk = asm_mod.CevaAsm(0x1000)
    bad_bk.mov32_d(3, 2)
    bad_bk.nop(6)
    bad_bk.mov_lci0(2)
    bad_bk.bkrep("bk_end")
    bad_bk.nop(1)
    bad_bk.label("bk_end")
    bad_bk.nop(1)
    bad_bk.nop(2)
    bad_bk.halt()
    _, ws_bk = bad_bk.finalize(align_bytes=16)
    try:
        CevaSim(ws_bk, base_addr=0x1000).run()
        raise AssertionError("Expected TimingHazard for SQ.mov lci0 -> SQ.bkrep < 4 pkts!")
    except TimingHazard:
        pass

    # 3. Scalar shifts, logic, mpy, mac, mpy2b, predicated store
    a = asm_mod.CevaAsm(0x1000)
    a.modg_nosat()
    a.mov32_r(0x0040, "r5")
    a.mov32_d(0x12345678, 1)
    a.mov32_d(0x0F0F0F0F, 2)
    a.nop(4)
    a.bxor(1, 2)                    # a2 ^= a1 -> 0x1D3B5977
    a.nop(4)
    a.stw(2, 5, post_inc=True)
    a.mov32_d(0xFFFD, 0)            # low half = -3
    a.mov32_d(7, 11)
    a.nop(4)
    a.mpy(0, False, 11, False, 12)  # -3 * 7 = -21 (0xFFFFFFEB)
    a.mov32_d(0x1234, 0)
    a.mov32_d(0x5678, 11)
    a.nop(4)
    a.stw(12, 5, post_inc=True)
    a.mpy2b(0, False, 11, False, 13)  # (0x12*0x56)<<16 | (0x34*0x78) = 0x060C1860
    a.mac(0, False, 11, False, 12)  # -21 + 0x1234*0x5678 = 0x0626004B
    a.nop(4)
    a.stw(13, 5, post_inc=True)
    a.stw(12, 5, post_inc=True)
    # Predicated store: r2 == 0 -> prg2 true; r3 == 1 -> prg1 false
    a.mov32_r(0, "r2")
    a.mov32_r(1, "r3")
    a.nop(2)
    a.cmpzs(2, "prg2", neq=False)
    a.cmpzs(3, "prg1", neq=False)
    a.nop(2)
    a.stw_pred(13, 5, "prg1", post_inc=True)  # false: skipped, r5 unchanged!
    a.stw_pred(12, 5, "prg2", post_inc=True)  # true: stored at 0x50!
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000)
    sim.run()
    assert sim.read_u32(0x40) == 0x1D3B5977
    assert sim.read_u32(0x44) == 0xFFFFFFEB
    assert sim.read_u32(0x48) == 0x060C1860
    assert sim.read_u32(0x4C) == 0x0626004B
    assert sim.read_u32(0x50) == 0x0626004B

    # 4. 16-wide Vector/SIMD: unaligned 64B load/store, VB.vadd16 (no carry), VA.vmpyxp{8op,conj}
    # Uses exact packed int16 complex hardware reference inputs/outputs
    x_words = [
        0x01000300, 0x0300FE00, 0x00000400, 0x04000000,
        0xFDD00150, 0x012007F0, 0xFF20FCB0, 0x066000A0,
    ]
    y_words = [
        0x05000200, 0xFC000100, 0x00000400, 0x00000400,
        0x0120FCF0, 0xFF500040, 0xFC1002D0, 0x0090FE60,
    ]
    expect_cmpy = [
        0xFE600160, 0xFF60FE40, 0x00000200, 0x02000000,
        0x00A7FF30, 0x00B70026, 0xFE0FFF44, 0xFEA90052,
    ]
    mem_init = {}
    for k, w in enumerate(x_words + y_words):
        mem_init[0x63100 + 4 * k] = w
    a = asm_mod.CevaAsm(0x1000)
    a.vec_init(enable_stride=False, include_modg=True)
    a.vlbf(8, "vps0")   # >> 11
    a.vlbf(3, "vmsn0")
    a.mov32_r(0x63100, "r0")
    a.mov32_r(0x63120, "r1")
    a.mov32_r(0x0040, "r5")
    a.nop(2)
    a.vlddw(0, "vi1")
    a.vlddw(1, "vi2")
    a.nop(1)
    a.vmpyxp_conj("vi1", "vi2", "vi4")
    a.nop(3)            # VA -> consumer = 4 packets
    a.vstdw("vi4", 5)
    # Also test 64-byte unaligned streaming load/store with stride0=0x0C + s0=0x40 + vadd16
    a.sc_lbf(0x0C, "stride0")
    a.sc_lbf(0x00, "stride1")
    a.mov32_r(0x40, "s0")
    a.mov32_r(0x63104, "r0")   # 4-byte-aligned, NOT 64-byte aligned!
    a.mov32_r(0x0100, "r2")
    a.nop(2)
    a.vlddw(0, "vi0", mode="s0", unit=1)
    a.nop(1)
    a.vadd16("vi0", "vi0", "vi3")
    a.nop(2)            # VB -> VB would need 3, VB -> vstdw needs 1!
    a.vstdw("vi3", 2, mode="s0")
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000, dmem=mem_init)
    sim.run()
    got_cmpy = [sim.read_u32(0x40 + 4 * k) for k in range(8)]
    assert got_cmpy == expect_cmpy, f"VA.vmpyxp mismatch: {[hex(x) for x in got_cmpy]}"
    # Verify unaligned 64B load + vadd16 lane wrap (no cross-lane carry)
    w0 = sim.read_u32(0x63104)  # 0x0300FE00 -> lo=0xFE00, hi=0x0300 -> 2x: lo=0xFC00 (wraps!), hi=0x0600 (NO carry!)
    assert sim.read_u32(0x100) == 0x0600FC00, f"vadd16 carry check failed: {sim.read_u32(0x100):#010x} (from {w0:#010x})"
    assert sim.sc[0] == 0x63144 and sim.sc[2] == 0x0140

    # 5. Verify VB -> VB early read raises TimingHazard (noting hardware returns 0)
    bad_vb = asm_mod.CevaAsm(0x1000)
    bad_vb.vadd32("vi0", "vi1", "vi2")
    bad_vb.nop(1)       # distance 2 < 3!
    bad_vb.vadd32("vi2", "vi1", "vi3")
    bad_vb.halt()
    _, ws_vb = bad_vb.finalize(align_bytes=16)
    try:
        CevaSim(ws_vb, base_addr=0x1000).run()
        raise AssertionError("Expected TimingHazard for VB -> VB distance 2!")
    except TimingHazard as e:
        assert "returns 0" in str(e)

    # 6. Verify vps0 = 6 zero-output trap is caught
    bad_vps = asm_mod.CevaAsm(0x1000)
    bad_vps.vlbf(6, "vps0")
    bad_vps.vmpyxp_conj("vi0", "vi1", "vi2")
    bad_vps.halt()
    _, ws_vps = bad_vps.finalize(align_bytes=16)
    try:
        CevaSim(ws_vps, base_addr=0x1000).run()
        raise AssertionError("Expected SimError for vps0=6 zero-output trap!")
    except SimError:
        pass

    print("[ok] s2_ceva_sim selftest PASSED (scalar, modg, bkrep, LAT+3, 16-wide SIMD, vmpyxp, hazards)!")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Clean-room timing-checked CEVA-XC DSP simulator.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("selftest", help="Run built-in scalar, loop, vector, and hazard self-tests.")
    args = ap.parse_args()
    if args.cmd == "selftest":
        return cmd_selftest()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
