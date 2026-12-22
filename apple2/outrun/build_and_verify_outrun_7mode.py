#!/usr/bin/env python3
"""
Standalone Build, Timing & Hardware Verification Suite for OutRun 60Hz Hybrid.

Zero external dependencies (Python 3 standard library only).

Usage:
    python3 build_and_verify_outrun.py               # Verify everything & build .dsk + Monitor hex
    python3 build_and_verify_outrun.py --verify-only # Run all checks without writing output files

What this script builds and verifies:
  1. 2-pass 6502 assembly of outrun_hybrid.txt + 100% round-trip disassembly +
     100% Apple ][+ 64-char ASCII ($A0-$DF) check on all strings.
  2. 1,600-frame Keyboard pixel-perfect Oracle (Lo-Res Page 2 + Text Page 1)
     and 8-phase 60Hz VBL cycle profiler (strict Apple //e 4,550-cycle ceiling).
  3. 1,200-frame Analog Joystick/Paddle ($C061/$C062/$C064/$C070) calibration,
     open-circuit max-resistance PDL0 worst-case VBL cycle check, Oracle check,
     auto-switching (PB0/PB1 -> JOY, A/D/W/S -> KEY, 'P' toggle), and 'M' Mute
     verification (0 speaker clicks on $C030 while muted).
  4. Gameplay & difficulty verification:
     - Hands-off test (grass cap + palm tree crashes -> GAME OVER on Stage 01)
     - Realistic 0 -> 180 MPH acceleration curve check
     - Skilled Joystick/Paddle run to Stage 02: verifies all 14 approaching
       checkpoint finish-line rows (0 Oracle diffs), upper-sky banner display &
       auto-clear, and strict < 4,550 cycles across all phases
  5. Pure unbroken 60Hz cadence check on GAME OVER (strict alternating Text/Lo-Res
     every VBL) + low-flicker Dark Blue/Dark Gray plaque check + explicit Page 1
     ($0400-$07FF) & Page 2 ($0800-$0BFF) full-wipe check on restart (PB0 latch).
  6. Apple ][+ cycle-accurate Floating Bus VBL verification ($FBB3 = $EA,
     56 live frames with max-resistance PDL0 = 255, 0 missed VBLs, clean 'Q'
     exit restoring $07F8 = $FF and leaving ROM Zero Page $20-$3F intact).
  7. 143,360-byte self-booting DOS-order .dsk builder (256-byte self-contained
     6-and-2 GCR Disk II bootloader) + cycle-accurate Disk II hardware boot
     test across Slot 6 (multiple angles + fast 30-cyc/nib motor) and Slot 5,
     plus 80 live frames and clean 'Q' exit to Apple II Monitor ($FF69).
"""

import argparse
import os
import re
import struct
import sys
import zlib

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_PATH = os.path.join(SCRIPT_DIR, "outrun_7mode.txt")
HEX_OUT_PATH = os.path.join(SCRIPT_DIR, "outrun_7mode_apple2ts.txt")
DSK_OUT_PATH = os.path.join(SCRIPT_DIR, "outrun_7mode.dsk")
D13_OUT_PATH = os.path.join(SCRIPT_DIR, "outrun_7mode.d13")
WOZ_OUT_PATH = os.path.join(SCRIPT_DIR, "outrun_7mode.woz")

VBL_CEILING = 4550  # Apple //e NTSC VBL = 70 scanlines * 65 cycles/line

# Apple II Text / Lo-Res Page 1 row base addresses (Page 2 = Page 1 + $0400)
ROW_ADDR = [
    0x0400, 0x0480, 0x0500, 0x0580, 0x0600, 0x0680, 0x0700, 0x0780,
    0x0428, 0x04A8, 0x0528, 0x05A8, 0x0628, 0x06A8, 0x0728, 0x07A8,
    0x0450, 0x04D0, 0x0550, 0x05D0, 0x0650, 0x06D0, 0x0750, 0x07D0,
]
ROAD_HW = [3, 4, 5, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15]

# Verified DOS 3.3 .dsk (DO) sector translation tables (matches DOS 3.3 $BFC0 & Apple2JS/Apple2TS/AppleWin)
DOS_TO_PHYS = [0x00, 0x0D, 0x0B, 0x09, 0x07, 0x05, 0x03, 0x01,
               0x0E, 0x0C, 0x0A, 0x08, 0x06, 0x04, 0x02, 0x0F]
PHYS_TO_DOS = [0x00, 0x07, 0x0E, 0x06, 0x0D, 0x05, 0x0C, 0x04,
               0x0B, 0x03, 0x0A, 0x02, 0x09, 0x01, 0x08, 0x0F]

# Official Apple II 6-and-2 GCR encode table (64 valid disk nibbles, max two consecutive 0s)
GCR62 = [
    0x96, 0x97, 0x9A, 0x9B, 0x9D, 0x9E, 0x9F, 0xA6,
    0xA7, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF, 0xB2, 0xB3,
    0xB4, 0xB5, 0xB6, 0xB7, 0xB9, 0xBA, 0xBB, 0xBC,
    0xBD, 0xBE, 0xBF, 0xCB, 0xCD, 0xCE, 0xCF, 0xD3,
    0xD6, 0xD7, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD, 0xDE,
    0xDF, 0xE5, 0xE6, 0xE7, 0xE9, 0xEA, 0xEB, 0xEC,
    0xED, 0xEE, 0xEF, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6,
    0xF7, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF,
]

# Official Apple II 13-sector 5-and-3 GCR encode table (32 valid disk nibbles, ZERO consecutive 0s)
GCR53 = [
    0xAB, 0xAD, 0xAE, 0xAF, 0xB5, 0xB6, 0xB7, 0xBA,
    0xBB, 0xBD, 0xBE, 0xBF, 0xD6, 0xD7, 0xDA, 0xDB,
    0xDD, 0xDE, 0xDF, 0xEA, 0xEB, 0xED, 0xEE, 0xEF,
    0xF5, 0xF6, 0xF7, 0xFA, 0xFB, 0xFD, 0xFE, 0xFF,
]

# Exact full 256-byte Apple II 13-sector Disk II P5 Boot ROM (341-0009, $C600-$C6FF)
DISK2_13_ROM = bytes([
    0xA2, 0x20, 0xA0, 0x00, 0xA9, 0x03, 0x85, 0x3C,
    0x18, 0x88, 0x98, 0x24, 0x3C, 0xF0, 0xF5, 0x26,
    0x3C, 0x90, 0xF8, 0xC0, 0xD5, 0xF0, 0xED, 0xCA,
    0x8A, 0x99, 0x00, 0x08, 0xD0, 0xE6, 0x20, 0x58,
    0xFF, 0xBA, 0xBD, 0x00, 0x01, 0x48, 0x0A, 0x0A,
    0x0A, 0x0A, 0x85, 0x2B, 0xAA, 0xA9, 0xD0, 0x48,
    0xBD, 0x8E, 0xC0, 0xBD, 0x8C, 0xC0, 0xBD, 0x8A,
    0xC0, 0xBD, 0x89, 0xC0, 0xA0, 0x50, 0xBD, 0x80,
    0xC0, 0x98, 0x29, 0x03, 0x0A, 0x05, 0x2B, 0xAA,
    0xBD, 0x81, 0xC0, 0xA9, 0x56, 0x20, 0xA8, 0xFC,
    0x88, 0x10, 0xEB, 0xA9, 0x03, 0x85, 0x27, 0xA9,
    0x00, 0x85, 0x26, 0x85, 0x3D, 0x18, 0x08, 0xBD,
    0x8C, 0xC0, 0x10, 0xFB, 0x49, 0xD5, 0xD0, 0xF7,
    0xBD, 0x8C, 0xC0, 0x10, 0xFB, 0xC9, 0xAA, 0xD0,
    0xF3, 0xEA, 0xBD, 0x8C, 0xC0, 0x10, 0xFB, 0xC9,
    0xB5, 0xF0, 0x09, 0x28, 0x90, 0xDF, 0x49, 0xAD,
    0xF0, 0x1F, 0xD0, 0xD9, 0xA0, 0x03, 0x84, 0x2A,
    0xBD, 0x8C, 0xC0, 0x10, 0xFB, 0x2A, 0x85, 0x3C,
    0xBD, 0x8C, 0xC0, 0x10, 0xFB, 0x25, 0x3C, 0x88,
    0xD0, 0xEE, 0x28, 0xC5, 0x3D, 0xD0, 0xBE, 0xB0,
    0xBD, 0xA0, 0x9A, 0x84, 0x3C, 0xBC, 0x8C, 0xC0,
    0x10, 0xFB, 0x59, 0x00, 0x08, 0xA4, 0x3C, 0x88,
    0x99, 0x00, 0x08, 0xD0, 0xEE, 0x84, 0x3C, 0xBC,
    0x8C, 0xC0, 0x10, 0xFB, 0x59, 0x00, 0x08, 0xA4,
    0x3C, 0x91, 0x26, 0xC8, 0xD0, 0xEF, 0xBC, 0x8C,
    0xC0, 0x10, 0xFB, 0x59, 0x00, 0x08, 0xD0, 0x8D,
    0x60, 0xA8, 0xA2, 0x00, 0xB9, 0x00, 0x08, 0x4A,
    0x3E, 0xCC, 0x03, 0x4A, 0x3E, 0x99, 0x03, 0x85,
    0x3C, 0xB1, 0x26, 0x0A, 0x0A, 0x0A, 0x05, 0x3C,
    0x91, 0x26, 0xC8, 0xE8, 0xE0, 0x33, 0xD0, 0xE4,
    0xC6, 0x2A, 0xD0, 0xDE, 0xCC, 0x00, 0x03, 0xD0,
    0x03, 0x4C, 0x01, 0x03, 0x4C, 0x2D, 0xFF, 0xFF,
])

# Complete 6502 opcode table: (mnemonic, mode) -> (opcode, size, base_cycles)
OPCODES = {
    ('ADC', 'imm'): (0x69, 2, 2), ('ADC', 'zp'):  (0x65, 2, 3), ('ADC', 'zpx'): (0x75, 2, 4),
    ('ADC', 'abs'): (0x6D, 3, 4), ('ADC', 'abx'): (0x7D, 3, 4), ('ADC', 'aby'): (0x79, 3, 4),
    ('ADC', 'izx'): (0x61, 2, 6), ('ADC', 'izy'): (0x71, 2, 5),
    ('AND', 'imm'): (0x29, 2, 2), ('AND', 'zp'):  (0x25, 2, 3), ('AND', 'zpx'): (0x35, 2, 4),
    ('AND', 'abs'): (0x2D, 3, 4), ('AND', 'abx'): (0x3D, 3, 4), ('AND', 'aby'): (0x39, 3, 4),
    ('AND', 'izx'): (0x21, 2, 6), ('AND', 'izy'): (0x31, 2, 5),
    ('ASL', 'acc'): (0x0A, 1, 2), ('ASL', 'imp'): (0x0A, 1, 2), ('ASL', 'zp'):  (0x06, 2, 5),
    ('ASL', 'zpx'): (0x16, 2, 6), ('ASL', 'abs'): (0x0E, 3, 6), ('ASL', 'abx'): (0x1E, 3, 7),
    ('BCC', 'rel'): (0x90, 2, 2), ('BCS', 'rel'): (0xB0, 2, 2), ('BEQ', 'rel'): (0xF0, 2, 2),
    ('BIT', 'zp'):  (0x24, 2, 3), ('BIT', 'abs'): (0x2C, 3, 4),
    ('BMI', 'rel'): (0x30, 2, 2), ('BNE', 'rel'): (0xD0, 2, 2), ('BPL', 'rel'): (0x10, 2, 2),
    ('BRK', 'imp'): (0x00, 1, 7), ('BVC', 'rel'): (0x50, 2, 2), ('BVS', 'rel'): (0x70, 2, 2),
    ('CLC', 'imp'): (0x18, 1, 2), ('CLD', 'imp'): (0xD8, 1, 2), ('CLI', 'imp'): (0x58, 1, 2), ('CLV', 'imp'): (0xB8, 1, 2),
    ('CMP', 'imm'): (0xC9, 2, 2), ('CMP', 'zp'):  (0xC5, 2, 3), ('CMP', 'zpx'): (0xD5, 2, 4),
    ('CMP', 'abs'): (0xCD, 3, 4), ('CMP', 'abx'): (0xDD, 3, 4), ('CMP', 'aby'): (0xD9, 3, 4),
    ('CMP', 'izx'): (0xC1, 2, 6), ('CMP', 'izy'): (0xD1, 2, 5),
    ('CPX', 'imm'): (0xE0, 2, 2), ('CPX', 'zp'):  (0xE4, 2, 3), ('CPX', 'abs'): (0xEC, 3, 4),
    ('CPY', 'imm'): (0xC0, 2, 2), ('CPY', 'zp'):  (0xC4, 2, 3), ('CPY', 'abs'): (0xCC, 3, 4),
    ('DEC', 'zp'):  (0xC6, 2, 5), ('DEC', 'zpx'): (0xD6, 2, 6), ('DEC', 'abs'): (0xCE, 3, 6), ('DEC', 'abx'): (0xDE, 3, 7),
    ('DEX', 'imp'): (0xCA, 1, 2), ('DEY', 'imp'): (0x88, 1, 2),
    ('EOR', 'imm'): (0x49, 2, 2), ('EOR', 'zp'):  (0x45, 2, 3), ('EOR', 'zpx'): (0x55, 2, 4),
    ('EOR', 'abs'): (0x4D, 3, 4), ('EOR', 'abx'): (0x5D, 3, 4), ('EOR', 'aby'): (0x59, 3, 4),
    ('EOR', 'izx'): (0x41, 2, 6), ('EOR', 'izy'): (0x51, 2, 5),
    ('INC', 'zp'):  (0xE6, 2, 5), ('INC', 'zpx'): (0xF6, 2, 6), ('INC', 'abs'): (0xEE, 3, 6), ('INC', 'abx'): (0xFE, 3, 7),
    ('INX', 'imp'): (0xE8, 1, 2), ('INY', 'imp'): (0xC8, 1, 2),
    ('JMP', 'abs'): (0x4C, 3, 3), ('JMP', 'ind'): (0x6C, 3, 5),
    ('JSR', 'abs'): (0x20, 3, 6),
    ('LDA', 'imm'): (0xA9, 2, 2), ('LDA', 'zp'):  (0xA5, 2, 3), ('LDA', 'zpx'): (0xB5, 2, 4),
    ('LDA', 'abs'): (0xAD, 3, 4), ('LDA', 'abx'): (0xBD, 3, 4), ('LDA', 'aby'): (0xB9, 3, 4),
    ('LDA', 'izx'): (0xA1, 2, 6), ('LDA', 'izy'): (0xB1, 2, 5),
    ('LDX', 'imm'): (0xA2, 2, 2), ('LDX', 'zp'):  (0xA6, 2, 3), ('LDX', 'zpy'): (0xB6, 2, 4),
    ('LDX', 'abs'): (0xAE, 3, 4), ('LDX', 'aby'): (0xBE, 3, 4),
    ('LDY', 'imm'): (0xA0, 2, 2), ('LDY', 'zp'):  (0xA4, 2, 3), ('LDY', 'zpx'): (0xB4, 2, 4),
    ('LDY', 'abs'): (0xAC, 3, 4), ('LDY', 'abx'): (0xBC, 3, 4),
    ('LSR', 'acc'): (0x4A, 1, 2), ('LSR', 'imp'): (0x4A, 1, 2), ('LSR', 'zp'):  (0x46, 2, 5),
    ('LSR', 'zpx'): (0x56, 2, 6), ('LSR', 'abs'): (0x4E, 3, 6), ('LSR', 'abx'): (0x5E, 3, 7),
    ('NOP', 'imp'): (0xEA, 1, 2),
    ('ORA', 'imm'): (0x09, 2, 2), ('ORA', 'zp'):  (0x05, 2, 3), ('ORA', 'zpx'): (0x15, 2, 4),
    ('ORA', 'abs'): (0x0D, 3, 4), ('ORA', 'abx'): (0x1D, 3, 4), ('ORA', 'aby'): (0x19, 3, 4),
    ('ORA', 'izx'): (0x01, 2, 6), ('ORA', 'izy'): (0x11, 2, 5),
    ('PHA', 'imp'): (0x48, 1, 3), ('PHP', 'imp'): (0x08, 1, 3), ('PLA', 'imp'): (0x68, 1, 4), ('PLP', 'imp'): (0x28, 1, 4),
    ('ROL', 'acc'): (0x2A, 1, 2), ('ROL', 'imp'): (0x2A, 1, 2), ('ROL', 'zp'):  (0x26, 2, 5),
    ('ROL', 'zpx'): (0x36, 2, 6), ('ROL', 'abs'): (0x2E, 3, 6), ('ROL', 'abx'): (0x3E, 3, 7),
    ('ROR', 'acc'): (0x6A, 1, 2), ('ROR', 'imp'): (0x6A, 1, 2), ('ROR', 'zp'):  (0x66, 2, 5),
    ('ROR', 'zpx'): (0x76, 2, 6), ('ROR', 'abs'): (0x6E, 3, 6), ('ROR', 'abx'): (0x7E, 3, 7),
    ('RTI', 'imp'): (0x40, 1, 6), ('RTS', 'imp'): (0x60, 1, 6),
    ('SBC', 'imm'): (0xE9, 2, 2), ('SBC', 'zp'):  (0xE5, 2, 3), ('SBC', 'zpx'): (0xF5, 2, 4),
    ('SBC', 'abs'): (0xED, 3, 4), ('SBC', 'abx'): (0xFD, 3, 4), ('SBC', 'aby'): (0xF9, 3, 4),
    ('SBC', 'izx'): (0xE1, 2, 6), ('SBC', 'izy'): (0xF1, 2, 5),
    ('SEC', 'imp'): (0x38, 1, 2), ('SED', 'imp'): (0xF8, 1, 2), ('SEI', 'imp'): (0x78, 1, 2),
    ('STA', 'zp'):  (0x85, 2, 3), ('STA', 'zpx'): (0x95, 2, 4), ('STA', 'abs'): (0x8D, 3, 4),
    ('STA', 'abx'): (0x9D, 3, 5), ('STA', 'aby'): (0x99, 3, 5), ('STA', 'izx'): (0x81, 2, 6), ('STA', 'izy'): (0x91, 2, 6),
    ('STX', 'zp'):  (0x86, 2, 3), ('STX', 'zpy'): (0x96, 2, 4), ('STX', 'abs'): (0x8E, 3, 4),
    ('STY', 'zp'):  (0x84, 2, 3), ('STY', 'zpx'): (0x94, 2, 4), ('STY', 'abs'): (0x8C, 3, 4),
    ('TAX', 'imp'): (0xAA, 1, 2), ('TAY', 'imp'): (0xA8, 1, 2), ('TSX', 'imp'): (0xBA, 1, 2),
    ('TXA', 'imp'): (0x8A, 1, 2), ('TXS', 'imp'): (0x9A, 1, 2), ('TYA', 'imp'): (0x98, 1, 2),
}
BRANCHES = {'BCC', 'BCS', 'BEQ', 'BMI', 'BNE', 'BPL', 'BVC', 'BVS'}
REV_OP = {op: (mn, mode, sz, cyc) for (mn, mode), (op, sz, cyc) in OPCODES.items() if mode != 'acc'}


def s8(v):
    return v - 256 if v >= 128 else v


# ============================================================================
# 1. TWO-PASS 6502 ASSEMBLER & ROUND-TRIP DISASSEMBLER
# ============================================================================
def strip_comment(line):
    in_str = False
    for i, ch in enumerate(line):
        if ch == '"':
            in_str = not in_str
        elif ch == ';' and not in_str:
            return line[:i]
    return line


def eval_expr(expr, syms, scope, allow_undef=False):
    expr = expr.strip()
    lo_hi = None
    if expr.startswith('<'):
        lo_hi = 'lo'
        expr = expr[1:].strip()
    elif expr.startswith('>'):
        lo_hi = 'hi'
        expr = expr[1:].strip()

    def resolve(tok):
        if tok.startswith('$'):
            return int(tok[1:], 16)
        if tok.isdigit():
            return int(tok, 10)
        key = (scope + tok) if tok.startswith('.') else tok
        if key in syms:
            return syms[key]
        if allow_undef:
            return None
        raise ValueError(f"Undefined symbol: {tok} (scope={scope})")

    parts = re.split(r'(\+|-)', expr)
    val = 0
    sign = 1
    for p in parts:
        p = p.strip()
        if not p:
            continue
        if p == '+':
            sign = 1
        elif p == '-':
            sign = -1
        else:
            r = resolve(p)
            if r is None:
                return None
            val += sign * r
    if lo_hi == 'lo':
        return val & 0xFF
    if lo_hi == 'hi':
        return (val >> 8) & 0xFF
    return val


def assemble_text(src_text):
    raw_lines = src_text.splitlines()
    syms = {}
    org = 0x1000
    for p in (1, 2):
        pc = org
        scope = ""
        out = bytearray()
        code_map = {}
        errors = []
        for lineno, raw in enumerate(raw_lines, 1):
            line = strip_comment(raw).strip()
            if not line:
                continue
            m_eq = re.match(r'^([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.+)$', line)
            if m_eq:
                name, expr = m_eq.group(1), m_eq.group(2)
                val = eval_expr(expr, syms, scope, allow_undef=(p == 1))
                if val is not None:
                    syms[name] = val
                continue
            m_lbl = re.match(r'^(\.?[A-Za-z_][A-Za-z0-9_]*):(.*)$', line)
            if m_lbl:
                lbl, rest = m_lbl.group(1), m_lbl.group(2).strip()
                if lbl.startswith('.'):
                    syms[scope + lbl] = pc
                else:
                    scope = lbl
                    syms[lbl] = pc
                line = rest
                if not line:
                    continue
            parts = line.split(None, 1)
            mn = parts[0].upper()
            arg = parts[1].strip() if len(parts) > 1 else ""

            if mn == 'ORG':
                org = eval_expr(arg, syms, scope)
                pc = org
                continue
            if mn == 'DFB':
                for it in [x.strip() for x in arg.split(',')]:
                    v = eval_expr(it, syms, scope, allow_undef=(p == 1))
                    if p == 2:
                        out.append(v & 0xFF)
                    pc += 1
                continue
            if mn == 'ASC':
                m_str = re.match(r'^"(.*)"$', arg)
                if not m_str:
                    raise ValueError(f"Line {lineno}: bad ASC {arg}")
                for ch in m_str.group(1):
                    if p == 2:
                        out.append(ord(ch) | 0x80)
                    pc += 1
                continue

            if not arg:
                mode, val = 'imp', 0
            elif arg.upper() == 'A' and (mn, 'acc') in OPCODES:
                mode, val = 'acc', 0
            elif arg.startswith('#'):
                mode = 'imm'
                val = eval_expr(arg[1:], syms, scope, allow_undef=(p == 1))
            elif re.match(r'^\(.+,\s*X\)$', arg, re.I):
                mode = 'izx'
                val = eval_expr(arg[1:-3], syms, scope, allow_undef=(p == 1))
            elif re.match(r'^\(.+\),\s*Y$', arg, re.I):
                mode = 'izy'
                val = eval_expr(arg[1:arg.rindex(')')], syms, scope, allow_undef=(p == 1))
            elif arg.startswith('(') and arg.endswith(')'):
                mode = 'ind'
                val = eval_expr(arg[1:-1], syms, scope, allow_undef=(p == 1))
            elif mn in BRANCHES:
                mode = 'rel'
                val = eval_expr(arg, syms, scope, allow_undef=(p == 1))
            elif re.search(r',\s*X$', arg, re.I):
                expr = re.sub(r',\s*X$', '', arg, flags=re.I)
                val = eval_expr(expr, syms, scope, allow_undef=(p == 1))
                mode = 'zpx' if (val is not None and 0 <= val <= 0xFF and (mn, 'zpx') in OPCODES) else 'abx'
            elif re.search(r',\s*Y$', arg, re.I):
                expr = re.sub(r',\s*Y$', '', arg, flags=re.I)
                val = eval_expr(expr, syms, scope, allow_undef=(p == 1))
                mode = 'zpy' if (val is not None and 0 <= val <= 0xFF and (mn, 'zpy') in OPCODES) else 'aby'
            else:
                val = eval_expr(arg, syms, scope, allow_undef=(p == 1))
                mode = 'zp' if (val is not None and 0 <= val <= 0xFF and (mn, 'zp') in OPCODES) else 'abs'

            if (mn, mode) not in OPCODES:
                raise ValueError(f"Line {lineno}: invalid opcode/mode ({mn}, {mode}) in '{line}'")
            op, sz, _ = OPCODES[(mn, mode)]
            if p == 2:
                code_map[pc] = (lineno, mn, mode, val)
                out.append(op)
                if sz == 2:
                    if mode == 'rel':
                        diff = val - (pc + 2)
                        if not (-128 <= diff <= 127):
                            errors.append(f"Line {lineno}: branch out of range ({mn} {arg}: {diff} bytes)")
                        out.append(diff & 0xFF)
                    else:
                        out.append(val & 0xFF)
                elif sz == 3:
                    out.append(val & 0xFF)
                    out.append((val >> 8) & 0xFF)
            pc += sz
        if p == 2 and errors:
            raise RuntimeError("\n".join(errors))
    return org, bytes(out), syms, code_map


def assemble_file(path):
    with open(path, "r", encoding="utf-8") as f:
        return assemble_text(f.read())


def verify_disasm(org, blob, code_map):
    for addr, (lineno, mn, mode, val) in sorted(code_map.items()):
        off = addr - org
        op = blob[off]
        d_mn, _, d_sz, _ = REV_OP[op]
        assert d_mn == mn, f"Line {lineno}: disasm mn {d_mn} != {mn}"
        if mode == 'rel':
            rel = s8(blob[off + 1])
            assert addr + 2 + rel == val, f"Line {lineno}: branch target mismatch"
        elif d_sz == 2:
            assert blob[off + 1] == (val & 0xFF), f"Line {lineno}: imm/zp mismatch"
        elif d_sz == 3:
            v16 = blob[off + 1] | (blob[off + 2] << 8)
            assert v16 == (val & 0xFFFF), f"Line {lineno}: abs mismatch"


# ============================================================================
# 2. CYCLE-ACCURATE 6502 + APPLE II HARDWARE EMULATOR (//e, ][+, JOY, DISK II)
# ============================================================================
class AppleIIEmulator:
    def __init__(self, org, blob, syms, is_iie=True, model=None, nib_tracks=None, woz_disk=None,
                 disk_slot=6, cyc_per_nib=32, disk_pos=0):
        self.mem = bytearray(65536)
        self.mem[org:org + len(blob)] = blob
        self.syms = syms
        self.model = model if model is not None else ('iie' if is_iie else 'iip')
        self.is_iie = (self.model != 'iip')
        if self.model == 'iie':
            self.mem[0xFBB3] = 0x06
            self.mem[0xFBC0] = 0xEA
            self.mem[0xFE1F] = 0x60  # RTS (leaves Carry set)
        elif self.model == 'iic':
            self.mem[0xFBB3] = 0x06
            self.mem[0xFBC0] = 0x00
            self.mem[0xFE1F] = 0x60
        elif self.model in ('iigs', 'iigs_r01'):
            self.mem[0xFBB3] = 0x06
            self.mem[0xFBC0] = 0xEA
            self.mem[0xFE1F] = 0x18  # CLC
            self.mem[0xFE20] = 0x60  # RTS
        else:
            self.mem[0xFBB3] = 0xEA
            self.mem[0xFBC0] = 0xEA
        # Apple IIgs Bank $E0 slow video RAM + hardware registers ($C029/$C035/$C036)
        # Pre-seed Bank $E0 with $55 garbage; realistic power-on: $C035 bit 5 = 1 (Page 2 NOT shadowed!), $C036 = $80 (2.8MHz)
        self.bank_e0 = bytearray([0x55] * 0x1000)
        self.gs_newvideo = 0x01
        self.gs_shadow = 0x28  # Bit 0=0 (Text P1 shadowed), Bit 5=1 (ROM 03 Text/LoRes P2 NOT shadowed by default!)
        self.gs_cyareg = 0x80  # Bit 7=1 (2.8 MHz Fast default!)
        self.gs_cyc_frac = 0.0
        self.mem[0xFF58] = 0x60      # Monitor RTS (used by 341-0009 $C61E)
        self.A = self.X = self.Y = 0
        self.P = 0x20                # IRQs enabled initially (I=0)
        self.PC = org
        self.cycles = 0
        self.total_cyc = 0
        self.kbd_queue = []
        self.kbd_latch = 0x00
        self.spkr_clicks = 0
        self.switches = {}
        self.vbl_phase = 0
        # Apple //c IOU latched VBL state ($C05B ENVBL / $C05A DISVBL / $C070 CLRVBL)
        self.iic_vbl_en = False
        self.iic_vbl_latch = False
        self.iic_last_frame = -1

        # Joystick / Paddle hardware ($C061/$C062/$C064/$C070)
        self.pb0 = False
        self.pb1 = False
        self.pdl0_val = 127  # 0..255; None = open circuit (infinite RC timer)
        self.ptrig_cyc = -1_000_000

        # Floating bus mode for Apple ][+ ($C056)
        self.floating_bus = False

        # Disk II hardware (optional: nib_tracks OR bit-accurate woz_disk)
        self.nib_tracks = nib_tracks
        self.woz_disk = woz_disk  # {'tmap': bytes(160), 'tracks': [(bit_count, data_bytes), ...]}
        self.disk_io = 0xC080 + (disk_slot << 4)
        self.cyc_per_nib = cyc_per_nib
        self.half_track = 0
        self.motor_on = (nib_tracks is not None) or (woz_disk is not None)
        self.motor_off_seen = False
        self.nib_pos = disk_pos
        self.woz_bit_pos = disk_pos
        self.woz_shift = 0
        self.last_nib_cyc = 0
        self.latched_nib = 0
        self.nib_ready = False

        # Install real Apple II ROM WAIT ($FCA8)
        wait_rom = bytes([0x38, 0x48, 0xE9, 0x01, 0xD0, 0xFC, 0x68, 0xE9, 0x01, 0xD0, 0xF5, 0x60])
        self.mem[0xFCA8:0xFCA8 + len(wait_rom)] = wait_rom

        # Pre-seed ROM ZP ($20-$3F) & Applesoft CHRGET ($B1-$C8) sentinels!
        for a in list(range(0x20, 0x40)) + list(range(0xB1, 0xC9)):
            self.mem[a] = 0xA5 ^ a

        # Install standard Apple II Monitor ROM RTS stubs for INIT/SETNORM/SETKBD/SETVID
        for rom_fn in (0xFB2F, 0xFE84, 0xFE89, 0xFE93):
            self.mem[rom_fn] = 0x60  # RTS
        self.SP = 0xFF

    def set_zn(self, v):
        v &= 0xFF
        self.P = (self.P & ~0x82) | (0x80 if (v & 0x80) else 0) | (0x02 if v == 0 else 0)
        return v

    def _update_disk(self):
        if not self.motor_on:
            return
        if self.woz_disk is not None:
            qtrk = self.half_track * 2
            t_idx = self.woz_disk['tmap'][qtrk] if qtrk < 160 else 0xFF
            if t_idx == 0xFF:
                self.last_nib_cyc = self.total_cyc
                return
            bit_count, data = self.woz_disk['tracks'][t_idx]
            cyc_per_bit = self.cyc_per_nib / 8.0
            elapsed = self.total_cyc - self.last_nib_cyc
            bits_to_shift = int(elapsed / cyc_per_bit)
            if bits_to_shift <= 0:
                return
            self.last_nib_cyc += bits_to_shift * cyc_per_bit
            for _ in range(bits_to_shift):
                bp = self.woz_bit_pos % bit_count
                bit = (data[bp >> 3] >> (7 - (bp & 7))) & 1
                self.woz_bit_pos = (bp + 1) % bit_count
                if self.woz_shift == 0 and bit == 0:
                    continue
                self.woz_shift = ((self.woz_shift << 1) | bit) & 0xFF
                if self.woz_shift & 0x80:
                    self.latched_nib = self.woz_shift
                    self.nib_ready = True
                    self.woz_shift = 0
            return
        if self.nib_tracks is None:
            return
        elapsed = self.total_cyc - self.last_nib_cyc
        if elapsed >= self.cyc_per_nib:
            steps = elapsed // self.cyc_per_nib
            trk = self.nib_tracks[self.half_track // 2]
            self.nib_pos = (self.nib_pos + steps) % len(trk)
            self.last_nib_cyc += steps * self.cyc_per_nib
            self.latched_nib = trk[self.nib_pos]
            self.nib_ready = True

    def _step_phase(self, phase, on):
        if on:
            cur = self.half_track & 3
            diff = (phase - cur) & 3
            if diff == 1:
                self.half_track = min(69, self.half_track + 1)
            elif diff == 3:
                self.half_track = max(0, self.half_track - 1)

    def _floating_bus_byte(self):
        """True Sather 262x65 Apple II/II+ NTSC video scanner floating-bus byte (Page 1 & Page 2)."""
        fcyc = self.total_cyc % 17030
        vline = fcyc // 65
        hcyc = fcyc % 65
        h = 0 if hcyc == 0 else (0x3F + hcyc)
        v = (0x100 + vline) if vline < 256 else (0x0FA + (vline - 256))
        h5_3 = (h >> 3) & 7
        v4_3 = (v >> 6) & 3
        a6_3 = (h5_3 + 13 + 5 * v4_3) & 0xF
        if self.switches.get('HIRES', 0) == 1:
            base = 0x4000 if self.switches.get('PAGE', 1) == 2 else 0x2000
            scan_addr = base | ((vline & 7) << 10) | (((v >> 3) & 7) << 7) | (a6_3 << 3) | (h & 7)
        else:
            base = 0x0800 if self.switches.get('PAGE', 1) == 2 else 0x0400
            scan_addr = base | (((v >> 3) & 7) << 7) | (a6_3 << 3) | (h & 7)
        return self.mem[scan_addr]

    def read(self, addr):
        addr &= 0xFFFF
        if (self.nib_tracks is not None or self.woz_disk is not None) and self.disk_io <= addr < self.disk_io + 16:
            reg = addr - self.disk_io
            if reg < 8:
                self._step_phase(reg >> 1, reg & 1)
                return 0x00
            if reg == 8:
                self.motor_on = False
                self.motor_off_seen = True
                return 0x00
            if reg == 9:
                self.motor_on = True
                return 0x00
            if reg == 0x0C:
                self._update_disk()
                if self.nib_ready:
                    val = self.latched_nib
                    self.nib_ready = False
                    return val
                return 0x00
            return 0x00
        if addr == 0xC000:
            if not (self.kbd_latch & 0x80) and self.kbd_queue:
                self.kbd_latch = self.kbd_queue.pop(0) | 0x80
            return self.kbd_latch
        if 0xC010 <= addr <= 0xC01F and self.model == 'iip':
            # Real Apple ][ / ][+ hardware: /C01X clears keyboard strobe for ALL $C010-$C01F and floats bus!
            self.kbd_latch &= 0x7F
            return self._floating_bus_byte() if self.floating_bus else (self.kbd_latch & 0x7F)
        if addr == 0xC010:
            self.kbd_latch &= 0x7F
            return self.kbd_latch
        if addr == 0xC019:
            if self.model == 'iic':
                # Real Apple //c latched VBL interrupt flag: sets bit 7 at V=192 if ENVBL is ON,
                # stays 1 until $C070 (PTRIG/CLRVBL) clears it!
                if self.iic_vbl_en:
                    fnum = self.total_cyc // 17030
                    fcyc = self.total_cyc % 17030
                    if fcyc >= 192 * 65 and fnum != self.iic_last_frame:
                        self.iic_last_frame = fnum
                        self.iic_vbl_latch = True
                return 0x80 if self.iic_vbl_latch else 0x00
            if self.model in ('iigs', 'iigs_r01'):
                # Apple IIgs: bit 7 == 1 during VBL (V>=192), 0 during active display (V<192)
                return 0x80 if (self.total_cyc % 17030) >= 192 * 65 else 0x00
            if self.model == 'iie' and self.floating_bus:
                # Cycle-accurate Apple //e RDVBL: bit 7 == 0 during VBL (V>=192), 1 during active (V<192)
                return 0x00 if (self.total_cyc % 17030) >= 192 * 65 else 0x80
            self.vbl_phase ^= 1
            return 0x80 if self.vbl_phase else 0x00
        if addr == 0xC029 and self.model in ('iigs', 'iigs_r01'):
            return self.gs_newvideo
        if addr == 0xC030:
            self.spkr_clicks += 1
            return 0x00
        if addr == 0xC035 and self.model in ('iigs', 'iigs_r01'):
            return self.gs_shadow
        if addr == 0xC036 and self.model in ('iigs', 'iigs_r01'):
            return self.gs_cyareg
        if addr == 0xC053 and self.floating_bus:
            self.switches['MIX'] = 1
            return self._floating_bus_byte()
        if addr == 0xC056 and self.floating_bus:
            self.switches['HIRES'] = 0
            return self._floating_bus_byte()
        if addr == 0xC057 and self.floating_bus:
            self.switches['HIRES'] = 1
            return self._floating_bus_byte()
        if 0xC050 <= addr <= 0xC05F:
            if addr == 0xC050: self.switches['TXT'] = 0
            if addr == 0xC051: self.switches['TXT'] = 1
            if addr == 0xC053: self.switches['MIX'] = 1
            if addr == 0xC054: self.switches['PAGE'] = 1
            if addr == 0xC055: self.switches['PAGE'] = 2
            if addr == 0xC056: self.switches['HIRES'] = 0
            if addr == 0xC057: self.switches['HIRES'] = 1
            if addr == 0xC05F: self.switches['AN3'] = 1
            return 0x00
        if addr == 0xC061:
            return 0x80 if self.pb0 else 0x00
        if addr == 0xC062:
            return 0x80 if self.pb1 else 0x00
        if addr == 0xC064:
            if self.pdl0_val is None:
                return 0x80
            return 0x80 if (self.total_cyc - self.ptrig_cyc) < (self.pdl0_val * 11) else 0x00
        if addr == 0xC070:
            self.ptrig_cyc = self.total_cyc
            self.iic_vbl_latch = False
            if (self.total_cyc % 17030) >= 192 * 65:
                self.iic_last_frame = self.total_cyc // 17030
            return 0x00
        return self.mem[addr]

    def write(self, addr, val):
        addr &= 0xFFFF
        val &= 0xFF
        if (self.nib_tracks is not None or self.woz_disk is not None) and self.disk_io <= addr < self.disk_io + 16:
            self.read(addr)
            return
        if addr == 0xC05A and self.model == 'iic':
            self.iic_vbl_en = False
            return
        if addr == 0xC05B and self.model == 'iic':
            self.iic_vbl_en = True
            return
        if addr == 0xC070:
            self.ptrig_cyc = self.total_cyc
            self.iic_vbl_latch = False
            if (self.total_cyc % 17030) >= 192 * 65:
                self.iic_last_frame = self.total_cyc // 17030
            return
        if addr in (0xC000, 0xC002, 0xC004, 0xC008, 0xC00C, 0xC07E, 0xC07F):
            self.switches[addr] = val
            return
        if addr == 0xC010:
            self.kbd_latch &= 0x7F
            return
        if addr == 0xC029 and self.model in ('iigs', 'iigs_r01'):
            self.gs_newvideo = val
            return
        if addr == 0xC030:
            self.spkr_clicks += 1
            return
        if addr == 0xC035 and self.model in ('iigs', 'iigs_r01'):
            self.gs_shadow = val
            return
        if addr == 0xC036 and self.model in ('iigs', 'iigs_r01'):
            self.gs_cyareg = val
            return
        if addr == 0xC070:
            self.ptrig_cyc = self.total_cyc
            return
        if 0xC050 <= addr <= 0xC05F:
            self.read(addr)
            return
        self.mem[addr] = val
        # Apple IIgs Bank $00 -> Bank $E0 video shadowing:
        #   - Text Page 1 ($0400-$07FF): shadowed on BOTH ROM 01 & ROM 03 when ($C035 & $01) == 0
        #   - Text/Lo-Res Page 2 ($0800-$0BFF): shadowed ONLY on ROM 03 when ($C035 & $20) == 0!
        if self.model in ('iigs', 'iigs_r01'):
            if 0x0400 <= addr < 0x0800 and (self.gs_shadow & 0x01) == 0:
                self.bank_e0[addr] = val
            elif 0x0800 <= addr < 0x0C00 and self.model == 'iigs' and (self.gs_shadow & 0x20) == 0:
                self.bank_e0[addr] = val

    def read16(self, addr):
        return self.read(addr) | (self.read((addr + 1) & 0xFFFF) << 8)

    def push(self, v):
        self.mem[0x0100 + self.SP] = v & 0xFF
        self.SP = (self.SP - 1) & 0xFF

    def pop(self):
        self.SP = (self.SP + 1) & 0xFF
        return self.mem[0x0100 + self.SP]

    def do_adc(self, m):
        c = 1 if (self.P & 1) else 0
        if self.P & 0x08:
            lo = (self.A & 0x0F) + (m & 0x0F) + c
            if lo > 9: lo += 6
            hi = (self.A >> 4) + (m >> 4) + (1 if lo > 0x0F else 0)
            if hi > 9: hi += 6
            self.P = (self.P & ~1) | (1 if hi > 0x0F else 0)
            self.A = self.set_zn(((hi & 0x0F) << 4) | (lo & 0x0F))
        else:
            s = self.A + m + c
            ov = (~(self.A ^ m) & (self.A ^ s) & 0x80) != 0
            self.P = (self.P & ~0x41) | (1 if s > 0xFF else 0) | (0x40 if ov else 0)
            self.A = self.set_zn(s & 0xFF)

    def do_sbc(self, m):
        c = 1 if (self.P & 1) else 0
        if self.P & 0x08:
            lo = (self.A & 0x0F) - (m & 0x0F) - (1 - c)
            borrow = 0
            if lo < 0:
                lo += 10
                borrow = 1
            hi = (self.A >> 4) - (m >> 4) - borrow
            if hi < 0:
                hi += 10
                self.P &= ~1
            else:
                self.P |= 1
            self.A = self.set_zn(((hi & 0x0F) << 4) | (lo & 0x0F))
        else:
            self.do_adc(m ^ 0xFF)

    def step(self):
        prev = self.cycles
        if self.PC == 0xFC58:  # ROM HOME (used only by EXIT_GAME)
            for a in range(0x0400, 0x0800):
                self.mem[a] = 0xA0
            lo = self.pop()
            hi = self.pop()
            self.PC = ((hi << 8) | lo) + 1
            self.cycles += 200
            self.total_cyc += self.cycles - prev
            return

        op = self.read(self.PC)
        # 65816 24-bit long addressing opcodes ($8F STA long, $9F STA long,X, $AF LDA long) on Apple IIgs
        if self.model in ('iigs', 'iigs_r01') and op in (0x8F, 0x9F, 0xAF):
            lo = self.read(self.PC + 1)
            hi = self.read(self.PC + 2)
            bank = self.read(self.PC + 3)
            laddr = ((hi << 8) | lo) + (self.X if op == 0x9F else 0)
            laddr &= 0xFFFF
            self.PC = (self.PC + 4) & 0xFFFF
            self.cycles += 5
            if op in (0x8F, 0x9F):
                if bank == 0xE0 and laddr < len(self.bank_e0):
                    self.bank_e0[laddr] = self.A
                elif bank == 0x00:
                    self.write(laddr, self.A)
            else:
                v = self.bank_e0[laddr] if (bank == 0xE0 and laddr < len(self.bank_e0)) else self.read(laddr)
                self.A = self.set_zn(v)
            # In 2.8 MHz Fast mode, Bank $E0 long access = 4 fast cyc (4/2.8) + 1 slow cyc (1.0) = ~2.43 1MHz us
            if self.gs_cyareg & 0x80:
                self.gs_cyc_frac += (4.0 / 2.8) + (1.0 if bank == 0xE0 else 1.0 / 2.8)
                inc = int(self.gs_cyc_frac)
                self.gs_cyc_frac -= inc
                self.total_cyc += inc
            else:
                self.total_cyc += 5
            return
        if op not in REV_OP:
            raise RuntimeError(f"Illegal opcode ${op:02X} at ${self.PC:04X}")
        mn, mode, sz, cyc = REV_OP[op]
        pc0 = self.PC
        self.PC = (self.PC + sz) & 0xFFFF
        self.cycles += cyc

        addr = None
        if mode == 'imm':
            val = self.read(pc0 + 1)
        elif mode == 'zp':
            addr = self.read(pc0 + 1)
        elif mode == 'zpx':
            addr = (self.read(pc0 + 1) + self.X) & 0xFF
        elif mode == 'zpy':
            addr = (self.read(pc0 + 1) + self.Y) & 0xFF
        elif mode == 'abs':
            addr = self.read16(pc0 + 1)
        elif mode == 'abx':
            base = self.read16(pc0 + 1)
            addr = (base + self.X) & 0xFFFF
            if (base & 0xFF00) != (addr & 0xFF00) and mn not in ('STA', 'ASL', 'LSR', 'ROL', 'ROR', 'INC', 'DEC'):
                self.cycles += 1
        elif mode == 'aby':
            base = self.read16(pc0 + 1)
            addr = (base + self.Y) & 0xFFFF
            if (base & 0xFF00) != (addr & 0xFF00) and mn != 'STA':
                self.cycles += 1
        elif mode == 'izy':
            zp = self.read(pc0 + 1)
            base = self.mem[zp] | (self.mem[(zp + 1) & 0xFF] << 8)
            addr = (base + self.Y) & 0xFFFF
            if (base & 0xFF00) != (addr & 0xFF00) and mn != 'STA':
                self.cycles += 1
        elif mode == 'izx':
            zp = (self.read(pc0 + 1) + self.X) & 0xFF
            addr = self.mem[zp] | (self.mem[(zp + 1) & 0xFF] << 8)
        elif mode == 'ind':
            ptr = self.read16(pc0 + 1)
            addr = self.read(ptr) | (self.read((ptr & 0xFF00) | ((ptr + 1) & 0xFF)) << 8)
        elif mode == 'rel':
            addr = (self.PC + s8(self.read(pc0 + 1))) & 0xFFFF

        def get_m():
            return val if mode == 'imm' else self.read(addr)

        if mn == 'LDA': self.A = self.set_zn(get_m())
        elif mn == 'LDX': self.X = self.set_zn(get_m())
        elif mn == 'LDY': self.Y = self.set_zn(get_m())
        elif mn == 'STA': self.write(addr, self.A)
        elif mn == 'STX': self.write(addr, self.X)
        elif mn == 'STY': self.write(addr, self.Y)
        elif mn == 'TAX': self.X = self.set_zn(self.A)
        elif mn == 'TAY': self.Y = self.set_zn(self.A)
        elif mn == 'TXA': self.A = self.set_zn(self.X)
        elif mn == 'TYA': self.A = self.set_zn(self.Y)
        elif mn == 'INX': self.X = self.set_zn(self.X + 1)
        elif mn == 'INY': self.Y = self.set_zn(self.Y + 1)
        elif mn == 'DEX': self.X = self.set_zn(self.X - 1)
        elif mn == 'DEY': self.Y = self.set_zn(self.Y - 1)
        elif mn == 'INC': self.write(addr, self.set_zn(self.read(addr) + 1))
        elif mn == 'DEC': self.write(addr, self.set_zn(self.read(addr) - 1))
        elif mn == 'AND': self.A = self.set_zn(self.A & get_m())
        elif mn == 'ORA': self.A = self.set_zn(self.A | get_m())
        elif mn == 'EOR': self.A = self.set_zn(self.A ^ get_m())
        elif mn == 'ADC': self.do_adc(get_m())
        elif mn == 'SBC': self.do_sbc(get_m())
        elif mn == 'CMP':
            m = get_m()
            self.P = (self.P & ~1) | (1 if self.A >= m else 0)
            self.set_zn(self.A - m)
        elif mn == 'CPX':
            m = get_m()
            self.P = (self.P & ~1) | (1 if self.X >= m else 0)
            self.set_zn(self.X - m)
        elif mn == 'CPY':
            m = get_m()
            self.P = (self.P & ~1) | (1 if self.Y >= m else 0)
            self.set_zn(self.Y - m)
        elif mn == 'ASL':
            v = self.A if mode == 'imp' else self.read(addr)
            self.P = (self.P & ~1) | (1 if (v & 0x80) else 0)
            r = self.set_zn(v << 1)
            if mode == 'imp': self.A = r
            else: self.write(addr, r)
        elif mn == 'LSR':
            v = self.A if mode == 'imp' else self.read(addr)
            self.P = (self.P & ~1) | (v & 1)
            r = self.set_zn(v >> 1)
            if mode == 'imp': self.A = r
            else: self.write(addr, r)
        elif mn == 'ROL':
            v = self.A if mode == 'imp' else self.read(addr)
            old_c = self.P & 1
            self.P = (self.P & ~1) | (1 if (v & 0x80) else 0)
            r = self.set_zn(((v << 1) | old_c) & 0xFF)
            if mode == 'imp': self.A = r
            else: self.write(addr, r)
        elif mn == 'ROR':
            v = self.A if mode == 'imp' else self.read(addr)
            old_c = self.P & 1
            self.P = (self.P & ~1) | (v & 1)
            r = self.set_zn((v >> 1) | (old_c << 7))
            if mode == 'imp': self.A = r
            else: self.write(addr, r)
        elif mn == 'BIT':
            v = self.read(addr)
            self.P = (self.P & ~0xC2) | (v & 0xC0) | (2 if (self.A & v) == 0 else 0)
        elif mn == 'NOP': pass
        elif mn == 'CLC': self.P &= ~1
        elif mn == 'SEC': self.P |= 1
        elif mn == 'CLI': self.P &= ~0x04
        elif mn == 'SEI': self.P |= 0x04
        elif mn == 'CLD': self.P &= ~0x08
        elif mn == 'SED': self.P |= 0x08
        elif mn == 'PHA': self.push(self.A)
        elif mn == 'PLA': self.A = self.set_zn(self.pop())
        elif mn == 'PHP': self.push(self.P | 0x30)
        elif mn == 'PLP': self.P = (self.pop() & 0xCF) | 0x20
        elif mn == 'TSX': self.X = self.set_zn(self.SP)
        elif mn == 'TXS': self.SP = self.X
        elif mn == 'JMP': self.PC = addr
        elif mn == 'JSR':
            ret = (self.PC - 1) & 0xFFFF
            self.push(ret >> 8)
            self.push(ret & 0xFF)
            self.PC = addr
        elif mn == 'RTS':
            lo = self.pop()
            hi = self.pop()
            self.PC = (((hi << 8) | lo) + 1) & 0xFFFF
        elif mn in BRANCHES:
            take = (
                (mn == 'BCC' and not (self.P & 1)) or
                (mn == 'BCS' and (self.P & 1)) or
                (mn == 'BEQ' and (self.P & 2)) or
                (mn == 'BNE' and not (self.P & 2)) or
                (mn == 'BMI' and (self.P & 0x80)) or
                (mn == 'BPL' and not (self.P & 0x80)) or
                (mn == 'BVC' and not (self.P & 0x40)) or
                (mn == 'BVS' and (self.P & 0x40))
            )
            if take:
                self.cycles += 1 + (1 if (self.PC & 0xFF00) != (addr & 0xFF00) else 0)
                self.PC = addr
        else:
            raise RuntimeError(f"Unhandled opcode {mn}")

        delta = self.cycles - prev
        if self.model in ('iigs', 'iigs_r01') and (self.gs_cyareg & 0x80):
            self.gs_cyc_frac += delta / 2.8
            inc = int(self.gs_cyc_frac)
            self.gs_cyc_frac -= inc
            self.total_cyc += inc
        else:
            self.total_cyc += delta


def step_vbl_frame(emu, syms):
    """Run one VBL-to-VBL frame cleanly (supports TITLE_SCREEN, MAIN_LOOP, GAME_OVER, and EXIT)."""
    wait_addr = syms['WAIT_VBL']
    go_wait = syms['GAME_OVER.GO_WAIT']
    start_c = emu.total_cyc
    steps = 0
    while True:
        if emu.PC == wait_addr:
            lo = emu.mem[0x100 + ((emu.SP + 1) & 0xFF)]
            hi = emu.mem[0x100 + ((emu.SP + 2) & 0xFF)]
            ret = ((hi << 8) | lo) + 1
            emu.SP = (emu.SP + 2) & 0xFF
            emu.PC = ret
            return emu.total_cyc - start_c, (ret == go_wait + 3), False
        if emu.PC == 0xE000:
            return emu.total_cyc - start_c, False, True
        emu.step()
        steps += 1
        if steps > 150_000:
            raise RuntimeError(f"CPU hung at PC=${emu.PC:04X}")


def start_past_title(emu, syms, use_pb0=False):
    """Step through first-boot VBL check + TITLE_SCREEN cleanly by pressing Space (or holding PB0 0.5s) to enter MAIN_LOOP."""
    step_vbl_frame(emu, syms)  # First-boot VBL diagnostic in NEW_GAME
    step_vbl_frame(emu, syms)  # Reaches TITLE_SCREEN.TT_WAIT
    if use_pb0:
        emu.pb0 = True
        for _ in range(30):
            step_vbl_frame(emu, syms)  # 30-VBL (0.50s) hold debounce!
    else:
        emu.kbd_queue.append(0x20)  # Space
        step_vbl_frame(emu, syms)  # Consumes Space, restores highway, reaches MAIN_LOOP!


# ============================================================================
# 3. PIXEL-PERFECT FULL-REDRAW ORACLES (LO-RES PAGE 2 & TEXT PAGE 1)
# ============================================================================
def oracle_lores(emu):
    grid = [[0] * 40 for _ in range(14)]
    chk_row = emu.mem[0xAD]
    for i in range(14):
        cx = s8(emu.mem[0x40 + i])
        st = emu.mem[0x4E + i] & 1
        hw = ROAD_HW[i]
        l, r = cx - hw, cx + hw
        g = 0x88 if st else 0x44
        k_out = 0x98 if st else 0x14   # 1x1 outer curb: top=Grass (25%), bottom=Curb (25/50%)
        k_in = 0x59 if st else 0x51    # 1x1 inner curb: top=Curb (25/50%), bottom=Asphalt (50%)
        for c in range(40):
            if l < c < r:
                grid[i][c] = (0x55 if (c & 1) else 0xAA) if i == chk_row else 0x55
            elif c == l or c == r:
                grid[i][c] = k_in
            else:
                grid[i][c] = g
        if 0 <= l - 1 < 40: grid[i][l - 1] = k_out
        if 0 <= r + 1 < 40: grid[i][r + 1] = k_out
        if i != chk_row and st and 0 <= cx < 40: grid[i][cx] = 0x99
    for i in range(14):
        if emu.mem[0x4E + i] & 2:
            cx = s8(emu.mem[0x40 + i])
            hw = ROAD_HW[i]
            trunk = 0x8C if i < 5 else 0x88
            for p in (cx - hw - 3, cx + hw + 3):
                if 0 <= p < 40:
                    grid[i][p] = trunk
                    if i >= 5:
                        grid[i - 1][p] = 0xCC
    for ci in range(2):
        z = emu.mem[0x60 + ci]
        lane = s8(emu.mem[0x64 + ci])
        clr = emu.mem[0x66 + ci]
        w = 1 if z < 4 else (2 if z < 9 else 4)
        car_x = s8(emu.mem[0x40 + z]) + lane * (ROAD_HW[z] >> 1) - (w >> 1)
        for dx in range(w):
            if 0 <= car_x + dx < 40:
                grid[z][car_x + dx] = clr
        if w == 4 and z < 13:
            for dx in (0, 3):
                if 0 <= car_x + dx < 40:
                    grid[z + 1][car_x + dx] = 0x00
    fx = 17 + s8(emu.mem[0x0E])
    for dx in (1, 2, 3): grid[11][fx + dx] = 0x16
    crash_fl = (emu.mem[0x1E] & 2) != 0
    brk = emu.mem[0x76] != 0
    tail = 0x99 if crash_fl else (0x19 if brk else 0x1D)
    body = 0x99 if crash_fl else 0x11
    grid[12][fx] = tail
    grid[12][fx + 1] = grid[12][fx + 2] = grid[12][fx + 3] = body
    grid[12][fx + 4] = tail
    grid[13][fx] = grid[13][fx + 4] = 0x00
    grid[13][fx + 1] = grid[13][fx + 2] = grid[13][fx + 3] = 0x51
    return grid


def oracle_text(emu):
    grid = [[0xA0] * 40 for _ in range(14)]
    chk_row = emu.mem[0xAD]
    for i in range(14):
        cx = s8(emu.mem[0x40 + i])
        st = emu.mem[0x4E + i]
        hw = ROAD_HW[i]
        l, r = cx - hw, cx + hw
        if 0 <= l < 40: grid[i][l] = 0xAF
        if 0 <= r < 40: grid[i][r] = 0xDC
        if (st & 1) and 0 <= cx < 40: grid[i][cx] = 0xBA
        if i == chk_row:
            for c in range(max(0, l + 1), min(40, r)):
                grid[i][c] = 0xBD
        if st & 2:
            trunk = 0xD9 if i < 5 else 0xC9
            for p in (l - 3, r + 3):
                if 0 <= p < 40:
                    grid[i][p] = trunk
                    if i >= 5:
                        grid[i - 1][p] = 0xD9
    for ci in range(2):
        z = emu.mem[0x60 + ci]
        lane = s8(emu.mem[0x64 + ci])
        w = 1 if z < 4 else (2 if z < 9 else 4)
        car_x = s8(emu.mem[0x40 + z]) + lane * (ROAD_HW[z] >> 1) - (w >> 1)
        chars = [0xBD] if w == 1 else ([0xDB, 0xDD] if w == 2 else [0xDB, 0xBD, 0xBD, 0xDD])
        for dx, ch in enumerate(chars):
            if 0 <= car_x + dx < 40:
                grid[z][car_x + dx] = ch
    fx = 17 + s8(emu.mem[0x0E])
    grid[11][fx + 1], grid[11][fx + 2], grid[11][fx + 3] = 0xAF, 0xBD, 0xDC
    for dx, ch in enumerate([0xDB, 0xCF, 0xBD, 0xCF, 0xDD]): grid[12][fx + dx] = ch
    for dx, ch in enumerate([0xA3, 0xBD, 0xBD, 0xBD, 0xA3]): grid[13][fx + dx] = ch
    return grid


# ============================================================================
# 4. SELF-BOOTING 256-BYTE DISK II GCR BOOTLOADER & .DSK BUILDER
# ============================================================================
def make_boot_asm(end_page):
    """2-stage .dsk bootloader:
    - boot0 (T0, phys 0 -> $0800): builds GCR62 table, loads T0 phys 1 (boot1) -> $0900, JMP $0900
    - boot1 (T0, phys 1 -> $0900): displays progress at $0400/$0401, uses proven .woz stepping,
      loads payload (T0 phys 2..15, T1 phys 0..15, T2+ ...) -> $4000..$(end_page-1)FF, JMP $4000.
    """
    boot0 = """
        ORG $0800
        DFB $01            ; P5 Boot ROM: load 1 sector to $0800, JMP $0801 (X=slot*16)

BOOT0:
        STX $2B            ; Save slot * 16 (universal Slots 1..7)
        TXA
        ORA #$8C           ; Q6L = $C08C + slot*16
        STA Q0A+1
        STA Q0P+1
        STA Q0C+1
        LDA $C080,X        ; Phase 0 OFF (matches working outrun_lt & .woz!)

        ; Build 6-and-2 GCR decode table at $0356..$03D5 (Wozniak P5 ROM algorithm)
        LDX #$03
        LDY #$00
.TBL:   STX $3C
        TXA
        ASL A
        BIT $3C
        BEQ .TNX
        ORA $3C
        EOR #$FF
        AND #$7E
.T0:    BCS .TNX
        LSR A
        BNE .T0
        TYA
        STA $0356,X
        INY
.TNX:   INX
        BPL .TBL

        ; Load boot1 (Track 0, phys sector 1) into $0900..$09FF
        LDA #$00
        STA $26
        LDA #$09
        STA $27
B0_SEC:
        LDX $2B
        LDA #$96
        JSR B0_HDR
        JSR B0_G44         ; Volume (ignore)
        JSR B0_G44         ; Track
        BNE B0_SEC         ; Must be Track 0
        JSR B0_G44         ; Physical sector
        CMP #$01
        BNE B0_SEC         ; Must be phys sector 1
        LDA #$AD
        JSR B0_HDR
        LDY #$55
        LDA #$00
B0_AUX:
Q0A:    LDX $C0EC
        BPL Q0A
        EOR $02D6,X
        STA $0300,Y
        DEY
        BPL B0_AUX
        INY
B0_PRI:
Q0P:    LDX $C0EC
        BPL Q0P
        EOR $02D6,X
        STA ($26),Y
        INY
        BNE B0_PRI
Q0C:    LDX $C0EC
        BPL Q0C
        EOR $02D6,X
        BNE B0_SEC
PD0_1:  LDX #$56
PD0_2:  DEX
        BMI PD0_1
        LDA ($26),Y
        LSR $0300,X
        ROL A
        LSR $0300,X
        ROL A
        STA ($26),Y
        INY
        BNE PD0_2
        JMP $0900

B0_HDR: STA $3E
.D5:    LDA $C08C,X
        BPL .D5
.CHK:   CMP #$D5
        BNE .D5
.AA:    LDA $C08C,X
        BPL .AA
        CMP #$AA
        BNE .CHK
.W3:    LDA $C08C,X
        BPL .W3
        CMP $3E
        BNE .CHK
        RTS

B0_G44:
.G1:    LDA $C08C,X
        BPL .G1
        SEC
        ROL A
        STA $3C
.G2:    LDA $C08C,X
        BPL .G2
        AND $3C
        RTS
"""
    boot1 = f"""
        ORG $0900

BOOT1:
        LDX $2B
        TXA
        ORA #$8C
        STA Q2+1
        STA Q3+1
        STA Q4+1
        LDA $C080,X        ; Phase 0 OFF

        LDA #$00
        STA $26            ; Dest lo = $00
        STA $40            ; Current Disk II phase*2 (Track 0 = phase 0)
        STA $41            ; Track 0
        LDA #$02
        STA $3D            ; First payload sector: Track 0, phys sector 2
        LDA #$40
        STA $27            ; Dest = $4000
        LDA #$B0           ; Visible track progress '0'..'2' at $0400
        STA $0400
        LDA #$C0           ; Sector ticker at $0401
        STA $0401

NEXT_SEC:
        LDX $2B
READ_SEC:
        LDA #$96
        JSR WAIT_HDR
        JSR GET_44         ; Volume (ignore)
        JSR GET_44         ; Track
        CMP $41
        BNE READ_SEC
        JSR GET_44         ; Physical sector
        CMP $3D
        BNE READ_SEC

        LDA #$AD
        JSR WAIT_HDR

        LDY #$55
        LDA #$00
RAUX:
Q2:     LDX $C0EC
        BPL Q2
        EOR $02D6,X
        STA $0300,Y
        DEY
        BPL RAUX

        INY
RPRI:
Q3:     LDX $C0EC
        BPL Q3
        EOR $02D6,X
        STA ($26),Y
        INY
        BNE RPRI

Q4:     LDX $C0EC
        BPL Q4
        EOR $02D6,X
        BNE NEXT_SEC

PD1:    LDX #$56
PD2:    DEX
        BMI PD1
        LDA ($26),Y
        LSR $0300,X
        ROL A
        LSR $0300,X
        ROL A
        STA ($26),Y
        INY
        BNE PD2

        INC $0401          ; Visual sector tick
        INC $27
        LDA $27
        CMP #${end_page:02X}
        BEQ LAUNCH
        INC $3D
        LDA $3D
        CMP #$10
        BNE NEXT_SEC

        ; Step Disk II head +1 full track (EXACT proven .woz stepping!)
        LDY #$02
.STP:   LDA $40
        CLC
        ADC #$02
        AND #$06
        STA $40
        ORA $2B
        TAX
        LDA $C081,X        ; Next phase ON
        LDA #$60           ; ~22ms step/settle delay
        JSR $FCA8
        LDA $C080,X        ; Next phase OFF
        DEY
        BNE .STP

        INC $0400          ; Visual track indicator ('1', '2')
        INC $41            ; Track++
        STY $3D            ; Physical sector 0 (Y == 0)
        JMP NEXT_SEC

LAUNCH:
        LDX $2B
        LDA $C088,X        ; Motor OFF
        JMP $4000

WAIT_HDR:
        STA $3E
WH_D5:  LDA $C08C,X
        BPL WH_D5
WH_CHK: CMP #$D5
        BNE WH_D5
.WAA:   LDA $C08C,X
        BPL .WAA
        CMP #$AA
        BNE WH_CHK
.W3:    LDA $C08C,X
        BPL .W3
        CMP $3E
        BNE WH_CHK
        RTS

GET_44:
.G4_1:  LDA $C08C,X
        BPL .G4_1
        SEC
        ROL A
        STA $3C
.G4_2:  LDA $C08C,X
        BPL .G4_2
        AND $3C
        RTS
"""
    return boot0, boot1


def encode_44(val):
    return [(val >> 1) | 0xAA, val | 0xAA]


def encode_62_sector(data256):
    aux = [0] * 86
    pri = [0] * 256
    for i, b in enumerate(data256):
        pri[i] = b >> 2
        pair = ((b & 1) << 1) | ((b & 2) >> 1)
        aux[85 - (i % 86)] |= pair << (2 * (i // 86))
    out = []
    prev = 0
    for idx in range(85, -1, -1):
        v = aux[idx]
        out.append(GCR62[v ^ prev])
        prev = v
    for v in pri:
        out.append(GCR62[v ^ prev])
        prev = v
    out.append(GCR62[prev])
    return out


def nibblize_dsk(dsk_bytes, volume=254):
    assert len(dsk_bytes) == 143360
    tracks = []
    for t in range(35):
        nib = []
        for p in range(16):
            off = (t * 16 + PHYS_TO_DOS[p]) * 256
            nib.extend([0xFF] * 24)
            nib.extend([0xD5, 0xAA, 0x96])
            nib.extend(encode_44(volume))
            nib.extend(encode_44(t))
            nib.extend(encode_44(p))
            nib.extend(encode_44(volume ^ t ^ p))
            nib.extend([0xDE, 0xAA, 0xEB])
            nib.extend([0xFF] * 8)
            nib.extend([0xD5, 0xAA, 0xAD])
            nib.extend(encode_62_sector(dsk_bytes[off:off + 256]))
            nib.extend([0xDE, 0xAA, 0xEB])
        tracks.append(nib)
    return tracks


def build_dsk_bytes(g_org, g_blob):
    num_sectors = (len(g_blob) + 255) // 256
    assert num_sectors <= 35 * 16 - 2, f"Binary too large for .dsk ({num_sectors} sectors)"
    end_page = (g_org >> 8) + num_sectors
    boot0_asm, boot1_asm = make_boot_asm(end_page)
    b0_org, b0_blob, _, b0_map = assemble_text(boot0_asm)
    verify_disasm(b0_org, b0_blob, b0_map)
    assert b0_org == 0x0800 and len(b0_blob) <= 256, f"boot0 exceeds 256 bytes: {len(b0_blob)}"
    b1_org, b1_blob, _, b1_map = assemble_text(boot1_asm)
    verify_disasm(b1_org, b1_blob, b1_map)
    assert b1_org == 0x0900 and len(b1_blob) <= 256, f"boot1 exceeds 256 bytes: {len(b1_blob)}"

    dsk = bytearray(35 * 16 * 256)
    dsk[0:len(b0_blob)] = b0_blob
    b1_off = PHYS_TO_DOS[1] * 256
    dsk[b1_off:b1_off + len(b1_blob)] = b1_blob
    padded = g_blob + bytes(num_sectors * 256 - len(g_blob))
    trk, psec = 0, 2
    for i in range(num_sectors):
        off = (trk * 16 + PHYS_TO_DOS[psec]) * 256
        dsk[off:off + 256] = padded[i * 256:(i + 1) * 256]
        psec += 1
        if psec == 16:
            trk += 1
            psec = 0
    return bytes(dsk), b0_blob, num_sectors


# ============================================================================
# 4a. SELF-BOOTING 13-SECTOR (.D13, 116,480 BYTES) 5-AND-3 GCR DISK BUILDER
# ============================================================================
# Standard Apple DOS 3.2 physical track interleave (13 sectors: 0,10,7,4,1,11,8,5,2,12,9,6,3)
DOS32_PHYS_ORDER = [0, 10, 7, 4, 1, 11, 8, 5, 2, 12, 9, 6, 3]


def make_d13_boot_stage0_asm():
    """Stage 0 (.d13 Track 0 Sector 0, $0300-$03EF, <=240B, preserves $03F0-$03FF vectors!).
    Booted by 341-0009 (or BOOT13), which leaves the 32-entry 5-and-3 decode table at $08AB-$08FF
    and slot*16 in $2B. Provides reusable READ_ONE_SEC and loads Stage 1 (Track 0 Sector 1) to $0900."""
    return """
        ORG $0300
        DFB $99            ; Required by 341-0009 ($C6F3: CPY $0300 -> JMP $0301)

BOOT13:
        LDA $2B
        AND #$8F           ; Valid slot*16 ($10..$70) has bit7=0 and low nibble=0
        BNE .DEF6
        LDA $2B
        BNE .SLOTOK
.DEF6:  LDA #$60           ; Fallback Slot 6
        STA $2B
.SLOTOK:
        LDA #$00
        STA $26            ; Dest ptr lo = $00
        STA $41            ; Track 0
        LDA #$09
        STA $27            ; Dest ptr hi = $09 ($0900 = Stage 1!)
        LDA #$01
        STA $3D            ; Sector 1
        JSR READ_ONE_SEC
        JMP $0900

READ_ONE_SEC:
        LDX $2B            ; slot * 16 (universal Slots 1..7)
        CLC                ; C=0 -> Address prologue D5 AA B5
.WHDR:  PHP
.WD5:   LDA $C08C,X
        BPL .WD5
.WCHK:  EOR #$D5
        BNE .WD5
.WAA:   LDA $C08C,X
        BPL .WAA
        CMP #$AA
        BNE .WCHK
.W3:    LDA $C08C,X
        BPL .W3
        CMP #$B5
        BEQ .GOT_A
        PLP
        BCC .WHDR          ; Wanted B5, keep looking (C=0 still set -> re-push via .WHDR!)
        CMP #$AD
        BEQ .GOT_D         ; Got D5 AA AD! (stack balanced!)
        SEC
        BCS .WHDR          ; Wanted AD, retry (C=1 -> re-push via .WHDR!)
.GOT_A: PLP
        BCS .WHDR          ; Wanted AD, not B5! (C=1 still set -> re-push via .WHDR!)
        JSR GET_44         ; Volume (ignore)
        JSR GET_44         ; Track
        CMP $41
        BNE READ_ONE_SEC
        JSR GET_44         ; Sector (0..12)
        CMP $3D
        BNE READ_ONE_SEC
        SEC                ; C=1 -> Data prologue D5 AA AD
        BCS .WHDR          ; Always taken

        ; Read 154 aux bytes into $0899..$0800 (26 cyc/nib < 32; preserves table at $08AB-$08FF!)
.GOT_D: LDY #$9A
        LDA #$00
.RAUX:  STY $3C
.R1:    LDY $C08C,X
        BPL .R1
        EOR $0800,Y
        LDY $3C
        DEY
        STA $0800,Y
        BNE .RAUX

        ; Read 256 primary bytes into ($26),Y (27 cyc/nib < 32)
.RPRI:  STY $3C
.R2:    LDY $C08C,X
        BPL .R2
        EOR $0800,Y
        LDY $3C
        STA ($26),Y
        INY
        BNE .RPRI

        ; Verify checksum nibble (A == 0 on match)
.RCHK:  LDY $C08C,X
        BPL .RCHK
        EOR $0800,Y
        BNE READ_ONE_SEC

        ; In-place 5-and-3 post-decode for ALL 256 bytes ($00..$FF) at page ($26)
        TAY                ; Y = 0
        LDA $27
        STA .PR1+2
        STA .PR2+2
        LDA #$03
        STA $2A            ; 3 passes x 51 = 153 bytes
.PD_P:  LDX #$00
.PD_L:  LDA $0800,Y
        LSR A
.PR1:   ROL $10CC,X        ; Reconstructs pri[204..254]
        LSR A
.PR2:   ROL $1099,X        ; Reconstructs pri[153..203]
        STA $3C
        LDA ($26),Y        ; Reconstructs pri[0..152]
        ASL A
        ASL A
        ASL A
        ORA $3C
        STA ($26),Y
        INY
        INX
        CPX #$33           ; 51
        BNE .PD_L
        DEC $2A
        BNE .PD_P

        ; Reconstruct byte 255 ($FF) from aux[153] bits 2..0 at $0899 (exact DOS 3.2 PRENIB13/POSTNB13 format:
        ; real BOOT13 $0E7D..$0E88 does LDA $0399 [v<<3] / LSR x3 / ORA $02FF -> bits 2..0 unshifted!)
        LDY #$FF
        LDA ($26),Y
        ASL A
        ASL A
        ASL A
        ORA $0899
        STA ($26),Y
        RTS

GET_44:
.G4_1:  LDA $C08C,X
        BPL .G4_1
        SEC
        ROL A
        STA $3C
.G4_2:  LDA $C08C,X
        BPL .G4_2
        AND $3C
        RTS
"""


def make_d13_boot_stage1_asm(read_sec_addr, end_page):
    """Stage 1 (.d13 Track 0 Sector 1, $0900-$09FF): loops Stage 0 READ_ONE_SEC across Tracks 0..2+,
    steps Disk II head, turns motor OFF, pushes $FF68 (clean Monitor 'Q' exit) and launches $1000."""
    return f"""
        ORG $0900

STAGE1:
        LDA #$00
        STA $26            ; Dest ptr lo = $00
        STA $40            ; Current phase*2 (0,2,4,6)
        STA $41            ; Current track = 0
        LDA #$B0           ; Boot progress char '0'..'2' at top-left ($0400; wiped by NEW_GAME!)
        STA $0400
        LDA #$40
        STA $27            ; Dest ptr hi = $40 ($4000)
        LDA #$02
        STA $3D            ; Game payload starts at Track 0 Sector 2

.LOOP:  JSR ${read_sec_addr:04X}
        INC $27
        LDA $27
        CMP #${end_page:02X}
        BEQ .LAUNCH
        INC $3D
        LDA $3D
        CMP #13            ; 13 sectors per track (0..12)
        BNE .LOOP

        ; Step Disk II head +1 full track (+2 half-tracks across Tracks 0->1->2->3..)
        LDY #$02
.ST_LP: LDA $40
        ORA $2B
        TAX
        LDA $C080,X        ; Current phase OFF
        LDA $40
        CLC
        ADC #$02
        AND #$06
        STA $40
        ORA $2B
        TAX
        LDA $C081,X        ; Next phase ON
        LDA #$50
        JSR $FCA8          ; ~16.7ms step/settle delay
        LDA $C080,X        ; Next phase OFF
        DEY
        BNE .ST_LP

        INC $0400          ; Progress indicator ('1', '2', ...)
        INC $41            ; Track++
        STY $3D            ; Sector = 0 (Y == 0)
        JMP .LOOP

.LAUNCH:
        LDX $2B
        LDA $C088,X        ; Motor OFF
        JMP $4000
"""


def d13_prescramble(linear256):
    """Inverse of standard Apple DOS 3.2 5-and-3 reverse-chunk prenibblization (PRENIB13).
    DOS 3.2 .d13 nibblizers (apple2js, AppleWin, MAME, CiderPress, real RWTS) pack 51 reverse
    5-byte groups (D[5*i+0..4] -> pri[(50-i) + {0,51,102,153,204}]). Pre-scrambling each sector
    makes 341-0009 and our in-place 5-and-3 decoder reconstruct linear256 in exact linear RAM order!"""
    assert len(linear256) == 256
    out = bytearray(256)
    for i in range(51):
        p = 50 - i
        out[5 * i + 0] = linear256[p + 0]
        out[5 * i + 1] = linear256[p + 51]
        out[5 * i + 2] = linear256[p + 102]
        out[5 * i + 3] = linear256[p + 153]
        out[5 * i + 4] = linear256[p + 204]
    out[255] = linear256[255]
    return bytes(out)


def encode_53_d13_sector(d13_sec256):
    """Standard Apple DOS 3.2 PRENIB13 5-and-3 GCR encoder for .d13 disk images (51 reverse 5-byte chunks)."""
    assert len(d13_sec256) == 256
    linear = bytearray(256)
    for i in range(51):
        p = 50 - i
        linear[p + 0]   = d13_sec256[5 * i + 0]
        linear[p + 51]  = d13_sec256[5 * i + 1]
        linear[p + 102] = d13_sec256[5 * i + 2]
        linear[p + 153] = d13_sec256[5 * i + 3]
        linear[p + 204] = d13_sec256[5 * i + 4]
    linear[255] = d13_sec256[255]
    return encode_53_sector(bytes(linear))


def build_d13_bytes(g_org, g_blob):
    """Build a standard 116,480-byte (35x13x256) self-booting Apple II 13-sector (.d13) disk image."""
    num_sectors = (len(g_blob) + 255) // 256
    assert num_sectors <= 35 * 13 - 2, f"Binary too large for .d13 ({num_sectors} sectors)"
    end_page = (g_org >> 8) + num_sectors

    s0_org, s0_blob, s0_syms, s0_map = assemble_text(make_d13_boot_stage0_asm())
    verify_disasm(s0_org, s0_blob, s0_map)
    assert s0_org == 0x0300 and len(s0_blob) <= 240, f".d13 Stage 0 touches $03F0+: {len(s0_blob)}B"

    s1_org, s1_blob, _, s1_map = assemble_text(make_d13_boot_stage1_asm(s0_syms['READ_ONE_SEC'], end_page))
    verify_disasm(s1_org, s1_blob, s1_map)
    assert s1_org == 0x0900 and len(s1_blob) <= 256, f".d13 Stage 1 exceeds 256B: {len(s1_blob)}B"

    d13 = bytearray(35 * 13 * 256)
    d13[0:256] = d13_prescramble(s0_blob + bytes(256 - len(s0_blob)))
    d13[256:512] = d13_prescramble(s1_blob + bytes(256 - len(s1_blob)))
    padded = g_blob + bytes(num_sectors * 256 - len(g_blob))
    # Linear sector layout: Track 0 Sector 2..12, Track 1 Sector 0..12, Track 2 Sector 0..
    for i in range(num_sectors):
        sec_idx = i + 2
        d13[sec_idx * 256:(sec_idx + 1) * 256] = d13_prescramble(padded[i * 256:(i + 1) * 256])
    return bytes(d13), s0_blob, num_sectors


def nibblize_d13(d13_bytes, volume=254):
    """Nibblize a 116,480-byte .d13 image into 35 tracks of standard DOS 3.2 5-and-3 GCR nibbles."""
    assert len(d13_bytes) == 116480
    tracks = []
    for t in range(35):
        nib = []
        for s in DOS32_PHYS_ORDER:
            off = (t * 13 + s) * 256
            nib.extend([0xFF] * 24)
            nib.extend([0xD5, 0xAA, 0xB5])
            nib.extend(encode_44(volume))
            nib.extend(encode_44(t))
            nib.extend(encode_44(s))
            nib.extend(encode_44(volume ^ t ^ s))
            nib.extend([0xDE, 0xAA, 0xEB])
            nib.extend([0xFF] * 8)
            nib.extend([0xD5, 0xAA, 0xAD])
            nib.extend(encode_53_d13_sector(d13_bytes[off:off + 256]))
            nib.extend([0xDE, 0xAA, 0xEB])
        tracks.append(nib)
    return tracks


# ============================================================================
# 4b. UNIVERSAL DUAL-BOOT (13-SECTOR + 16-SECTOR) WOZ 2.0 BUILDER
# ============================================================================
def encode_53_sector(data256):
    """Exact Apple II 13-sector 5-and-3 GCR encoder matching BOTH 341-0009 ($C6A0-$C6FE) and DOS 3.2 POSTNB13."""
    assert len(data256) == 256
    pri = [b >> 3 for b in data256]
    aux = [0] * 154
    aux[153] = data256[255] & 7  # Exact DOS 3.2 POSTNB13 ($0E7D..$0E88: LSR x3 on aux[153]<<3) expects bits 2..0!
    for x in range(51):
        b0 = data256[x]
        b1 = data256[x + 51]
        b2 = data256[x + 102]
        b3 = data256[x + 153]
        b4 = data256[x + 204]
        aux[x]       = ((b0 & 7) << 2) | (((b3 >> 2) & 1) << 1) | ((b4 >> 2) & 1)
        aux[x + 51]  = ((b1 & 7) << 2) | (((b3 >> 1) & 1) << 1) | ((b4 >> 1) & 1)
        aux[x + 102] = ((b2 & 7) << 2) | ((b3 & 1) << 1)        | (b4 & 1)
    out = []
    prev = 0
    for idx in range(153, -1, -1):
        v = aux[idx]
        out.append(GCR53[v ^ prev])
        prev = v
    for v in pri:
        out.append(GCR53[v ^ prev])
        prev = v
    out.append(GCR53[prev])
    return out


def make_woz_boot_asm(org_addr, header_byte, end_page, pad_cc=0):
    """Universal self-contained 4-and-4 track loader (zero consecutive 0-bits -> works on BOTH 13-sec P6 & 16-sec P6A!).
    Supports:
      - org_addr=$0300, header=$99: 13-sector 341-0009 Boot0 (places $08 at $03CC so Apple BOOT13 boots Track 0 Sector 1 at $0900!)
      - org_addr=$0900, header=None: Apple DOS 3.3 BOOT13 Track 0 Sector 1 entry (runs directly at $0900 with X=slot*16!)
      - org_addr=$0800, header=$01: 16-sector 341-0027 Boot0 (runs at $0801 with X=slot*16!)"""
    hdr_line = f"        DFB ${header_byte:02X}      ; Boot ROM signature byte" if header_byte is not None else ""
    if org_addr == 0x0300:
        # 13-sector 341-0009 clobbers X=$33 during post-nibble ($C6EC) and always passes slot*16 in $2B ($C62B)
        slot_init = """        LDA $2B            ; slot * 16 set by 341-0009 ($C62B)
        TAX"""
        pad_lines = ("        DFB " + ",".join(["$00"] * pad_cc) + "\n") if pad_cc > 0 else ""
        boot13_sig = f"""{pad_lines}BOOT13_SIG:
        DFB $08            ; Exact byte $03CC (b13[204] -> BOOT13 $0CFE): load page=$08, jump=$0900!"""
    else:
        # 16-sector 341-0027 ($0801) AND Apple BOOT13 ($0900) both pass slot*16 in X!
        slot_init = """        STX $2B            ; Save slot * 16 (universal Slots 1..7)
        TXA"""
        boot13_sig = ""
    return f"""
        ORG ${org_addr:04X}
{hdr_line}

BOOT:
{slot_init}
        ORA #$8C           ; Q6L = $C08C + slot*16
        STA Q1+1
        STA Q2+1
        LDA $C080,X        ; Phase 0 OFF (every .ST_LP iter leaves its phase OFF too!)

        LDA #$00
        STA $26            ; Dest ptr lo = $00
        STA $40            ; Current Disk II phase*2 (Track 0 = phase 0)
        STA $41            ; Current track = 0
        LDA #$B0           ; Progress char '0'..'3' at top-left ($0400; wiped by NEW_GAME!)
        STA $0400
        LDA #$40
        STA $27            ; Dest ptr hi = $40 ($4000)
        JMP STEP_TRK       ; Step Track 0 -> Track 1 and begin loading!

READ_SEC:
        LDX $2B
        LDA #$B5           ; Address prologue D5 AA B5 (zero consecutive 0-bits!)
        JSR WAIT_HDR
        JSR GET_44         ; Track (23 cyc from B5!)
        CMP $41
        BNE READ_SEC
        JSR GET_44         ; Sector (0..9; 26 cyc!)
        CMP $3D
        BNE READ_SEC
        JSR GET_44         ; Header checksum (Track ^ Sector; 26 cyc!)
        EOR $41
        CMP $3D
        BNE READ_SEC

        LDA #$AD           ; Data prologue D5 AA AD
        JSR WAIT_HDR

        ; Read 256 bytes in universal 4-and-4 GCR (<= 26 cycles/nibble everywhere!)
        LDY #$00
        STY $3F            ; Running XOR checksum = 0
R44:
Q1:     LDA $C0EC
        BPL Q1
        SEC
        ROL A
        STA $3C
Q2:     LDA $C0EC
        BPL Q2
        AND $3C
        STA ($26),Y
        EOR $3F
        STA $3F
        INY
        BNE R44

        ; Verify 4-and-4 data checksum byte (inlined -> 25 cyc from last Q2 nibble!)
.CK1:   LDA $C08C,X
        BPL .CK1
        SEC
        ROL A
        STA $3C
.CK2:   LDA $C08C,X
        BPL .CK2
        AND $3C
        CMP $3F
        BNE READ_SEC

        ; Advance dest page; launch when $27 == ${end_page:02X}
        INC $27
        LDA $27
        CMP #${end_page:02X}
        BEQ LAUNCH
        INC $3D
        LDA $3D
        CMP #10            ; 10 4-and-4 sectors per track (0..9)
        BNE READ_SEC

; Step Disk II head +1 full track (+2 half-tracks across any track 0->1->2->3..!)
STEP_TRK:
        LDY #$02
.ST_LP: LDA $40
        CLC
        ADC #$02
        AND #$06
        STA $40
        ORA $2B
        TAX
        LDA $C081,X        ; Next phase ON
        LDA #$50
        JSR $FCA8          ; ~16.7ms step/settle delay
        LDA $C080,X        ; Next phase OFF
        DEY
        BNE .ST_LP

        INC $0400          ; Boot progress indicator ('1', '2', '3')
        INC $41            ; Track++
        STY $3D            ; Sector = 0 (Y == 0)
        JMP READ_SEC

WAIT_HDR:
        STA $3E
WH_D5:  LDA $C08C,X
        BPL WH_D5
WH_CHK: CMP #$D5
        BNE WH_D5
.WAA:   LDA $C08C,X
        BPL .WAA
        CMP #$AA
        BNE WH_CHK
.W3:    LDA $C08C,X        ; Inlined -> 23 cyc from matching $3E to first GET_44 nibble!
        BPL .W3
        CMP $3E
        BNE WH_CHK
        RTS

{boot13_sig}

GET_44:
.G4_1:  LDA $C08C,X
        BPL .G4_1
        SEC
        ROL A
        STA $3C
.G4_2:  LDA $C08C,X
        BPL .G4_2
        AND $3C
        RTS

LAUNCH:
        LDX $2B
        LDA $C088,X        ; Motor OFF
        JMP $4000
"""


class BitStreamBuilder:
    """MSB-first WOZ 2.0 bitstream writer supporting 9-bit (111111110) self-sync bytes."""
    def __init__(self):
        self.bits = []

    def write_sync(self, count):
        # 9-bit sync (111111110): zero consecutive 0-bits -> works on BOTH 13-sec P6 & 16-sec P6A!
        for _ in range(count):
            self.bits.extend((1, 1, 1, 1, 1, 1, 1, 1, 0))

    def write_bytes(self, byte_seq):
        for b in byte_seq:
            for sh in range(7, -1, -1):
                self.bits.append((b >> sh) & 1)

    def pad_to_bits(self, target_bits):
        while len(self.bits) < target_bits:
            self.write_sync(1)

    def to_bitstring(self):
        return "".join("1" if b else "0" for b in self.bits)

    def to_bytes(self):
        bit_count = len(self.bits)
        out = bytearray((bit_count + 7) // 8)
        for i, bit in enumerate(self.bits):
            if bit:
                out[i >> 3] |= (1 << (7 - (i & 7)))
        return bit_count, bytes(out)


def build_woz2_bytes(g_org, g_blob, volume=254):
    """Build a standard WOZ 2.0 image (boot_sector_format=3) that boots on 13-sector 341-0009,
    Apple DOS 3.3 BOOT13, AND 16-sector 341-0027 drives!"""
    num_sectors = (len(g_blob) + 255) // 256
    end_page = (g_org >> 8) + num_sectors
    padded = g_blob + bytes(num_sectors * 256 - len(g_blob))

    # 1) 13-sector 341-0009 Boot0 ($0300, hdr=$99, <=240B preserving $03F0-$03FF vectors!)
    #    Places $08 at exact $03CC (b13[204] -> BOOT13 $0CFE) and $08 at $03FF (b13[255] -> BOOT13 $0CFF)!
    _, _, tmp_syms, _ = assemble_text(make_woz_boot_asm(0x0300, 0x99, end_page, pad_cc=0))
    pad_cc = 0x03CC - tmp_syms['BOOT13_SIG']
    assert pad_cc >= 0, f"13-sec boot code overflowed $03CC by {-pad_cc}B!"
    b13_org, b13_blob, b13_syms, b13_map = assemble_text(make_woz_boot_asm(0x0300, 0x99, end_page, pad_cc=pad_cc))
    verify_disasm(b13_org, b13_blob, b13_map)
    assert b13_org == 0x0300 and b13_syms['BOOT13_SIG'] == 0x03CC and b13_blob[204] == 0x08
    assert len(b13_blob) <= 240, f"13-sec boot touches $03F0+: {len(b13_blob)}B"
    b13_sec = bytearray(b13_blob + bytes(256 - len(b13_blob)))
    b13_sec[255] = 0x08  # BOOT13 ($0D1A): $0CFF >> 3 == 1 -> load Track 0 Sectors 0..1 to $0800/$0900 -> JMP $0900!
    b13_sec = bytes(b13_sec)

    # 2) Apple DOS 3.3 BOOT13 Track 0 Sector 1 ($0900 direct entry, X=slot*16, encoded with DOS 3.2 PRENIB13!)
    bb13_org, bb13_blob, _, bb13_map = assemble_text(make_woz_boot_asm(0x0900, None, end_page))
    verify_disasm(bb13_org, bb13_blob, bb13_map)
    assert bb13_org == 0x0900 and len(bb13_blob) <= 256, f"BOOT13 Sector 1 exceeds 256B: {len(bb13_blob)}"
    bb13_sec = bb13_blob + bytes(256 - len(bb13_blob))

    # 3) 16-sector 341-0027 Boot0 ($0800, hdr=$01)
    b16_org, b16_blob, _, b16_map = assemble_text(make_woz_boot_asm(0x0800, 0x01, end_page))
    verify_disasm(b16_org, b16_blob, b16_map)
    assert b16_org == 0x0800 and len(b16_blob) <= 256, f"16-sec boot exceeds 256B: {len(b16_blob)}"
    b16_sec = b16_blob + bytes(256 - len(b16_blob))

    # --- Track 0: 3 copies of [13-sec Sec 0 + 13-sec Sec 1 (BOOT13) + 16-sec Sec 0] ---
    # Verify BOTH 13-sector sectors have ZERO consecutive 0-bits (strict 341-0010 P6 compliance!)
    chk13 = BitStreamBuilder()
    for sec_n, enc_bytes in [(0, encode_53_sector(b13_sec)), (1, encode_53_d13_sector(bb13_sec))]:
        chk13.write_sync(32)
        chk13.write_bytes([0xD5, 0xAA, 0xB5] + encode_44(volume) + encode_44(0) + encode_44(sec_n) + encode_44(volume ^ 0 ^ sec_n) + [0xDE, 0xAA, 0xEB])
        chk13.write_sync(12)
        chk13.write_bytes([0xD5, 0xAA, 0xAD] + enc_bytes + [0xDE, 0xAA, 0xEB])
    assert "00" not in chk13.to_bitstring(), "Illegal '00' transition in 13-sector Track 0 Sectors 0..1!"

    t0 = BitStreamBuilder()
    for _ in range(3):
        t0.write_sync(32)
        t0.write_bytes([0xD5, 0xAA, 0xB5] + encode_44(volume) + encode_44(0) + encode_44(0) + encode_44(volume ^ 0 ^ 0) + [0xDE, 0xAA, 0xEB])
        t0.write_sync(12)
        t0.write_bytes([0xD5, 0xAA, 0xAD] + encode_53_sector(b13_sec) + [0xDE, 0xAA, 0xEB])

        t0.write_sync(24)
        t0.write_bytes([0xD5, 0xAA, 0xB5] + encode_44(volume) + encode_44(0) + encode_44(1) + encode_44(volume ^ 0 ^ 1) + [0xDE, 0xAA, 0xEB])
        t0.write_sync(12)
        t0.write_bytes([0xD5, 0xAA, 0xAD] + encode_53_d13_sector(bb13_sec) + [0xDE, 0xAA, 0xEB])

        t0.write_sync(32)
        t0.write_bytes([0xD5, 0xAA, 0x96] + encode_44(volume) + encode_44(0) + encode_44(0) + encode_44(volume ^ 0 ^ 0) + [0xDE, 0xAA, 0xEB])
        t0.write_sync(12)
        t0.write_bytes([0xD5, 0xAA, 0xAD] + encode_62_sector(b16_sec) + [0xDE, 0xAA, 0xEB])
    t0.pad_to_bits(50000)
    raw_tracks = [t0.to_bytes()]

    # --- Tracks 1..N: 10 universal 4-and-4 sectors/track (ZERO consecutive 0-bits -> P6 & P6A compatible!) ---
    num_data_tracks = (num_sectors + 9) // 10
    for dt in range(num_data_tracks):
        trk_num = dt + 1
        bs = BitStreamBuilder()
        secs_here = min(10, num_sectors - dt * 10)
        for s in range(secs_here):
            sec_data = padded[(dt * 10 + s) * 256:(dt * 10 + s + 1) * 256]
            xsum = 0
            for b in sec_data:
                xsum ^= b
            bs.write_sync(24)
            bs.write_bytes([0xD5, 0xAA, 0xB5] + encode_44(trk_num) + encode_44(s) + encode_44(trk_num ^ s) + [0xDE, 0xAA, 0xEB])
            bs.write_sync(10)
            data_nibs = []
            for b in sec_data:
                data_nibs.extend(encode_44(b))
            data_nibs.extend(encode_44(xsum))
            bs.write_bytes([0xD5, 0xAA, 0xAD] + data_nibs + [0xDE, 0xAA, 0xEB])
        bs.pad_to_bits(50000)
        bstr = bs.to_bitstring()
        assert "00" not in (bstr + bstr[0]), f"Illegal '00' transition on universal Track {trk_num}!"
        raw_tracks.append(bs.to_bytes())

    # --- Assemble WOZ 2.0 Chunks: INFO (60B), TMAP (160B), TRKS (1280B table + 512B-aligned tracks) ---
    trk_blocks = [((len(td) + 511) // 512) for _, td in raw_tracks]
    largest_track = max(trk_blocks)

    creator = b"OutRun 60Hz Hybrid Builder      "
    assert len(creator) == 32
    info_data = bytearray(60)
    info_data[0] = 2              # INFO version 2
    info_data[1] = 1              # 5.25-inch floppy
    info_data[2] = 1              # Write protected
    info_data[3] = 0              # Not cross-track synchronized
    info_data[4] = 1              # Cleaned (no weak bits)
    info_data[5:37] = creator
    info_data[37] = 1             # Disk sides = 1
    info_data[38] = 3             # Boot sector format = 3 (BOTH 13-sector AND 16-sector!)
    info_data[39] = 32            # Optimal bit timing = 32 (4.0 us/bit)
    struct.pack_into("<H", info_data, 40, 0x01FF)        # Compatible with all Apple II models
    struct.pack_into("<H", info_data, 42, 48)            # Required RAM = 48 KiB
    struct.pack_into("<H", info_data, 44, largest_track) # Largest track in 512-byte blocks

    tmap_data = bytearray([0xFF] * 160)
    for t in range(len(raw_tracks)):
        for qt in (4 * t - 1, 4 * t, 4 * t + 1):
            if 0 <= qt < 160:
                tmap_data[qt] = t

    trks_header = bytearray(160 * 8)
    trks_payload = bytearray()
    cur_block = 3  # Header (12) + INFO (68) + TMAP (168) + TRKS hdr (8) + 160*8 (1280) = 1536 = 3 * 512
    for t, ((bit_count, td), nblk) in enumerate(zip(raw_tracks, trk_blocks)):
        struct.pack_into("<HHI", trks_header, t * 8, cur_block, nblk, bit_count)
        trks_payload.extend(td)
        trks_payload.extend(bytes(nblk * 512 - len(td)))
        cur_block += nblk

    body = (
        b"INFO" + struct.pack("<I", len(info_data)) + bytes(info_data) +
        b"TMAP" + struct.pack("<I", len(tmap_data)) + bytes(tmap_data) +
        b"TRKS" + struct.pack("<I", len(trks_header) + len(trks_payload)) + bytes(trks_header) + bytes(trks_payload)
    )
    crc = zlib.crc32(body) & 0xFFFFFFFF
    woz_bytes = b"WOZ2\xFF\x0A\x0D\x0A" + struct.pack("<I", crc) + body
    return woz_bytes, len(b13_blob), len(b16_blob), len(raw_tracks)


def parse_woz2_bytes(woz_bytes):
    """Strict WOZ 2.0 validator & parser (verifies magic, CRC32, INFO, TMAP, TRKS block alignment)."""
    assert woz_bytes[:8] == b"WOZ2\xFF\x0A\x0D\x0A", "Bad WOZ2 header"
    hdr_crc = struct.unpack_from("<I", woz_bytes, 8)[0]
    calc_crc = zlib.crc32(woz_bytes[12:]) & 0xFFFFFFFF
    assert hdr_crc == calc_crc, f"WOZ2 CRC32 mismatch: {hdr_crc:08X} != {calc_crc:08X}"

    pos = 12
    info = tmap = tracks = None
    while pos < len(woz_bytes):
        cid = woz_bytes[pos:pos + 4]
        clen = struct.unpack_from("<I", woz_bytes, pos + 4)[0]
        cdata = woz_bytes[pos + 8:pos + 8 + clen]
        pos += 8 + clen
        if cid == b"INFO":
            assert clen == 60 and cdata[0] == 2 and cdata[1] == 1 and cdata[38] == 3 and cdata[39] == 32
            info = cdata
        elif cid == b"TMAP":
            assert clen == 160
            tmap = cdata
        elif cid == b"TRKS":
            tracks = []
            for t in range(160):
                sblk, nblk, bcnt = struct.unpack_from("<HHI", cdata, t * 8)
                if sblk == 0 and nblk == 0:
                    tracks.append((0, b""))
                else:
                    off = sblk * 512
                    tracks.append((bcnt, woz_bytes[off:off + nblk * 512]))
    assert info is not None and tmap is not None and tracks is not None
    return {'info': info, 'tmap': tmap, 'tracks': tracks}


def make_p5a_16sec_boot_rom():
    """Faithful 16-sector Disk II P5A Boot ROM ($C650, <=21 cyc/nibble) for testing WOZ2 16-sector boot."""
    return """
        ORG $C650
        LDA $2B
        ORA #$8C
        STA .Q1+1
        STA .Q2+1
        STA .Q3+1
        ; Build 6-and-2 decode table at $0356..$03D5 (exact 341-0027 algorithm)
        LDX #$03
        LDY #$00
.T1:    STX $3C
        TXA
        ASL A
        BIT $3C
        BEQ .TN
        ORA $3C
        EOR #$FF
        AND #$7E
.T0:    BCS .TN
        LSR A
        BNE .T0
        TYA
        STA $0356,X
        INY
.TN:    INX
        BPL .T1
        ; Read Track 0 Sector 0 (D5 AA 96) into $0800..$08FF and JMP $0801
        LDA #$00
        STA $26
        LDA #$08
        STA $27
        LDX $2B
.FIND:  JSR .NIB
.CHK:   CMP #$D5
        BNE .FIND
        JSR .NIB
        CMP #$AA
        BNE .CHK
        JSR .NIB
        CMP #$96
        BNE .CHK
        JSR .G44           ; Vol
        JSR .G44           ; Trk
        BNE .FIND
        JSR .G44           ; Sec
        BNE .FIND
.DATA:  JSR .NIB
.DCHK:  CMP #$D5
        BNE .DATA
        JSR .NIB
        CMP #$AA
        BNE .DCHK
        JSR .NIB
        CMP #$AD
        BNE .DCHK
        LDY #$55
        LDA #$00
.RA:
.Q1:    LDX $C0EC
        BPL .Q1
        EOR $02D6,X
        STA $0300,Y
        DEY
        BPL .RA
        INY
.RP:
.Q2:    LDX $C0EC
        BPL .Q2
        EOR $02D6,X
        STA ($26),Y
        INY
        BNE .RP
.Q3:    LDX $C0EC
        BPL .Q3
        EOR $02D6,X
        BEQ .PD1
        LDX $2B
        JMP .FIND
.PD1:   LDX #$56
.PD2:   DEX
        BMI .PD1
        LDA ($26),Y
        LSR $0300,X
        ROL A
        LSR $0300,X
        ROL A
        STA ($26),Y
        INY
        BNE .PD2
        LDA $0800
        CMP #$01
        BEQ .GO
        LDX $2B
        JMP .FIND
.GO:    LDX $2B
        JMP $0801
.G44:   JSR .NIB
        SEC
        ROL A
        STA $3C
        JSR .NIB
        AND $3C
        RTS
.NIB:   LDA $C08C,X
        BPL .NIB
        RTS
"""


def format_monitor_hex(org, blob):
    lines = ["CALL -151"]
    for i in range(0, len(blob), 16):
        chunk = blob[i:i + 16]
        lines.append(f"{org + i:04X}:" + " ".join(f"{b:02X}" for b in chunk))
    lines.append(f"{org:04X}G")
    return "\n".join(lines) + "\n"


# ============================================================================
# 5. FULL VERIFICATION RUNNER
# ============================================================================
def run_all_tests(write_outputs=True):
    # --- 1. Assemble, Disassemble & Apple ][+ ASCII check ---
    org, blob, syms, code_map = assemble_file(SRC_PATH)
    verify_disasm(org, blob, code_map)
    for name in ['TT_T0', 'TT_T1', 'TT_T2', 'TT_T3', 'TT_T4', 'TT_T5',
                 'GO_T0', 'GO_T1', 'GO_T2', 'GO_T3', 'GO_T4', 'GO_T5', 'GO_T6',
                 'CHK_BAN_STR', 'VBL_MSG0', 'VBL_MSG1', 'VBL_MSG2',
                 'HUD_L0', 'HUD_L1', 'HUD_L2', 'HUD_L3', 'HUD_TIMEUP']:
        addr = syms[name]
        length = 23 if name == 'CHK_BAN_STR' else (24 if name.startswith(('GO_', 'TT_')) else 40)
        for i in range(length):
            ch = blob[addr - org + i]
            assert 0xA0 <= ch <= 0xDF, f"Non-Apple ][+ char ${ch:02X} in {name}[{i}]"
    # Verify ZERO page-boundary branch crossings inside cycle-exact KEEPALIVE_COLORBURST!
    kc_addr = syms['KEEPALIVE_COLORBURST']
    kc_cur = kc_addr
    while True:
        lineno, mn, mode, val = code_map[kc_cur]
        _, sz, _ = OPCODES[(mn, mode)]
        if mode == 'rel':
            assert ((kc_cur + sz) >> 8) == (val >> 8), f"Page crossing in KEEPALIVE_COLORBURST L{lineno} (${kc_cur:04X} -> ${val:04X})!"
        kc_cur += sz
        if mn == 'RTS':
            break
    print(f"[PASS] 1. Assembly & Disasm: {len(code_map)} instructions, {len(blob)} bytes (${org:04X}-${org + len(blob) - 1:04X}), 100% Apple ][+ ASCII, KEEPALIVE_COLORBURST page-aligned")

    # --- 1b. First-Boot VBL Diagnostic & Startup Title Screen Verification ---
    emu_tt = AppleIIEmulator(org, blob, syms, is_iie=True)
    # 1st WAIT_VBL is the first-boot VBL diagnostic on solid Text Page 1!
    step_vbl_frame(emu_tt, syms)
    assert emu_tt.switches.get('TXT') == 1 and emu_tt.switches.get('PAGE') == 1
    vb_r10 = bytes(b & 0x7F for b in emu_tt.mem[ROW_ADDR[10]:ROW_ADDR[10] + 40]).decode()
    vb_r11 = bytes(b & 0x7F for b in emu_tt.mem[ROW_ADDR[11]:ROW_ADDR[11] + 40]).decode()
    vb_r12 = bytes(b & 0x7F for b in emu_tt.mem[ROW_ADDR[12]:ROW_ADDR[12] + 40]).decode()
    assert "CHECKING VBLANK SYNC" in vb_r10 and "VBLANK IS NOT WORKING" in vb_r11 and "EMULATOR" in vb_r12
    # 2nd WAIT_VBL reaches TITLE_SCREEN with VBL message completely wiped!
    step_vbl_frame(emu_tt, syms)
    p1_tt = bytes(b & 0x7F for b in emu_tt.mem[0x0400:0x0800])
    assert b"VBLANK" not in p1_tt and b"EMULATOR" not in p1_tt
    tt_r9 = bytes(b & 0x7F for b in emu_tt.mem[ROW_ADDR[9] + 8:ROW_ADDR[9] + 32]).decode()
    tt_r11 = bytes(b & 0x7F for b in emu_tt.mem[ROW_ADDR[11] + 8:ROW_ADDR[11] + 32]).decode()
    assert "OUTRUN  60HZ" in tt_r9 and "PRESS SPACE TO BEGIN" in tt_r11, f"Bad title: {tt_r9!r} / {tt_r11!r}"
    assert all(b == 0x66 for b in emu_tt.mem[ROW_ADDR[9] + 0x0400 + 9:ROW_ADDR[9] + 0x0400 + 31])
    assert all(b == 0x55 for b in emu_tt.mem[ROW_ADDR[11] + 0x0400 + 9:ROW_ADDR[11] + 0x0400 + 31])
    # Verify pure unbroken 60Hz alternation for first 180 VBLs (3.0s), then solid non-flickering Text P1!
    prev_lo = None
    for v in range(180):
        step_vbl_frame(emu_tt, syms)
        is_lo = (emu_tt.switches.get('TXT') == 0 and emu_tt.switches.get('PAGE') == 2)
        if prev_lo is not None:
            assert is_lo != prev_lo, f"Title screen skipped a 60Hz flip at v={v}!"
        prev_lo = is_lo
        if v < 20:
            assert emu_tt.mem[syms['TIME_BCD']] == 0x28 and emu_tt.mem[syms['SPEED']] == 0
    # After 180 VBLs (3.0s), screensaver must lock onto solid non-flickering Text Page 1!
    for _ in range(30):
        step_vbl_frame(emu_tt, syms)
        assert emu_tt.switches.get('TXT') == 1 and emu_tt.switches.get('PAGE') == 1, "Title screensaver did not lock to solid Text!"
    emu_tt.kbd_queue.append(ord('m'))  # Test lowercase 'm' on title screen!
    step_vbl_frame(emu_tt, syms)
    assert emu_tt.mem[syms['MUTE_FLG']] == 1
    assert bytes(b & 0x7F for b in emu_tt.mem[0x0750 + 28:0x0750 + 31]) == b"OFF"
    emu_tt.kbd_queue.append(ord('M'))
    step_vbl_frame(emu_tt, syms)
    assert emu_tt.mem[syms['MUTE_FLG']] == 0
    emu_tt.kbd_queue.append(ord('p'))  # Test lowercase 'p' on title screen!
    step_vbl_frame(emu_tt, syms)
    assert emu_tt.mem[syms['JOY_MODE']] == 1
    emu_tt.kbd_queue.append(ord('P'))
    step_vbl_frame(emu_tt, syms)
    assert emu_tt.mem[syms['JOY_MODE']] == 0
    # Simulate emulator Alt+Tab glitch (Left-Alt = Open-Apple = PB0 brief pulse + Tab): MUST NOT start race!
    emu_tt.pb0 = True
    for _ in range(12):
        step_vbl_frame(emu_tt, syms)
    emu_tt.kbd_queue.append(0x09)  # Tab
    step_vbl_frame(emu_tt, syms)
    emu_tt.pb0 = False
    step_vbl_frame(emu_tt, syms)
    p1_still = bytes(b & 0x7F for b in emu_tt.mem[0x0400:0x0800])
    assert b"PRESS SPACE" in p1_still and emu_tt.mem[syms['JOY_MODE']] == 0, "Alt+Tab PB0 pulse accidentally started game!"
    # Press Space -> verify title banner completely erased & race starts cleanly!
    emu_tt.kbd_queue.append(0x20)
    step_vbl_frame(emu_tt, syms)
    p1_after = bytes(b & 0x7F for b in emu_tt.mem[0x0400:0x0800])
    assert b"PRESS SPACE" not in p1_after and b"BUTTON" not in p1_after
    # Also test lowercase 'q' directly from title screen exits cleanly to BASIC ($E000)!
    emu_tq = AppleIIEmulator(org, blob, syms, is_iie=True)
    step_vbl_frame(emu_tq, syms)  # Boot VBL diagnostic
    step_vbl_frame(emu_tq, syms)  # Title screen
    emu_tq.kbd_queue.append(ord('q'))
    _, _, exited = step_vbl_frame(emu_tq, syms)
    assert exited and emu_tq.PC == 0xE000 and emu_tq.SP == 0xFF and emu_tq.mem[0x07F8] == 0xFF
    print("[PASS] 1b. Boot VBL Diagnostic + Title Banner: 60Hz -> 3.0s screensaver, Alt+Tab safe, m/p/q -> $E000 BASIC")

    # --- 2. 1,600-frame Keyboard Oracle & 8-Phase Cycle Profile ---
    emu = AppleIIEmulator(org, blob, syms, is_iie=True)
    start_past_title(emu, syms)
    ph_cycs = {p: [] for p in range(8)}
    ph_max = {p: 0 for p in range(8)}
    lo_mm = tx_mm = 0
    sv_min = 99
    sv_max = -99
    for f in range(1600):
        if f % 400 == 0: emu.mem[syms['TIME_BCD']] = 0x40
        if 80 <= f <= 160 and f % 8 == 0: emu.kbd_queue.append(ord('d'))  # Lowercase 'd' steer right!
        if 240 <= f <= 400 and f % 8 == 0: emu.kbd_queue.append(ord('a'))  # Lowercase 'a' steer left!
        if 480 <= f <= 600 and f % 8 == 0: emu.kbd_queue.append(ord('D'))
        if f == 640: emu.kbd_queue.append(ord('S'))
        if f == 680: emu.kbd_queue.append(ord('W'))
        if 800 <= f <= 920 and f % 8 == 0: emu.kbd_queue.append(ord('A'))
        if 1000 <= f <= 1160 and f % 8 == 0: emu.kbd_queue.append(ord('D'))
        ph = emu.mem[syms['PHASE']] & 7
        c, _, _ = step_vbl_frame(emu, syms)
        sv = s8(emu.mem[syms['STEER_VIS']])
        if sv < sv_min: sv_min = sv
        if sv > sv_max: sv_max = sv
        ph_cycs[ph].append(c)
        if c > ph_max[ph]: ph_max[ph] = c
        # Verify pure unbroken 60Hz double-buffering: Even phases show Text P1, Odd show Lo-Res P2
        if ph % 2 == 0:
            assert emu.switches.get('TXT') == 1 and emu.switches.get('PAGE') == 1
        else:
            assert emu.switches.get('TXT') == 0 and emu.switches.get('PAGE') == 2
        if ph == 6:
            ref = oracle_lores(emu)
            for i in range(14):
                a2 = ROW_ADDR[i + 6] + 0x0400
                if list(emu.mem[a2:a2 + 40]) != ref[i]: lo_mm += 1
        elif ph == 7:
            ref = oracle_text(emu)
            for i in range(14):
                a1 = ROW_ADDR[i + 6]
                if list(emu.mem[a1:a1 + 40]) != ref[i]: tx_mm += 1
        for r in range(20, 24):
            a1 = ROW_ADDR[r]
            assert emu.mem[a1:a1 + 40] == emu.mem[a1 + 0x0400:a1 + 0x0428], f"HUD mismatch row {r}"
    assert lo_mm == 0 and tx_mm == 0, f"Keyboard Oracle mismatch: lo={lo_mm}, tx={tx_mm}"
    assert sv_min <= -5 and sv_max >= 5, f"Ferrari glide range too narrow: {sv_min}..{sv_max}"
    print(f"[PASS] 2. Keyboard Oracle (1,600 frames: 0 mismatches, Ferrari glide={sv_min:+d}..{sv_max:+d} cols) & 8-Phase Cycles (ceiling = {VBL_CEILING}):")
    for p in range(8):
        assert ph_max[p] < VBL_CEILING, f"Phase {p} exceeded {VBL_CEILING}: {ph_max[p]}"
        print(f"          Phase {p}: avg={sum(ph_cycs[p]) // len(ph_cycs[p]):4d}, max={ph_max[p]:4d} [OK]")

    # --- 3. Joystick/Paddle Calibration, Open-Circuit PDL0, Auto-Switch & 'M' Mute ---
    emu = AppleIIEmulator(org, blob, syms, is_iie=True)
    start_past_title(emu, syms, use_pb0=True)
    emu.pb0 = True
    j_max = {p: 0 for p in range(8)}
    lo_mm = tx_mm = 0
    for f in range(1200):
        if f % 400 == 0: emu.mem[syms['TIME_BCD']] = 0x40
        if f < 200: emu.pdl0_val = None  # Open-circuit worst case (128 iters)
        elif f < 400: emu.pdl0_val = 255
        elif f < 600: emu.pdl0_val = 0
        elif f < 800: emu.pdl0_val = 127
        elif f < 1000:
            emu.pdl0_val = 190
            emu.pb1 = (f % 40 < 8)
        else:
            emu.pdl0_val = 65
            emu.pb1 = False
        ph = emu.mem[syms['PHASE']] & 7
        c, _, _ = step_vbl_frame(emu, syms)
        if c > j_max[ph]: j_max[ph] = c
        if f == 20:
            assert emu.mem[syms['JOY_MODE']] == 1
            assert bytes(b & 0x7F for b in emu.mem[0x0750 + 21:0x0750 + 24]) == b"JOY"
        if f == 120: assert emu.mem[syms['PDL_VAL']] == 128
        if f == 320: assert 124 <= emu.mem[syms['PDL_VAL']] <= 128
        if f == 520: assert emu.mem[syms['PDL_VAL']] <= 2
        if f == 720: assert 60 <= emu.mem[syms['PDL_VAL']] <= 67
        if ph == 6:
            ref = oracle_lores(emu)
            for i in range(14):
                a2 = ROW_ADDR[i + 6] + 0x0400
                if list(emu.mem[a2:a2 + 40]) != ref[i]: lo_mm += 1
        elif ph == 7:
            ref = oracle_text(emu)
            for i in range(14):
                a1 = ROW_ADDR[i + 6]
                if list(emu.mem[a1:a1 + 40]) != ref[i]: tx_mm += 1
    assert lo_mm == 0 and tx_mm == 0
    for p in range(8):
        assert j_max[p] < VBL_CEILING, f"Joystick Phase {p} exceeded {VBL_CEILING}: {j_max[p]}"

    # Auto-return to KEY, 'P' toggle, and 'M' Mute (0 speaker clicks)
    emu.pb0 = emu.pb1 = False
    emu.kbd_queue.append(ord('D'))
    for _ in range(16): step_vbl_frame(emu, syms)
    assert emu.mem[syms['JOY_MODE']] == 0
    assert bytes(b & 0x7F for b in emu.mem[0x0750 + 21:0x0750 + 24]) == b"KEY"
    emu.kbd_queue.append(ord('P'))
    for _ in range(16): step_vbl_frame(emu, syms)
    assert emu.mem[syms['JOY_MODE']] == 1
    emu.kbd_queue.append(ord('P'))
    for _ in range(16): step_vbl_frame(emu, syms)
    assert emu.mem[syms['JOY_MODE']] == 0

    emu.kbd_queue.append(ord('W'))
    for _ in range(16): step_vbl_frame(emu, syms)
    c0 = emu.spkr_clicks
    for _ in range(32): step_vbl_frame(emu, syms)
    assert emu.spkr_clicks > c0, "No speaker activity when unmuted"
    emu.kbd_queue.append(ord('M'))
    for _ in range(16): step_vbl_frame(emu, syms)
    assert emu.mem[syms['MUTE_FLG']] == 1
    assert bytes(b & 0x7F for b in emu.mem[0x0750 + 28:0x0750 + 31]) == b"OFF"
    assert bytes(b & 0x7F for b in emu.mem[0x0B50 + 28:0x0B50 + 31]) == b"OFF"
    emu.mem[syms['CRASH_SFX']] = 4
    c_muted = emu.spkr_clicks
    for _ in range(64): step_vbl_frame(emu, syms)
    assert emu.spkr_clicks == c_muted, "Speaker clicked while muted!"
    emu.kbd_queue.append(ord('M'))
    for _ in range(16): step_vbl_frame(emu, syms)
    assert emu.mem[syms['MUTE_FLG']] == 0
    assert bytes(b & 0x7F for b in emu.mem[0x0750 + 28:0x0750 + 31]) == b"SND"
    print(f"[PASS] 3. Joystick/Paddle (open-circuit Phase 5 max={j_max[5]}, overall max={max(j_max.values())}), auto-switch & 'M' Mute (0 clicks muted)")

    # --- 4. Gameplay: Hands-off, Acceleration, Checkpoint Line & Sky Banner ---
    emu = AppleIIEmulator(org, blob, syms, is_iie=True)
    start_past_title(emu, syms)
    crashes = prev_cr = 0
    go_f = None
    for f in range(3000):
        _, hit_go, _ = step_vbl_frame(emu, syms)
        cr = emu.mem[syms['CRASH_TMR']]
        if cr > prev_cr: crashes += 1
        prev_cr = cr
        if hit_go:
            go_f = f
            break
    assert go_f is not None and emu.mem[syms['STAGE_BCD']] == 0x01 and crashes >= 1
    print(f"[PASS] 4a. Hands-off: GAME OVER at {go_f / 60:.1f}s (Stage 01, palm crashes={crashes})")

    emu = AppleIIEmulator(org, blob, syms, is_iie=True)
    start_past_title(emu, syms)
    t180 = None
    for f in range(1000):
        emu.mem[syms['ROAD_CURVE']] = 0
        emu.mem[syms['PLAYER_X']] = 0
        emu.mem[syms['CAR_Z']] = emu.mem[syms['CAR_Z'] + 1] = 0
        step_vbl_frame(emu, syms)
        if emu.mem[syms['SPEED']] >= 180:
            t180 = f / 60.0
            break
    assert t180 is not None and 6.0 <= t180 <= 9.5
    print(f"[PASS] 4b. Acceleration 0 -> 180 MPH = {t180:.2f}s")

    emu = AppleIIEmulator(org, blob, syms, is_iie=True)
    start_past_title(emu, syms, use_pb0=True)
    emu.pb0 = True
    reached_s2 = None
    seen_chk_rows = set()
    saw_ban = cleared_ban = False
    chk_lo_mm = chk_tx_mm = chk_max_cyc = 0
    for f in range(3000):
        px = s8(emu.mem[syms['PLAYER_X']])
        cz0, cz1 = emu.mem[syms['CAR_Z']], emu.mem[syms['CAR_Z'] + 1]
        cl0, cl1 = s8(emu.mem[syms['CAR_LANE']]), s8(emu.mem[syms['CAR_LANE'] + 1])
        target = 0
        for cz, cl in [(cz0, cl0), (cz1, cl1)]:
            if cz >= 8 and abs(px - cl * 8) < 7:
                target = -8 if cl >= 0 else 8
        diff = target - px
        emu.pdl0_val = 240 if diff >= 3 else (185 if diff >= 1 else (15 if diff <= -3 else (75 if diff <= -1 else 127)))
        ph = emu.mem[syms['PHASE']] & 7
        c, _, _ = step_vbl_frame(emu, syms)
        if c > chk_max_cyc: chk_max_cyc = c
        cr = emu.mem[syms['CHK_ROW']]
        if cr != 0xFF: seen_chk_rows.add(cr)
        if ph == 6:
            ref = oracle_lores(emu)
            for i in range(14):
                a2 = ROW_ADDR[i + 6] + 0x0400
                if list(emu.mem[a2:a2 + 40]) != ref[i]: chk_lo_mm += 1
        elif ph == 7:
            ref = oracle_text(emu)
            for i in range(14):
                a1 = ROW_ADDR[i + 6]
                if list(emu.mem[a1:a1 + 40]) != ref[i]: chk_tx_mm += 1
        if emu.mem[syms['STAGE_BCD']] >= 2 and reached_s2 is None:
            reached_s2 = (f / 60.0, emu.mem[syms['TIME_BCD']])
        if reached_s2 is not None and ph == 7:
            ban_tx = bytes(b & 0x7F for b in emu.mem[0x0500 + 8:0x0500 + 31]).decode()
            if ban_tx == "* CHECKPOINT! +16 SEC *":
                assert all(b == 0x55 for b in emu.mem[0x0900 + 7:0x0900 + 32])
                saw_ban = True
            elif saw_ban and ban_tx == " " * 23:
                assert all(b == 0x66 for b in emu.mem[0x0900 + 7:0x0900 + 32])
                cleared_ban = True
                break
    assert reached_s2 is not None and len(seen_chk_rows) == 14
    assert saw_ban and cleared_ban and chk_lo_mm == 0 and chk_tx_mm == 0
    assert chk_max_cyc < VBL_CEILING, f"Checkpoint phase exceeded {VBL_CEILING}: {chk_max_cyc}"
    print(f"[PASS] 4c. Checkpoint Line (14/14 rows, 0 diffs), Sky Banner shown & cleared, max={chk_max_cyc}/{VBL_CEILING}, Stage 02 in {reached_s2[0]:.1f}s")

    # --- 5. Pure Unbroken 60Hz GAME OVER Cadence + Low-Flicker Colors + Explicit Wipe ---
    emu.mem[syms['TIME_BCD']] = 0x00
    emu.pb0 = True  # Still holding Gas when Time Up hits
    hit_go = False
    for _ in range(16):
        _, hit_go, _ = step_vbl_frame(emu, syms)
        if hit_go: break
    assert hit_go
    # Verify ultra-low-contrast Medium Blue ($66) header on Row 9 and Dark Gray ($55) interior on Rows 10..13
    assert all(b == 0x66 for b in emu.mem[ROW_ADDR[9] + 0x0400 + 9:ROW_ADDR[9] + 0x0400 + 31])
    for r in range(10, 14):
        assert all(b == 0x55 for b in emu.mem[ROW_ADDR[r] + 0x0400 + 9:ROW_ADDR[r] + 0x0400 + 31])

    # Verify strict unbroken 60Hz alternation for 180 VBLs (3.0s), then solid non-flickering Text P1!
    prev_lo = None
    for v in range(180):
        _, still_go, _ = step_vbl_frame(emu, syms)
        assert still_go, "Holding PB0 accidentally skipped GAME OVER!"
        is_lo = (emu.switches.get('TXT') == 0 and emu.switches.get('PAGE') == 2)
        if prev_lo is not None:
            assert is_lo != prev_lo, f"GAME OVER skipped a 60Hz flip at v={v}!"
        prev_lo = is_lo
    for _ in range(30):
        _, still_go, _ = step_vbl_frame(emu, syms)
        assert still_go
        assert emu.switches.get('TXT') == 1 and emu.switches.get('PAGE') == 1, "GAME OVER screensaver did not lock to solid Text!"

    # Release PB0, verify brief Alt+Tab PB0 pulse doesn't restart, then hold PB0 0.5s -> restart cleanly!
    emu.pb0 = False
    for _ in range(3):
        _, still_go, _ = step_vbl_frame(emu, syms)
        assert still_go
    emu.pb0 = True
    for _ in range(10):
        _, still_go, _ = step_vbl_frame(emu, syms)
        assert still_go, "Brief Alt+Tab PB0 pulse accidentally restarted GAME OVER!"
    emu.pb0 = False
    step_vbl_frame(emu, syms)
    emu.pb0 = True
    restarted = False
    for _ in range(35):
        _, still_go, _ = step_vbl_frame(emu, syms)
        if not still_go:
            restarted = True
            break
    assert restarted and emu.mem[syms['JOY_MODE']] == 1 and emu.mem[syms['TIME_BCD']] == 0x28
    p1_ascii = bytes(b & 0x7F for b in emu.mem[0x0400:0x0800])
    p2_ascii = bytes(b & 0x7F for b in emu.mem[0x0800:0x0C00])
    assert b"GAME" not in p1_ascii and b"OVER" not in p1_ascii and b"TIME UP" not in p1_ascii
    assert b"GAME" not in p2_ascii and b"OVER" not in p2_ascii and b"TIME UP" not in p2_ascii
    print("[PASS] 5. GAME OVER 60Hz -> 3.0s solid-Text screensaver + Mid-tone plaque + Explicit Page 1/2 Wipe verified")

    # --- 6. Apple ][+ Cycle-Accurate Floating Bus VBL + HBL Colorburst Keepalive (Always ON!) + Max-PDL0 + Clean 'Q' Exit ---
    emu_iip = AppleIIEmulator(org, blob, syms, is_iie=False)
    emu_iip.floating_bus = True
    emu_iip.pb0 = True
    emu_iip.pdl0_val = 255
    frame_starts = []
    max_vbl_end = 0
    iip_ts_h, iip_tc_h = set(), set()
    kc_lp_ts = syms['KEEPALIVE_COLORBURST.KC_LP']
    kc_lp_tc = syms['KEEPALIVE_COLORBURST.KC_TC']
    assert (syms['KEEPALIVE_COLORBURST'] >> 8) == (syms['NEXT_RNG'] >> 8), \
        f"KEEPALIVE_COLORBURST crosses a page boundary (${syms['KEEPALIVE_COLORBURST']:04X}..${syms['NEXT_RNG']:04X})!"
    while len(frame_starts) < 56:
        if emu_iip.PC == syms['MAIN_LOOP.ML_FLIP']:
            if frame_starts and (len(frame_starts) % 2 == 1):
                # Apple ][+: keepalive disabled -> plain TXTSET + Page 1 at end of Even frames
                assert emu_iip.switches.get('TXT') == 1 and emu_iip.switches.get('PAGE') == 1
            frame_starts.append(emu_iip.total_cyc)
        if emu_iip.PC in (syms['WAIT_VBL'], syms['MAIN_LOOP.EVEN_DONE']) and frame_starts:
            fcyc = emu_iip.total_cyc % 17030
            vbl_used = (fcyc - 192 * 65) if fcyc >= 192 * 65 else ((17030 - 192 * 65) + fcyc)
            if vbl_used > max_vbl_end: max_vbl_end = vbl_used
        if emu_iip.PC == kc_lp_ts:
            iip_ts_h.add(emu_iip.total_cyc % 65)
        elif emu_iip.PC == kc_lp_tc:
            iip_tc_h.add(emu_iip.total_cyc % 65)
        emu_iip.step()
    assert emu_iip.mem[syms['IS_IIE']] == 0 and emu_iip.mem[syms['NO_FLICKER']] == 0x00
    assert not iip_ts_h and not iip_tc_h, "Apple ][+ must not run HBL keepalive!"
    deltas = [frame_starts[i + 1] - frame_starts[i] for i in range(len(frame_starts) - 1)]
    assert all(16500 <= d <= 17500 for d in deltas), f"Apple ][+ VBL drift: {min(deltas)}..{max(deltas)}"
    assert max_vbl_end < VBL_CEILING, f"Apple ][+ exceeded VBL: {max_vbl_end}"
    emu_iip.kbd_queue.append(ord('Q'))
    for _ in range(300_000):
        if emu_iip.PC == 0xE000: break
        emu_iip.step()
    assert emu_iip.PC == 0xE000 and emu_iip.SP == 0xFF and emu_iip.mem[0x07F8] == 0xFF
    for a in list(range(0x20, 0x40)) + list(range(0xB1, 0xC9)):
        assert emu_iip.mem[a] == (0xA5 ^ a), f"Protected ZP ${a:02X} clobbered!"
    print(f"[PASS] 6. Apple ][+ Floating Bus VBL (keepalive off) + Max-PDL0: 56 frames locked (delta {min(deltas)}..{max(deltas)}, TXTSET h={sorted(iip_ts_h)}, TXTCLR h={sorted(iip_tc_h)}, max VBL {max_vbl_end}/{VBL_CEILING})")

    # --- 6c. Real Apple //e Cycle-Accurate RDVBL + Floating Bus HBL Colorburst Keepalive ---
    emu_re = AppleIIEmulator(org, blob, syms, model='iie')
    emu_re.floating_bus = True
    emu_re.pb0 = True
    emu_re.pdl0_val = 127
    re_starts = []
    re_ts_h, re_tc_h = set(), set()
    while len(re_starts) < 40:
        if emu_re.PC == syms['MAIN_LOOP.ML_FLIP']:
            if re_starts and (len(re_starts) % 2 == 1):
                assert emu_re.switches.get('TXT') == 0 and emu_re.switches.get('PAGE') == 1
            re_starts.append(emu_re.total_cyc)
        if emu_re.PC == kc_lp_ts:
            re_ts_h.add(emu_re.total_cyc % 65)
        elif emu_re.PC == kc_lp_tc:
            re_tc_h.add(emu_re.total_cyc % 65)
        emu_re.step()
        assert emu_re.total_cyc < 4_000_000, f"Real Apple //e test hung at PC=${emu_re.PC:04X}!"
    assert emu_re.mem[syms['IS_IIE']] == 1 and emu_re.mem[syms['NO_FLICKER']] == 0x80
    assert re_ts_h and all(18 <= h <= 21 for h in re_ts_h), f"Apple //e TXTSET hcyc out of HBL margin: {sorted(re_ts_h)}"
    assert re_tc_h and all(0 <= h <= 4 for h in re_tc_h), f"Apple //e TXTCLR hcyc out of HBL margin: {sorted(re_tc_h)}"
    re_deltas = [re_starts[i + 1] - re_starts[i] for i in range(len(re_starts) - 1)]
    assert all(16900 <= d <= 17160 for d in re_deltas), f"Real Apple //e VBL drift: {min(re_deltas)}..{max(re_deltas)}"
    emu_re.kbd_queue.append(ord('Q'))
    for _ in range(300_000):
        if emu_re.PC == 0xE000: break
        emu_re.step()
    assert emu_re.PC == 0xE000 and emu_re.SP == 0xFF and emu_re.mem[0x07F8] == 0xFF
    print(f"[PASS] 6c. Real Apple //e RDVBL + HBL Colorburst Keepalive: 40 frames locked (delta {min(re_deltas)}..{max(re_deltas)}, TXTSET h={sorted(re_ts_h)}, TXTCLR h={sorted(re_tc_h)})")

    # --- 6a. Real Apple ][+ Edge Cases: $FBB3=$06 (LC RAM / Clone ROM) + Poisoned Screen Holes + Arrow Keys + 'F' Solid Mode ---
    emu_trap = AppleIIEmulator(org, blob, syms, is_iie=False)
    emu_trap.floating_bus = True
    emu_trap.mem[0xFBB3] = 0x06  # Simulate Apple ][+ with LC RAM / enhanced / clone ROM where $FBB3==$06!
    emu_trap.mem[0xFBC0] = 0xEA
    # Poison ALL 12 non-sentinel screen holes with $5A/$7F garbage (uninitialized DRAM / bootloader leftovers)
    # and record original Page 1 hole bytes to verify clean restore on 'Q' exit!
    orig_p1_holes = {}
    for base in (0x04F8, 0x0578, 0x05F8, 0x0678, 0x06F8, 0x0778):
        for i in range(8):
            val = 0x5A if (i & 1) == 0 else 0x7F
            emu_trap.mem[base + i] = val
            orig_p1_holes[base + i] = val
            emu_trap.mem[base + 0x0400 + i] = val
    # Step to TITLE_SCREEN, verify IS_IIE==0 via hardware $C019 floating-bus probe, and start with Space!
    reached_tt = False
    for _ in range(800_000):
        if emu_trap.PC == syms['TITLE_SCREEN.TT_WAIT']:
            reached_tt = True
            break
        emu_trap.step()
    assert reached_tt and emu_trap.mem[syms['IS_IIE']] == 0, "Hardware $C019 probe failed to force IS_IIE=0 on Apple ][+!"
    emu_trap.kbd_queue.append(0x20)  # Space must start the race (proving $C019 isn't wiping KBDSTRB!)
    entered_main = False
    for _ in range(800_000):
        if emu_trap.PC == syms['MAIN_LOOP']:
            entered_main = True
            break
        emu_trap.step()
    assert entered_main, "Space key failed on Apple ][+ with $FBB3==$06!"
    # Run 48 frames verifying locked 60Hz VBL despite poisoned holes, single-tap Left/Right follow-through, and 'F' solid Lo-Res toggle!
    t_starts = []
    solid_checks = 0
    px_before_r = px_after_r = px_before_l = px_after_l = None
    while len(t_starts) < 48:
        if emu_trap.PC == syms['MAIN_LOOP'] + 3:
            t_starts.append(emu_trap.total_cyc)
            n = len(t_starts)
            if n == 9:
                px_before_r = s8(emu_trap.mem[syms['PLAYER_X']])
                emu_trap.kbd_queue.append(0x15)   # Single tap Right Arrow (->) -> should glide +4 over 2 ticks!
            elif n == 25:
                px_after_r = s8(emu_trap.mem[syms['PLAYER_X']])
                px_before_l = px_after_r
                emu_trap.kbd_queue.append(0x08)   # Single tap Left Arrow (<-) -> should glide -4 over 2 ticks!
            elif n == 41:
                px_after_l = s8(emu_trap.mem[syms['PLAYER_X']])
            if n == 20: emu_trap.kbd_queue.append(ord('F'))  # Toggle Solid Lo-Res (0% flicker!)
            elif n == 32: emu_trap.kbd_queue.append(ord('F'))  # Toggle back to 60Hz Hybrid
        if emu_trap.PC == syms['MAIN_LOOP'] and 22 <= len(t_starts) <= 30:
            assert emu_trap.switches.get('TXT') == 0 and emu_trap.switches.get('PAGE') == 2, "'F' solid Lo-Res mode still flickered!"
            solid_checks += 1
        emu_trap.step()
        assert emu_trap.total_cyc < 5_000_000, "Apple ][+ trap test hung!"
    assert px_after_r == px_before_r + 4, f"Right single-tap follow-through failed: {px_before_r} -> {px_after_r}"
    assert px_after_l == px_before_l - 4, f"Left single-tap follow-through failed: {px_before_l} -> {px_after_l}"
    tdeltas = [t_starts[i + 1] - t_starts[i] for i in range(len(t_starts) - 1)]
    assert all(16500 <= d <= 17500 for d in tdeltas), f"Poisoned-hole Apple ][+ VBL drift: {min(tdeltas)}..{max(tdeltas)}"
    assert solid_checks >= 6 and (emu_trap.mem[syms['NO_FLICKER']] & 1) == 0
    # Verify 'Q' exits cleanly & restores all original Page 1 screen holes!
    emu_trap.kbd_queue.append(ord('Q'))
    for _ in range(400_000):
        if emu_trap.PC == 0xE000: break
        emu_trap.step()
    assert emu_trap.PC == 0xE000 and emu_trap.SP == 0xFF and emu_trap.mem[0x07F8] == 0xFF
    for addr_h, exp_v in orig_p1_holes.items():
        assert emu_trap.mem[addr_h] == exp_v, f"Page 1 hole ${addr_h:04X} not restored on Q exit!"
    print(f"[PASS] 6a. Apple ][+ Hardening ($FBB3=$06 probe -> IS_IIE=0, poisoned holes cleared/restored, Space/Arrows/'F' solid mode, delta {min(tdeltas)}..{max(tdeltas)})")

    # --- 6b. Apple //c (Latched $C05B/$C019/$C070 + SEI/CLI) & Apple IIgs ROM 03 & ROM 01 (Shadowing + Bank $E0 Sync!) ---
    for mdl, exp_mode in [('iic', 2), ('iigs', 3), ('iigs_r01', 3)]:
        emu_m = AppleIIEmulator(org, blob, syms, model=mdl)
        emu_m.pb0 = True
        emu_m.pdl0_val = 200
        f_starts = []
        m_max_vbl = 0
        e0_checks = 0
        while len(f_starts) < 40:
            if emu_m.PC == syms['MAIN_LOOP'] + 3:
                f_starts.append(emu_m.total_cyc)
                if mdl == 'iic':
                    assert emu_m.iic_vbl_en and (emu_m.P & 0x04), "Apple //c ENVBL or SEI not active!"
                if mdl in ('iigs', 'iigs_r01') and len(f_starts) >= 10:
                    # Right after Phase 0 finishes (Phase 6 GS_COPY_LO + Phase 0 GS_COPY_HI), verify ALL 24 rows of Bank $E0 match Bank $00!
                    ph_now = (emu_m.mem[syms['PHASE']] - 1) & 7
                    if ph_now == 0:
                        for r in range(24):
                            a2 = ROW_ADDR[r] + 0x0400
                            assert emu_m.bank_e0[a2:a2 + 40] == emu_m.mem[a2:a2 + 40], (
                                f"{mdl} Bank $E0 row {r} mismatch (unshadowed Page 2 garbage)!"
                            )
                        e0_checks += 1
            if emu_m.PC == syms['WAIT_VBL'] and f_starts:
                fcyc = emu_m.total_cyc % 17030
                vbl_u = (fcyc - 192 * 65) if fcyc >= 192 * 65 else ((17030 - 192 * 65) + fcyc)
                if vbl_u > m_max_vbl: m_max_vbl = vbl_u
            emu_m.step()
            assert emu_m.total_cyc < 5_000_000, f"{mdl} VBL hung at PC=${emu_m.PC:04X}!"
        assert emu_m.mem[syms['IS_IIE']] == exp_mode
        if mdl == 'iigs':
            assert emu_m.mem[syms['GS_COPY']] == 0, "ROM 03 IIgs should use HW $C035 bit 5 shadow (GS_COPY=0)!"
            assert (emu_m.gs_shadow & 0x21) == 0 and (emu_m.gs_cyareg & 0x80) == 0 and e0_checks >= 3
        elif mdl == 'iigs_r01':
            assert emu_m.mem[syms['GS_COPY']] == 1, "ROM 01 IIgs should auto-enable Bank $E0 copy (GS_COPY=1)!"
            assert (emu_m.gs_cyareg & 0x80) != 0 and e0_checks >= 3
        mdeltas = [f_starts[i + 1] - f_starts[i] for i in range(len(f_starts) - 1)]
        assert all(16900 <= d <= 17160 for d in mdeltas), f"{mdl} VBL drift: {min(mdeltas)}..{max(mdeltas)}"
        assert m_max_vbl < VBL_CEILING, f"{mdl} exceeded VBL: {m_max_vbl}"
        emu_m.kbd_queue.append(ord('Q'))
        for _ in range(300_000):
            if emu_m.PC == 0xE000: break
            emu_m.step()
        assert emu_m.PC == 0xE000 and emu_m.SP == 0xFF and emu_m.mem[0x07F8] == 0xFF
        if mdl == 'iic':
            assert not emu_m.iic_vbl_en and not (emu_m.P & 0x04), "Apple //c DISVBL/CLI not restored on Q!"
        elif mdl in ('iigs', 'iigs_r01'):
            assert emu_m.gs_shadow == 0x28 and emu_m.gs_cyareg == 0x80 and emu_m.gs_newvideo == 0x01, (
                f"{mdl} did not restore $C029/$C035/$C036 on Q exit!"
            )
    print("[PASS] 6b. Apple //c + Apple IIgs ROM 03 ($C035 HW P2 shadow) + ROM 01 (65816 Bank $E0 sync): 40 frames exact-locked, Bank $E0 100% verified + clean Q restore!")

    # --- 7. Build & Hardware-Test 143,360-byte Self-Booting .dsk ---
    dsk_bytes, boot_blob, num_secs = build_dsk_bytes(org, blob)
    nib_tracks = nibblize_dsk(dsk_bytes)
    for slot, cyc_per_nib, start_pos in [(6, 32, 0), (6, 32, 2345), (6, 30, 4123), (5, 32, 777)]:
        emu_dsk = AppleIIEmulator(0x0800, dsk_bytes[0:256], syms, is_iie=True,
                                  nib_tracks=nib_tracks, disk_slot=slot, cyc_per_nib=cyc_per_nib, disk_pos=start_pos)
        emu_dsk.PC = 0x0801
        emu_dsk.X = slot << 4
        emu_dsk.SP = 0xFF
        steps = 0
        while emu_dsk.PC != org:
            emu_dsk.step()
            steps += 1
            if steps > 6_000_000:
                raise RuntimeError(f"Disk boot failed (slot={slot}, cyc={cyc_per_nib})")
        assert emu_dsk.half_track == 2 and emu_dsk.motor_off_seen and not emu_dsk.motor_on
        assert bytes(emu_dsk.mem[org:org + len(blob)]) == blob, "Booted RAM mismatch!"
        if slot == 6 and cyc_per_nib == 32 and start_pos == 0:
            # Dismiss startup title banner with Space, run 60 live frames + clean 'Q' exit to BASIC $E000
            start_past_title(emu_dsk, syms)
            for _ in range(60):
                step_vbl_frame(emu_dsk, syms)
            emu_dsk.kbd_queue.append(ord('Q'))
            for _ in range(500_000):
                if emu_dsk.PC == syms['WAIT_VBL']:
                    lo = emu_dsk.mem[0x100 + ((emu_dsk.SP + 1) & 0xFF)]
                    hi = emu_dsk.mem[0x100 + ((emu_dsk.SP + 2) & 0xFF)]
                    emu_dsk.SP = (emu_dsk.SP + 2) & 0xFF
                    emu_dsk.PC = ((hi << 8) | lo) + 1
                    continue
                if emu_dsk.PC == 0xE000:
                    break
                emu_dsk.step()
            assert emu_dsk.PC == 0xE000 and emu_dsk.SP == 0xFF, f"Booted Q exit failed: PC=${emu_dsk.PC:04X}"
    print(f"[PASS] 7. Disk II Hardware Boot ({len(boot_blob)}B boot0, {num_secs} sectors): Slot 6 (norm/offset/fast) & Slot 5 loaded {len(blob)}B exact + clean Q -> $E000 BASIC")

    # --- 7b. Build & Bitstream-Test Universal Dual-Boot (13-Sector + 16-Sector) WOZ 2.0 ---
    woz_bytes, b13_sz, b16_sz, woz_ntrks = build_woz2_bytes(org, blob)
    woz_parsed = parse_woz2_bytes(woz_bytes)
    p5a_org, p5a_blob, _, p5a_map = assemble_text(make_p5a_16sec_boot_rom())
    verify_disasm(p5a_org, p5a_blob, p5a_map)

    # Exact Apple DOS 3.3 BOOT13 ($0D00-$0D35 main loop + $0E2C-$0E88 POSTNB13, dumped verbatim!)
    BOOT13_D00 = bytes([
        0xA9, 0x00, 0x85, 0xF0, 0x85, 0xF1, 0x85, 0x3E, 0x85, 0x12, 0xA9, 0x0C, 0x85, 0x3F, 0x20, 0x00,
        0x0E, 0xAD, 0xFE, 0x0C, 0x85, 0x3F, 0x85, 0x13, 0xE6, 0x13, 0xAD, 0xFF, 0x0C, 0x4A, 0x4A, 0x4A,
        0x85, 0x10, 0x20, 0x00, 0x0E, 0xE6, 0x3F, 0xE6, 0xF1, 0xA5, 0xF1, 0xC5, 0x10, 0xF0, 0xF3, 0x90,
        0xF1, 0xA2, 0x60, 0x6C, 0x12, 0x00,
    ])
    BOOT13_POSTNB = bytes([
        0xA2, 0x32, 0xA0, 0x00, 0xBD, 0x00, 0x03, 0x4A, 0x4A, 0x4A, 0x85, 0x27, 0x4A, 0x85, 0x26, 0x4A,
        0x1D, 0x00, 0x02, 0x91, 0x3E, 0xC8, 0xBD, 0x33, 0x03, 0x4A, 0x4A, 0x4A, 0x4A, 0x26, 0x27, 0x4A,
        0x26, 0x26, 0x1D, 0x33, 0x02, 0x91, 0x3E, 0xC8, 0xBD, 0x66, 0x03, 0x4A, 0x4A, 0x4A, 0x4A, 0x26,
        0x27, 0x4A, 0x26, 0x26, 0x1D, 0x66, 0x02, 0x91, 0x3E, 0xC8, 0xA5, 0x26, 0x29, 0x07, 0x1D, 0x99,
        0x02, 0x91, 0x3E, 0xC8, 0xA5, 0x27, 0x29, 0x07, 0x1D, 0xCC, 0x02, 0x91, 0x3E, 0xC8, 0xCA, 0x10,
        0xB3, 0xAD, 0x99, 0x03, 0x4A, 0x4A, 0x4A, 0x0D, 0xFF, 0x02, 0x91, 0x3E, 0x60,
    ])
    # Compact $0E00 helper for BOOT13 test: reads Track $F0 Sector $F1 (D5 AA B5 / 5-and-3) -> $0300/$0200 (<<3) -> JMP $0E2C
    b13_rd_org, b13_rd_blob, _, _ = assemble_text("""
        ORG $0E90
        LDX $2B
.FIND:  JSR .NIB
.CHK:   CMP #$D5
        BNE .FIND
        JSR .NIB
        CMP #$AA
        BNE .CHK
        JSR .NIB
        CMP #$B5
        BNE .CHK
        JSR .G44
        JSR .G44
        CMP $F0
        BNE .FIND
        JSR .G44
        CMP $F1
        BNE .FIND
.DATA:  JSR .NIB
.DCHK:  CMP #$D5
        BNE .DATA
        JSR .NIB
        CMP #$AA
        BNE .DCHK
        JSR .NIB
        CMP #$AD
        BNE .DCHK
        LDY #$9A
        LDA #$00
.RAUX:  STY $3C
.R1:    LDY $C08C,X
        BPL .R1
        EOR $0D00,Y
        LDY $3C
        DEY
        STA $0300,Y
        BNE .RAUX
.RPRI:  STY $3C
.R2:    LDY $C08C,X
        BPL .R2
        EOR $0D00,Y
        LDY $3C
        STA $0200,Y
        INY
        BNE .RPRI
.RCHK:  LDY $C08C,X
        BPL .RCHK
        EOR $0D00,Y
        BNE .FIND
        JMP $0E2C
.G44:   JSR .NIB
        SEC
        ROL A
        STA $3C
        JSR .NIB
        AND $3C
        RTS
.NIB:   LDA $C08C,X
        BPL .NIB
        RTS
    """)

    # Test ALL THREE: 13-sector (real 341-0009), Apple DOS 3.3 BOOT13 ($0D00+$0E2C), AND 16-sector (341-0027)!
    for mode in ("13-sec", "boot13", "16-sec"):
        for slot, cyc_per_nib, start_bit in [(6, 32, 0), (6, 32, 13579), (6, 30, 31415), (5, 32, 7777)]:
            emu_w = AppleIIEmulator(0x0000, b"", syms, is_iie=(mode != "13-sec"),
                                    woz_disk=woz_parsed, disk_slot=slot, cyc_per_nib=cyc_per_nib, disk_pos=start_bit)
            emu_w.X = slot << 4
            emu_w.SP = 0xFF
            if mode == "13-sec":
                # Execute the EXACT full 256-byte 341-0009 ROM ($C600-$C6FF) from the slot!
                slot_base = 0xC000 + (slot << 8)
                emu_w.mem[slot_base:slot_base + 256] = DISK2_13_ROM
                emu_w.PC = slot_base
            elif mode == "boot13":
                # Execute exact Apple 1979 BOOT13 ($0D00-$0D35 + $0E2C-$0E88 POSTNB13) with slot*16 patched!
                emu_w.mem[0x0D00:0x0D00 + len(BOOT13_D00)] = BOOT13_D00
                emu_w.mem[0x0D32] = slot << 4
                emu_w.mem[0x0E00:0x0E03] = bytes([0x4C, b13_rd_org & 0xFF, b13_rd_org >> 8])
                emu_w.mem[0x0E2C:0x0E2C + len(BOOT13_POSTNB)] = BOOT13_POSTNB
                emu_w.mem[b13_rd_org:b13_rd_org + len(b13_rd_blob)] = b13_rd_blob
                for idx, gv in enumerate(GCR53):
                    emu_w.mem[0x0D00 + gv] = idx << 3  # Exact BOOT13 $0DAB-$0DFF table (5-bit << 3!)
                emu_w.mem[0x2B] = slot << 4
                emu_w.PC = 0x0D00
            else:
                emu_w.mem[p5a_org:p5a_org + len(p5a_blob)] = p5a_blob
                emu_w.mem[0x2B] = slot << 4
                emu_w.PC = p5a_org

            steps = 0
            while emu_w.PC != org:
                if emu_w.PC == 0xFF2D:
                    raise RuntimeError(f"WOZ {mode} 341-0009 jumped to ERR ($FF2D)!")
                emu_w.step()
                steps += 1
                if steps > 12_000_000:
                    raise RuntimeError(f"WOZ {mode} boot failed (slot={slot}, cyc={cyc_per_nib}, PC=${emu_w.PC:04X}, half_trk={emu_w.half_track}, sec={emu_w.mem[0x3D]})")
            assert emu_w.motor_off_seen and not emu_w.motor_on
            assert bytes(emu_w.mem[org:org + len(blob)]) == blob, f"WOZ {mode} booted RAM mismatch!"
            if slot == 6 and cyc_per_nib == 32 and start_bit == 0 and mode == "16-sec":
                start_past_title(emu_w, syms)
                for _ in range(30):
                    step_vbl_frame(emu_w, syms)
                emu_w.kbd_queue.append(ord('Q'))
                for _ in range(500_000):
                    if emu_w.PC == syms['WAIT_VBL']:
                        lo = emu_w.mem[0x100 + ((emu_w.SP + 1) & 0xFF)]
                        hi = emu_w.mem[0x100 + ((emu_w.SP + 2) & 0xFF)]
                        emu_w.SP = (emu_w.SP + 2) & 0xFF
                        emu_w.PC = ((hi << 8) | lo) + 1
                        continue
                    if emu_w.PC == 0xE000:
                        break
                    emu_w.step()
                assert emu_w.PC == 0xE000 and emu_w.SP == 0xFF, f"WOZ booted Q exit failed: PC=${emu_w.PC:04X}"
    print(f"[PASS] 7b. Triple-Boot WOZ 2.0 ({len(woz_bytes):,}B, {woz_ntrks} tracks, 13-sec={b13_sz}B / 16-sec={b16_sz}B): ALL THREE (341-0009, Apple BOOT13 & 341-0027) booted {len(blob)}B exact (Slot 6 norm/offset/fast & Slot 5)!")

    # --- 7c. Build & Hardware-Test 116,480-byte Self-Booting 13-Sector (.d13) Disk Image ---
    d13_bytes, d13_boot_blob, d13_secs = build_d13_bytes(org, blob)
    d13_nibs = nibblize_d13(d13_bytes)
    for slot, cyc_per_nib, start_pos in [(6, 32, 0), (6, 32, 1999), (6, 30, 3456), (5, 32, 888)]:
        emu_d13 = AppleIIEmulator(0x0000, b"", syms, is_iie=False,
                                  nib_tracks=d13_nibs, disk_slot=slot, cyc_per_nib=cyc_per_nib, disk_pos=start_pos)
        slot_base = 0xC000 + (slot << 8)
        emu_d13.mem[slot_base:slot_base + 256] = DISK2_13_ROM
        emu_d13.PC = slot_base
        emu_d13.SP = 0xFF
        steps = 0
        while emu_d13.PC != org:
            if emu_d13.PC == 0xFF2D:
                raise RuntimeError(f".d13 341-0009 jumped to ERR ($FF2D)!")
            emu_d13.step()
            steps += 1
            if steps > 12_000_000:
                raise RuntimeError(f".d13 boot failed (slot={slot}, cyc={cyc_per_nib}, PC=${emu_d13.PC:04X}, half_trk={emu_d13.half_track}, sec={emu_d13.mem[0x3D]})")
        assert emu_d13.motor_off_seen and not emu_d13.motor_on
        assert bytes(emu_d13.mem[org:org + len(blob)]) == blob, ".d13 booted RAM mismatch!"
        if slot == 6 and cyc_per_nib == 32 and start_pos == 0:
            emu_d13.floating_bus = True
            for _ in range(800_000):
                if emu_d13.PC == syms['TITLE_SCREEN.TT_WAIT']:
                    break
                emu_d13.step()
            emu_d13.kbd_queue.append(0x20)  # Space to start race
            d13_frames = 0
            for _ in range(2_000_000):
                if emu_d13.PC == syms['MAIN_LOOP.ML_FLIP']:
                    d13_frames += 1
                    if d13_frames == 20:
                        emu_d13.kbd_queue.append(ord('Q'))
                if emu_d13.PC == 0xE000:
                    break
                emu_d13.step()
            assert d13_frames >= 20 and emu_d13.PC == 0xE000 and emu_d13.SP == 0xFF, f".d13 Q exit failed: PC=${emu_d13.PC:04X}"
    print(f"[PASS] 7c. 13-Sector .d13 Hardware Boot ({len(d13_bytes):,}B, {len(d13_boot_blob)}B boot0, {d13_secs} sectors): real 341-0009 booted {len(blob)}B exact + clean Q -> $E000 BASIC!")

    # --- 8. Write Outputs ---
    if write_outputs:
        hex_text = format_monitor_hex(org, blob)
        with open(HEX_OUT_PATH, "w", encoding="utf-8") as f:
            f.write(hex_text)
        with open(DSK_OUT_PATH, "wb") as f:
            f.write(dsk_bytes)
        with open(D13_OUT_PATH, "wb") as f:
            f.write(d13_bytes)
        with open(WOZ_OUT_PATH, "wb") as f:
            f.write(woz_bytes)
        print(f"\n[DONE] Wrote {DSK_OUT_PATH} ({len(dsk_bytes):,} bytes)")
        print(f"[DONE] Wrote {D13_OUT_PATH} ({len(d13_bytes):,} bytes)")
        print(f"[DONE] Wrote {WOZ_OUT_PATH} ({len(woz_bytes):,} bytes)")
        print(f"[DONE] Wrote {HEX_OUT_PATH} ({len(hex_text):,} bytes, {len(hex_text.splitlines())} lines)")
    else:
        print("\n[DONE] Verification complete (--verify-only, no files written).")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Build and verify OutRun 60Hz Hybrid for Apple II.")
    parser.add_argument("--verify-only", action="store_true", help="Run all tests without overwriting .dsk/.txt")
    args = parser.parse_args()
    run_all_tests(write_outputs=not args.verify_only)
