# -*- coding: utf-8 -*-
"""可读的逐周期演示：运行一个 .yo，打印每条指令在六阶段中的关键数据与控制流。
用法:  python demo_run.py test/abs-asum-cmov.yo
"""
import sys
from cpu import (Y86Simulator, I_HALT, I_NOP, I_RRMOVQ, I_IRMOVQ, I_RMMOVQ,
                  I_MRMOVQ, I_ALU, I_JMP, I_CALL, I_RET, I_PUSHQ, I_POPQ,
                  AOK, HLT, ADR, INS, RNONE)

ICODE_NAME = {
    0: "halt", 1: "nop", 2: "rrmovq", 3: "irmovq", 4: "rmmovq", 5: "mrmovq",
    6: "OPq", 7: "jXX", 8: "call", 9: "ret", 10: "pushq", 11: "popq",
}
IFUN_ALU = {0: "addq", 1: "subq", 2: "andq", 3: "xorq"}
IFUN_JCC = {0: "jmp", 1: "jle", 2: "jl", 3: "je", 4: "jne", 5: "jge", 6: "jg"}
IFUN_CMOV = {0: "rrmovq", 1: "cmovle", 2: "cmovl", 3: "cmove", 4: "cmovne",
             5: "cmovge", 6: "cmovg"}
STAT_NAME = {AOK: "AOK", HLT: "HLT", ADR: "ADR", INS: "INS"}

def hx(v):
    return "0x%x" % (v & 0xFFFFFFFFFFFFFFFF)

def instr_name(s):
    ic = s.icode
    if ic == I_ALU:
        return IFUN_ALU.get(s.ifun, "OPq?")
    if ic == I_JMP:
        return IFUN_JCC.get(s.ifun, "jXX?")
    if ic == I_RRMOVQ:
        return IFUN_CMOV.get(s.ifun, "rrmovq?")
    return ICODE_NAME.get(ic, "?")

def main(path):
    s = Y86Simulator()
    with open(path) as f:
        s.load_program(f)

    print("程序: %s" % path)
    print("=" * 92)
    cycle = 0
    while s.STAT == AOK:
        cycle += 1
        pc0 = s.PC
        s.fetch()
        if s.STAT != AOK:
            print("周期 %2d  PC=%s  取指异常 STAT=%s" % (cycle, hx(pc0), STAT_NAME[s.STAT]))
            break
        name = instr_name(s)
        s.decode()
        s.execute()
        s.memory_stage()
        s.write_back()
        normal = (s.STAT == AOK)
        if normal:
            s.update_pc()
            nxt = hx(s.PC)
        else:
            nxt = "（异常停机，不更新PC）"
        print("周期 %2d  PC=%-6s 指令=%-7s | valA=%-14s valB=%-14s valE=%-14s valM=%-14s Cnd=%-5s | 下一PC=%-12s STAT=%s"
              % (cycle, hx(pc0), name, hx(s.valA), hx(s.valB), hx(s.valE), hx(s.valM),
                 str(s.Cnd), nxt, STAT_NAME[s.STAT]))
        if not normal:
            break

    print("=" * 92)
    print("共 %d 个时钟周期，最终 STAT=%s，最终 PC=%s" % (cycle, STAT_NAME[s.STAT], hx(s.PC)))
    print("最终 rax = %s (%d)" % (hx(s.REG[0]), s.to_signed64(s.REG[0])))
    print("最终 rsp = %s" % hx(s.REG[4]))
    print("最终条件码 CC = ZF:%d SF:%d OF:%d" % (s.CC["ZF"], s.CC["SF"], s.CC["OF"]))

if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "test/abs-asum-cmov.yo")
