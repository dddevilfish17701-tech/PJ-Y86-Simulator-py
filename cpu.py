import sys
import json
import struct

# --- 常量定义 ---
AOK, HLT, ADR, INS = 1, 2, 3, 4

RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI = 0, 1, 2, 3, 4, 5, 6, 7
R8, R9, R10, R11, R12, R13, R14, RNONE = 8, 9, 10, 11, 12, 13, 14, 15

I_HALT, I_NOP, I_RRMOVQ, I_IRMOVQ = 0, 1, 2, 3
I_RMMOVQ, I_MRMOVQ, I_ALU, I_JMP = 4, 5, 6, 7
I_CALL, I_RET, I_PUSHQ, I_POPQ = 8, 9, 10, 11

class Y86Simulator:
    def __init__(self, mem_size=8192):
        self.REG_NAMES = {
            0: "rax", 1: "rcx", 2: "rdx", 3: "rbx", 4: "rsp", 5: "rbp", 6: "rsi", 7: "rdi",
            8: "r8", 9: "r9", 10: "r10", 11: "r11", 12: "r12", 13: "r13", 14: "r14"
        }
        self.mem_size = mem_size
        self.memory = bytearray(mem_size)
        self.PC = 0
        self.STAT = AOK

        self.REG = {i: 0 for i in range(15)}
        self.REG[RNONE] = 0

        # 条件码寄存器：ZF 零标志、SF 符号标志、OF 溢出标志
        self.CC = {"ZF": 1, "SF": 0, "OF": 0}

        # CPU 内部暂存器 / 数据通路状态变量 (用于在多周期状态机的各阶段间传递当前指令的数据)
        self.icode = I_NOP
        self.ifun = 0
        self.rA = RNONE
        self.rB = RNONE
        self.valC = 0
        self.valP = 0
        self.valA = 0
        self.valB = 0
        self.valE = 0
        self.valM = 0
        self.Cnd = False

        self.trace = []

    # ---------------- 辅助方法 ----------------
    def to_signed64(self, val):
        """将无符号 64 位整数截断并转换为有符号补码整数"""
        val = val & 0xFFFFFFFFFFFFFFFF
        if val & 0x8000000000000000:
            val -= 0x10000000000000000
        return val

    def sign_extend(self, val, bits=64):
        """将指定位数的无符号整数转换为补码有符号整数"""
        sign_bit = 1 << (bits - 1)
        return (val & (sign_bit - 1)) - (val & sign_bit)

    def uint64(self, val):
        """将数值截断为 64 位无符号整数"""
        return val & 0xFFFFFFFFFFFFFFFF

    def read_mem(self, addr, size):
        """从指定内存地址读取指定字节数的数据，若地址越界则触发 ADR 异常"""
        if addr < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return 0
        data = self.memory[addr : addr+size]
        if size == 1:
            return data[0]
        elif size == 8:
            return struct.unpack('<Q', data)[0]
        return 0

    def write_mem(self, addr, size, val):
        """将数据写入指定内存地址，若地址越界则触发 ADR 异常"""
        if addr < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return
        if size == 8:
            self.memory[addr : addr+size] = struct.pack('<Q', self.uint64(val))

    def check_cond(self, ifun):
        """根据当前条件码寄存器，判断跳转或条件传送是否满足"""
        zf, sf, of = self.CC["ZF"], self.CC["SF"], self.CC["OF"]
        if ifun == 0: return True
        if ifun == 1: return (sf ^ of) | zf
        if ifun == 2: return sf ^ of
        if ifun == 3: return zf
        if ifun == 4: return not zf
        if ifun == 5: return not (sf ^ of)
        if ifun == 6: return not (sf ^ of) and not zf
        return False

    # ---------------- 核心 FSM 逻辑 ----------------

    def fetch(self):
        """
        取指阶段 (Fetch)
        从 PC 指向的内存读取指令字节，解析出 icode/ifun、寄存器指示符和常数 valC，
        并计算顺序下一条指令地址 valP。同时负责指令合法性与 halt 的判定。
        """
        # PC 本身越界：取指地址错误
        if self.PC < 0 or self.PC >= self.mem_size:
            self.STAT = ADR
            return

        byte0 = self.read_mem(self.PC, 1)
        if self.STAT != AOK: return

        self.icode = byte0 >> 4
        self.ifun = byte0 & 0x0F

        # 合法指令的 icode 范围为 0..11，否则为非法指令
        if self.icode not in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11):
            self.STAT = INS
            return

        # halt 指令：机器正常停机
        if self.icode == I_HALT:
            self.STAT = HLT
            return

        # 哪些指令带寄存器指示符字节、哪些带 8 字节常数
        need_reg = self.icode in (I_RRMOVQ, I_IRMOVQ, I_RMMOVQ, I_MRMOVQ, I_ALU, I_PUSHQ, I_POPQ)
        need_valC = self.icode in (I_IRMOVQ, I_RMMOVQ, I_MRMOVQ, I_JMP, I_CALL)

        offset = 1
        if need_reg:
            reg_byte = self.read_mem(self.PC + offset, 1)
            if self.STAT != AOK: return
            self.rA = reg_byte >> 4
            self.rB = reg_byte & 0x0F
            offset += 1
        else:
            self.rA = RNONE
            self.rB = RNONE

        if need_valC:
            self.valC = self.read_mem(self.PC + offset, 8)
            if self.STAT != AOK: return
            offset += 8
        else:
            self.valC = 0

        # valP = 顺序执行时下一条指令的地址
        self.valP = self.PC + offset

    def decode(self):
        """
        译码阶段 (Decode)
        确定两个读寄存器端口 srcA、srcB，从寄存器文件读出 valA、valB。
        栈相关指令 (pushq/popq/call/ret) 隐式使用 %rsp。
        """
        srcA = RNONE
        srcB = RNONE

        # 读端口 A
        if self.icode in (I_RRMOVQ, I_RMMOVQ, I_ALU, I_PUSHQ):
            srcA = self.rA
        elif self.icode in (I_POPQ, I_RET):
            srcA = RSP

        # 读端口 B
        if self.icode in (I_ALU, I_RMMOVQ, I_MRMOVQ):
            srcB = self.rB
        elif self.icode in (I_PUSHQ, I_POPQ, I_CALL, I_RET):
            srcB = RSP

        self.valA = self.REG[srcA] if srcA != RNONE else 0
        self.valB = self.REG[srcB] if srcB != RNONE else 0

    def execute(self):
        """
        执行阶段 (Execute)
        选择 ALU 的两个操作数 aluA、aluB，完成算术/逻辑运算或地址计算得到 valE。
        OPq 指令据此更新条件码；跳转和条件传送在此计算条件 Cnd。
        """
        self.valE = 0
        self.Cnd = False

        aluA = 0
        aluB = 0

        # 选择 ALU 输入 A
        if self.icode in (I_RRMOVQ, I_ALU):
            aluA = self.valA
        elif self.icode in (I_IRMOVQ, I_RMMOVQ, I_MRMOVQ):
            aluA = self.valC
        elif self.icode in (I_CALL, I_PUSHQ):
            aluA = -8
        elif self.icode in (I_RET, I_POPQ):
            aluA = 8

        # 选择 ALU 输入 B
        if self.icode in (I_RMMOVQ, I_MRMOVQ, I_ALU, I_CALL, I_PUSHQ, I_RET, I_POPQ):
            aluB = self.valB
        elif self.icode in (I_RRMOVQ, I_IRMOVQ):
            aluB = 0

        if self.icode == I_ALU:
            # 四条 OPq 指令：ifun 分别为 addq/subq/andq/xorq
            if self.ifun == 0:
                self.valE = self.uint64(aluB + aluA)
            elif self.ifun == 1:
                self.valE = self.uint64(aluB - aluA)
            elif self.ifun == 2:
                self.valE = self.uint64(aluB & aluA)
            elif self.ifun == 3:
                self.valE = self.uint64(aluB ^ aluA)

            # 用带符号数判定条件码与溢出
            a = self.sign_extend(aluB)
            b = self.sign_extend(aluA)
            t = self.to_signed64(self.valE)

            self.CC["ZF"] = 1 if t == 0 else 0
            self.CC["SF"] = 1 if t < 0 else 0

            of = 0
            sa, sb, st = (a >= 0), (b >= 0), (t >= 0)
            if self.ifun == 0:          # addq：两数同号而结果异号则溢出
                if sa == sb and st != sa:
                    of = 1
            elif self.ifun == 1:        # subq：两数异号而结果与被减数异号则溢出
                if sa != sb and st != sa:
                    of = 1
            # andq / xorq 不会溢出，OF 保持 0
            self.CC["OF"] = of
        else:
            # 其余指令 ALU 只做加法（地址计算、栈指针增减）
            self.valE = self.uint64(aluB + aluA)

        # 条件跳转与条件传送的条件判定
        if self.icode in (I_RRMOVQ, I_JMP):
            self.Cnd = self.check_cond(self.ifun)

    def memory_stage(self):
        """
        访存阶段 (Memory)
        按指令类型对内存进行读写：
        - rmmovq/pushq 写 valA，call 写返回地址 valP
        - mrmovq/popq/ret 读出 8 字节存入 valM
        """
        self.valM = 0

        if self.icode == I_RMMOVQ:
            self.write_mem(self.valE, 8, self.valA)
        elif self.icode == I_PUSHQ:
            self.write_mem(self.valE, 8, self.valA)
        elif self.icode == I_CALL:
            self.write_mem(self.valE, 8, self.valP)
        elif self.icode == I_MRMOVQ:
            self.valM = self.read_mem(self.valE, 8)
        elif self.icode == I_POPQ:
            self.valM = self.read_mem(self.valB, 8)   # 旧栈指针 = valB
        elif self.icode == I_RET:
            self.valM = self.read_mem(self.valA, 8)   # 旧栈指针 = valA

    def write_back(self):
        """
        写回阶段 (Write Back)
        确定 valE 与 valM 各自的目标寄存器 dstE、dstM 并写回寄存器文件。
        条件传送不满足条件时不写 dstE；先写 dstE 再写 dstM，
        保证 popq %rsp 时内存读出的 valM 覆盖递增后的 valE。
        """
        dstE = RNONE
        dstM = RNONE

        # valE 的目标
        if self.icode in (I_RRMOVQ, I_IRMOVQ, I_ALU):
            dstE = self.rB
        elif self.icode in (I_PUSHQ, I_POPQ, I_CALL, I_RET):
            dstE = RSP

        # 条件传送不成立：取消写回
        if self.icode == I_RRMOVQ and not self.Cnd:
            dstE = RNONE

        # valM 的目标
        if self.icode in (I_MRMOVQ, I_POPQ):
            dstM = self.rA

        if dstE != RNONE:
            self.REG[dstE] = self.valE
        if dstM != RNONE:
            self.REG[dstM] = self.valM

    def update_pc(self):
        """
        更新 PC 阶段 (Update PC)
        call 取目标 valC；条件跳转按 Cnd 取 valC 或 valP；
        ret 取栈中读出的 valM；其余指令顺序取 valP。
        """
        if self.icode == I_CALL:
            self.PC = self.valC
        elif self.icode == I_JMP:
            self.PC = self.valC if self.Cnd else self.valP
        elif self.icode == I_RET:
            self.PC = self.valM
        else:
            self.PC = self.valP

    # ---------------- JSON 序列化输出 ----------------
    def dump_state(self):
        """将当前状态转存为字典"""
        mem_dump = {}
        for addr in range(0, self.mem_size, 8):
            val = struct.unpack('<q', self.memory[addr:addr+8])[0]
            if val != 0:
                mem_dump[str(addr)] = val

        state = {
            "CC": dict(self.CC),
            "MEM": mem_dump,
            "PC": self.PC,
            "REG": {self.REG_NAMES[k]: self.to_signed64(v) for k, v in sorted(self.REG.items()) if k != RNONE},
            "STAT": self.STAT
        }
        self.trace.append(state)

    # ---------------- 入口流转 ----------------
    def load_program(self, file_obj):
        """解析器 Parser"""
        for line in file_obj:
            idx = line.find('|')
            code_part = line[:idx].strip() if idx != -1 else line.strip()
            if not code_part: continue
            if ':' in code_part:
                addr_str, data_str = code_part.split(':', 1)
                addr_str, data_str = addr_str.strip(), data_str.strip()
                if addr_str and data_str:
                    addr = int(addr_str, 16)
                    data_bytes = bytes.fromhex(data_str)
                    for i, b in enumerate(data_bytes):
                        if addr + i < len(self.memory):
                            self.memory[addr + i] = b

    def run(self):
        """主循环：时钟步进"""
        while self.STAT == AOK:
            self.fetch()
            if self.STAT != AOK:
                self.dump_state()
                break

            self.decode()
            self.execute()
            self.memory_stage()

            self.write_back()

            if self.STAT != AOK:
                self.dump_state()
                break

            self.update_pc()
            self.dump_state()

        print(json.dumps(self.trace, indent=4))

if __name__ == "__main__":
    sim = Y86Simulator()
    sim.load_program(sys.stdin)
    sim.run()
