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
            0: "rax", 1: "rcx", 2: "rdx", 3: "rbx",
            4: "rsp", 5: "rbp", 6: "rsi", 7: "rdi",
            8: "r8", 9: "r9", 10: "r10", 11: "r11",
            12: "r12", 13: "r13", 14: "r14"
        }

        self.mem_size = mem_size
        self.memory = bytearray(mem_size)
        self.PC = 0
        self.STAT = AOK

        self.REG = {i: 0 for i in range(15)}
        self.REG[RNONE] = 0

        self.CC = {"ZF": 1, "SF": 0, "OF": 0}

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
        val &= 0xFFFFFFFFFFFFFFFF
        if val & 0x8000000000000000:
            val -= 0x10000000000000000
        return val

    def sign_extend(self, val, bits=64):
        sign_bit = 1 << (bits - 1)
        return (val & (sign_bit - 1)) - (val & sign_bit)

    def uint64(self, val):
        return val & 0xFFFFFFFFFFFFFFFF

    def read_mem(self, addr, size):
        if addr < 0 or size < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return 0

        data = self.memory[addr:addr + size]

        if size == 1:
            return data[0]
        elif size == 8:
            return struct.unpack('<Q', data)[0]

        return 0

    def write_mem(self, addr, size, val):
        if addr < 0 or size < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return

        if size == 8:
            self.memory[addr:addr + size] = struct.pack(
                '<Q', self.uint64(val)
            )
        elif size == 1:
            self.memory[addr] = val & 0xFF

    def check_cond(self, ifun):
        zf = self.CC["ZF"]
        sf = self.CC["SF"]
        of = self.CC["OF"]

        if ifun == 0:
            return True
        if ifun == 1:
            return (sf ^ of) | zf
        if ifun == 2:
            return sf ^ of
        if ifun == 3:
            return zf
        if ifun == 4:
            return not zf
        if ifun == 5:
            return not (sf ^ of)
        if ifun == 6:
            return not (sf ^ of) and not zf

        return False

    # ---------------- Fetch ----------------

    def fetch(self):
        if self.PC < 0 or self.PC >= self.mem_size:
            self.STAT = ADR
            return

        byte0 = self.read_mem(self.PC, 1)

        if self.STAT != AOK:
            return

        self.icode = byte0 >> 4
        self.ifun = byte0 & 0x0F

        if self.icode > I_POPQ:
            self.STAT = INS
            return

        valid_ifun = {
            I_HALT: (0,),
            I_NOP: (0,),
            I_RRMOVQ: tuple(range(7)),
            I_IRMOVQ: (0,),
            I_RMMOVQ: (0,),
            I_MRMOVQ: (0,),
            I_ALU: (0, 1, 2, 3),
            I_JMP: tuple(range(7)),
            I_CALL: (0,),
            I_RET: (0,),
            I_PUSHQ: (0,),
            I_POPQ: (0,)
        }

        if self.ifun not in valid_ifun[self.icode]:
            self.STAT = INS
            return

        if self.icode == I_HALT:
            self.STAT = HLT
            return

        need_reg = self.icode in (
            I_RRMOVQ, I_IRMOVQ, I_RMMOVQ,
            I_MRMOVQ, I_ALU, I_PUSHQ, I_POPQ
        )

        need_valC = self.icode in (
            I_IRMOVQ, I_RMMOVQ, I_MRMOVQ,
            I_JMP, I_CALL
        )

        offset = 1

        self.rA = RNONE
        self.rB = RNONE
        self.valC = 0

        if need_reg:
            regbyte = self.read_mem(self.PC + offset, 1)

            if self.STAT != AOK:
                return

            self.rA = regbyte >> 4
            self.rB = regbyte & 0x0F
            offset += 1

        if self.icode == I_IRMOVQ:
            if self.rA != RNONE or self.rB == RNONE:
                self.STAT = INS
                return

        elif self.icode in (
            I_RRMOVQ, I_RMMOVQ, I_MRMOVQ, I_ALU
        ):
            if self.rA == RNONE or self.rB == RNONE:
                self.STAT = INS
                return

        elif self.icode in (I_PUSHQ, I_POPQ):
            if self.rA == RNONE or self.rB != RNONE:
                self.STAT = INS
                return

        if need_valC:
            self.valC = self.read_mem(self.PC + offset, 8)

            if self.STAT != AOK:
                return

            offset += 8

        self.valP = self.PC + offset

    # ---------------- Decode ----------------

    def decode(self):
        srcA = RNONE
        srcB = RNONE

        if self.icode in (
            I_RRMOVQ, I_RMMOVQ, I_ALU
        ):
            srcA = self.rA

        if self.icode in (
            I_RMMOVQ, I_MRMOVQ, I_ALU
        ):
            srcB = self.rB

        if self.icode == I_PUSHQ:
            srcA = self.rA
            srcB = RSP

        elif self.icode == I_POPQ:
            srcA = RSP
            srcB = RSP

        elif self.icode == I_CALL:
            srcA = RNONE
            srcB = RSP

        elif self.icode == I_RET:
            srcA = RSP
            srcB = RSP

        self.valA = self.REG[srcA] if srcA != RNONE else 0
        self.valB = self.REG[srcB] if srcB != RNONE else 0

        if self.icode == I_CALL:
            self.valA = self.valP

    # ---------------- Execute ----------------

    def execute(self):
        self.valE = 0
        self.Cnd = False

        aluA = 0
        aluB = 0

        if self.icode == I_RRMOVQ:
            aluA = 0
            aluB = self.valA

        elif self.icode == I_IRMOVQ:
            aluA = self.valC
            aluB = 0

        elif self.icode in (I_RMMOVQ, I_MRMOVQ):
            aluA = self.valC
            aluB = self.valB

        elif self.icode == I_ALU:
            aluA = self.valA
            aluB = self.valB

        elif self.icode in (I_PUSHQ, I_CALL):
            aluA = -8
            aluB = self.valB

        elif self.icode in (I_POPQ, I_RET):
            aluA = 8
            aluB = self.valB

        elif self.icode == I_JMP:
            aluA = 0
            aluB = 0

        if self.icode == I_ALU:
            a = self.uint64(aluA)
            b = self.uint64(aluB)

            if self.ifun == 0:
                result = self.uint64(b + a)
                overflow = ((~(a ^ b) & (a ^ result)) >> 63) & 1

            elif self.ifun == 1:
                result = self.uint64(b - a)
                overflow = (((b ^ a) & (b ^ result)) >> 63) & 1

            elif self.ifun == 2:
                result = b & a
                overflow = 0

            elif self.ifun == 3:
                result = b ^ a
                overflow = 0

            else:
                self.STAT = INS
                return

            self.valE = result

            signed_result = self.to_signed64(result)

            self.CC["ZF"] = int(result == 0)
            self.CC["SF"] = int(signed_result < 0)
            self.CC["OF"] = int(overflow)

        else:
            self.valE = self.uint64(aluB + aluA)

        if self.icode in (I_JMP, I_RRMOVQ):
            self.Cnd = self.check_cond(self.ifun)

    # ---------------- Memory ----------------

    def memory_stage(self):
        self.valM = 0

        if self.icode == I_RMMOVQ:
            self.write_mem(self.valE, 8, self.valA)

        elif self.icode in (I_PUSHQ, I_CALL):
            self.write_mem(self.valE, 8, self.valA)

        elif self.icode == I_MRMOVQ:
            self.valM = self.read_mem(self.valE, 8)

        elif self.icode in (I_POPQ, I_RET):
            self.valM = self.read_mem(self.valA, 8)

    # ---------------- Write Back ----------------

    def write_back(self):
        dstE = RNONE
        dstM = RNONE

        if self.icode == I_RRMOVQ:
            if self.Cnd:
                dstE = self.rB

        elif self.icode in (I_IRMOVQ, I_ALU):
            dstE = self.rB

        elif self.icode in (
            I_PUSHQ, I_POPQ, I_CALL, I_RET
        ):
            dstE = RSP

        if self.icode == I_MRMOVQ:
            dstM = self.rA

        elif self.icode == I_POPQ:
            dstM = self.rA

        if dstE != RNONE:
            self.REG[dstE] = self.uint64(self.valE)

        if dstM != RNONE:
            self.REG[dstM] = self.uint64(self.valM)

    # ---------------- Update PC ----------------

    def update_pc(self):
        if self.icode == I_CALL:
            self.PC = self.valC

        elif self.icode == I_JMP:
            if self.Cnd:
                self.PC = self.valC
            else:
                self.PC = self.valP

        elif self.icode == I_RET:
            self.PC = self.valM

        else:
            self.PC = self.valP

    # ---------------- JSON 输出 ----------------

    def dump_state(self):
        mem_dump = {}

        for addr in range(0, self.mem_size, 8):
            val = struct.unpack(
                '<q', self.memory[addr:addr + 8]
            )[0]

            if val != 0:
                mem_dump[str(addr)] = val

        state = {
            "CC": dict(self.CC),
            "MEM": mem_dump,
            "PC": self.PC,
            "REG": {
                self.REG_NAMES[k]: self.to_signed64(v)
                for k, v in sorted(self.REG.items())
                if k != RNONE
            },
            "STAT": self.STAT
        }

        self.trace.append(state)

    # ---------------- Parser ----------------

    def load_program(self, file_obj):
        for line in file_obj:
            idx = line.find('|')

            code_part = (
                line[:idx].strip()
                if idx != -1
                else line.strip()
            )

            if not code_part:
                continue

            if ':' in code_part:
                addr_str, data_str = code_part.split(':', 1)

                addr_str = addr_str.strip()
                data_str = data_str.strip()

                if addr_str and data_str:
                    addr = int(addr_str, 16)
                    data_bytes = bytes.fromhex(data_str)

                    if addr < 0 or addr + len(data_bytes) > self.mem_size:
                        raise ValueError(
                            "Program exceeds memory boundary"
                        )

                    for i, b in enumerate(data_bytes):
                        self.memory[addr + i] = b

    # ---------------- Main FSM ----------------

    def run(self):
        while self.STAT == AOK:

            # Fetch
            self.fetch()

            if self.STAT != AOK:
                self.dump_state()
                break

            # Decode
            self.decode()

            # Execute
            self.execute()

            if self.STAT != AOK:
                self.dump_state()
                break

            # Memory
            self.memory_stage()

            # 关键修正：
            # 即使 Memory 阶段触发 ADR，也必须执行当前指令的写回。
            self.write_back()

            # 写回完成后再检查异常状态
            if self.STAT != AOK:
                self.dump_state()
                break

            # Update PC
            self.update_pc()

            # 记录周期结束状态
            self.dump_state()

        print(json.dumps(self.trace, indent=4))


if __name__ == "__main__":

    sim = Y86Simulator()

    sim.load_program(sys.stdin)

    sim.run()
