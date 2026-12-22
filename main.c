#include <stdio.h>
#include <stdint.h>

#define ADDR_A0 (1 << 0)   // Register/offset select bit
#define ADDR_A1 (1 << 1)   // Register/offset select bit
#define ADDR_A2 (1 << 2)   // RIOT: 0=ports, 1=timer
#define ADDR_A3 (1 << 3)   // TIA read register bit
#define ADDR_A4 (1 << 4)   // RIOT: timer write select
#define ADDR_A5 (1 << 5)   // TIA write register bit
#define ADDR_A6 (1 << 6)   // RAM index bit (TIA ignores)
#define ADDR_A7 (1 << 7)   // 0=TIA, 1=RIOT
#define ADDR_A8 (1 << 8)   // Unused by console (mirrors)
#define ADDR_A9 (1 << 9)   // RIOT: 0=RAM, 1=I/O
#define ADDR_A10 (1 << 10) // Cartridge offset only
#define ADDR_A11 (1 << 11) // Cartridge offset only
#define ADDR_A12 (1 << 12) // 1=cartridge, 0=TIA/RIOT

#define ADDR_MASK 0x1FFF    // 13-bit address bus
#define CART_MASK 0x0FFF    // 4K cartridge window offset
#define ROM_2K_MASK 0x07FF  // 2K ROM mirror mask
#define RAM_MASK 0x7F       // 128-byte RAM index
#define TIA_WRITE_MASK 0x3F // 64 TIA write registers
#define TIA_READ_MASK 0x0F  // 16 TIA read registers

#define ROM_SIZE_MAX 32768 // ROM buffer size (32K)
#define ROM_SIZE_2K 2048   // 2K cartridge
#define ROM_SIZE_4K 4096   // 4K cartridge
#define RAM_SIZE 128       // RIOT RAM size

#define STACK_BASE 0x0100     // Stack page: $0100-$01FF
#define LOW_BYTE_MASK 0x00FF  // Low byte of 16-bit value
#define HIGH_BYTE_MASK 0xFF00 // High byte (page number)

#define FLAG_C (1 << 0) // Carry
#define FLAG_Z (1 << 1) // Zero result
#define FLAG_I (1 << 2) // IRQ disable
#define FLAG_D (1 << 3) // Decimal mode (BCD)
#define FLAG_B (1 << 4) // Break (only when pushed)
#define FLAG_U (1 << 5) // Unused, always 1
#define FLAG_V (1 << 6) // Signed overflow
#define FLAG_N (1 << 7) // Negative (bit 7)

#define BIT_0 0x01 // Lowest bit
#define BIT_7 0x80 // Highest bit (sign)

#define CC_MASK 0b11   // Opcode bits 1-0: group
#define BBB_MASK 0b111 // Opcode bits 4-2: addressing mode

#define GROUP_0 0b00 // BIT STY LDY CPY CPX
#define GROUP_1 0b01 // ORA AND EOR ADC STA LDA CMP SBC
#define GROUP_2 0b10 // ASL ROL LSR ROR STX LDX DEC INC

#define BRANCH_MASK 0b00011111    // Low 5 bits of opcode
#define BRANCH_PATTERN 0b00010000 // Branches: xxy10000
#define BRANCH_FLAG 0b11000000    // xx: 0=N, 1=V, 2=C, 3=Z
#define BRANCH_COND 0b00100000    // y: expected flag value

#define RESET_SP 0xFD // SP after reset (0 - 3)

#define NMI_VEC 0xFFFA   // NMI vector address
#define RESET_VEC 0xFFFC // Reset vector address
#define IRQ_VEC 0xFFFE   // IRQ/BRK vector address

typedef struct
{
    uint8_t A;
    uint8_t X, Y;
    uint8_t S;
    uint16_t PC;
    uint8_t P;
} CPU;

static uint8_t rom[ROM_SIZE_MAX];
static size_t rom_size;
static uint8_t ram[RAM_SIZE]; // RIOT RAM (128 bytes)

static size_t load_rom(const char *path)
{
    FILE *file = fopen(path, "rb");
    if (file == NULL)
    {
        fprintf(stderr, "Can't open ROM: %s\n", path);
        return 0;
    }
    size_t length = fread(rom, 1, sizeof rom, file); // Whole file, from offset 0
    fclose(file);
    printf("ROM loaded: %zu bytes\n", length);
    return length;
}

static uint8_t cart_read(uint16_t off) // off: 0x000-0xFFF
{
    if (rom_size == ROM_SIZE_2K)
        return rom[off & ROM_2K_MASK]; // 2K mirrored twice
    return rom[off];                   // 4K
}

static uint8_t bus_read(uint16_t addr)
{
    addr &= ADDR_MASK; // 13-bit address bus
    if (addr & ADDR_A12)
        return cart_read(addr & CART_MASK);
    if (!(addr & ADDR_A7))
        return 0; // TIA
    if (!(addr & ADDR_A9))
        return ram[addr & RAM_MASK]; // RAM
    return 0;                        // RIOT
}

static void bus_write(uint16_t addr, uint8_t value)
{
    addr &= ADDR_MASK; // 13-bit address bus
    if (addr & ADDR_A12)
    { // Cartridge (ROM)
        return;
    }
    if (!(addr & ADDR_A7))
    { // TIA
        return;
    }
    if (!(addr & ADDR_A9))
    { // RAM
        ram[addr & RAM_MASK] = value;
        return;
    }
}

static void update_nz_flags(CPU *cpu, uint8_t value)
{
    cpu->P &= ~(FLAG_N | FLAG_Z);        // Clear N and Z
    cpu->P |= value & FLAG_N;            // N = bit 7
    cpu->P |= (value == 0) ? FLAG_Z : 0; // Z if value=0
}

static void push(CPU *cpu, uint8_t value) // Write, then S--
{
    bus_write(STACK_BASE + cpu->S, value);
    cpu->S--;
}

static uint8_t pull(CPU *cpu) // S++, then read
{
    cpu->S++;
    return bus_read(STACK_BASE + cpu->S);
}

static void push_pc(CPU *cpu, uint16_t addr) // High byte first
{
    push(cpu, addr >> 8);
    push(cpu, addr & LOW_BYTE_MASK);
}

static void pull_pc(CPU *cpu) // Low byte first (reverse of push)
{
    uint8_t low = pull(cpu);
    uint8_t high = pull(cpu);

    cpu->PC = (high << 8) | low;
}

static void jump_absolute(CPU *cpu) // PC = 16-bit operand at PC+1
{
    cpu->PC = bus_read(cpu->PC + 1) | (bus_read(cpu->PC + 2) << 8);
}

static void branch(CPU *cpu, uint8_t flag, uint8_t expected)
{
    if (flag == expected)
    {
        int8_t offset = bus_read(cpu->PC + 1);
        cpu->PC += offset + 2;
    }
    else
    {
        cpu->PC += 2;
    }
}

static uint8_t fetch8(CPU *cpu) // Read at PC, then PC++
{
    return bus_read(cpu->PC++);
}

static uint16_t fetch16(CPU *cpu) // Little-endian: low byte first
{
    uint8_t low = fetch8(cpu);
    uint8_t high = fetch8(cpu);
    return ((uint16_t)high << 8) | low;
}

static uint16_t zero_page_indirect(CPU *cpu, uint8_t zp) // Address stored in page 0
{
    uint8_t low = bus_read(zp);
    uint8_t high = bus_read((uint8_t)(zp + 1));
    return ((uint16_t)high << 8) | low;
}

static uint16_t indexed_indirect(CPU *cpu) // (zp,X): add X, then read address
{
    uint8_t zp = (uint8_t)(fetch8(cpu) + cpu->X); // Stays in page 0
    return zero_page_indirect(cpu, zp);
}

static uint16_t indirect_indexed(CPU *cpu) // (zp),Y: read address, then add Y
{
    uint8_t zp = fetch8(cpu);
    return zero_page_indirect(cpu, zp) + cpu->Y;
}

static uint16_t absolute_x(CPU *cpu) // abs,X
{
    return fetch16(cpu) + cpu->X;
}

static uint16_t absolute_y(CPU *cpu) // abs,Y
{
    return fetch16(cpu) + cpu->Y;
}

static void compare(CPU *cpu, uint8_t reg, uint8_t value) // reg - value, not stored
{
    uint16_t result = (uint16_t)reg - value;

    cpu->P &= ~FLAG_C;
    if (reg >= value) // C = 1: no borrow
        cpu->P |= FLAG_C;

    update_nz_flags(cpu, (uint8_t)result);
}

static void adc(CPU *cpu, uint8_t value) // A = A + value + C
{
    uint16_t result = (uint16_t)cpu->A + value + ((cpu->P & FLAG_C) != 0);

    uint8_t out = (uint8_t)result;

    cpu->P &= ~(FLAG_C | FLAG_V);

    if (result > 0xFF) // Unsigned overflow
        cpu->P |= FLAG_C;

    if ((~(cpu->A ^ value) & (cpu->A ^ out) & BIT_7) != 0) // Same-sign inputs & different-sign output = sign changed
        cpu->P |= FLAG_V;

    cpu->A = out;
    update_nz_flags(cpu, cpu->A);
}

static void sbc(CPU *cpu, uint8_t value) // Use adc: A - M - !C == A + ~M + C
{
    adc(cpu, (uint8_t)~value);
}

static uint8_t asl_value(CPU *cpu, uint8_t value)
{
    cpu->P &= ~FLAG_C;

    if (value & BIT_7) // Bit 7 -> C
        cpu->P |= FLAG_C;

    value <<= 1;
    update_nz_flags(cpu, value);
    return value;
}

static uint8_t lsr_value(CPU *cpu, uint8_t value)
{
    cpu->P &= ~FLAG_C;

    if (value & BIT_0) // Bit 0 -> C
        cpu->P |= FLAG_C;

    value >>= 1;
    update_nz_flags(cpu, value);
    return value;
}

static uint8_t rol_value(CPU *cpu, uint8_t value)
{
    uint8_t carry = (cpu->P & FLAG_C) != 0; // Save old C first

    cpu->P &= ~FLAG_C;

    if (value & BIT_7) // Bit 7 -> C
        cpu->P |= FLAG_C;

    value = (uint8_t)((value << 1) | carry); // Old C -> bit 0
    update_nz_flags(cpu, value);
    return value;
}

static uint8_t ror_value(CPU *cpu, uint8_t value)
{
    uint8_t carry = (cpu->P & FLAG_C) ? BIT_7 : 0; // Save old C first

    cpu->P &= ~FLAG_C;

    if (value & BIT_0) // Bit 0 -> C
        cpu->P |= FLAG_C;

    value = (uint8_t)((value >> 1) | carry); // Old C -> bit 7
    update_nz_flags(cpu, value);
    return value;
}

static int execute_opcode(CPU *cpu)
{
    uint8_t op = bus_read(cpu->PC);

    if ((op & BRANCH_MASK) == BRANCH_PATTERN)
    {
        uint8_t xx = (op & BRANCH_FLAG) >> 6; // Which flag
        uint8_t y = (op & BRANCH_COND) >> 5;  // Expected value

        // "!= 0" turns each flag into 0 or 1
        switch (xx)
        {
            case 0b00: // N
                branch(cpu, (cpu->P & FLAG_N) != 0, y);
                break;
            case 0b01: // V
                branch(cpu, (cpu->P & FLAG_V) != 0, y);
                break;
            case 0b10: // C
                branch(cpu, (cpu->P & FLAG_C) != 0, y);
                break;
            case 0b11: // Z
                branch(cpu, (cpu->P & FLAG_Z) != 0, y);
                break;
        }

        return 1;
    }

    switch (op)
    {
        case 0x00:                               // BRK
            push_pc(cpu, cpu->PC + 2);           // Skips a padding byte
            push(cpu, cpu->P | FLAG_B | FLAG_U); // B=1 in pushed copy
            cpu->P |= FLAG_I;
            cpu->PC = bus_read(IRQ_VEC) | (bus_read(IRQ_VEC + 1) << 8);
            break;

        case 0x08:                               // PHP
            push(cpu, cpu->P | FLAG_B | FLAG_U); // B=1 in pushed copy
            cpu->PC++;
            break;

        case 0x18: // CLC
            cpu->P &= ~FLAG_C;
            cpu->PC++;
            break;

        case 0x20:                     // JSR
            push_pc(cpu, cpu->PC + 2); // Last byte of JSR
            jump_absolute(cpu);
            break;

        case 0x28:                                   // PLP
            cpu->P = (pull(cpu) & ~FLAG_B) | FLAG_U; // B ignored, U always 1
            cpu->PC++;
            break;

        case 0x38: // SEC
            cpu->P |= FLAG_C;
            cpu->PC++;
            break;

        case 0x40:
        { // RTI
            uint8_t p = pull(cpu);
            pull_pc(cpu); // No +1, unlike RTS
            cpu->P = (p & ~FLAG_B) | FLAG_U;
            break;
        }

        case 0x48: // PHA
            push(cpu, cpu->A);
            cpu->PC++;
            break;

        case 0x4C: // JMP abs
            jump_absolute(cpu);
            break;

        case 0x58: // CLI
            cpu->P &= ~FLAG_I;
            cpu->PC++;
            break;

        case 0x60: // RTS
            pull_pc(cpu);
            cpu->PC++; // Skip last JSR byte
            break;

        case 0x68: // PLA
            cpu->A = pull(cpu);
            update_nz_flags(cpu, cpu->A);
            cpu->PC++;
            break;

        case 0x6C:
        { // JMP (ind)
            uint16_t addr = bus_read(cpu->PC + 1) | (bus_read(cpu->PC + 2) << 8);
            uint8_t low = bus_read(addr);
            uint8_t high = bus_read((addr & HIGH_BYTE_MASK) | ((addr + 1) & LOW_BYTE_MASK)); // 6502 bug: no page carry

            cpu->PC = (high << 8) | low;
            break;
        }

        case 0x78: // SEI
            cpu->P |= FLAG_I;
            cpu->PC++;
            break;

        case 0x88: // DEY
            cpu->Y--;
            update_nz_flags(cpu, cpu->Y);
            cpu->PC++;
            break;

        case 0x8A: // TXA
            cpu->A = cpu->X;
            update_nz_flags(cpu, cpu->A);
            cpu->PC++;
            break;

        case 0x98: // TYA
            cpu->A = cpu->Y;
            update_nz_flags(cpu, cpu->A);
            cpu->PC++;
            break;

        case 0x9A:           // TXS
            cpu->S = cpu->X; // No flags, unlike TSX
            cpu->PC++;
            break;

        case 0xA8: // TAY
            cpu->Y = cpu->A;
            update_nz_flags(cpu, cpu->Y);
            cpu->PC++;
            break;

        case 0xAA: // TAX
            cpu->X = cpu->A;
            update_nz_flags(cpu, cpu->X);
            cpu->PC++;
            break;

        case 0xB8: // CLV
            cpu->P &= ~FLAG_V;
            cpu->PC++;
            break;

        case 0xBA: // TSX
            cpu->X = cpu->S;
            update_nz_flags(cpu, cpu->X);
            cpu->PC++;
            break;

        case 0xC8: // INY
            cpu->Y++;
            update_nz_flags(cpu, cpu->Y);
            cpu->PC++;
            break;

        case 0xCA: // DEX
            cpu->X--;
            update_nz_flags(cpu, cpu->X);
            cpu->PC++;
            break;

        case 0xD8: // CLD
            cpu->P &= ~FLAG_D;
            cpu->PC++;
            break;

        case 0xE8: // INX
            cpu->X++;
            update_nz_flags(cpu, cpu->X);
            cpu->PC++;
            break;

        case 0xEA: // NOP
            cpu->PC++;
            break;

        case 0xF8: // SED
            cpu->P |= FLAG_D;
            cpu->PC++;
            break;

        default:
        {
            uint8_t cc = op & CC_MASK;          // Group
            uint8_t bbb = (op >> 2) & BBB_MASK; // Addressing mode
            uint8_t aaa = op >> 5;              // Operation

            // Group 1: ORA AND EOR ADC STA LDA CMP SBC
            if (cc == GROUP_1)
            {
                // STA immediate is not a legal official opcode.
                if (aaa == 0b100 && bbb == 0b010)
                    return 0;

                cpu->PC++; // Skip opcode

                uint16_t addr = 0;
                uint8_t value = 0;

                switch (bbb)
                {
                    case 0: // (zp,X)
                        addr = indexed_indirect(cpu);
                        break;
                    case 1: // zp
                        addr = fetch8(cpu);
                        break;
                    case 2: // #imm: operand is the value
                        value = fetch8(cpu);
                        break;
                    case 3: // abs
                        addr = fetch16(cpu);
                        break;
                    case 4: // (zp),Y
                        addr = indirect_indexed(cpu);
                        break;
                    case 5:                                     // zp,X
                        addr = (uint8_t)(fetch8(cpu) + cpu->X); // Stays in page 0
                        break;
                    case 6: // abs,Y
                        addr = absolute_y(cpu);
                        break;
                    case 7: // abs,X
                        addr = absolute_x(cpu);
                        break;
                }

                if (aaa != 0b100 && bbb != 0b010) // Not STA, not #imm
                    value = bus_read(addr);

                switch (aaa)
                {
                    case 0: // ORA
                        cpu->A |= value;
                        update_nz_flags(cpu, cpu->A);
                        break;

                    case 1: // AND
                        cpu->A &= value;
                        update_nz_flags(cpu, cpu->A);
                        break;

                    case 2: // EOR
                        cpu->A ^= value;
                        update_nz_flags(cpu, cpu->A);
                        break;

                    case 3: // ADC
                        adc(cpu, value);
                        break;

                    case 4: // STA
                        bus_write(addr, cpu->A);
                        break;

                    case 5: // LDA
                        cpu->A = value;
                        update_nz_flags(cpu, cpu->A);
                        break;

                    case 6: // CMP
                        compare(cpu, cpu->A, value);
                        break;

                    case 7: // SBC
                        sbc(cpu, value);
                        break;
                }

                return 1;
            }

            // Group 2: ASL ROL LSR ROR STX LDX DEC INC
            if (cc == GROUP_2)
            {
                uint16_t addr = 0;
                uint8_t value = 0;
                int accumulator = 0; // 1 = operate on A

                // Validate the addressing modes before advancing PC.
                switch (aaa)
                {
                    case 0:
                    case 1:
                    case 2:
                    case 3:           // ASL ROL LSR ROR
                        if (bbb == 2) // A (accumulator)
                            accumulator = 1;
                        else if (bbb != 1 && bbb != 3 &&
                                 bbb != 5 && bbb != 7) // zp, abs, zp,X, abs,X
                            return 0;
                        break;

                    case 4:                                   // STX
                        if (bbb != 1 && bbb != 3 && bbb != 5) // zp, abs, zp,Y
                            return 0;
                        break;

                    case 5: // LDX
                        if (bbb != 0 && bbb != 1 && bbb != 3 &&
                            bbb != 5 && bbb != 7) // #imm, zp, abs, zp,Y, abs,Y
                            return 0;
                        break;

                    case 6:
                    case 7: // DEC / INC
                        if (bbb != 1 && bbb != 3 &&
                            bbb != 5 && bbb != 7) // zp, abs, zp,X, abs,X
                            return 0;
                        break;
                }

                cpu->PC++; // Skip opcode

                if (accumulator)
                    value = cpu->A;
                else
                {
                    switch (bbb)
                    {
                        case 0: // Immediate, used by LDX
                            value = fetch8(cpu);
                            break;

                        case 1: // Zero page
                            addr = fetch8(cpu);
                            break;

                        case 3: // Absolute
                            addr = fetch16(cpu);
                            break;

                        case 5: // Zero page indexed
                            if (aaa == 4 || aaa == 5)
                                addr = (uint8_t)(fetch8(cpu) + cpu->Y);
                            else
                                addr = (uint8_t)(fetch8(cpu) + cpu->X);
                            break;

                        case 7: // Absolute indexed
                            if (aaa == 5)
                                addr = absolute_y(cpu);
                            else
                                addr = absolute_x(cpu);
                            break;
                    }

                    if (bbb != 0 && aaa != 4) // Not #imm, not STX
                        value = bus_read(addr);
                }

                switch (aaa)
                {
                    case 0: // ASL
                        value = asl_value(cpu, value);
                        break;

                    case 1: // ROL
                        value = rol_value(cpu, value);
                        break;

                    case 2: // LSR
                        value = lsr_value(cpu, value);
                        break;

                    case 3: // ROR
                        value = ror_value(cpu, value);
                        break;

                    case 4: // STX
                        bus_write(addr, cpu->X);
                        return 1; // Skip write-back below

                    case 5: // LDX
                        cpu->X = value;
                        update_nz_flags(cpu, cpu->X);
                        return 1; // Skip write-back below

                    case 6: // DEC
                        value--;
                        update_nz_flags(cpu, value);
                        break;

                    case 7: // INC
                        value++;
                        update_nz_flags(cpu, value);
                        break;
                }

                if (accumulator)
                    cpu->A = value;
                else
                    bus_write(addr, value); // Write result back

                return 1;
            }

            // Group 0: BIT STY LDY CPY CPX
            if (cc == GROUP_0)
            {
                uint16_t addr = 0;
                uint8_t value = 0;

                // Validate addressing modes before advancing PC.
                switch (aaa)
                {
                    case 1:                       // BIT
                        if (bbb != 1 && bbb != 3) // zp, abs
                            return 0;
                        break;

                    case 4:                                   // STY
                        if (bbb != 1 && bbb != 3 && bbb != 5) // zp, abs, zp,X
                            return 0;
                        break;

                    case 5: // LDY
                        if (bbb != 0 && bbb != 1 && bbb != 3 &&
                            bbb != 5 && bbb != 7) // #imm, zp, abs, zp,X, abs,X
                            return 0;
                        break;

                    case 6:
                    case 7:                                   // CPY / CPX
                        if (bbb != 0 && bbb != 1 && bbb != 3) // #imm, zp, abs
                            return 0;
                        break;

                    default: // aaa 0, 2, 3: no generic instruction
                        return 0;
                }

                cpu->PC++; // Skip opcode

                switch (bbb)
                {
                    case 0: // Immediate
                        value = fetch8(cpu);
                        break;

                    case 1: // Zero page
                        addr = fetch8(cpu);
                        break;

                    case 3: // Absolute
                        addr = fetch16(cpu);
                        break;

                    case 5: // Zero page,X
                        addr = (uint8_t)(fetch8(cpu) + cpu->X);
                        break;

                    case 7: // Absolute,X
                        addr = absolute_x(cpu);
                        break;
                }

                if (bbb != 0 && aaa != 4) // Not #imm, not STY
                    value = bus_read(addr);

                switch (aaa)
                {
                    case 1: // BIT
                        cpu->P &= ~(FLAG_N | FLAG_V | FLAG_Z);
                        cpu->P |= value & (FLAG_N | FLAG_V);
                        if ((cpu->A & value) == 0)
                            cpu->P |= FLAG_Z;
                        break;

                    case 4: // STY
                        bus_write(addr, cpu->Y);
                        break;

                    case 5: // LDY
                        cpu->Y = value;
                        update_nz_flags(cpu, cpu->Y);
                        break;

                    case 6: // CPY
                        compare(cpu, cpu->Y, value);
                        break;

                    case 7: // CPX
                        compare(cpu, cpu->X, value);
                        break;
                }

                return 1;
            }

            return 0;
        }
    }

    return 1;
}

int main(void)
{
    CPU cpu = {0};

    rom_size = load_rom("breakout.a26");
    if (rom_size == 0)
        return 1;
    if (rom_size != ROM_SIZE_2K && rom_size != ROM_SIZE_4K)
    {
        fprintf(stderr, "Unsupported ROM size: %zu bytes\n", rom_size);
        return 1;
    }

    cpu.S = RESET_SP;
    cpu.P = FLAG_U | FLAG_I; // State after reset
    cpu.PC = bus_read(RESET_VEC) | (bus_read(RESET_VEC + 1) << 8);
    printf("Reset vector: $%04X\n", cpu.PC);

    int running = 1;
    while (running)
    {
        running = execute_opcode(&cpu);
    }
    return 0;
}
