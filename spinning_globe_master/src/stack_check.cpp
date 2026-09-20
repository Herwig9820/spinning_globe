#include <stdint.h>
#include <avr/io.h>

extern uint8_t _end;
extern uint8_t __stack;

static const uint8_t STACK_CANARY = 0xC5;

// ========== initialise RAM between end of .bss segment and start of stack (which is end of RAM on AVR) ===========

// heap starts at end of .bss; stack grows downward from end of RAM
 
// Runs before the C runtime initialises .data/.bss, so it must be naked
// and written in asm — there is no usable stack frame yet.
 
// MUST be in a .cpp file (not the .ino file)
void stackPaint(void) __attribute__((naked, used, section(".init1")));

void stackPaint(void) {
    __asm volatile (
    "    ldi r30, lo8(_end)\n"
        "    ldi r31, hi8(_end)\n"
        "    ldi r24, lo8(0xc5)\n"
        "    ldi r25, hi8(__stack)\n"
        "    rjmp .cmp\n"
        ".loop:\n"
        "    st Z+, r24\n"
        ".cmp:\n"
        "    cpi r30, lo8(__stack)\n"
        "    cpc r31, r25\n"
        "    brlo .loop\n"
        "    breq .loop\n"
        ::
        );
}


// ========== returns number of bytes never touched by stack or heap since reset ('stack high-water mark') ==========

uint16_t stackUnused(void) {
    const uint8_t* p = &_end;
    const uint8_t* const limit = (const uint8_t*)RAMEND;
    uint16_t count = 0;
    while (p < limit && *p == STACK_CANARY) { p++; count++; }
    return count;
}   