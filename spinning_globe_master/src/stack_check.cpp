/*
==================================================================================================
Floating and spinning earth globe
---------------------------------
Copyright 2019, 2026 Herwig Taveirne

Program written and tested for classic (8-bit) Arduino Nano.

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.

See GitHub for more information and documentation: https://github.com/Herwig9820/spinning_globe

A complete description of this project can be found here:
https://www.instructables.com/Floating-and-Spinning-Earth-Globe/


Spinning globe extension: using the Wire interface to exchange messages with an Arduino nano esp32.
---------------------------------------------------------------------------------------------------
Include this line:
#define WITH_WIRE_COMM 1
An Arduino nano esp32, acting as a bridge, will control the spinning globe (changing settings, checking states)
over WiFi, e.g. using MQTT.

Note that, if the program is compiled with this option enabled, hardware buttons and LCD (connector SV2)...
...will be inoperable (switches are still functioning). USB terminal is not used except for a welcome message.

===============================================================================================
*/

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