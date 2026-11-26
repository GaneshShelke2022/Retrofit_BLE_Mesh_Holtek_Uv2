/*
 * =============================================================================
 * PROJECT      : 4 Switch BLE Mesh Node - Holtek BS86D12C Firmware
 * FILE         : 4swicthesNew.c
 * DEVICE       : Holtek BS86D12C
 * CLOCK        : 8 MHz
 * UART         : 9600 baud, 8N1, Full-Duplex
 *
 * PIN ASSIGNMENT:
 *   Inputs  (pull-up):  PB0=SW1, PB1=SW2, PB2=SW3, PB3=SW4
 *   Outputs (relay):    PB4=Relay1, PB5=Relay2, PB6=Relay3, PB7=Relay4
 *   UART TX : Holtek TX -> ESP32 GPIO20
 *   UART RX : ESP32 GPIO21 -> Holtek RX
 *   GND     : Common ground
 *
 * UART PACKET FORMAT (4 bytes):
 *   Byte 0 : 0xAA   (header)
 *   Byte 1 : Relay# (1-4)
 *   Byte 2 : State  (0=OFF, 1=ON)
 *   Byte 3 : CRC    = (Byte0 + Byte1 + Byte2) & 0xFF
 *
 * EXAMPLES:
 *   Relay2 ON  -> AA 02 01 AD
 *   Relay4 OFF -> AA 04 00 AE
 *
 * PROTOCOL RULES:
 *   - Switch press   : Toggle relay locally, send UART status update, no ACK expected.
 *   - ESP32 command  : Update relay locally, send UART ACK only (no re-broadcast).
 *   - This prevents endless UART feedback loops.
 *
 * SWITCH TYPE SUPPORT:
 *   Each debounced input change (press OR release, i.e. every physical
 *   transition) updates its relay. This naturally supports two switch types
 *   on the same inputs with no configuration:
 *     - Bell / momentary push button (normally released): press sets the
 *       relay ON, release sets it back OFF -> relay mirrors the button
 *       being held, exactly like a bell/buzzer.
 *     - Simple maintained mechanical switch: flipping ON sets the relay ON,
 *       flipping OFF sets the relay OFF -> relay simply follows the
 *       switch position.
 *
 *   FIX (mechanical-switch desync after app/UART command):
 *   Previously, each debounced transition *toggled* relay_state[i]
 *   (flipped whatever it currently was). That is fine as long as
 *   relay_state[i] always mirrors the physical switch position - but an
 *   app/UART command changes relay_state[i] WITHOUT moving the physical
 *   switch, so the two fall out of sync. Next time the switch was
 *   physically moved, the toggle would flip the relay to the WRONG state
 *   (e.g. app turns relay ON, then flipping the mechanical switch to ON
 *   would toggle the relay back OFF).
 *   Fix: each debounced transition now SETS relay_state[i] directly from
 *   the switch's new physical position (closed/pressed = ON) instead of
 *   toggling the previous relay_state[i]. For a bell/momentary button
 *   this produces the exact same sequence as before (press->ON,
 *   release->OFF), so that behavior is unchanged. For a maintained
 *   mechanical switch, the relay now always ends up matching the switch's
 *   physical position, so it can no longer be toggled to the wrong state
 *   by a prior app/UART command. See scan_switches().
 *
 *   Boot-time initialisation below reads each switch's physical position
 *   and seeds relay_state[] to match it, so a mechanical switch's relay is
 *   correct immediately after power-up, while a momentary bell button
 *   (normally released at boot) still starts OFF as before. No other
 *   behavior is changed.
 *
 * INTEGRATION:
 *   Works with ESP32-C3 BLE Mesh firmware (uart_driver + holtek_protocol + relay_manager).
 *   ESP32 firmware must NOT be modified.
 *
 * COMPILER : Holtek HT8 GCC (holtek-gcc v3.23 or later)
 * =============================================================================
 */

/* ============================================================
 * SYSTEM FREQUENCY - Must be defined before including header
 * ============================================================ */
#define _fsys 8000000UL

#include "BS86D12C.h"

/* ============================================================
 * PROTOCOL CONSTANTS
 * ============================================================ */
#define PACKET_HEADER   0xAAU   /* Fixed first byte of every packet           */
#define PACKET_LEN      4U      /* Total packet length in bytes                */
#define NUM_RELAYS      4U      /* Number of relay channels                    */

/* ============================================================
 * TIMING CONSTANTS
 * Calibrated for 8 MHz clock.
 * Each inner loop in _delay_ms iterates ~400 times per ms.
 * ============================================================ */
#define LOOP_PER_MS     400U
#define DEBOUNCE_MS     30U     /* Switch software debounce period (ms)        */
#define STARTUP_MS      400U    /* Startup stabilisation delay (ms)            */

/* ============================================================
 * RELAY STATE ARRAY
 * ONLY apply_outputs() is permitted to read relay_state[] and
 * drive PB4-PB7. All other code sets relay_state[] only.
 * ============================================================ */
static unsigned char relay_state[NUM_RELAYS]; /* 0=OFF, 1=ON for relays 1-4   */

/* ============================================================
 * SWITCH DEBOUNCE STATE
 * Non-blocking: updated on every 1-ms tick in scan_switches().
 * ============================================================ */
static unsigned char sw_raw_prev[NUM_RELAYS];   /* Previous raw pin reading    */
static unsigned char sw_debounce_cnt[NUM_RELAYS];/* Stable-low ms counter      */
static unsigned char sw_pressed[NUM_RELAYS];    /* Flag: press event pending   */

/* ============================================================
 * UART RX STATE MACHINE
 * Collects bytes one at a time (non-blocking) and sets a flag
 * when a valid, CRC-verified 4-byte packet is assembled.
 * ============================================================ */
static unsigned char rx_buf[PACKET_LEN];        /* Incoming packet assembly    */
static unsigned char rx_pos;                    /* Next byte index in rx_buf   */
static unsigned char rx_ready;                  /* 1 = valid packet in rx_buf  */

/* ============================================================
 * _delay_ms  -  Blocking millisecond delay
 *
 * Used only during initialisation and NOT inside the main
 * event loop.  Clears the watchdog timer on every ms tick.
 * ============================================================ */
static void _delay_ms(unsigned int ms)
{
    volatile unsigned int i, j;
    for (i = 0U; i < ms; i++)
    {
        _clrwdt();
        for (j = 0U; j < LOOP_PER_MS; j++);
    }
}

/* ============================================================
 * calculate_crc  -  Simple modulo-256 byte sum
 *
 * CRC = (Byte0 + Byte1 + Byte2) & 0xFF
 * Matches holtek_calculate_crc() on the ESP32 side.
 * ============================================================ */
static unsigned char calculate_crc(const unsigned char *data, unsigned char len)
{
    unsigned char sum = 0U;
    unsigned char i;
    for (i = 0U; i < len; i++)
    {
        sum = (unsigned char)(sum + data[i]);
    }
    return sum;
}

/* ============================================================
 * gpio_init  -  Configure port B direction and pull-ups
 *
 *  PB0-PB3 : Input, pull-up enabled  (switch inputs, active-low)
 *  PB4-PB7 : Output, initial value 0 (relays, all OFF at startup)
 * ============================================================ */

static void gpio_init(void)
{
    /* --- Switch inputs: set PBC bit = 1 (input), PBPU bit = 1 (pull-up) --- */
    _pbc0 = 1; _pbpu0 = 1;   /* PB0 -> SW1 */
    _pbc1 = 1; _pbpu1 = 1;   /* PB1 -> SW2 */
    _pbc2 = 1; _pbpu2 = 1;   /* PB2 -> SW3 */
    _pbc3 = 1; _pbpu3 = 1;   /* PB3 -> SW4 */

    /* --- Relay outputs: set PBC bit = 0 (output), PB bit = 0 (OFF) --- */
    _pbc4 = 0; _pb4 = 0;     /* PB4 -> Relay1 OFF */
    _pbc5 = 0; _pb5 = 0;     /* PB5 -> Relay2 OFF */
    _pbc6 = 0; _pb6 = 0;     /* PB6 -> Relay3 OFF */
    _pbc7 = 0; _pb7 = 0;     /* PB7 -> Relay4 OFF */
}

/* ============================================================
 * uart_init  -  Configure UART0 for 9600 baud, 8N1
 *
 * Baud rate formula (BRGH=1 high-speed mode):
 *   BRG = (Fsys / (16 * Baud)) - 1
 *   BRG = (8,000,000 / (16 * 9600)) - 1 = 51.08 -> 51
 *
 * Actual baud = 8,000,000 / (16 * (51+1)) = 9615 baud
 * Error = 0.16% (well within UART tolerance of ±2%)
 * ============================================================ */
static void uart_init(void)
{
    _brgh0   = 1;    /* High-speed baud rate mode                             */
    _brg0    = 51;   /* Baud rate divisor for 9600 baud at 8 MHz              */
    _stops0  = 0;    /* 1 stop bit                                             */
    _pren0   = 0;    /* No parity                                              */
    _uarten0 = 1;    /* Enable UART0                                           */
    _txen0   = 1;    /* Enable transmitter                                     */
    _rxen0   = 1;    /* Enable receiver                                        */
}

/* ============================================================
 * apply_outputs  -  Write relay_state[] to physical GPIO pins
 *
 * This is the ONLY function that drives PB4-PB7.
 * It is called after every relay state change.
 * ============================================================ */
static void apply_outputs(void)
{
    _pb4 = relay_state[0] ? 1 : 0;   /* Relay 1 */
    _pb5 = relay_state[1] ? 1 : 0;   /* Relay 2 */
    _pb6 = relay_state[2] ? 1 : 0;   /* Relay 3 */
    _pb7 = relay_state[3] ? 1 : 0;   /* Relay 4 */
}

/* ============================================================
 * send_packet  -  Transmit a 4-byte UART packet to ESP32
 *
 * Packet format:
 *   [0xAA] [relay_num 1-4] [state 0/1] [CRC]
 *
 * Blocks on each byte only until the TX buffer is free.
 * The watchdog is cleared while waiting to prevent resets.
 *
 * Parameters:
 *   relay_num : 1-based relay index (1 to 4)
 *   state     : 0 = OFF, 1 = ON
 * ============================================================ */
static void send_packet(unsigned char relay_num, unsigned char state)
{
    unsigned char pkt[PACKET_LEN];
    unsigned char i;

    /* Build packet */
    pkt[0] = PACKET_HEADER;
    pkt[1] = relay_num;
    pkt[2] = state;
    pkt[3] = calculate_crc(pkt, PACKET_LEN - 1U);

    /* Transmit each byte */
    for (i = 0U; i < PACKET_LEN; i++)
    {
        /* Wait until TX buffer is free; clear WDT while waiting */
        while (_txif0 == 0) { _clrwdt(); }
        _txr_rxr0 = pkt[i];
    }

    /*
     * Debug comment (no printf available on BS86D12C):
     * UART TX: AA [relay_num] [state] [CRC]
     */
}

/* ============================================================
 * receive_packet  -  Non-blocking UART RX byte collector
 *
 * Called on every main-loop tick. Reads one byte at a time
 * from the UART receive register only when _rxif0 is set.
 *
 * State machine:
 *   - Waiting for 0xAA header (rx_pos == 0)
 *   - Collecting remaining 3 bytes (rx_pos 1-3)
 *   - When 4 bytes collected, validates CRC and sets rx_ready
 *
 * Returns: 1 if a valid packet was just completed, else 0.
 *          (Caller should also check rx_ready.)
 * ============================================================ */
static unsigned char receive_packet(void)
{
    unsigned char byte_in;

    /* No byte available - return immediately */
    if (_rxif0 == 0)
    {
        return 0U;
    }

    /* Read the received byte (this clears _rxif0 on BS86D12C) */
    byte_in = _txr_rxr0;

    if (rx_pos == 0U)
    {
        /* Only start packet assembly on valid header */
        if (byte_in == PACKET_HEADER)
        {
            rx_buf[0] = byte_in;
            rx_pos    = 1U;
        }
        /* else: ignore stray bytes / noise */
    }
    else
    {
        rx_buf[rx_pos] = byte_in;
        rx_pos++;

        if (rx_pos == PACKET_LEN)
        {
            /* Full packet received - validate CRC */
            rx_pos = 0U;  /* Reset for next packet regardless of CRC outcome */

            if (rx_buf[3] == calculate_crc(rx_buf, PACKET_LEN - 1U))
            {
                rx_ready = 1U;   /* Signal valid packet to process_uart() */
                return 1U;
                /*
                 * Debug comment:
                 * UART RX: AA [rx_buf[1]] [rx_buf[2]] [rx_buf[3]] - CRC PASS
                 */
            }
            else
            {
                /*
                 * Debug comment:
                 * UART RX: CRC Error - Packet Dropped
                 */
                return 0U;
            }
        }
    }

    return 0U;
}

/* ============================================================
 * process_uart  -  Handle an assembled and validated command
 *
 * Called after receive_packet() sets rx_ready = 1.
 *
 * Actions:
 *   1. Extract relay index and desired state from rx_buf[].
 *   2. Update relay_state[].
 *   3. Call apply_outputs() to drive the GPIO pin.
 *   4. Send an ACK packet back (same format, reflects current state).
 *   5. Do NOT send a second unsolicited state update - this prevents
 *      the endless UART echo loop:
 *        Holtek->ESP32->Holtek->ESP32->...
 * ============================================================ */
static void process_uart(void)
{
    unsigned char relay_num;
    unsigned char state;
    unsigned char index;

    if (rx_ready == 0U)
    {
        return;
    }

    rx_ready = 0U;  /* Consume the packet */

    relay_num = rx_buf[1];   /* 1-based relay number */
    state     = rx_buf[2];   /* 0 or 1               */

    /* Validate relay number range */
    if ((relay_num < 1U) || (relay_num > NUM_RELAYS))
    {
        /*
         * Debug comment:
         * UART RX: Unknown relay number - Packet ignored
         */
        return;
    }

    index = relay_num - 1U;  /* Convert to 0-based array index */

    /* Update relay state and drive output */
    relay_state[index] = (state != 0U) ? 1U : 0U;
    apply_outputs();

    /*
     * Debug comment:
     * UART RX Relay[relay_num] [ON/OFF] - State applied
     */

    /*
     * Send ACK: reflect the current relay state back to ESP32.
     * This confirms execution but does NOT create a feedback loop
     * because the ESP32's relay_rx_task only applies state locally
     * and does NOT re-transmit when it receives an ACK.
     */
    send_packet(relay_num, relay_state[index]);

    /*
     * Debug comment:
     * UART ACK Relay[relay_num] [ON/OFF] sent
     */
}

/* ============================================================
 * scan_switches  -  Non-blocking 30 ms software debounce
 *
 * Called every 1 ms from the main loop tick.
 *
 * For each switch:
 *   - Reads the raw pin state (active-low with pull-up).
 *   - Counts consecutive ms of stable changed state (edge transition).
 *   - After DEBOUNCE_MS stable ms, registers a toggle event
 *     and updates the stable switch state.
 *   - On detected transition: sets relay_state directly from the new
 *     switch position, calls apply_outputs(), then sends a UART update
 *     packet to the ESP32.
 *
 * This same edge-triggered logic supports both switch types without any
 * extra configuration:
 *   - Bell / momentary push button: press = one transition -> relay set
 *     ON, release = the next transition -> relay set back OFF -> relay
 *     follows the button being held down.
 *   - Simple maintained mechanical switch: turning it ON = one transition
 *     -> relay set ON, turning it OFF = the next transition -> relay set
 *     OFF -> relay always follows the switch position.
 *
 * FIX: relay_state[i] is now SET directly from the debounced pin value
 * (raw[i]==0 -> ON) instead of being toggled from its previous value.
 * This produces identical results to the old toggle logic for a bell
 * button (since it only ever alternates press/release from a known
 * state), but it also means the relay can never be driven to the wrong
 * state if an app/UART command changed relay_state[i] since the last
 * physical switch transition - the switch always wins with its actual
 * physical position, which is exactly what a maintained mechanical
 * switch requires.
 *
 * Parameters:  none
 * ============================================================ */
static void scan_switches(void)
{
    unsigned char raw[NUM_RELAYS];
    unsigned char i;

    /* Sample all switch pins (active-low; pressed = 0, released = 1) */
    raw[0] = _pb0;
    raw[1] = _pb1;
    raw[2] = _pb2;
    raw[3] = _pb3;

    for (i = 0U; i < NUM_RELAYS; i++)
    {
        if (raw[i] != sw_raw_prev[i])
        {
            /* Pin state is different from last stable state - increment debounce */
            if (sw_debounce_cnt[i] < 0xFFU)
            {
                sw_debounce_cnt[i]++;
            }

            /* Exactly at debounce threshold - sync relay to new switch position */
            if (sw_debounce_cnt[i] == DEBOUNCE_MS)
            {
                /* Set relay state directly from the new debounced switch
                 * position (active-low: pin==0 -> closed/pressed -> ON).
                 * See FIX note above scan_switches(). */
                relay_state[i] = (raw[i] == 0U) ? 1U : 0U;

                /* Apply new state to GPIO */
                apply_outputs();

                /* Notify ESP32 via UART (1-based relay number) */
                send_packet((unsigned char)(i + 1U), relay_state[i]);

                /* Update stable state to current raw state */
                sw_raw_prev[i] = raw[i];
                sw_debounce_cnt[i] = 0U;
            }
        }
        else
        {
            /* State is same as last stable state, reset counter */
            sw_debounce_cnt[i] = 0U;
        }
    }
}

/* ============================================================
 * main  -  Application entry point
 *
 * Initialisation sequence:
 *   1. gpio_init()   - Set PB directions and pull-ups
 *   2. uart_init()   - Configure UART0 at 9600 baud 8N1
 *   3. relay_state[] - Seeded from the physical switch position at boot
 *                       (see note below), so a maintained mechanical
 *                       switch's relay is correct immediately at
 *                       power-up, while a momentary bell button (normally
 *                       released at boot) still starts OFF as before.
 *   4. apply_outputs() - Drive outputs to match the seeded relay_state[]
 *   5. _delay_ms(400) - Allow UART line and ESP32 to stabilise
 *   6. Initialise switch debounce state arrays
 *
 * Main loop (1 ms tick):
 *   - Clear watchdog timer
 *   - scan_switches()   : Check for local button presses
 *   - receive_packet()  : Poll UART RX for incoming bytes
 *   - process_uart()    : Execute valid received commands + ACK
 *   - _delay_ms(1)      : ~1 ms tick (innermost loop for timing)
 * ============================================================ */
void main(void)
{
    unsigned char i;
    unsigned char boot_raw[NUM_RELAYS]; /* Raw switch pin state read once at boot */

    /* ---- 1. GPIO Initialisation ---- */
    gpio_init();

    /* ---- 2. UART Initialisation ---- */
    uart_init();

    /*
     * ---- 3. Relay State - Seed from physical switch position at boot ----
     * Read each switch pin now (active-low: 0 = closed/pressed, 1 = open).
     * A closed/pressed input sets that relay ON, matching:
     *   - a mechanical switch left ON across a reboot, and
     *   - a bell push button, which is normally released (1) at boot
     *     anyway and so still starts OFF as before.
     */
    boot_raw[0] = _pb0;
    boot_raw[1] = _pb1;
    boot_raw[2] = _pb2;
    boot_raw[3] = _pb3;

    for (i = 0U; i < NUM_RELAYS; i++)
    {
        relay_state[i] = (boot_raw[i] == 0U) ? 1U : 0U;
    }

    /* ---- 4. Drive outputs to match relay_state (seeded from switches) ---- */
    apply_outputs();

    /* ---- 5. Startup stabilisation delay ---- */
    _delay_ms(STARTUP_MS);

    /* ---- Send BOOT Handshake packet to ESP32 ---- */
    send_packet(0xFF, 0x00);

    /* ---- 6. Initialise switch debounce state ---- */
    sw_raw_prev[0] = _pb0;
    sw_raw_prev[1] = _pb1;
    sw_raw_prev[2] = _pb2;
    sw_raw_prev[3] = _pb3;

    for (i = 0U; i < NUM_RELAYS; i++)
    {
        sw_debounce_cnt[i] = 0U;
        sw_pressed[i]      = 0U;
    }

    /* ---- Initialise UART RX state machine ---- */
    rx_pos   = 0U;
    rx_ready = 0U;

    /* ================================================================
     * MAIN EVENT LOOP
     *
     * Runs indefinitely.  Designed so that:
     *   - Local switches always work, even if ESP32 is disconnected.
     *   - UART commands from ESP32 update relays immediately.
     *   - No UART feedback loops can occur.
     * ================================================================ */
    while (1)
    {
        /* Clear watchdog timer on every iteration */
        _clrwdt();

        /* --- Prioritize UART: Process any pending UART bytes/packets immediately --- */
        while (_rxif0 != 0)
        {
            receive_packet();
            process_uart();
        }

        /* --- Scan all 4 switch inputs (non-blocking debounce) --- */
        scan_switches();

        /* --- Non-blocking 1 ms tick delay: polls UART RX constantly --- */
        volatile unsigned int j;
        for (j = 0U; j < LOOP_PER_MS; j++)
        {
            _clrwdt();
            if (_rxif0 != 0)
            {
                receive_packet();
                process_uart();
            }
        }
    }
}

