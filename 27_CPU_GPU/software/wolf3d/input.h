/* ===========================================================================
 *  input.h -- turn the bytes from the PC into game input and game time
 * ---------------------------------------------------------------------------
 *  Two kinds of sender share the USB serial link:
 *
 *  1. tools/pad_bridge.py (game controller), about 60 packets a second:
 *
 *         0xFF  seq  fwd  strafe  turn  buttons
 *
 *     fwd/strafe/turn are 0..254 with 127 = centre (the game sees value-127),
 *     buttons is BTN_* from game.h, and seq is the bridge's clock in 1/60 s
 *     ticks, counting 0..254 and wrapping.  0xFF never appears inside a
 *     packet, so a lost byte only costs that one packet: the parser resyncs
 *     at the next 0xFF.
 *
 *     The packets carry the controller's STATE (how far each stick is
 *     pushed), not "one key press per step", so nothing piles up when a frame
 *     is slow, and seq says how much time really passed, so the game runs at
 *     real speed whatever the frame rate.
 *
 *  2. tools/key_bridge.py (keyboard), one packet on every KEYDOWN/KEYUP
 *     plus a periodic heartbeat:
 *
 *         0xFE  seq  keymask_lo  keymask_hi  buttons
 *
 *     keymask is a 16-bit bitmask of currently held keys (KB_* below),
 *     buttons is BTN_FIRE | BTN_START, and seq is the bridge's clock in
 *     1/60 s ticks.  0xFE never appears inside a packet.
 *
 *     Because every packet carries the FULL current state, holding a key
 *     really is continuous movement: the game reads the live bitmask each
 *     tick and stops the instant the key is released and the next packet
 *     arrives.  A heartbeat (resending the whole state ~60 times a second)
 *     means a dropped packet never sticks a key.
 *
 *  Without either bridge the game assumes IN_FALLBACK_TICKS ticks per frame;
 *  raw terminal key presses set bits that clear on bridge timeout.
 * ==========================================================================*/
#ifndef INPUT_H
#define INPUT_H

#include <stdint.h>
#include "game.h"

/* Keyboard bitmask bits (0xFE packets from tools/key_bridge.py). */
#define KB_W (1u << 0)     /* forward */
#define KB_S (1u << 1)     /* back */
#define KB_A (1u << 2)     /* strafe left */
#define KB_D (1u << 3)     /* strafe right */
#define KB_LEFT (1u << 4)  /* turn left */
#define KB_RIGHT (1u << 5) /* turn right */
#define KB_UP (1u << 6)    /* forward (arrow alt) */
#define KB_DOWN (1u << 7)  /* back (arrow alt) */

#define IN_MAX_TICKS 8       /* a very slow frame advances at most this */
#define IN_FALLBACK_TICKS 3  /* ticks per frame without the bridge      */
#define IN_BRIDGE_TIMEOUT 30 /* frames without a packet: bridge is gone */

/* Arrow-key turn deflection, out of the 127 full-stick range.  Was 90,
 * then 16, then 4, then 2 (too slow to aim).  Now 20 (~10x): holding an
 * arrow turns near full speed, while a short tap is still a fine adjust.
 * sat_add clamps at 127, so holding is instant max-turn, not a runaway. */
#define IN_TURN_STEP 200

typedef struct
{
    /* packet parser */
    uint8_t pkt[5];
    uint8_t pos;      /* bytes of the current packet seen, 0 = idle */
    uint8_t pkt_sync; /* 0xFF (controller) or 0xFE (keyboard)       */
    uint8_t esc;      /* escape sequence state (terminal fallback)  */
    uint8_t have_seq;
    uint8_t last_seq;
    uint16_t pending_ticks; /* time reported by packets since last frame  */
    uint16_t frames_quiet;  /* frames since the last packet               */

    g_input_t pad;    /* latest controller state (0xFF packets)     */
    uint16_t kb_mask; /* live keyboard bitmask (0xFE packets)       */
} in_state_t;

void in_init(in_state_t *s);
void in_byte(in_state_t *s, uint8_t b);      /* feed every received byte    */
int in_frame_ticks(in_state_t *s);           /* once per frame: ticks to run */
void in_tick(in_state_t *s, g_input_t *out); /* once per tick: input to use  */

#endif /* INPUT_H */
