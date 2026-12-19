/* ===========================================================================
 *  input.c -- see input.h
 * ==========================================================================*/
#include "input.h"

void in_init(in_state_t *s)
{
    uint8_t *p = (uint8_t *)s;
    uint32_t i;

    for (i = 0; i < sizeof *s; i++)
        p[i] = 0;
    s->frames_quiet = IN_BRIDGE_TIMEOUT; /* no bridge until a packet */
}

static int8_t axis(uint8_t v)
{
    int r = (int)v - 127;

    return (int8_t)(r < -127 ? -127 : r > 127 ? 127
                                              : r);
}

/* Terminal fallback: set a bit in the keyboard bitmask for a key press.
 * There is no key-up over a raw serial terminal, so bits set here are
 * cleared by the bridge timeout in in_frame_ticks(). */
static void key_bit(in_state_t *s, uint8_t b)
{
    switch (b)
    {
    case 'w':
    case 'W':
        s->kb_mask |= KB_W;
        break;
    case 's':
    case 'S':
        s->kb_mask |= KB_S;
        break;
    case 'a':
    case 'A':
        s->kb_mask |= KB_A;
        break;
    case 'd':
    case 'D':
        s->kb_mask |= KB_D;
        break;
    default:
        break; /* other keys: ignore          */
    }
}

/* Final byte of an ESC [ x / ESC O x sequence: arrow keys set bits. */
static void arrow_key(in_state_t *s, uint8_t c)
{
    switch (c)
    {
    case 'A':
        s->kb_mask |= KB_UP;
        break; /* up    */
    case 'B':
        s->kb_mask |= KB_DOWN;
        break; /* down  */
    case 'C':
        s->kb_mask |= KB_RIGHT;
        break; /* right */
    case 'D':
        s->kb_mask |= KB_LEFT;
        break; /* left  */
    default:
        break; /* other sequences: ignore     */
    }
}

void in_byte(in_state_t *s, uint8_t b)
{
    if (b == 0xFFu || b == 0xFEu)
    { /* start of a packet, always */
        s->pos = 1;
        s->pkt_sync = b;
        s->esc = 0;
        return;
    }
    if (s->esc)
    { /* inside ESC ... sequence   */
        if (s->esc == 1)
        {
            if (b == '[' || b == 'O')
            {
                s->esc = 2;
                return;
            }
            s->esc = 0; /* just an ESC, not a sequence */
        }
        else
        {
            s->esc = 0;
            arrow_key(s, b);
            return;
        }
    }
    if (b == 0x1Bu)
    { /* ESC: start of a sequence;
       * can never be inside a packet */
        s->esc = 1;
        s->pos = 0;
        return;
    }
    if (s->pos == 0)
    { /* not in a packet: a key    */
        key_bit(s, b);
        return;
    }

    /* Collect a payload byte.  Packet length depends on the sync byte:
     *   0xFE keyboard packet:  sync + 4 payload (seq, mask_lo, mask_hi, buttons)
     *   0xFF controller packet: sync + 5 payload (seq, fwd, strafe, turn, buttons)
     * A new sync byte aborts any partial packet and resynchronises. */
    s->pkt[s->pos - 1] = b;
    ++s->pos;
    {
        uint8_t total = (s->pkt_sync == 0xFEu) ? 5u : 6u;
        if (s->pos < total)
            return;
    }
    s->pos = 0;

    if (s->pkt_sync == 0xFEu)
    {
        /* complete keyboard packet: seq keymask_lo keymask_hi buttons */
        uint8_t seq = s->pkt[0];
        uint16_t mask = (uint16_t)s->pkt[1] | ((uint16_t)s->pkt[2] << 8);
        uint8_t buttons = s->pkt[3] & (uint8_t)(BTN_FIRE | BTN_START);

        if (seq < 255u && s->have_seq)
        {
            int d = (int)seq - (int)s->last_seq;

            if (d < 0)
                d += 255;
            if (d > 60) /* bridge restarted / long gap */
                d = 1;
            s->pending_ticks = (uint16_t)(s->pending_ticks + d);
            if (s->pending_ticks > 600)
                s->pending_ticks = 600;
        }
        s->last_seq = seq;
        s->have_seq = 1;
        s->kb_mask = mask;        /* live state, no timers       */
        s->pad.buttons = buttons; /* keyboard fire / start       */
        s->frames_quiet = 0;
        return;
    }

    /* complete controller packet: seq fwd strafe turn buttons */
    {
        uint8_t seq = s->pkt[0];

        if (seq < 255u && s->have_seq)
        {
            int d = (int)seq - (int)s->last_seq;

            if (d < 0)
                d += 255;
            if (d > 60) /* bridge restarted / long gap */
                d = 1;
            s->pending_ticks = (uint16_t)(s->pending_ticks + d);
            if (s->pending_ticks > 600)
                s->pending_ticks = 600;
        }
        s->last_seq = seq;
        s->have_seq = 1;
    }
    s->pad.fwd = axis(s->pkt[1]);
    s->pad.strafe = axis(s->pkt[2]);
    s->pad.turn = axis(s->pkt[3]);
    s->pad.buttons = (uint8_t)(s->pkt[4] & (BTN_FIRE | BTN_RUN | BTN_START));
    s->frames_quiet = 0;
}

int in_frame_ticks(in_state_t *s)
{
    int n;

    if (s->frames_quiet >= IN_BRIDGE_TIMEOUT)
    {
        /* no bridge: forget its last state, assume a frame rate */
        s->pad.fwd = s->pad.strafe = s->pad.turn = 0;
        s->pad.buttons = 0;
        s->kb_mask = 0; /* clear any stuck keys        */
        s->have_seq = 0;
        s->pending_ticks = 0;
        return IN_FALLBACK_TICKS;
    }
    s->frames_quiet++;

    n = s->pending_ticks;
    s->pending_ticks = 0;
    return n > IN_MAX_TICKS ? IN_MAX_TICKS : n;
}

static int8_t sat_add(int8_t a, int8_t b)
{
    int r = (int)a + (int)b;

    return (int8_t)(r < -127 ? -127 : r > 127 ? 127
                                              : r);
}

void in_tick(in_state_t *s, g_input_t *out)
{
    *out = s->pad; /* controller state            */

    /* Keyboard bridge: live bitmask, combined with the controller state.
     * Movement/turning continues while a bit is set and stops the instant
     * it clears on key release — no countdown timers, no drift.           */
    if (s->kb_mask & KB_W)
        out->fwd = sat_add(out->fwd, 127);
    if (s->kb_mask & KB_S)
        out->fwd = sat_add(out->fwd, -127);
    if (s->kb_mask & KB_A)
        out->strafe = sat_add(out->strafe, -127);
    if (s->kb_mask & KB_D)
        out->strafe = sat_add(out->strafe, 127);
    if (s->kb_mask & KB_UP)
        out->fwd = sat_add(out->fwd, 127);
    if (s->kb_mask & KB_DOWN)
        out->fwd = sat_add(out->fwd, -127);
    if (s->kb_mask & KB_LEFT)
        out->turn = sat_add(out->turn, IN_TURN_STEP);
    if (s->kb_mask & KB_RIGHT)
        out->turn = sat_add(out->turn, -IN_TURN_STEP);
}
