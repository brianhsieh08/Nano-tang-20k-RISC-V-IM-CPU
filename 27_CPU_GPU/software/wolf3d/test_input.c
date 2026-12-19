/* ===========================================================================
 *  test_input.c -- host unit tests for input.c packet parsing
 *
 *  Compile:
 *    gcc -I. -I.. test_input.c input.c -o test_input
 *    ./test_input
 *
 *  Covers:
 *    - complete 5-byte keyboard packets (0xFE + 4 payload)
 *    - complete 6-byte controller packets (0xFF + 5 payload)
 *    - keyboard button press and release
 *    - simultaneous movement keys
 *    - incomplete packets and recovery
 *    - sequence-number handling (incl. wrap-around)
 *    - bridge timeout clearing keyboard state
 * ==========================================================================*/
#include <stdio.h>
#include <string.h>
#include "input.h"
#include "game.h"

static int failures = 0;

#define CHECK(cond, msg) do {                                     \
    if (!(cond)) {                                                \
        printf("  FAIL: %s\n", msg);                              \
        failures++;                                               \
    } else {                                                      \
        printf("  ok: %s\n", msg);                                \
    }                                                             \
} while (0)

static void feed(in_state_t *s, const uint8_t *bytes, int n)
{
    int i;
    for (i = 0; i < n; i++)
        in_byte(s, bytes[i]);
}

/* ---- 1. complete 5-byte keyboard packet ------------------------------ */

static void test_keyboard_packet_complete(void)
{
    in_state_t s;
    uint8_t pkt[] = {0xFE, 10, 0x05, 0x00, 0x01};
    /* seq=10, mask_lo=0x05 (KB_W|KB_A), mask_hi=0x00, buttons=0x01 (FIRE) */

    printf("test: complete 5-byte keyboard packet\n");
    in_init(&s);
    feed(&s, pkt, sizeof pkt);

    CHECK(s.kb_mask == (KB_W | KB_A), "keyboard mask updated (W|A)");
    CHECK(s.pad.buttons == BTN_FIRE, "keyboard buttons = FIRE");
    CHECK(s.frames_quiet == 0, "frames_quiet reset");
    CHECK(s.have_seq == 1, "have_seq set");
    CHECK(s.last_seq == 10, "last_seq = 10");
    CHECK(s.pos == 0, "parser position reset after packet");
}

/* ---- 2. complete 6-byte controller packet ---------------------------- */

static void test_controller_packet_complete(void)
{
    in_state_t s;
    uint8_t pkt[] = {0xFF, 20, 127, 200, 50, 0x04};
    /* seq=20, fwd=0, strafe=73, turn=-77, buttons=START */

    printf("test: complete 6-byte controller packet\n");
    in_init(&s);
    feed(&s, pkt, sizeof pkt);

    CHECK(s.pad.fwd == 0, "controller fwd = 0");
    CHECK(s.pad.strafe == 73, "controller strafe = 73");
    CHECK(s.pad.turn == -77, "controller turn = -77");
    CHECK(s.pad.buttons == BTN_START, "controller buttons = START");
    CHECK(s.frames_quiet == 0, "frames_quiet reset");
    CHECK(s.have_seq == 1, "have_seq set");
    CHECK(s.last_seq == 20, "last_seq = 20");
    CHECK(s.pos == 0, "parser position reset after packet");
}

/* ---- 3. keyboard button press and release ---------------------------- */

static void test_keyboard_buttons_release(void)
{
    in_state_t s;
    uint8_t press[]  = {0xFE, 1, KB_W, 0x00, BTN_FIRE};
    uint8_t release[] = {0xFE, 2, 0x00, 0x00, 0x00};

    printf("test: keyboard button press and release\n");
    in_init(&s);

    feed(&s, press, sizeof press);
    CHECK(s.kb_mask == KB_W, "W pressed");
    CHECK(s.pad.buttons & BTN_FIRE, "FIRE pressed");

    feed(&s, release, sizeof release);
    CHECK(s.kb_mask == 0, "all keys released");
    CHECK(s.pad.buttons == 0, "buttons cleared on release");
}

/* ---- 4. simultaneous movement keys ----------------------------------- */

static void test_simultaneous_keys(void)
{
    in_state_t s;
    uint8_t pkt[] = {0xFE, 3,
                     (uint8_t)(KB_W | KB_D | KB_LEFT | KB_UP), 0x00, 0x00};

    printf("test: simultaneous movement keys\n");
    in_init(&s);
    feed(&s, pkt, sizeof pkt);

    CHECK(s.kb_mask == (KB_W | KB_D | KB_LEFT | KB_UP),
          "all four keys held simultaneously");
}

/* ---- 5. incomplete packet and recovery ------------------------------- */

static void test_incomplete_packet_recovery(void)
{
    in_state_t s;
    uint8_t partial[] = {0xFE, 1, 0x05};       /* sync + 2 of 4 payload bytes */
    uint8_t complete[] = {0xFF, 2, 127, 127, 127, 127, 0x00};

    printf("test: incomplete packet then resync\n");
    in_init(&s);

    /* partial keyboard packet: only 2 payload bytes, parser must wait */
    feed(&s, partial, sizeof partial);
    CHECK(s.pos == 3, "parser waits for remaining payload bytes");
    CHECK(s.kb_mask == 0, "mask not updated from incomplete packet");

    /* new sync aborts the partial packet and starts a controller packet */
    feed(&s, complete, sizeof complete);
    CHECK(s.pkt_sync == 0xFF, "resynced to controller packet");
    CHECK(s.frames_quiet == 0, "complete controller packet processed");
    CHECK(s.pos == 0, "parser position reset after controller packet");
}

/* ---- 6. sequence-number handling ------------------------------------- */

static void test_sequence_handling(void)
{
    in_state_t s;
    uint8_t pkt[] = {0xFE, 12, KB_W, 0x00, 0x00};

    printf("test: sequence-number handling\n");

    /* normal delta: last_seq=10, seq=12 -> 2 ticks */
    in_init(&s);
    s.have_seq = 1;
    s.last_seq = 10;
    s.pending_ticks = 0;
    feed(&s, pkt, sizeof pkt);
    CHECK(s.pending_ticks == 2, "sequence delta = 2 ticks");

    /* wrap-around: last_seq=254, seq=1 -> 1-254+255 = 2 ticks */
    in_init(&s);
    s.have_seq = 1;
    s.last_seq = 254;
    s.pending_ticks = 0;
    pkt[1] = 1;
    pkt[2] = KB_S;
    feed(&s, pkt, sizeof pkt);
    CHECK(s.pending_ticks == 2, "sequence wrap-around delta = 2 ticks");

    /* first packet ever: have_seq=0, no delta accumulated */
    in_init(&s);
    s.have_seq = 0;
    s.pending_ticks = 0;
    pkt[1] = 5;
    pkt[2] = KB_D;
    feed(&s, pkt, sizeof pkt);
    CHECK(s.pending_ticks == 0, "first packet: no delta");
    CHECK(s.have_seq == 1, "have_seq set after first packet");
    CHECK(s.last_seq == 5, "last_seq = 5");
}

/* ---- 7. bridge timeout clears keyboard state ------------------------- */

static void test_bridge_timeout_clears_keys(void)
{
    in_state_t s;
    uint8_t pkt[] = {0xFE, 1, KB_W | KB_D, 0x00, BTN_FIRE};
    int ticks;

    printf("test: bridge timeout clears keyboard state\n");
    in_init(&s);

    feed(&s, pkt, sizeof pkt);
    CHECK(s.kb_mask != 0, "keys set before timeout");
    CHECK(s.pad.buttons & BTN_FIRE, "FIRE set before timeout");

    /* simulate 30 frames without any packet */
    s.frames_quiet = IN_BRIDGE_TIMEOUT;
    ticks = in_frame_ticks(&s);

    CHECK(ticks == IN_FALLBACK_TICKS, "fallback ticks on timeout");
    CHECK(s.kb_mask == 0, "keyboard mask cleared on timeout");
    CHECK(s.pad.buttons == 0, "buttons cleared on timeout");
    CHECK(s.pad.fwd == 0 && s.pad.strafe == 0 && s.pad.turn == 0,
          "controller axes cleared on timeout");
    CHECK(s.have_seq == 0, "have_seq cleared on timeout");
    CHECK(s.pending_ticks == 0, "pending_ticks cleared on timeout");
}

/* ---- main ------------------------------------------------------------ */

int main(void)
{
    test_keyboard_packet_complete();
    test_controller_packet_complete();
    test_keyboard_buttons_release();
    test_simultaneous_keys();
    test_incomplete_packet_recovery();
    test_sequence_handling();
    test_bridge_timeout_clears_keys();

    if (failures) {
        printf("\n%d test(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll input tests passed\n");
    return 0;
}
