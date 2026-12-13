/*
 * tetris_vs.c - Two-player Tetris with AI, PIC18F4520, XC8
 *
 * C port of tetris_vs_pic18f4520.asm. Same pins, same rules, same AI and the
 * same 212-byte UART frame, so pc/tetris_vs_monitor.html works unchanged.
 *
 *   Interrupt : Timer0 1 ms time base + UART TX interrupt (frame sender)
 *   Timer     : Timer0 1 ms, Timer2 as PWM time base
 *   PWM       : CCP1 / CCP2 drive one warning LED per player
 *   ADC       : potentiometer on AN0 sets the falling speed (600 ms .. 110 ms)
 *   UART      : 115200 8N1 frames to the PC display page
 *
 * Hardware
 *   RB0..RB4 : player 1  left / right / soft drop / hard drop / rotate
 *   RB5      : pause / resume / restart (shared)
 *              PORTB uses the internal pull-ups, buttons connect to GND
 *   RD0..RD4 : player 2  left / right / soft drop / hard drop / rotate
 *   RD5      : player 1 human <-> AI toggle
 *   RD6      : player 2 human <-> AI toggle
 *              PORTD has NO internal pull-ups: each RD pin needs 10k to +5V
 *   RA0/AN0  : 10k potentiometer wiper (ends to +5V and GND)
 *   RC2/CCP1 : player 1 LED (330R to GND)
 *   RC1/CCP2 : player 2 LED (330R to GND)  -> CONFIG CCP2MX = PORTC
 *   RC6/TX   : USB-TTL RXD
 *
 * UART frame, one frame per player, 212 bytes
 *   [0]      0xA5
 *   [1]      0x5A
 *   [2]      player 0 / 1
 *   [3..202] board 10 x 20, row 0 = top
 *            0 empty, 1 locked, 2 active piece, 3 garbage
 *   [203]    score high      [204] score low
 *   [205]    lines           [206] level
 *   [207]    state 0 running, 1 paused, 2 game over
 *   [208]    flags bit0 AI on, bit1 winner, bit2 under attack
 *   [209]    pending garbage rows
 *   [210]    gravity period in 10 ms units
 *   [211]    checksum = XOR of byte 0 .. 210
 *
 * Game rules
 *   7-bag randomiser (every 7 pieces contain each shape once), own seed per player.
 *   Score 100 / 300 / 500 / 800, level = clear events / 4 + 1 (max 10).
 *   Clearing 2 / 3 / 4 lines sends 1 / 2 / 4 garbage rows to the opponent.
 *   Own pending garbage is cancelled first. Garbage enters on the next lock.
 *
 * AI (runs on the PIC)
 *   One-ply exhaustive search: every rotation (4) x every column (12)
 *   is dropped, scored, and the cheapest placement wins.
 *     cost = 51*height + 36*holes + 18*bumpiness + 76*(4 - lines)
 *   The AI then "presses" one key every AI_TICKS x 10 ms.
 */

#pragma config OSC = INTIO67    // internal oscillator, RA6/RA7 are I/O
#pragma config FCMEN = OFF, IESO = OFF
#pragma config PWRT = ON, BOREN = OFF, BORV = 3
#pragma config WDT = OFF, WDTPS = 32768
#pragma config CCP2MX = PORTC   // CCP2 on RC1 (RB3 is a button)
#pragma config PBADEN = OFF     // RB0..RB4 digital at reset
#pragma config LPT1OSC = OFF
#pragma config MCLRE = OFF      // no 10k on pin 1; ICSP uses VPP
#pragma config STVREN = ON, LVP = OFF, XINST = OFF, DEBUG = OFF
#pragma config CP0 = OFF, CP1 = OFF, CP2 = OFF, CP3 = OFF, CPB = OFF, CPD = OFF
#pragma config WRT0 = OFF, WRT1 = OFF, WRT2 = OFF, WRT3 = OFF
#pragma config WRTC = OFF, WRTB = OFF, WRTD = OFF
#pragma config EBTR0 = OFF, EBTR1 = OFF, EBTR2 = OFF, EBTR3 = OFF, EBTRB = OFF

#include <xc.h>
#include <stdint.h>
#include <string.h>

#define _XTAL_FREQ   32000000UL

#define W            10
#define H            20
#define CELLS        (W * H)
#define FRAME_N      212        // UART frame length
#define AI_TICKS     5          // AI presses one key every 50 ms
#define DANGER_H     12         // stack height that starts LED blinking
#define MAX_GARBAGE  10         // pending garbage limit

#define SF_HB        0x01       // sysf : 100 ms heartbeat
#define SF_AI        0x02       // sysf : AI key tick
#define SF_G1        0x04       // sysf : player 1 gravity
#define SF_G2        0x08       // sysf : player 2 gravity

// key event bits (act1 / act2)
#define K_LEFT       0x01
#define K_RIGHT      0x02
#define K_SOFT       0x04
#define K_HARD       0x08
#define K_ROT        0x10
#define K_PAUSE      0x20       // act1 : pause      act2 : AI toggle player 1
#define K_AI2        0x40       //                   act2 : AI toggle player 2

enum { RUNNING = 0, PAUSED = 1, OVER = 2 };

/* ---------------- tables ---------------- */

static const int8_t kick_tab[5] = { 0, -1, 1, -2, 2 };
static const uint16_t score_tab[4] = { 100, 300, 500, 800 };

// 7 pieces x 4 rotations x 4 rows, bit0 = left column of the 4x4 box
static const uint8_t piece_table[7][4][4] = {
    { {0x00,0x0F,0x00,0x00}, {0x04,0x04,0x04,0x04}, {0x00,0x00,0x0F,0x00}, {0x02,0x02,0x02,0x02} }, // I
    { {0x06,0x06,0x00,0x00}, {0x06,0x06,0x00,0x00}, {0x06,0x06,0x00,0x00}, {0x06,0x06,0x00,0x00} }, // O
    { {0x02,0x07,0x00,0x00}, {0x04,0x0C,0x04,0x00}, {0x00,0x00,0x0E,0x04}, {0x00,0x02,0x03,0x02} }, // T
    { {0x06,0x03,0x00,0x00}, {0x04,0x0C,0x08,0x00}, {0x00,0x00,0x0C,0x06}, {0x00,0x01,0x03,0x02} }, // S
    { {0x03,0x06,0x00,0x00}, {0x08,0x0C,0x04,0x00}, {0x00,0x00,0x06,0x0C}, {0x00,0x02,0x03,0x01} }, // Z
    { {0x01,0x07,0x00,0x00}, {0x0C,0x04,0x04,0x00}, {0x00,0x00,0x0E,0x08}, {0x00,0x02,0x02,0x03} }, // J
    { {0x04,0x07,0x00,0x00}, {0x04,0x04,0x0C,0x00}, {0x00,0x00,0x0E,0x02}, {0x00,0x03,0x02,0x02} }, // L
};

/* ---------------- state ---------------- */

typedef struct {
    uint8_t  ptype;             // piece type 0..6 (I O T S Z J L)
    uint8_t  prot;              // rotation 0..3
    int8_t   px;                // box x (signed)
    uint8_t  py;                // box y
    uint16_t score;
    uint8_t  lines;
    uint8_t  clears;            // line clear events
    uint8_t  level;
    uint8_t  ai_on;             // 1 = AI plays
    uint8_t  ai_rot;            // AI target rotation
    int8_t   ai_x;              // AI target x
    uint8_t  ai_ok;             // 1 = target is valid for this piece
    uint8_t  gpend;             // incoming garbage rows
    uint8_t  bag;               // 7-bag used pieces
    uint16_t rng;               // 16-bit LFSR
} player_t;

typedef struct {                // key scanner, interrupt side only
    uint8_t last;               // previous sample
    uint8_t stab;               // debounced state
    uint8_t rl, rr, rd;         // auto repeat counters left / right / down
} keys_t;

static player_t pl[2];
static uint8_t  board[2][CELLS];
static uint8_t  txbuf[FRAME_N];

// interrupt side
static volatile uint8_t act1, act2;     // key events
static volatile uint8_t sysf;           // system events, see SF_xx
static volatile uint8_t tx_left;        // bytes left in the frame (0 = idle)
static volatile uint8_t grav_ms[2];     // gravity period, 10 ms units (written by main)
static volatile uint8_t atk[2];         // attack alarm timer, 10 ms units
static volatile uint8_t game_state;
static volatile uint8_t loser;          // 0 none, 1 player 1 lost, 2 player 2 lost
static volatile uint8_t hgt[2];         // stack height 0..20
static uint8_t *txp;
static keys_t   keys1, keys2;
static uint8_t  tick_ms, hb_cnt, ai_cnt, ftick, breath, duty_br;
static uint8_t  grav_cnt[2];
static uint8_t  blc[2] = { 1, 1 };      // LED blink countdown
static uint8_t  blon[2];                // LED blink phase

// main side
static uint8_t  cur_p;                  // player being processed
static player_t *P;                     // pl[cur_p]
static uint8_t  *B;                     // board[cur_p]
static uint8_t  snaps;                  // sysf snapshot
static uint8_t  dirty;                  // bit0 / bit1 : frame of player 1 / 2 must be sent
static uint8_t  last_tx;
static uint8_t  base_grav;              // gravity period from the knob
static uint8_t  seed = 0x5A;
static uint8_t  cells[4];               // board offsets of the 4 cells (get_cells)

/* ---------------- interrupt ---------------- */

static void scan_keys(keys_t *k, uint8_t raw, volatile uint8_t *act)
{
    // debounce (2 equal samples = 20 ms), press edges,
    // auto repeat for left / right / soft drop (first 80 ms, then every 30 ms)
    if (raw != k->last) {
        k->last = raw;                  // wait for a second equal sample
        return;
    }
    if (raw != k->stab) {
        *act |= (raw ^ k->stab) & raw;  // changed AND pressed = new press
        if (!(raw & K_LEFT))  k->rl = 0;
        if (!(raw & K_RIGHT)) k->rr = 0;
        if (!(raw & K_SOFT))  k->rd = 0;
        k->stab = raw;
    }
    if ((k->stab & K_LEFT)  && ++k->rl == 8) { k->rl = 5; *act |= K_LEFT; }
    if ((k->stab & K_RIGHT) && ++k->rr == 8) { k->rr = 5; *act |= K_RIGHT; }
    if ((k->stab & K_SOFT)  && ++k->rd == 8) { k->rd = 5; *act |= K_SOFT; }
}

// LEDs (PWM duty, PR2 = 255, 1.95 kHz)
//   running, safe        : breathing (duty follows a squared triangle, 2.56 s)
//   running, height >= 12: on / off blink, faster when higher
//   under attack         : fast blink for 1 s
//   paused               : dim
//   game over            : winner blinks, loser off
static uint8_t led_duty(uint8_t p)
{
    if (game_state == OVER)
        return (loser == p + 1) ? 0 : ((ftick & 0x20) ? 0xFF : 0);
    if (game_state != RUNNING)
        return 0x10;
    if (atk[p]) {
        atk[p]--;
        return (ftick & 0x04) ? 0xFF : 0;
    }
    if (hgt[p] < DANGER_H)
        return duty_br;
    if (--blc[p] == 0) {
        blc[p] = (uint8_t)((20 - hgt[p]) * 2 + 2);  // half period in ticks
        blon[p] ^= 1;
    }
    return blon[p] ? 0xFF : 0;
}

static void tick_10ms(void)
{
    uint8_t w;

    ftick++;
    if (++hb_cnt == 10) { hb_cnt = 0; sysf |= SF_HB; }
    if (++ai_cnt == AI_TICKS) { ai_cnt = 0; sysf |= SF_AI; }

    scan_keys(&keys1, (uint8_t)~PORTB & 0x3F, &act1);  // active low -> 1 = pressed
    scan_keys(&keys2, (uint8_t)~PORTD & 0x7F, &act2);

    // gravity countdown, only while running
    if (game_state == RUNNING) {
        if (--grav_cnt[0] == 0) { grav_cnt[0] = grav_ms[0]; sysf |= SF_G1; }
        if (--grav_cnt[1] == 0) { grav_cnt[1] = grav_ms[1]; sysf |= SF_G2; }
    }

    w = ++breath;
    if (w & 0x80)
        w = ~w;                         // triangle 0..127..0
    w <<= 1;                            // 0..254
    duty_br = (uint8_t)(((uint16_t)w * w) >> 8) + 2;   // square, never completely dark

    CCPR1L = led_duty(0);
    CCPR2L = led_duty(1);
}

void __interrupt() isr(void)
{
    // UART TX : send the next byte of the frame
    if (PIE1bits.TXIE && PIR1bits.TXIF) {
        TXREG = *txp++;
        if (--tx_left == 0)
            PIE1bits.TXIE = 0;          // frame finished
    }
    if (INTCONbits.TMR0IF) {
        INTCONbits.TMR0IF = 0;
        TMR0H = 0xE0;                   // 65536 - 8000 = 0xE0C0 -> 1 ms at 32 MHz
        TMR0L = 0xC0;
        if (++tick_ms == 10) {
            tick_ms = 0;
            tick_10ms();
        }
    }
}

/* ---------------- board helpers ---------------- */

static void select(uint8_t p)
{
    cur_p = p;
    P = &pl[p];
    B = board[p];
}

static void set_dirty(void)
{
    dirty |= (uint8_t)(1 << cur_p);
}

// cells of the current piece type with rotation rot at x / y.
// Returns 1 when a cell is outside the board.
static uint8_t get_cells(int8_t x, uint8_t y, uint8_t rot)
{
    const uint8_t *t = piece_table[P->ptype][rot & 3];
    uint8_t r, c, mask, nx, ny, n = 0;

    for (r = 0; r < 4; r++) {
        mask = t[r];
        for (c = 0; mask; c++, mask >>= 1) {
            if (!(mask & 1))
                continue;
            ny = y + r;
            if (ny >= H)
                return 1;
            nx = (uint8_t)(x + c);      // x = -1 is 0xFF, fails "< 10" too
            if (nx >= W)
                return 1;
            cells[n++] = ny * W + nx;
        }
    }
    return 0;
}

static uint8_t collision(int8_t x, uint8_t y, uint8_t rot)
{
    uint8_t i;

    if (get_cells(x, y, rot))
        return 1;
    for (i = 0; i < 4; i++)
        if (B[cells[i]])
            return 1;
    return 0;
}

static void stamp(int8_t x, uint8_t y, uint8_t rot, uint8_t val)
{
    uint8_t i;

    get_cells(x, y, rot);
    for (i = 0; i < 4; i++)
        B[cells[i]] = val;
}

static void calc_height(void)
{
    uint8_t i = 0;

    while (i < CELLS && !B[i])
        i++;
    hgt[cur_p] = H - i / W;
}

/* ---------------- random numbers : 16-bit Galois LFSR (taps 0xB400) ---------------- */

static uint8_t rand_byte(void)
{
    uint8_t i;

    for (i = 0; i < 8; i++) {
        if (P->rng & 1)
            P->rng = (P->rng >> 1) ^ 0xB400;
        else
            P->rng >>= 1;
    }
    return (uint8_t)P->rng;
}

static uint8_t rand10(void)
{
    uint8_t r;

    do
        r = rand_byte() & 0x0F;
    while (r >= 10);
    return r;
}

/* ---------------- game ---------------- */

static void player_lost(void)
{
    if (!loser)
        loser = cur_p + 1;
    game_state = OVER;
    dirty |= 0x03;
}

// 7-bag, every piece once per 7 pieces
static void spawn_piece(void)
{
    uint8_t t, m;

    if (P->bag == 0x7F)
        P->bag = 0;                     // bag empty -> refill
    for (;;) {
        t = rand_byte() & 0x07;
        if (t == 7)
            continue;                   // 7 is not a piece
        m = (uint8_t)(1 << t);
        if (!(P->bag & m))
            break;                      // not used in this bag yet
    }
    P->bag |= m;
    P->ptype = t;
    P->prot = 0;
    P->px = 3;
    P->py = 0;
    P->ai_ok = 0;                       // AI must plan the new piece
    if (collision(P->px, P->py, P->prot))
        player_lost();                  // no room -> this player loses
    set_dirty();
}

static uint8_t row_full(uint8_t row)
{
    const uint8_t *r = B + row * W;
    uint8_t c;

    for (c = 0; c < W; c++)
        if (!r[c])
            return 0;
    return 1;
}

// remove full rows (bottom up), update score, lines, level. Returns rows removed.
static uint8_t clear_lines(void)
{
    uint8_t row = H - 1, n = 0;
    uint16_t s;

    for (;;) {
        if (row_full(row)) {
            n++;
            memmove(B + W, B, row * W);     // rows above move down one
            memset(B, 0, W);
            continue;                       // same row again
        }
        if (row == 0)
            break;
        row--;
    }
    if (!n)
        return 0;

    if (P->clears != 255)
        P->clears++;
    P->level = (P->clears >> 2) + 1;        // level = clears / 4 + 1, max 10
    if (P->level > 10)
        P->level = 10;
    P->lines += n;
    s = P->score + score_tab[n - 1];
    P->score = (s < P->score) ? 0xFFFF : s; // saturate at 65535
    return n;
}

// 2 / 3 / 4 lines -> 1 / 2 / 4 garbage rows, cancel own pending first
static void attack(uint8_t n_lines)
{
    uint8_t send;
    player_t *opp;

    if (n_lines < 2)
        return;
    send = (n_lines == 4) ? 4 : n_lines - 1;
    if (P->gpend) {
        if (send < P->gpend) {
            P->gpend -= send;
            send = 0;
        } else {
            send -= P->gpend;
            P->gpend = 0;
        }
    }
    if (!send)
        return;
    opp = &pl[cur_p ^ 1];
    opp->gpend += send;
    if (opp->gpend > MAX_GARBAGE)
        opp->gpend = MAX_GARBAGE;
    atk[cur_p ^ 1] = 100;               // 1 s alarm on the opponent's LED
    dirty |= 0x03;
}

// push the board up by gpend rows and fill the bottom with garbage (value 3)
// that has one random hole per row
static void apply_garbage(void)
{
    uint8_t k = P->gpend, ofs = k * W, i, c, hole;
    uint8_t *row;

    P->gpend = 0;
    for (i = 0; i < ofs; i++)
        if (B[i]) {                     // blocks in the top k rows -> lose
            player_lost();
            return;
        }
    memmove(B, B + ofs, CELLS - ofs);
    row = B + CELLS - ofs;
    while (k--) {
        hole = rand10();
        for (c = 0; c < W; c++)
            *row++ = (c == hole) ? 0 : 3;
    }
}

// fix the piece, clear lines, attack, take garbage, next piece
static void lock_piece(void)
{
    stamp(P->px, P->py, P->prot, 1);
    attack(clear_lines());
    if (P->gpend)
        apply_garbage();
    if (game_state == RUNNING)          // not pushed out by garbage
        spawn_piece();
    calc_height();
    set_dirty();
}

static uint8_t try_move(int8_t dx)
{
    int8_t x = P->px + dx;

    if (collision(x, P->py, P->prot))
        return 0;
    P->px = x;
    set_dirty();
    return 1;
}

static uint8_t do_rotate(void)          // clockwise, kicks 0, -1, +1, -2, +2
{
    uint8_t nr, k;
    int8_t x;

    if (P->ptype == 1)
        return 0;                       // O piece
    nr = (P->prot + 1) & 3;
    for (k = 0; k < 5; k++) {
        x = P->px + kick_tab[k];
        if (!collision(x, P->py, nr)) {
            P->px = x;
            P->prot = nr;
            set_dirty();
            return 1;
        }
    }
    return 0;
}

static void soft_drop(void)             // one row down, lock when blocked
{
    if (collision(P->px, P->py + 1, P->prot)) {
        lock_piece();
        return;
    }
    P->py++;
    set_dirty();
}

static void hard_drop(void)
{
    uint8_t y = P->py;

    while (!collision(P->px, y + 1, P->prot))
        y++;
    P->py = y;
    lock_piece();
}

/* ---------------- ADC ---------------- */

// knob -> base gravity 60 .. 11 ticks (600 .. 110 ms)
static void read_knob(void)
{
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO)
        ;
    base_grav = 60 - (uint8_t)(((uint16_t)ADRESH * 50) >> 8);
}

// grav = max(10, base_grav - 5 * (level - 1))
static void update_grav(void)
{
    uint8_t d = 5 * (P->level - 1);

    grav_ms[cur_p] = (d > base_grav || base_grav - d < 10) ? 10 : base_grav - d;
}

/* ---------------- reset / pause ---------------- */

static void reset_game(void)
{
    uint8_t p;

    memset(board, 0, sizeof board);
    seed += TMR0L;                      // button timing adds randomness
    seed += 0x2F;
    game_state = RUNNING;
    loser = 0;
    atk[0] = atk[1] = 0;
    for (p = 0; p < 2; p++) {
        select(p);
        P->score = 0;
        P->lines = 0;
        P->clears = 0;
        P->gpend = 0;
        P->bag = 0;
        P->level = 1;
        // player 2 gets seed ^ 0x55, so an AI vs AI game does not mirror the
        // same board; high byte never 0, the LFSR stays alive
        P->rng = 0xA700 | (uint8_t)(p ? seed ^ 0x55 : seed);
        spawn_piece();
        calc_height();
    }
    select(0);
    grav_cnt[0] = grav_cnt[1] = 60;
    dirty |= 0x03;
}

static void do_pause(void)              // run -> pause -> run, over -> new game
{
    if (game_state == OVER) {
        reset_game();
        return;
    }
    game_state = (game_state == RUNNING) ? PAUSED : RUNNING;
    dirty |= 0x03;
}

/* ---------------- AI ---------------- */

static uint8_t rowfull[H];

// cost of the current board as if full rows were already removed
static uint16_t evaluate(void)
{
    uint8_t r, c, nfull = 0, agg = 0, holes = 0, bump = 0;
    uint8_t colh, prevh = 0, remain;
    const uint8_t *p;

    for (r = 0; r < H; r++)             // pass 1 : full rows
        nfull += (rowfull[r] = row_full(r));

    for (c = 0; c < W; c++) {           // pass 2 : columns
        remain = H - nfull;             // non-full rows from here to the bottom
        colh = 0;                       // 0 = no block seen yet
        p = B + c;
        for (r = 0; r < H; r++, p += W) {
            if (rowfull[r])
                continue;               // full rows do not count
            if (*p) {
                if (!colh)
                    colh = remain;      // first block: column height
            } else if (colh) {
                holes++;                // empty below a block = hole
            }
            remain--;
        }
        agg += colh;
        if (c)
            bump += (colh > prevh) ? colh - prevh : prevh - colh;
        prevh = colh;
    }
    return 51u * agg + 36u * holes + 18u * bump + 76u * (uint8_t)(4 - nfull);
}

// pick ai_rot / ai_x
static void ai_plan(void)
{
    uint16_t best = 0xFFFF, cost;
    uint8_t r, y;
    int8_t x;

    P->ai_rot = P->prot;                // fallback: drop where it is
    P->ai_x = P->px;
    for (r = 0; r < 4; r++) {
        for (x = -2; x < W; x++) {
            if (collision(x, P->py, r))
                continue;
            y = P->py;
            while (!collision(x, y + 1, r))
                y++;
            stamp(x, y, r, 1);          // place it for a moment
            cost = evaluate();
            stamp(x, y, r, 0);          // and remove it again
            if (cost < best) {
                best = cost;
                P->ai_rot = r;
                P->ai_x = x;
            }
        }
    }
    P->ai_ok = 1;
}

// rotate first, then move, then hard drop. Blocked -> drop now.
static void ai_step(void)
{
    if (!P->ai_ok)
        return;
    if (P->prot != P->ai_rot) {
        if (!do_rotate())
            hard_drop();
        return;
    }
    if (P->px == P->ai_x) {
        hard_drop();
        return;
    }
    if (!try_move(P->ai_x > P->px ? 1 : -1))
        hard_drop();
}

/* ---------------- main loop parts ---------------- */

static void process_player(uint8_t p, uint8_t act, uint8_t tog, uint8_t grav)
{
    select(p);
    if (tog) {                          // human <-> AI
        P->ai_on ^= 1;
        P->ai_ok = 0;
        set_dirty();
    }
    update_grav();
    if (game_state != RUNNING)
        return;

    if (P->ai_on) {
        if (!P->ai_ok)
            ai_plan();
        if (snaps & SF_AI)
            ai_step();
    } else {
        if (act & K_LEFT)  try_move(-1);
        if (act & K_RIGHT) try_move(1);
        if (act & K_ROT)   do_rotate();
        if (act & K_SOFT)  soft_drop();
        if ((act & K_HARD) && game_state == RUNNING)
            hard_drop();
    }
    if (grav && game_state == RUNNING)
        soft_drop();
}

static void build_frame(void)
{
    uint8_t i, flags = 0, sum = 0;

    txbuf[0] = 0xA5;
    txbuf[1] = 0x5A;
    txbuf[2] = cur_p;
    memcpy(txbuf + 3, B, CELLS);
    if (game_state != OVER && !get_cells(P->px, P->py, P->prot))
        for (i = 0; i < 4; i++)
            txbuf[3 + cells[i]] = 2;    // active piece = 2 in the frame
    txbuf[203] = (uint8_t)(P->score >> 8);
    txbuf[204] = (uint8_t)P->score;
    txbuf[205] = P->lines;
    txbuf[206] = P->level;
    txbuf[207] = game_state;
    if (P->ai_on & 1)
        flags |= 0x01;
    if (game_state == OVER && loser != cur_p + 1)
        flags |= 0x02;                  // game over and not the loser
    if (atk[cur_p])
        flags |= 0x04;
    txbuf[208] = flags;
    txbuf[209] = P->gpend;
    txbuf[210] = grav_ms[cur_p];
    for (i = 0; i < FRAME_N - 1; i++)
        sum ^= txbuf[i];
    txbuf[211] = sum;
}

// start the next frame when the sender is idle
static void tx_service(void)
{
    uint8_t p;

    if (tx_left || !dirty)
        return;
    if (dirty == 0x03)
        p = last_tx ^ 1;                // both dirty -> take turns
    else
        p = (dirty & 0x02) ? 1 : 0;
    last_tx = p;
    dirty &= (uint8_t)~(1 << p);
    select(p);
    build_frame();
    txp = txbuf;
    tx_left = FRAME_N;
    PIE1bits.TXIE = 1;                  // the interrupt sends the bytes
}

/* ---------------- main ---------------- */

static void init(void)
{
    OSCCON = 0x70;                      // internal oscillator, 8 MHz
    OSCTUNEbits.PLLEN = 1;              // 4x PLL -> 32 MHz
    __delay_ms(2);                      // PLL lock

    ADCON1 = 0x0E;                      // AN0 analog, the rest digital
    ADCON2 = 0x16;                      // left justified, 4 TAD, Fosc/64
    ADCON0 = 0x01;                      // channel 0, ADC on
    TRISA = 0xFF;
    TRISB = 0xFF;
    TRISD = 0xFF;                       // RD0..RD6 buttons (external pull-ups)
    INTCON2bits.RBPU = 0;               // PORTB pull-ups on
    TRISC = 0x80;                       // RC7 in, RC6 TX, RC1 / RC2 PWM out

    // PWM : Timer2 prescaler 16, PR2 = 255 -> 1.95 kHz
    PR2 = 255;
    CCPR1L = 0;
    CCPR2L = 0;
    CCP1CON = 0x0C;
    CCP2CON = 0x0C;
    T2CON = 0x06;

    // Timer0 : 16 bit, no prescaler, 1 ms
    T0CON = 0x88;
    TMR0H = 0xE0;
    TMR0L = 0xC0;
    INTCONbits.TMR0IF = 0;
    INTCONbits.TMR0IE = 1;

    // UART : 115200 8N1, BRG16 = 1, BRGH = 1, SPBRG = 68
    TXSTA = 0x24;                       // TXEN, BRGH
    RCSTA = 0x90;                       // SPEN, CREN
    BAUDCONbits.BRG16 = 1;
    SPBRGH = 0;
    SPBRG = 68;
}

void main(void)
{
    uint8_t snap1, snap2;

    init();
    read_knob();
    reset_game();

    INTCONbits.PEIE = 1;                // UART TX interrupt is a peripheral
    INTCONbits.GIE = 1;

    for (;;) {
        INTCONbits.GIE = 0;             // take the events atomically
        snap1 = act1;
        snap2 = act2;
        snaps = sysf;
        act1 = 0;
        act2 = 0;
        sysf = 0;
        INTCONbits.GIE = 1;

        if (snaps & SF_HB) {            // every 100 ms: knob + refresh frames
            read_knob();
            dirty |= 0x03;
        }
        if (snap1 & K_PAUSE)
            do_pause();

        process_player(0, snap1 & 0x1F, snap2 & K_PAUSE, snaps & SF_G1);
        tx_service();
        process_player(1, snap2 & 0x1F, snap2 & K_AI2, snaps & SF_G2);
        tx_service();
    }
}
