;==============================================================================
;  File    : tetris_vs_pic18f4520.asm
;  Project : 2026 Microprocessor Final Project - Two-player Tetris with AI
;  Target  : PIC18F4520, internal oscillator, 8 MHz + 4x PLL -> Fosc = 32 MHz
;  Tool    : MPLAB X IDE v5.20 + MPASM (absolute code, no linker needed)
;
;  Modules used
;    Interrupt : Timer0 (1 ms time base) + UART TX interrupt (frame sender)
;    Timer     : Timer0 1 ms, Timer2 as PWM time base
;    PWM       : CCP1 / CCP2 drive one warning LED per player
;    ADC       : potentiometer on AN0 sets the falling speed (600 ms .. 110 ms)
;    UART      : 115200 8N1 frames to the PC display page
;
;  Hardware
;    RB0..RB4 : player 1  left / right / soft drop / hard drop / rotate
;    RB5      : pause / resume / restart (shared)
;               PORTB uses the internal pull-ups, buttons connect to GND
;    RD0..RD4 : player 2  left / right / soft drop / hard drop / rotate
;    RD5      : player 1 human <-> AI toggle
;    RD6      : player 2 human <-> AI toggle
;               PORTD has NO internal pull-ups: each RD pin needs 10k to +5V
;    RA0/AN0  : 10k potentiometer wiper (ends to +5V and GND)
;    RC2/CCP1 : player 1 LED (330R to GND)
;    RC1/CCP2 : player 2 LED (330R to GND)  -> CONFIG CCP2MX = PORTC
;    RC6/TX   : USB-TTL RXD
;
;  UART frame, one frame per player, 212 bytes
;    [0]      0xA5
;    [1]      0x5A
;    [2]      player 0 / 1
;    [3..202] board 10 x 20, row 0 = top
;             0 empty, 1 locked, 2 active piece, 3 garbage
;    [203]    score high      [204] score low
;    [205]    lines           [206] level
;    [207]    state 0 running, 1 paused, 2 game over
;    [208]    flags bit0 AI on, bit1 winner, bit2 under attack
;    [209]    pending garbage rows
;    [210]    gravity period in 10 ms units
;    [211]    checksum = XOR of byte 0 .. 210
;
;  Game rules
;    7-bag randomiser (every 7 pieces contain each shape once), own seed per player.
;    Score 100 / 300 / 500 / 800, level = clear events / 4 + 1 (max 10).
;    Clearing 2 / 3 / 4 lines sends 1 / 2 / 4 garbage rows to the opponent.
;    Own pending garbage is cancelled first. Garbage enters on the next lock.
;
;  AI (runs on the PIC)
;    One-ply exhaustive search: every rotation (4) x every column (12)
;    is dropped, scored, and the cheapest placement wins.
;      cost = 51*height + 36*holes + 18*bumpiness + 76*(4 - lines)
;    (weights from Yiyuan Lee's Tetris AI, x100, written as a cost >= 0
;    so only unsigned 16-bit arithmetic is needed)
;    The AI then "presses" one key every AI_TICKS x 10 ms.
;==============================================================================

        LIST    P=18F4520
        #include <P18F4520.INC>

;------------------------------------------------------------------------------
; Configuration bits
;------------------------------------------------------------------------------
        CONFIG  OSC = INTIO67           ; internal oscillator, RA6/RA7 are I/O
        CONFIG  FCMEN = OFF
        CONFIG  IESO = OFF
        CONFIG  PWRT = ON
        CONFIG  BOREN = OFF
        CONFIG  BORV = 3
        CONFIG  WDT = OFF
        CONFIG  WDTPS = 32768
        CONFIG  CCP2MX = PORTC          ; CCP2 on RC1 (RB3 is a button)
        CONFIG  PBADEN = OFF            ; RB0..RB4 digital I/O at reset
        CONFIG  LPT1OSC = OFF
        CONFIG  MCLRE = OFF             ; no 10k on pin 1; ICSP uses VPP
        CONFIG  STVREN = ON
        CONFIG  LVP = OFF
        CONFIG  XINST = OFF
        CONFIG  DEBUG = OFF
        CONFIG  CP0 = OFF
        CONFIG  CP1 = OFF
        CONFIG  CP2 = OFF
        CONFIG  CP3 = OFF
        CONFIG  CPB = OFF
        CONFIG  CPD = OFF
        CONFIG  WRT0 = OFF
        CONFIG  WRT1 = OFF
        CONFIG  WRT2 = OFF
        CONFIG  WRT3 = OFF
        CONFIG  WRTC = OFF
        CONFIG  WRTB = OFF
        CONFIG  WRTD = OFF
        CONFIG  EBTR0 = OFF
        CONFIG  EBTR1 = OFF
        CONFIG  EBTR2 = OFF
        CONFIG  EBTR3 = OFF
        CONFIG  EBTRB = OFF

;------------------------------------------------------------------------------
; Constants
;------------------------------------------------------------------------------
FRAME_N         EQU d'212'      ; UART frame length
AI_TICKS        EQU d'5'        ; AI presses one key every 50 ms
DANGER_H        EQU d'12'       ; stack height that starts LED blinking
MAX_GARBAGE     EQU d'10'       ; pending garbage limit
SF_HB           EQU 0           ; sysf bit : 100 ms heartbeat
SF_AI           EQU 1           ; sysf bit : AI key tick
SF_G1           EQU 2           ; sysf bit : player 1 gravity
SF_G2           EQU 3           ; sysf bit : player 2 gravity

;------------------------------------------------------------------------------
; RAM map
;   0x000 - 0x0BF  variables (bank 0, BSR stays 0)
;   0x0C0 - 0x0D0  player 1 saved context
;   0x0D8 - 0x0E8  player 2 saved context
;   0x100 - 0x1C7  player 1 board (page aligned: FSR0H = page, FSR0L = cell)
;   0x200 - 0x2C7  player 2 board
;   0x300 - 0x3D3  UART frame buffer
;   0x400 - 0x413  AI scratch : full-row flags
;------------------------------------------------------------------------------
BOARD1          EQU 0x100
BOARD2          EQU 0x200
TXBUF           EQU 0x300
ROWFULL         EQU 0x400
CTX1            EQU 0x0C0
CTX2            EQU 0x0D8

        CBLOCK  0x000
        ; ---- interrupt side ----
tick_ms                 ; 1 ms counter 0..9
hb_cnt                  ; 10 ms counter 0..9 -> 100 ms heartbeat
ai_cnt                  ; 10 ms counter -> AI key tick
ftick                   ; free running 10 ms counter (LED blink phase)
breath                  ; breathing LED phase
duty_br                 ; breathing LED duty
isr_pl                  ; PRODL saved by the ISR
isr_ph                  ; PRODH saved by the ISR
k1_raw                  ; player 1 keys : raw sample (1 = pressed)
k1_last                 ;   previous sample
k1_stab                 ;   debounced state
k1_rl                   ;   auto repeat counters left / right / down
k1_rr
k1_rd
act1                    ; player 1 key events b0 L b1 R b2 soft b3 hard b4 rot b5 pause
k2_raw                  ; player 2 keys (same layout, b5 AI1 toggle, b6 AI2 toggle)
k2_last
k2_stab
k2_rl
k2_rr
k2_rd
act2
sysf                    ; system events, see SF_xx
grav_ms1                ; gravity period, 10 ms units (written by main)
grav_cnt1               ; gravity countdown (interrupt)
grav_ms2
grav_cnt2
blc1                    ; LED blink countdown
blon1                   ; LED blink phase bit0
blc2
blon2
tx_left                 ; bytes left in the frame being sent (0 = idle)
        ; ---- shared ----
game_state              ; 0 running, 1 paused, 2 game over
loser                   ; 0 none, 1 player 1 lost, 2 player 2 lost
h1                      ; stack height of player 1 (0..20)
h2
atk1                    ; attack alarm timer, 10 ms units
atk2
        ; ---- main loop ----
snap1                   ; snapshots of act1 / act2 / sysf
snap2
snaps
cur_p                   ; player being processed 0 / 1
cur_bh                  ; board page of cur_p (FSR high byte)
cur_act                 ; key events of cur_p
cur_tog                 ; b0 = toggle AI of cur_p
cur_grav                ; b0 = gravity step of cur_p
dirty                   ; b0 / b1 : frame of player 1 / 2 must be sent
last_tx                 ; player of the last sent frame
knob                    ; ADC result, 8 bit
base_grav               ; gravity period from the knob
seed                    ; game seed
chk_x                   ; piece test position (x is signed, -2..9)
chk_y
chk_rot
new_rot
kick_idx
tbl_ofs
t_r
t_c
t_mask
t_ny
t_nx
stamp_val
cell0                   ; board offsets of the 4 cells (get_cells)
cell1
cell2
cell3
row_idx
n_lines
n_send
shift_k
shift_ofs
tmpx
tmpy
rb_cnt
hole
checksum
        ; ---- AI ----
ai_r                    ; candidate rotation
ai_xx                   ; candidate x
best_l                  ; best cost so far
best_h
cost_l                  ; cost of this candidate
cost_h
e_agg                   ; aggregate height
e_holes                 ; holes
e_bump                  ; bumpiness
e_prevh                 ; height of the previous column
e_colh                  ; height of this column
e_remain                ; non-full rows from here to the bottom
e_nfull                 ; full rows
e_c
e_r
e_tmp
        ; ---- context of the player being processed (copied in / out) ----
c_ptype                 ; piece type 0..6 (I O T S Z J L)
c_prot                  ; rotation 0..3
c_px                    ; box x (signed)
c_py                    ; box y
c_score_h
c_score_l
c_lines
c_clears                ; line clear events
c_level
c_ai_on                 ; 1 = AI plays
c_ai_rot                ; AI target rotation
c_ai_x                  ; AI target x
c_ai_ok                 ; 1 = target is valid for this piece
c_gpend                 ; incoming garbage rows
c_bag                   ; 7-bag used pieces
c_rng_h                 ; 16-bit LFSR
c_rng_l
_vars_end
        ENDC

CTX_N           EQU c_rng_l - c_ptype + 1
OFS_GPEND       EQU c_gpend - c_ptype

        if _vars_end > CTX1
        error "variables overlap the context area"
        endif

;------------------------------------------------------------------------------
; Vectors
;------------------------------------------------------------------------------
        ORG     0x0000
        goto    main

        ORG     0x0008
        goto    HighInt

;------------------------------------------------------------------------------
; High priority interrupt (IPEN = 0, all sources come here)
; retfie FAST restores W, STATUS and BSR from the shadow registers.
; PROD is saved by hand because the LED code uses the multiplier.
; FSR2 belongs to the UART sender only; main never touches it.
;------------------------------------------------------------------------------
HighInt:
        movff   PRODL,isr_pl
        movff   PRODH,isr_ph

        ; ---- UART TX : send the next byte of the frame ----
        btfss   PIE1,TXIE
        bra     isr_timer
        btfss   PIR1,TXIF
        bra     isr_timer
        movf    POSTINC2,W
        movwf   TXREG
        decfsz  tx_left,F
        bra     isr_timer
        bcf     PIE1,TXIE               ; frame finished

isr_timer:
        btfss   INTCON,TMR0IF
        bra     isr_exit
        bcf     INTCON,TMR0IF
        movlw   0xE0                    ; 65536 - 8000 = 0xE0C0 -> 1 ms at 32 MHz
        movwf   TMR0H
        movlw   0xC0
        movwf   TMR0L
        incf    tick_ms,F
        movlw   d'10'
        cpfseq  tick_ms
        bra     isr_exit
        clrf    tick_ms
        call    tick_10ms

isr_exit:
        movff   isr_pl,PRODL
        movff   isr_ph,PRODH
        retfie  FAST

;------------------------------------------------------------------------------
; tick_10ms : heartbeat, AI tick, key scan, gravity, LEDs
;------------------------------------------------------------------------------
tick_10ms:
        incf    ftick,F
        incf    hb_cnt,F
        movlw   d'10'
        cpfseq  hb_cnt
        bra     t10_ai
        clrf    hb_cnt
        bsf     sysf,SF_HB

t10_ai:
        incf    ai_cnt,F
        movlw   AI_TICKS
        cpfseq  ai_cnt
        bra     t10_keys
        clrf    ai_cnt
        bsf     sysf,SF_AI

t10_keys:
        call    scan_p1
        call    scan_p2

        ; ---- gravity countdown, only while running ----
        movf    game_state,W
        bnz     t10_led
        decfsz  grav_cnt1,F
        bra     t10_g2
        movff   grav_ms1,grav_cnt1
        bsf     sysf,SF_G1
t10_g2:
        decfsz  grav_cnt2,F
        bra     t10_led
        movff   grav_ms2,grav_cnt2
        bsf     sysf,SF_G2

t10_led:
        call    led_breath
        call    led_p1
        call    led_p2
        return

;------------------------------------------------------------------------------
; scan_p1 / scan_p2 : debounce (2 equal samples = 20 ms), press edges,
; auto repeat for left / right / soft drop (first 80 ms, then every 30 ms)
;------------------------------------------------------------------------------
scan_p1:
        movf    PORTB,W
        andlw   0x3F                    ; RB0..RB5
        xorlw   0x3F                    ; active low -> 1 = pressed
        movwf   k1_raw
        xorwf   k1_last,W
        bz      s1_same
        movff   k1_raw,k1_last          ; wait for a second equal sample
        return
s1_same:
        movf    k1_raw,W
        xorwf   k1_stab,W               ; changed bits
        bz      s1_held
        andwf   k1_raw,W                ; changed AND pressed = new press
        iorwf   act1,F
        btfss   k1_raw,0
        clrf    k1_rl
        btfss   k1_raw,1
        clrf    k1_rr
        btfss   k1_raw,2
        clrf    k1_rd
        movff   k1_raw,k1_stab
s1_held:
        btfss   k1_stab,0
        bra     s1_right
        incf    k1_rl,F
        movlw   d'8'
        cpfseq  k1_rl
        bra     s1_right
        movlw   d'5'
        movwf   k1_rl
        bsf     act1,0
s1_right:
        btfss   k1_stab,1
        bra     s1_down
        incf    k1_rr,F
        movlw   d'8'
        cpfseq  k1_rr
        bra     s1_down
        movlw   d'5'
        movwf   k1_rr
        bsf     act1,1
s1_down:
        btfss   k1_stab,2
        return
        incf    k1_rd,F
        movlw   d'8'
        cpfseq  k1_rd
        return
        movlw   d'5'
        movwf   k1_rd
        bsf     act1,2
        return

scan_p2:
        movf    PORTD,W
        andlw   0x7F                    ; RD0..RD6
        xorlw   0x7F
        movwf   k2_raw
        xorwf   k2_last,W
        bz      s2_same
        movff   k2_raw,k2_last
        return
s2_same:
        movf    k2_raw,W
        xorwf   k2_stab,W
        bz      s2_held
        andwf   k2_raw,W
        iorwf   act2,F
        btfss   k2_raw,0
        clrf    k2_rl
        btfss   k2_raw,1
        clrf    k2_rr
        btfss   k2_raw,2
        clrf    k2_rd
        movff   k2_raw,k2_stab
s2_held:
        btfss   k2_stab,0
        bra     s2_right
        incf    k2_rl,F
        movlw   d'8'
        cpfseq  k2_rl
        bra     s2_right
        movlw   d'5'
        movwf   k2_rl
        bsf     act2,0
s2_right:
        btfss   k2_stab,1
        bra     s2_down
        incf    k2_rr,F
        movlw   d'8'
        cpfseq  k2_rr
        bra     s2_down
        movlw   d'5'
        movwf   k2_rr
        bsf     act2,1
s2_down:
        btfss   k2_stab,2
        return
        incf    k2_rd,F
        movlw   d'8'
        cpfseq  k2_rd
        return
        movlw   d'5'
        movwf   k2_rd
        bsf     act2,2
        return

;------------------------------------------------------------------------------
; LEDs (PWM duty = CCPRxL, PR2 = 255, 1.95 kHz)
;   running, safe        : breathing (duty follows a squared triangle, 2.56 s)
;   running, height >= 12: on / off blink, faster when higher
;   under attack         : fast blink for 1 s
;   paused               : dim
;   game over            : winner blinks, loser off
;------------------------------------------------------------------------------
led_breath:
        incf    breath,F
        movf    breath,W
        btfsc   WREG,7
        comf    WREG,W                  ; triangle 0..127..0
        addwf   WREG,W                  ; 0..254
        mulwf   WREG                    ; square for a softer look
        movf    PRODH,W
        addlw   d'2'                    ; never completely dark
        movwf   duty_br
        return

led_p1:
        movlw   d'2'
        cpfseq  game_state
        bra     l1_notover
        movlw   d'1'
        cpfseq  loser
        bra     l1_win
        clrf    CCPR1L                  ; player 1 lost
        return
l1_win:
        movlw   0xFF
        btfss   ftick,5
        movlw   0x00
        movwf   CCPR1L
        return
l1_notover:
        movf    game_state,W
        bz      l1_run
        movlw   0x10
        movwf   CCPR1L
        return
l1_run:
        movf    atk1,W
        bz      l1_noatk
        decf    atk1,F
        movlw   0xFF
        btfss   ftick,2
        movlw   0x00
        movwf   CCPR1L
        return
l1_noatk:
        movlw   DANGER_H
        cpfslt  h1                      ; skip if h1 < DANGER_H
        bra     l1_danger
        movff   duty_br,CCPR1L
        return
l1_danger:
        decfsz  blc1,F
        bra     l1_out
        movf    h1,W
        sublw   d'20'                   ; half period = (20 - h) * 2 + 2 ticks
        addwf   WREG,W
        addlw   d'2'
        movwf   blc1
        btg     blon1,0
l1_out:
        movlw   0xFF
        btfss   blon1,0
        movlw   0x00
        movwf   CCPR1L
        return

led_p2:
        movlw   d'2'
        cpfseq  game_state
        bra     l2_notover
        movlw   d'2'
        cpfseq  loser
        bra     l2_win
        clrf    CCPR2L
        return
l2_win:
        movlw   0xFF
        btfss   ftick,5
        movlw   0x00
        movwf   CCPR2L
        return
l2_notover:
        movf    game_state,W
        bz      l2_run
        movlw   0x10
        movwf   CCPR2L
        return
l2_run:
        movf    atk2,W
        bz      l2_noatk
        decf    atk2,F
        movlw   0xFF
        btfss   ftick,2
        movlw   0x00
        movwf   CCPR2L
        return
l2_noatk:
        movlw   DANGER_H
        cpfslt  h2
        bra     l2_danger
        movff   duty_br,CCPR2L
        return
l2_danger:
        decfsz  blc2,F
        bra     l2_out
        movf    h2,W
        sublw   d'20'
        addwf   WREG,W
        addlw   d'2'
        movwf   blc2
        btg     blon2,0
l2_out:
        movlw   0xFF
        btfss   blon2,0
        movlw   0x00
        movwf   CCPR2L
        return

;------------------------------------------------------------------------------
; Context switch : copy player cur_p into c_xxx (load) or back (store)
;------------------------------------------------------------------------------
load_ctx:
        lfsr    0, CTX1
        btfsc   cur_p,0
        lfsr    0, CTX2
        lfsr    1, c_ptype
        movlw   CTX_N
        movwf   tmpx
lc_loop:
        movff   POSTINC0,POSTINC1
        decfsz  tmpx,F
        bra     lc_loop
        movlw   HIGH(BOARD1)
        btfsc   cur_p,0
        movlw   HIGH(BOARD2)
        movwf   cur_bh
        return

store_ctx:
        lfsr    0, c_ptype
        lfsr    1, CTX1
        btfsc   cur_p,0
        lfsr    1, CTX2
        movlw   CTX_N
        movwf   tmpx
sc_loop:
        movff   POSTINC0,POSTINC1
        decfsz  tmpx,F
        bra     sc_loop
        return

set_dirty:
        movlw   0x01
        btfsc   cur_p,0
        movlw   0x02
        iorwf   dirty,F
        return

;------------------------------------------------------------------------------
; board_ptr0 / board_ptr1 : W = cell offset 0..199 of the current board
;------------------------------------------------------------------------------
board_ptr0:
        movwf   FSR0L
        movff   cur_bh,FSR0H
        return

board_ptr1:
        movwf   FSR1L
        movff   cur_bh,FSR1H
        return

;------------------------------------------------------------------------------
; get_cells : cells of piece c_ptype / chk_rot at chk_x, chk_y
; Writes the 4 board offsets to cell0..cell3.
; Returns W = 1 when a cell is outside the board, else W = 0.
; chk_x is signed: x = -1 is 0xFF, which fails the "< 10" test as well.
;------------------------------------------------------------------------------
get_cells:
        movf    c_ptype,W
        mullw   d'16'
        movff   PRODL,tbl_ofs
        movf    chk_rot,W
        andlw   0x03
        mullw   d'4'
        movf    PRODL,W
        addwf   tbl_ofs,W
        addlw   LOW(piece_table)
        movwf   TBLPTRL
        clrf    TBLPTRH
        clrf    TBLPTRU
        movlw   HIGH(piece_table)
        addwfc  TBLPTRH,F
        lfsr    1, cell0
        clrf    t_r
gc_row:
        tblrd   *+
        movf    TABLAT,W
        andlw   0x0F
        movwf   t_mask
        bz      gc_next_row
        clrf    t_c
gc_col:
        btfss   t_mask,0
        bra     gc_shift
        movf    chk_y,W
        addwf   t_r,W
        movwf   t_ny
        movlw   d'20'
        cpfslt  t_ny                    ; skip if row < 20
        retlw   1
        movf    chk_x,W
        addwf   t_c,W
        movwf   t_nx
        movlw   d'10'
        cpfslt  t_nx                    ; skip if column < 10
        retlw   1
        movf    t_ny,W
        mullw   d'10'
        movf    t_nx,W
        addwf   PRODL,W
        movwf   POSTINC1
gc_shift:
        incf    t_c,F
        bcf     STATUS,C
        rrcf    t_mask,F                ; next column, stop when no bits left
        bnz     gc_col
gc_next_row:
        incf    t_r,F
        movlw   d'4'
        cpfseq  t_r
        bra     gc_row
        retlw   0

;------------------------------------------------------------------------------
; collision : W = 1 when the piece at chk_x / chk_y / chk_rot does not fit
;------------------------------------------------------------------------------
collision:
        call    get_cells
        btfsc   WREG,0
        retlw   1
        lfsr    1, cell0
        movlw   d'4'
        movwf   t_r
col_loop:
        movf    POSTINC1,W
        call    board_ptr0
        movf    INDF0,W
        bnz     col_hit
        decfsz  t_r,F
        bra     col_loop
        retlw   0
col_hit:
        retlw   1

;------------------------------------------------------------------------------
; stamp : write W into the 4 cells of the piece at chk_x / chk_y / chk_rot
;------------------------------------------------------------------------------
stamp:
        movwf   stamp_val
        call    get_cells
        lfsr    1, cell0
        movlw   d'4'
        movwf   t_r
st_loop:
        movf    POSTINC1,W
        call    board_ptr0
        movff   stamp_val,INDF0
        decfsz  t_r,F
        bra     st_loop
        return

set_chk:
        movff   c_px,chk_x
        movff   c_py,chk_y
        movff   c_prot,chk_rot
        return

;------------------------------------------------------------------------------
; Piece movement. try_move / do_rotate return W = 1 on success.
;------------------------------------------------------------------------------
try_move:                               ; W = dx (+1 or -1)
        addwf   c_px,W
        movwf   chk_x
        movff   c_py,chk_y
        movff   c_prot,chk_rot
        call    collision
        btfsc   WREG,0
        retlw   0
        movff   chk_x,c_px
        call    set_dirty
        retlw   1

do_rotate:                              ; clockwise, kicks 0, -1, +1, -2, +2
        movlw   d'1'
        cpfseq  c_ptype
        bra     rot_go
        retlw   0                       ; O piece
rot_go:
        incf    c_prot,W
        andlw   0x03
        movwf   new_rot
        clrf    kick_idx
rot_loop:
        movf    kick_idx,W
        call    get_kick
        addwf   c_px,W
        movwf   chk_x
        movff   c_py,chk_y
        movff   new_rot,chk_rot
        call    collision
        btfss   WREG,0
        bra     rot_ok
        incf    kick_idx,F
        movlw   d'5'
        cpfseq  kick_idx
        bra     rot_loop
        retlw   0
rot_ok:
        movff   chk_x,c_px
        movff   new_rot,c_prot
        call    set_dirty
        retlw   1

get_kick:
        movwf   TBLPTRL
        clrf    TBLPTRH
        clrf    TBLPTRU
        movlw   LOW(kick_tab)
        addwf   TBLPTRL,F
        movlw   HIGH(kick_tab)
        addwfc  TBLPTRH,F
        tblrd   *
        movf    TABLAT,W
        return

soft_drop:                              ; one row down, lock when blocked
        movff   c_px,chk_x
        incf    c_py,W
        movwf   chk_y
        movff   c_prot,chk_rot
        call    collision
        btfsc   WREG,0
        bra     lock_piece
        incf    c_py,F
        call    set_dirty
        return

hard_drop:
        movff   c_px,chk_x
        movff   c_py,chk_y
        movff   c_prot,chk_rot
hd_loop:
        incf    chk_y,F
        call    collision
        btfss   WREG,0
        bra     hd_loop
        decf    chk_y,F
        movff   chk_y,c_py
        bra     lock_piece

;------------------------------------------------------------------------------
; lock_piece : fix the piece, clear lines, attack, take garbage, next piece
;------------------------------------------------------------------------------
lock_piece:
        call    set_chk
        movlw   0x01
        call    stamp
        call    clear_lines
        call    attack
        movf    c_gpend,W
        btfss   STATUS,Z
        call    apply_garbage
        movf    game_state,W
        bnz     lk_end                  ; pushed out by garbage
        call    spawn_piece
lk_end:
        call    calc_height
        call    set_dirty
        return

;------------------------------------------------------------------------------
; row_full : W = 1 when row row_idx has no empty cell
;------------------------------------------------------------------------------
row_full:
        movf    row_idx,W
        mullw   d'10'
        movf    PRODL,W
        call    board_ptr0
        movlw   d'10'
        movwf   t_c
rf_loop:
        movf    POSTINC0,W
        bz      rf_no
        decfsz  t_c,F
        bra     rf_loop
        retlw   1
rf_no:
        retlw   0

;------------------------------------------------------------------------------
; clear_lines : remove full rows (bottom up), n_lines = rows removed,
; update score, lines, level
;------------------------------------------------------------------------------
clear_lines:
        clrf    n_lines
        movlw   d'19'
        movwf   row_idx
cl_scan:
        call    row_full
        btfss   WREG,0
        bra     cl_up
        incf    n_lines,F
        movf    row_idx,W
        bz      cl_top
        movff   row_idx,shift_k
cl_shift_row:                           ; row k = row k-1, from row_idx up to 1
        movf    shift_k,W
        mullw   d'10'
        movf    PRODL,W
        movwf   shift_ofs
        addlw   0xF6                    ; source = destination - 10
        call    board_ptr0
        movf    shift_ofs,W
        call    board_ptr1
        movlw   d'10'
        movwf   tmpx
cl_shift_byte:
        movff   POSTINC0,POSTINC1
        decfsz  tmpx,F
        bra     cl_shift_byte
        decfsz  shift_k,F
        bra     cl_shift_row
cl_top:
        movlw   0x00
        call    board_ptr0
        movlw   d'10'
        movwf   tmpx
cl_top_loop:
        clrf    POSTINC0
        decfsz  tmpx,F
        bra     cl_top_loop
        bra     cl_scan                 ; same row again
cl_up:
        movf    row_idx,W
        bz      cl_done
        decf    row_idx,F
        bra     cl_scan

cl_done:
        movf    n_lines,W
        bnz     cl_count
        return
cl_count:
        incfsz  c_clears,F              ; saturate at 255
        bra     cl_level
        setf    c_clears
cl_level:
        movf    c_clears,W              ; level = clears / 4 + 1, max 10
        rrncf   WREG,W
        rrncf   WREG,W
        andlw   0x3F                    ; drop the bits rotated in at the top
        addlw   d'1'
        movwf   c_level
        movlw   d'10'
        cpfsgt  c_level
        bra     cl_score
        movwf   c_level
cl_score:
        movf    n_lines,W
        addwf   c_lines,F
        decf    n_lines,W               ; 0..3 -> score table index
        addwf   WREG,W                  ; x2 bytes per entry
        movwf   TBLPTRL
        clrf    TBLPTRH
        clrf    TBLPTRU
        movlw   LOW(score_tab)
        addwf   TBLPTRL,F
        movlw   HIGH(score_tab)
        addwfc  TBLPTRH,F
        tblrd   *+
        movf    TABLAT,W
        addwf   c_score_l,F
        tblrd   *
        movf    TABLAT,W
        addwfc  c_score_h,F
        bnc     cl_exit
        setf    c_score_h               ; saturate at 65535
        setf    c_score_l
cl_exit:
        return

;------------------------------------------------------------------------------
; attack : 2 / 3 / 4 lines -> 1 / 2 / 4 garbage rows, cancel own pending first
;------------------------------------------------------------------------------
attack:
        clrf    n_send
        movlw   d'2'
        cpfslt  n_lines                 ; skip if n_lines < 2
        bra     atk_calc
        return
atk_calc:
        decf    n_lines,W
        movwf   n_send
        movlw   d'3'
        cpfseq  n_send
        bra     atk_cancel
        movlw   d'4'                    ; tetris sends 4
        movwf   n_send
atk_cancel:
        movf    c_gpend,W
        bz      atk_send
        cpfslt  n_send                  ; skip if n_send < pending
        bra     atk_all
        movf    n_send,W                ; pending -= send, nothing left to send
        subwf   c_gpend,F
        clrf    n_send
        bra     atk_send
atk_all:
        subwf   n_send,F                ; send -= pending, pending = 0
        clrf    c_gpend
atk_send:
        movf    n_send,W
        bnz     atk_go
        return
atk_go:
        lfsr    0, CTX2 + OFS_GPEND     ; opponent's pending counter
        btfsc   cur_p,0
        lfsr    0, CTX1 + OFS_GPEND
        movf    n_send,W
        addwf   INDF0,F
        movlw   MAX_GARBAGE
        cpfsgt  INDF0
        bra     atk_flash
        movwf   INDF0
atk_flash:
        movlw   d'100'                  ; 1 s alarm on the opponent's LED
        btfss   cur_p,0
        movwf   atk2
        btfsc   cur_p,0
        movwf   atk1
        movlw   0x03
        iorwf   dirty,F
        return

;------------------------------------------------------------------------------
; apply_garbage : push the board up by c_gpend rows and fill the bottom with
; garbage (value 3) that has one random hole per row.
;------------------------------------------------------------------------------
apply_garbage:
        movf    c_gpend,W
        movwf   tmpx                    ; k rows
        clrf    c_gpend
        mullw   d'10'
        movff   PRODL,shift_ofs         ; k * 10
        movlw   0x00                    ; blocks in the top k rows -> lose
        call    board_ptr0
        movff   shift_ofs,tmpy
ag_chk:
        movf    POSTINC0,W
        bnz     ag_lose
        decfsz  tmpy,F
        bra     ag_chk
        movf    shift_ofs,W             ; move everything up k rows
        call    board_ptr0
        movlw   0x00
        call    board_ptr1
        movf    shift_ofs,W
        sublw   d'200'
        movwf   tmpy
ag_move:
        movff   POSTINC0,POSTINC1
        decfsz  tmpy,F
        bra     ag_move
ag_row:                                 ; FSR1 is now at the first new row
        call    rand10
        movwf   hole
        clrf    t_c
ag_cell:
        movf    hole,W
        cpfseq  t_c
        bra     ag_fill
        clrf    POSTINC1
        bra     ag_next
ag_fill:
        movlw   d'3'
        movwf   POSTINC1
ag_next:
        incf    t_c,F
        movlw   d'10'
        cpfseq  t_c
        bra     ag_cell
        decfsz  tmpx,F
        bra     ag_row
        return
ag_lose:
        bra     player_lost

;------------------------------------------------------------------------------
; Random numbers : 16-bit Galois LFSR (taps 0xB400) per player
;------------------------------------------------------------------------------
rand_byte:
        movlw   d'8'
        movwf   rb_cnt
rb_loop:
        bcf     STATUS,C
        rrcf    c_rng_h,F
        rrcf    c_rng_l,F
        bnc     rb_next
        movlw   0xB4
        xorwf   c_rng_h,F
rb_next:
        decfsz  rb_cnt,F
        bra     rb_loop
        movf    c_rng_l,W
        return

rand10:                                 ; W = 0..9
        call    rand_byte
        andlw   0x0F
        movwf   hole
        movlw   d'10'
        cpfslt  hole
        bra     rand10
        movf    hole,W
        return

;------------------------------------------------------------------------------
; spawn_piece : 7-bag, every piece once per 7 pieces
;------------------------------------------------------------------------------
spawn_piece:
        movf    c_bag,W
        xorlw   0x7F
        btfsc   STATUS,Z
        clrf    c_bag                   ; bag empty -> refill
sp_pick:
        call    rand_byte
        andlw   0x07
        movwf   tmpx
        xorlw   0x07
        bz      sp_pick                 ; 7 is not a piece
        movlw   0x01                    ; tmpy = 1 << tmpx
        movwf   tmpy
        movf    tmpx,W
        bz      sp_mask
        movwf   t_r
sp_shift:
        rlncf   tmpy,F
        decfsz  t_r,F
        bra     sp_shift
sp_mask:
        movf    tmpy,W
        andwf   c_bag,W
        bnz     sp_pick                 ; already used in this bag
        movf    tmpy,W
        iorwf   c_bag,F
        movff   tmpx,c_ptype
        clrf    c_prot
        movlw   d'3'
        movwf   c_px
        clrf    c_py
        clrf    c_ai_ok                 ; AI must plan the new piece
        call    set_chk
        call    collision
        btfsc   WREG,0
        call    player_lost             ; no room -> this player loses
        call    set_dirty
        return

player_lost:
        movf    loser,W
        bnz     pl_set
        incf    cur_p,W
        movwf   loser
pl_set:
        movlw   d'2'
        movwf   game_state
        movlw   0x03
        iorwf   dirty,F
        return

;------------------------------------------------------------------------------
; calc_height : h1 / h2 = 20 - first non-empty row
;------------------------------------------------------------------------------
calc_height:
        movlw   0x00
        call    board_ptr0
        clrf    t_r
ch_row:
        movlw   d'10'
        movwf   t_c
ch_cell:
        movf    POSTINC0,W
        bnz     ch_found
        decfsz  t_c,F
        bra     ch_cell
        incf    t_r,F
        movlw   d'20'
        cpfseq  t_r
        bra     ch_row
ch_found:
        movf    t_r,W
        sublw   d'20'
        btfss   cur_p,0
        movwf   h1
        btfsc   cur_p,0
        movwf   h2
        return

;------------------------------------------------------------------------------
; ADC : knob -> base gravity 60 .. 11 ticks (600 .. 110 ms)
;------------------------------------------------------------------------------
read_knob:
        bsf     ADCON0,GO
rk_wait:
        btfsc   ADCON0,GO
        bra     rk_wait
        movf    ADRESH,W                ; left justified, 8 MSBs
        movwf   knob
        mullw   d'50'
        movf    PRODH,W                 ; knob * 50 / 256 = 0..49
        sublw   d'60'
        movwf   base_grav
        return

; grav = max(10, base_grav - 5 * (level - 1))
update_grav:
        decf    c_level,W
        mullw   d'5'
        movf    PRODL,W
        subwf   base_grav,W
        bnc     ug_min
        movwf   tmpx
        movlw   d'10'
        cpfslt  tmpx
        bra     ug_store
ug_min:
        movlw   d'10'
        movwf   tmpx
ug_store:
        movf    tmpx,W
        btfss   cur_p,0
        movwf   grav_ms1
        btfsc   cur_p,0
        movwf   grav_ms2
        return

;------------------------------------------------------------------------------
; reset_game : clear both boards, new seed
;------------------------------------------------------------------------------
reset_game:
        lfsr    0, BOARD1
        call    clear200
        lfsr    0, BOARD2
        call    clear200
        movf    TMR0L,W                 ; button timing adds randomness
        addwf   seed,F
        movlw   0x2F
        addwf   seed,F
        clrf    game_state
        clrf    loser
        clrf    atk1
        clrf    atk2
        clrf    cur_p
rg_player:
        call    load_ctx
        clrf    c_score_h
        clrf    c_score_l
        clrf    c_lines
        clrf    c_clears
        clrf    c_gpend
        clrf    c_bag
        movlw   d'1'
        movwf   c_level
        movf    seed,W                  ; player 2 gets seed ^ 0x55, so an AI vs AI
        btfsc   cur_p,0                 ; game does not mirror the same board
        xorlw   0x55
        movwf   c_rng_l
        movlw   0xA7                    ; never 0, LFSR stays alive
        movwf   c_rng_h
        call    spawn_piece
        call    calc_height
        call    store_ctx
        incf    cur_p,F
        btfss   cur_p,1                 ; until cur_p = 2
        bra     rg_player
        clrf    cur_p
        movlw   d'60'
        movwf   grav_cnt1
        movwf   grav_cnt2
        movlw   0x03
        iorwf   dirty,F
        return

clear200:
        movlw   d'200'
        movwf   tmpx
c200_loop:
        clrf    POSTINC0
        decfsz  tmpx,F
        bra     c200_loop
        return

do_pause:                               ; run -> pause -> run, over -> new game
        movf    game_state,W
        bz      dp_on
        movlw   d'2'
        cpfseq  game_state
        bra     dp_off
        bra     reset_game
dp_on:
        movlw   d'1'
        movwf   game_state
        bra     dp_end
dp_off:
        clrf    game_state
dp_end:
        movlw   0x03
        iorwf   dirty,F
        return

;------------------------------------------------------------------------------
; AI : ai_plan picks c_ai_rot / c_ai_x, ai_step presses one key
;------------------------------------------------------------------------------
ai_plan:
        setf    best_l
        setf    best_h
        movff   c_prot,c_ai_rot         ; fallback: drop where it is
        movff   c_px,c_ai_x
        clrf    ai_r
ap_rot:
        movlw   0xFE                    ; x = -2 .. 9
        movwf   ai_xx
ap_x:
        movff   ai_xx,chk_x
        movff   c_py,chk_y
        movff   ai_r,chk_rot
        call    collision
        btfsc   WREG,0
        bra     ap_next
ap_drop:
        incf    chk_y,F
        call    collision
        btfss   WREG,0
        bra     ap_drop
        decf    chk_y,F
        movlw   0x01                    ; place it for a moment
        call    stamp
        call    evaluate
        movlw   0x00                    ; and remove it again
        call    stamp
        movf    best_l,W                ; cost - best, borrow means better
        subwf   cost_l,W
        movf    best_h,W
        subwfb  cost_h,W
        bc      ap_next
        movff   cost_l,best_l
        movff   cost_h,best_h
        movff   ai_r,c_ai_rot
        movff   ai_xx,c_ai_x
ap_next:
        incf    ai_xx,F
        movlw   d'10'
        cpfseq  ai_xx
        bra     ap_x
        incf    ai_r,F
        movlw   d'4'
        cpfseq  ai_r
        bra     ap_rot
        movlw   0x01
        movwf   c_ai_ok
        return

; evaluate : cost of the current board as if full rows were already removed
evaluate:
        clrf    e_nfull                 ; ---- pass 1 : full rows ----
        lfsr    1, ROWFULL
        movlw   0x00
        call    board_ptr0
        clrf    e_r
ev_rf_row:
        movlw   d'10'
        movwf   e_c
        movlw   0x01
        movwf   e_tmp
ev_rf_cell:
        movf    POSTINC0,W
        btfsc   STATUS,Z
        clrf    e_tmp                   ; empty cell -> not full
        decfsz  e_c,F
        bra     ev_rf_cell
        movf    e_tmp,W
        movwf   POSTINC1
        addwf   e_nfull,F
        incf    e_r,F
        movlw   d'20'
        cpfseq  e_r
        bra     ev_rf_row

        clrf    e_agg                   ; ---- pass 2 : columns ----
        clrf    e_holes
        clrf    e_bump
        clrf    e_c
ev_col:
        movf    e_c,W
        call    board_ptr0
        lfsr    1, ROWFULL
        movf    e_nfull,W
        sublw   d'20'
        movwf   e_remain
        clrf    e_colh                  ; 0 = no block seen yet
        movlw   d'20'
        movwf   e_r
ev_cell:
        movf    POSTINC1,W
        bnz     ev_skip                 ; full rows do not count
        movf    INDF0,W
        bz      ev_empty
        movf    e_colh,W
        bnz     ev_dec
        movff   e_remain,e_colh         ; first block: column height
        bra     ev_dec
ev_empty:
        movf    e_colh,W
        btfss   STATUS,Z
        incf    e_holes,F               ; empty below a block = hole
ev_dec:
        decf    e_remain,F
ev_skip:
        movlw   d'10'
        addwf   FSR0L,F                 ; next row, same column
        decfsz  e_r,F
        bra     ev_cell
        movf    e_colh,W
        addwf   e_agg,F
        movf    e_c,W
        bz      ev_first
        movf    e_prevh,W
        subwf   e_colh,W                ; |h - previous h|
        bnn     ev_pos
        negf    WREG
ev_pos:
        addwf   e_bump,F
ev_first:
        movff   e_colh,e_prevh
        incf    e_c,F
        movlw   d'10'
        cpfseq  e_c
        bra     ev_col

        movf    e_agg,W                 ; ---- cost ----
        mullw   d'51'
        movff   PRODL,cost_l
        movff   PRODH,cost_h
        movf    e_holes,W
        mullw   d'36'
        movf    PRODL,W
        addwf   cost_l,F
        movf    PRODH,W
        addwfc  cost_h,F
        movf    e_bump,W
        mullw   d'18'
        movf    PRODL,W
        addwf   cost_l,F
        movf    PRODH,W
        addwfc  cost_h,F
        movf    e_nfull,W
        sublw   d'4'
        mullw   d'76'
        movf    PRODL,W
        addwf   cost_l,F
        movf    PRODH,W
        addwfc  cost_h,F
        return

; ai_step : rotate first, then move, then hard drop. Blocked -> drop now.
ai_step:
        movf    c_ai_ok,W
        btfsc   STATUS,Z
        return
        movf    c_prot,W
        xorwf   c_ai_rot,W
        bz      ai_move
        call    do_rotate
        btfss   WREG,0
        bra     hard_drop
        return
ai_move:
        movf    c_px,W
        xorwf   c_ai_x,W
        bnz     ai_shift                ; hard_drop is out of bz range
        bra     hard_drop
ai_shift:
        movf    c_px,W
        subwf   c_ai_x,W                ; target - x
        btfsc   WREG,7
        bra     ai_left
        movlw   0x01
        call    try_move
        btfss   WREG,0
        bra     hard_drop
        return
ai_left:
        movlw   0xFF
        call    try_move
        btfss   WREG,0
        bra     hard_drop
        return

;------------------------------------------------------------------------------
; process_player : one main loop pass for player cur_p
;------------------------------------------------------------------------------
process_player:
        call    load_ctx
        btfss   cur_tog,0
        bra     pp_mode_ok
        btg     c_ai_on,0               ; human <-> AI
        clrf    c_ai_ok
        call    set_dirty
pp_mode_ok:
        call    update_grav
        movf    game_state,W
        bnz     pp_done
        movf    c_ai_on,W
        bz      pp_human

        movf    c_ai_ok,W               ; ---- AI ----
        btfsc   STATUS,Z
        call    ai_plan
        btfsc   snaps,SF_AI
        call    ai_step
        bra     pp_grav

pp_human:                               ; ---- buttons ----
        btfss   cur_act,0
        bra     pp_h1
        movlw   0xFF
        call    try_move
pp_h1:
        btfss   cur_act,1
        bra     pp_h2
        movlw   0x01
        call    try_move
pp_h2:
        btfss   cur_act,4
        bra     pp_h3
        call    do_rotate
pp_h3:
        btfss   cur_act,2
        bra     pp_h4
        call    soft_drop
pp_h4:
        btfss   cur_act,3
        bra     pp_grav
        movf    game_state,W
        bnz     pp_done
        call    hard_drop

pp_grav:
        movf    game_state,W
        bnz     pp_done
        btfsc   cur_grav,0
        call    soft_drop
pp_done:
        call    store_ctx
        return

;------------------------------------------------------------------------------
; UART : start the next frame when the sender is idle
;------------------------------------------------------------------------------
tx_service:
        movf    tx_left,W
        btfss   STATUS,Z
        return                          ; still sending
        movf    dirty,W
        btfsc   STATUS,Z
        return
        movlw   0x03
        cpfseq  dirty
        bra     tx_one
        movf    last_tx,W               ; both dirty -> take turns
        xorlw   0x01
        bra     tx_pick
tx_one:
        movlw   0x00
        btfsc   dirty,1
        movlw   0x01
tx_pick:
        movwf   cur_p
        movwf   last_tx
        movlw   0xFE
        btfsc   cur_p,0
        movlw   0xFD
        andwf   dirty,F
        call    load_ctx
        call    build_frame
        lfsr    2, TXBUF
        movlw   FRAME_N
        movwf   tx_left
        bsf     PIE1,TXIE               ; the interrupt sends the bytes
        return

build_frame:
        lfsr    1, TXBUF
        movlw   0xA5
        movwf   POSTINC1
        movlw   0x5A
        movwf   POSTINC1
        movff   cur_p,POSTINC1
        movlw   0x00
        call    board_ptr0
        movlw   d'200'
        movwf   tmpx
bf_copy:
        movff   POSTINC0,POSTINC1
        decfsz  tmpx,F
        bra     bf_copy
        movlw   d'2'
        cpfseq  game_state
        call    overlay_piece
        lfsr    1, TXBUF + d'203'
        movff   c_score_h,POSTINC1
        movff   c_score_l,POSTINC1
        movff   c_lines,POSTINC1
        movff   c_level,POSTINC1
        movff   game_state,POSTINC1
        clrf    tmpx                    ; flags
        btfsc   c_ai_on,0
        bsf     tmpx,0
        movlw   d'2'
        cpfseq  game_state
        bra     bf_atk
        incf    cur_p,W
        cpfseq  loser
        bsf     tmpx,1                  ; game over and not the loser
bf_atk:
        movf    atk1,W
        btfsc   cur_p,0
        movf    atk2,W
        btfss   STATUS,Z
        bsf     tmpx,2
        movff   tmpx,POSTINC1
        movff   c_gpend,POSTINC1
        movf    grav_ms1,W
        btfsc   cur_p,0
        movf    grav_ms2,W
        movwf   POSTINC1
        lfsr    0, TXBUF                ; checksum of bytes 0..210
        movlw   d'211'
        movwf   tmpx
        clrf    checksum
bf_sum:
        movf    POSTINC0,W
        xorwf   checksum,F
        decfsz  tmpx,F
        bra     bf_sum
        movff   checksum,POSTINC1
        return

overlay_piece:                          ; active piece = 2 in the frame
        call    set_chk
        call    get_cells
        btfsc   WREG,0
        return
        lfsr    1, cell0
        movlw   d'4'
        movwf   t_r
ov_loop:
        movf    POSTINC1,W
        addlw   d'3'                    ; board starts at frame byte 3
        movwf   FSR0L
        movlw   HIGH(TXBUF)
        movwf   FSR0H
        movlw   d'2'
        movwf   INDF0
        decfsz  t_r,F
        bra     ov_loop
        return

;------------------------------------------------------------------------------
; main
;------------------------------------------------------------------------------
main:
        movlb   0
        movlw   0x70                    ; internal oscillator, 8 MHz
        movwf   OSCCON
        bsf     OSCTUNE,PLLEN           ; 4x PLL -> 32 MHz
        lfsr    0, 0x000                ; clear variables and contexts
ram_clr:
        clrf    POSTINC0
        tstfsz  FSR0L
        bra     ram_clr

        clrf    tmpx                    ; wait for the PLL to lock
pll_outer:
        clrf    tmpy
pll_inner:
        decfsz  tmpy,F
        bra     pll_inner
        decfsz  tmpx,F
        bra     pll_outer

        movlw   0x0E                    ; AN0 analog, the rest digital
        movwf   ADCON1
        movlw   0x16                    ; left justified, 4 TAD, Fosc/64
        movwf   ADCON2
        movlw   0x01                    ; channel 0, ADC on
        movwf   ADCON0
        setf    TRISA
        setf    TRISB
        setf    TRISD                   ; RD0..RD6 buttons (external pull-ups)
        bcf     INTCON2,RBPU            ; PORTB pull-ups on
        movlw   0x80                    ; RC7 in, RC6 TX, RC1 / RC2 PWM out
        movwf   TRISC

        ; ---- PWM : Timer2 prescaler 16, PR2 = 255 -> 1.95 kHz ----
        setf    PR2
        clrf    CCPR1L
        clrf    CCPR2L
        movlw   0x0C
        movwf   CCP1CON
        movwf   CCP2CON
        movlw   0x06
        movwf   T2CON

        ; ---- Timer0 : 16 bit, no prescaler, 1 ms ----
        movlw   0x88
        movwf   T0CON
        movlw   0xE0
        movwf   TMR0H
        movlw   0xC0
        movwf   TMR0L
        bcf     INTCON,TMR0IF
        bsf     INTCON,TMR0IE

        ; ---- UART : 115200 8N1, BRG16 = 1, BRGH = 1, SPBRG = 68 ----
        movlw   0x24                    ; TXEN, BRGH
        movwf   TXSTA
        movlw   0x90                    ; SPEN, CREN
        movwf   RCSTA
        bsf     BAUDCON,BRG16
        movlw   d'68'
        movwf   SPBRG
        clrf    SPBRGH

        bcf     EECON1,CFGS             ; table reads from program memory
        bsf     EECON1,EEPGD

        movlw   d'1'
        movwf   blc1
        movwf   blc2
        movlw   0x5A
        movwf   seed
        call    read_knob
        call    reset_game

        bsf     INTCON,PEIE             ; UART TX interrupt is a peripheral
        bsf     INTCON,GIE

main_loop:
        bcf     INTCON,GIE              ; take the events atomically
        movff   act1,snap1
        movff   act2,snap2
        movff   sysf,snaps
        clrf    act1
        clrf    act2
        clrf    sysf
        bsf     INTCON,GIE

        btfss   snaps,SF_HB             ; every 100 ms: knob + refresh frames
        bra     ml_pause
        call    read_knob
        movlw   0x03
        iorwf   dirty,F
ml_pause:
        btfsc   snap1,5
        call    do_pause

        clrf    cur_p                   ; ---- player 1 ----
        movf    snap1,W
        andlw   0x1F
        movwf   cur_act
        clrf    cur_tog
        btfsc   snap2,5
        bsf     cur_tog,0
        clrf    cur_grav
        btfsc   snaps,SF_G1
        bsf     cur_grav,0
        call    process_player
        call    tx_service

        movlw   d'1'                    ; ---- player 2 ----
        movwf   cur_p
        movf    snap2,W
        andlw   0x1F
        movwf   cur_act
        clrf    cur_tog
        btfsc   snap2,6
        bsf     cur_tog,0
        clrf    cur_grav
        btfsc   snaps,SF_G2
        bsf     cur_grav,0
        call    process_player
        call    tx_service
        bra     main_loop

;------------------------------------------------------------------------------
; Program memory tables
;------------------------------------------------------------------------------
kick_tab:
        db      0x00, 0xFF, 0x01, 0xFE, 0x02

score_tab:                              ; 100, 300, 500, 800 (low, high)
        db      0x64, 0x00, 0x2C, 0x01, 0xF4, 0x01, 0x20, 0x03

; 7 pieces x 4 rotations x 4 rows, bit0 = left column of the 4x4 box
piece_table:
        db      0x00, 0x0F, 0x00, 0x00 ; I rot0  .... / #### / .... / ....
        db      0x04, 0x04, 0x04, 0x04 ; I rot1  ..#. / ..#. / ..#. / ..#.
        db      0x00, 0x00, 0x0F, 0x00 ; I rot2  .... / .... / #### / ....
        db      0x02, 0x02, 0x02, 0x02 ; I rot3  .#.. / .#.. / .#.. / .#..
        db      0x06, 0x06, 0x00, 0x00 ; O rot0  .##. / .##. / .... / ....
        db      0x06, 0x06, 0x00, 0x00 ; O rot1
        db      0x06, 0x06, 0x00, 0x00 ; O rot2
        db      0x06, 0x06, 0x00, 0x00 ; O rot3
        db      0x02, 0x07, 0x00, 0x00 ; T rot0  .#.. / ###. / .... / ....
        db      0x04, 0x0C, 0x04, 0x00 ; T rot1  ..#. / ..## / ..#. / ....
        db      0x00, 0x00, 0x0E, 0x04 ; T rot2  .... / .... / .### / ..#.
        db      0x00, 0x02, 0x03, 0x02 ; T rot3  .... / .#.. / ##.. / .#..
        db      0x06, 0x03, 0x00, 0x00 ; S rot0  .##. / ##.. / .... / ....
        db      0x04, 0x0C, 0x08, 0x00 ; S rot1  ..#. / ..## / ...# / ....
        db      0x00, 0x00, 0x0C, 0x06 ; S rot2  .... / .... / ..## / .##.
        db      0x00, 0x01, 0x03, 0x02 ; S rot3  .... / #... / ##.. / .#..
        db      0x03, 0x06, 0x00, 0x00 ; Z rot0  ##.. / .##. / .... / ....
        db      0x08, 0x0C, 0x04, 0x00 ; Z rot1  ...# / ..## / ..#. / ....
        db      0x00, 0x00, 0x06, 0x0C ; Z rot2  .... / .... / .##. / ..##
        db      0x00, 0x02, 0x03, 0x01 ; Z rot3  .... / .#.. / ##.. / #...
        db      0x01, 0x07, 0x00, 0x00 ; J rot0  #... / ###. / .... / ....
        db      0x0C, 0x04, 0x04, 0x00 ; J rot1  ..## / ..#. / ..#. / ....
        db      0x00, 0x00, 0x0E, 0x08 ; J rot2  .... / .... / .### / ...#
        db      0x00, 0x02, 0x02, 0x03 ; J rot3  .... / .#.. / .#.. / ##..
        db      0x04, 0x07, 0x00, 0x00 ; L rot0  ..#. / ###. / .... / ....
        db      0x04, 0x04, 0x0C, 0x00 ; L rot1  ..#. / ..#. / ..## / ....
        db      0x00, 0x00, 0x0E, 0x02 ; L rot2  .... / .... / .### / .#..
        db      0x00, 0x03, 0x02, 0x02 ; L rot3  .... / ##.. / .#.. / .#..

        END
