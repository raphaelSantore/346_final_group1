#include <stdlib.h>
#include <string.h>
#include "stm32l476xx.h"
#include "config.h"
#include "cmd.h"
#include "stepper.h"
#include "limits.h"
#include "encoder.h"
#include "telemetry.h"
#include "link.h"
#include "OLED.h"
#include "UART.h"
#include "fmt.h"

/*
 * Host commands (USART2, 460800 8N1, lines end in \n, CR ignored, case-insensitive).
 * Every command gets exactly one reply line: OK ... or ERR <code> <reason>.
 *
 *   HOME                          seek home switch, back off, zero encoder and step count
 *   MOVE <mm> <v_mm_s> <a_mm_s2>  trapezoidal move to an absolute position
 *   STOP                          decelerate to rest at the current acceleration
 *   MSTEP <1|2|4|8|16>            microstep setting (match the driver DIPs); refused while moving
 *   RATE <hz>                     telemetry rate, 0 (off) to TELEM_MAX_HZ
 *   STAT?                         OK STAT,<state>,<pos_mm>,<enc>,<cmd_steps>,<home_sw>,<far_sw>,
 *                                 <mstep>,<rate_hz>,<homed>,<fault>,<dropped>,<oled>,<pos_req>
 *   POS?                          OK POS,<t_us>,<enc_counts>,<state>  (same as the P2 link)
 *
 * Error codes: 1 unknown command, 2 bad argument, 3 busy, 4 not homed,
 *              5 in FAULT (send HOME), 6 outside soft limits, 7 limit switch open
 */

static void reply(const char *s) { UART_Write(s); UART_Write("\r\n"); }

static void upcase(char *s) { for (; *s; s++) if (*s >= 'a' && *s <= 'z') *s = (char)(*s - 32); }

/* next whitespace-separated token, or 0 */
static char *token(char **s)
{
    char *t;
    while (**s == ' ' || **s == '\t') (*s)++;
    if (**s == 0) return 0;
    t = *s;
    while (**s && **s != ' ' && **s != '\t') (*s)++;
    if (**s) { **s = 0; (*s)++; }
    return t;
}

static int to_float(const char *t, float *out)
{
    char *end;
    if (!t) return 0;
    *out = strtof(t, &end);
    return end != t && *end == 0 && *out == *out;   /* whole token, not NaN */
}

static int to_uint(const char *t, uint32_t *out)
{
    char *end;
    unsigned long v;
    if (!t || *t == '-') return 0;
    v = strtoul(t, &end, 10);
    if (end == t || *end != 0 || v > 1000000UL) return 0;
    *out = (uint32_t)v;
    return 1;
}

static void cmd_move(char *args)
{
    float mm, v, a, spm;
    int32_t target;

    if (!to_float(token(&args), &mm) || !to_float(token(&args), &v) ||
        !to_float(token(&args), &a) || token(&args) != 0) {
        reply("ERR 2 usage: MOVE <mm> <v_mm_s> <a_mm_s2>"); return;
    }
    if (state == ST_FAULT)   { reply("ERR 5 in FAULT, send HOME"); return; }
    if (!Stepper_Homed())    { reply("ERR 4 not homed"); return; }
    if (Stepper_Busy())      { reply("ERR 3 busy"); return; }
    if (mm < SOFT_LIMIT_MIN_MM || mm > SOFT_LIMIT_MAX_MM) { reply("ERR 6 outside soft limits"); return; }
    if (v <= 0.0f || v > V_MAX_MM_S)   { reply("ERR 2 velocity out of range"); return; }
    if (a <= 0.0f || a > A_MAX_MM_S2)  { reply("ERR 2 acceleration out of range"); return; }

    spm = Stepper_StepsPerMm();
    if (v * spm > (float)MAX_STEP_RATE_SPS) { reply("ERR 2 step rate too high for this MSTEP"); return; }

    target = (int32_t)(mm * spm + 0.5f);
    if (Stepper_MoveTo(target, v * spm, a * spm) != 0) { reply("ERR 3 busy"); return; }
    reply("OK");
}

static void cmd_stat(void)
{
    char out[160];
    char *p = out;
    float spm = Stepper_StepsPerMm();

    p = fmt_str(p, "OK STAT,");
    p = fmt_str(p, State_Str(state));                       *p++ = ',';
    p = fmt_fix(p, (float)Stepper_CmdSteps() / spm, 2);     *p++ = ',';
    p = fmt_i32(p, Encoder_Count());                        *p++ = ',';
    p = fmt_i32(p, Stepper_CmdSteps());                     *p++ = ',';
    p = fmt_u32(p, Limit_HomeTripped());                    *p++ = ',';
    p = fmt_u32(p, Limit_FarTripped());                     *p++ = ',';
    p = fmt_u32(p, Stepper_Microstep());                    *p++ = ',';
    p = fmt_u32(p, Telemetry_Rate());                       *p++ = ',';
    p = fmt_u32(p, Stepper_Homed());                        *p++ = ',';
    p = fmt_str(p, Stepper_FaultReason());                  *p++ = ',';
    p = fmt_u32(p, Telemetry_Dropped());                    *p++ = ',';
    p = fmt_u32(p, OLED_Ok());                              *p++ = ',';
    p = fmt_u32(p, Link_Requests());
    *p = 0;
    reply(out);
}

void Cmd_Process(char *line)
{
    char *args = line;
    char *cmd;
    uint32_t n;

    upcase(line);
    cmd = token(&args);
    if (!cmd) return;                                        /* blank line: no reply */

    if (strcmp(cmd, "HOME") == 0) {
        if (token(&args))             { reply("ERR 2 HOME takes no arguments"); return; }
        if (Stepper_Busy())           { reply("ERR 3 busy"); return; }
        if (Limit_FarTripped())       { reply("ERR 7 far limit open"); return; }
        if (Stepper_Home() != 0)      { reply("ERR 3 busy"); return; }
        reply("OK");
    } else if (strcmp(cmd, "MOVE") == 0) {
        cmd_move(args);
    } else if (strcmp(cmd, "STOP") == 0) {
        Stepper_Stop();
        reply("OK");
    } else if (strcmp(cmd, "MSTEP") == 0) {
        if (!to_uint(token(&args), &n) || token(&args)) { reply("ERR 2 usage: MSTEP <1|2|4|8|16>"); return; }
        switch (Stepper_SetMicrostep(n)) {
            case 0:  reply("OK"); break;
            case -1: reply("ERR 3 refused while moving"); break;
            default: reply("ERR 2 MSTEP must be 1, 2, 4, 8 or 16"); break;
        }
    } else if (strcmp(cmd, "RATE") == 0) {
        if (!to_uint(token(&args), &n) || token(&args) || Telemetry_SetRate(n) != 0) {
            reply("ERR 2 RATE must be 0 to 1000"); return;
        }
        reply("OK");
    } else if (strcmp(cmd, "STAT?") == 0) {
        cmd_stat();
    } else if (strcmp(cmd, "POS?") == 0) {
        char out[64];
        char *p = out;
        uint32_t t = Time_Us();
        int32_t enc = Encoder_Count();
        p = fmt_str(p, "OK POS,");
        p = fmt_u32(p, t);   *p++ = ',';
        p = fmt_i32(p, enc); *p++ = ',';
        p = fmt_str(p, State_Str(state));
        *p = 0;
        reply(out);
    } else {
        reply("ERR 1 unknown command");
    }
}
