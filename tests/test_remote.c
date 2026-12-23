/* IEEE 488.1-1987 2.13, Table 38. Reference codes are literals and
 * address offsets, independent of the production masks and encoder. */
#include "gpib/gpib_proto.h"
#include "gpib/gpib_cfg.h"
#include "test_util.h"

void remote_bus(void);
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
void remote_send(void);
#endif

static const gpib_ifcmd_class_t primary[32] = {
    [1] = GPIB_CMD_GTL, [4] = GPIB_CMD_SDC, [5] = GPIB_CMD_PPC,
    [8] = GPIB_CMD_GET, [9] = GPIB_CMD_TCT, [17] = GPIB_CMD_LLO,
    [20] = GPIB_CMD_DCL, [21] = GPIB_CMD_PPU, [24] = GPIB_CMD_SPE,
    [25] = GPIB_CMD_SPD
};

static void codebook(void) {
    for (unsigned raw = 0; raw < 256; ++raw) {
        unsigned c = raw % 128;
        gpib_ifcmd_class_t cls;
        unsigned arg = 0;
        if (c < 32) cls = primary[c];
        else if (c == 63) cls = GPIB_CMD_UNL;
        else if (c == 95) cls = GPIB_CMD_UNT;
        else if (c < 63) { cls = GPIB_CMD_MLA; arg = c-32; }
        else if (c < 95) { cls = GPIB_CMD_MTA; arg = c-64; }
        else { cls = GPIB_CMD_SECONDARY; arg = c-96; }
        gpib_ifcmd_t actual = gpib_decode_atn_byte((uint8_t)raw);
        CHECK(actual.raw == raw);
        CHECK(actual.cls == cls);
        CHECK(actual.arg == arg);
    }
    for (uint8_t pad = 0; pad <= 30; ++pad) {
        CHECK(gpib_mk_mla(pad) == 32 + pad);
        CHECK(gpib_mk_mta(pad) == 64 + pad);
        CHECK(gpib_mk_sad(pad) == 96 + pad);
    }
    for (uint8_t line = 0; line < 8; ++line) {
        CHECK(gpib_mk_ppe(0, line) == 96 + line);
        CHECK(gpib_mk_ppe(1, line) == 104 + line);
    }
}

/* A secondary byte alone must never act as a primary address. Verify
 * all usable SADs against all SCG codes, including 0x7f and 0xff. */
static void secondary(void) {
    for (uint8_t sad = 0; sad <= 30; ++sad) {
        for (unsigned raw = 0; raw < 256; ++raw) {
            unsigned c = raw % 128;
            if (c < 96) continue;
            gpib_talker_t t;
            gpib_listener_t l;
            gpib_talker_init_ex(&t, 5, true, true, true, sad);
            gpib_listener_init_ex(&l, 5, true, true, sad);
            gpib_t_in_t ti = { .atn = true, .cmd_valid = true };
            gpib_l_in_t li = { .atn = true, .cmd_valid = true };
            gpib_t_out_t to;
            gpib_l_out_t lo;
            ti.cmd = li.cmd = gpib_decode_atn_byte((uint8_t)raw);
            gpib_talker_step(&t, &ti, &to);
            gpib_listener_step(&l, &li, &lo);
            CHECK(!to.talk_addressed && !lo.listen_addressed);
            ti.cmd = gpib_decode_atn_byte(0xc5);
            li.cmd = gpib_decode_atn_byte(0xa5);
            gpib_talker_step(&t, &ti, &to);
            gpib_listener_step(&l, &li, &lo);
            CHECK(t.sec == GPIB_T_TPAS && l.sec == GPIB_L_LPAS);
            ti.cmd = li.cmd = gpib_decode_atn_byte((uint8_t)raw);
            gpib_talker_step(&t, &ti, &to);
            gpib_listener_step(&l, &li, &lo);
            CHECK(to.talk_addressed == (c-96 == sad));
            CHECK(lo.listen_addressed == (c-96 == sad));
        }
    }
}

void suite_remote(void) {
    codebook();
    secondary();
    remote_bus();
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    remote_send();
#endif
}
