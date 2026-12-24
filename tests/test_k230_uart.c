#include "mock_uart.h"

static void frame(const char *body)
{
    char wire[192];
    const char *p;
    unsigned int checksum = 0;
    for (p = body; *p; p++) checksum ^= (unsigned char)*p;
    assert(snprintf(wire, sizeof(wire), "$%s*%02x\r\n", body, checksum) < (int)sizeof(wire));
    feed(wire);
}

static void test_legacy(void)
{
    const vision_state_t *state = k230_get_state();
    tick = 50;
    feed("$V,1,1,24,-12,6000,42*7E\r\n");
    assert(!strcmp(reply, "$C,ACK,42*0C\n"));
    assert(state->ok_cnt == 1 && state->dx == 24 && state->dy == -12);
    assert(k230_is_fresh() && !k230_get_mission()->ok_cnt);
    reply_len = 0;
    frame("V,1,1,24,-12,6000,-2147483648");
    assert(!strcmp(reply, "$C,ACK,-2147483648*22\n"));
    reply_len = 0;
    frame("V,1,1,24,-12,6000,-2147483649");
    frame("V,1,1,24,-12,6000,2147483648");
    frame("V,1,1,24,-12,6000,42,1");
    feed("$V,1,1,25,-12,6000,42*7E\n");
    assert(state->ok_cnt == 2 && state->bad_cnt == 4 && !reply_len);
    feed("$V,1,1,24,-12,6000,42*7");
    port.DR = 'E';
    pending = USART_SR_RXNE | USART_SR_ORE;
    k230_poll_rx();
    feed("\n");
    assert(state->ok_cnt == 2 && !reply_len);
    tick += K230_LINK_TIMEOUT_MS + 1;
    assert(!k230_is_fresh());
}

static void test_session_and_sequence(void)
{
    const mission_vision_t *m = k230_get_mission();
    frame("M,1,1,0,0,0,0,0,0");
    assert(!m->ok_cnt);
    k230_begin_mission(2147483647);
    frame("M,2147483647,9999,0,0,0,0,0,0");
    assert(m->ok_cnt == 1 && m->seq == 9999);
    tick++;
    frame("M,2147483647,0,1,-320,239,307200,15,319");
    assert(m->ok_cnt == 2 && m->seq == 0 && m->rx_tick_ms == tick);
    assert(m->track == 1 && m->pixels == 307200 && m->dx == -320 && m->dy == 239);
    assert(m->flags == 15 && m->zone_dx == 319);
    tick++;
    frame("M,2147483647,0,0,0,0,0,0,0");
    frame("M,2147483647,9999,0,0,0,0,0,0");
    frame("M,2147483647,5000,0,0,0,0,0,0");
    assert(m->ok_cnt == 2 && m->seq == 0 && m->rx_tick_ms == tick - 1);
    frame("M,2147483647,4999,1,319,-240,1,13,-320");
    assert(m->ok_cnt == 3 && m->seq == 4999 && m->zone_dx == -320);
    k230_begin_mission(1);
    assert(m->session == 1 && m->ok_cnt == 0 && m->pixels == 0 && m->rx_tick_ms == 0);
    frame("M,2147483647,5000,0,0,0,0,0,0");
    assert(!m->ok_cnt);
    frame("M,1,0,0,0,0,0,16,0");
    frame("M,1,1,1,0,0,0,16,0");
    assert(m->ok_cnt == 2 && m->track == 1 && m->flags == MV_WAIT);
    k230_begin_mission(0);
    frame("M,1,2,1,0,0,2,1,0");
    frame("M,0,2,1,0,0,2,1,0");
    assert(!m->session && !m->ok_cnt && !reply_len && !k230_is_fresh());
}

static void test_zone_without_guide(void)
{
    const mission_vision_t *m = k230_get_mission();
    k230_begin_mission(5);
    frame("M,5,0,0,0,0,0,32,0");
    assert(m->ok_cnt == 1 && m->flags == MV_OPPONENT && !m->track);
    frame("M,5,1,0,0,0,0,4,55");
    assert(m->ok_cnt == 2 && m->flags == MV_ZONE && m->zone_dx == 55);
    frame("M,5,2,1,0,0,0,52,-320");
    assert(m->ok_cnt == 3 && m->flags == (MV_OPPONENT | MV_ZONE | MV_WAIT));
    frame("M,5,3,1,0,0,1,33,0");
    assert(m->ok_cnt == 4 && m->flags == (MV_TARGET | MV_OPPONENT));
    frame("M,5,4,1,0,80,6200,47,5");
    assert(m->ok_cnt == 5 && m->flags == (MV_TARGET | MV_SEATED | MV_ZONE | MV_INSIDE | MV_OPPONENT));
}

static void test_cluster_frames(void)
{
    const mission_vision_t *m = k230_get_mission();
    unsigned int before;
    k230_begin_mission(9);
    frame("M,9,0,0,-25,10,10587,128,0");
    assert(m->ok_cnt == 1 && m->track == 0 && m->dx == -25 && m->dy == 10 &&
           m->pixels == 10587 && m->flags == MV_CLUSTER && m->zone_dx == 0);
    frame("M,9,1,0,-25,10,10587,160,0");
    assert(m->ok_cnt == 2 && m->flags == (MV_CLUSTER | MV_OPPONENT));
    before = m->ok_cnt;
    {
        const char *invalid[] = {
            "M,9,2,1,-25,10,10587,128,0",
            "M,9,3,0,-25,10,10587,129,0",
            "M,9,4,0,-25,10,10587,130,0",
            "M,9,5,0,-25,10,10587,144,0",
            "M,9,6,0,-25,10,10587,136,0",
            "M,9,7,0,-25,10,10587,192,0",
            "M,9,8,0,-25,10,0,128,0",
        };
        size_t i;
        for (i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) frame(invalid[i]);
    }
    assert(m->ok_cnt == before);
}

static void test_rejected_frames(void)
{
    const mission_vision_t *m = k230_get_mission();
    const char *invalid[] = {
        "M,2147483648,1,0,0,0,0,0,0", "M,4,1,1,4294967296,0,1,1,0",
        "M,4,-1,0,0,0,0,0,0", "M,4,10000,0,0,0,0,0,0",
        "M,4,1,0,0,0,0,0", "M,4,1,0,0,0,0,0,0,1", "M,4,1,0,0,0,0,0,0,",
        "M,4,1,0,0,0,0,,0", "M,4,1,0,0+0,0,0,0", "M,4,1,0,0,0,0,0,0x",
        "M,4,1,1,0,0,0,0,0", "M,4,1,2,0,0,0,16,0", "M,4,1,0,0,0,0,16,1",
        "M,4,1,0,0,0,1,1,0", "M,4,1,1,320,0,1,1,0", "M,4,1,1,0,-241,1,1,0",
        "M,4,1,1,0,0,0,1,0", "M,4,1,1,0,0,307201,1,0", "M,4,1,1,0,0,1,1,1",
        "M,4,1,1,0,0,1,5,320", "M,4,1,1,0,0,1,9,0", "M,4,1,1,0,0,1,2,0",
        "M,4,1,1,0,0,1,17,0", "M,4,1,1,0,0,1,67,0", "M,4,1,1,0,0,1,-1,0",
        "M,4,1,0,0,0,0,80,0", "M,4,1,1,0,0,0,64,0", "M,4,1,1,0,0,0,82,0",
        "M,4,1,1,0,0,0,128,0", "M,4,1,1,2,0,0,80,0",
        "M,4,1,0,0,0,0,44,0", "M,4,1,0,0,0,0,34,0", "M,4,1,0,0,0,0,32,5",
        "M,4,1,1,0,0,1,52,0", "M,4,1,0,0,0,0,36,320",
    };
    size_t i;
    k230_begin_mission(4);
    frame("M,4,0,1,5,-9,120,3,0");
    tick++;
    for (i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        frame(invalid[i]);
        assert(m->ok_cnt == 1 && m->seq == 0 && m->dx == 5 && m->rx_tick_ms == tick - 1);
    }
    feed("$M,4,1,0,0,0,0,0,0*ZZ\n$M,4,1,0,0,0,0,0,0*10\n");
    feed("$M,4,1,0,0,0,0,0,0*00MORE\n$M,");
    for (i = 0; i < 140; i++) feed("9");
    feed("\n");
    assert(m->ok_cnt == 1 && k230_get_state()->bad_cnt == 4);
    feed("noise$M,4,broken");
    frame("M,4,1,1,0,0,1,1,0");
    assert(m->ok_cnt == 2 && m->seq == 1 && !reply_len);
    frame("M,4,2,1,0,0,0,80,0");
    assert(m->ok_cnt == 3 && m->flags == (MV_MULTI | MV_WAIT));
    frame("M,4,3,1,0,0,6200,65,0");
    assert(m->ok_cnt == 4 && m->flags == (MV_TARGET | MV_MULTI));
    frame("M,4,4,1,0,0,34000,257,0");
    frame("M,4,4,1,0,0,34000,323,0");
    assert(m->ok_cnt == 4);
    frame("M,4,4,1,0,50,34000,321,0");
    assert(m->ok_cnt == 5 && m->flags == (MV_ENTRY | MV_TARGET | MV_MULTI));
}

static void test_bay_frames(void)
{
    const mission_vision_t *m = k230_get_mission();
    k230_begin_mission(12);
    frame("M,12,0,0,0,0,0,5124,12");
    assert(m->ok_cnt == 1 && m->flags == (MV_ZONE | MV_ZONE_CLEAR | MV_ZONE_NEAR));
    frame("M,12,1,0,0,0,0,1028,12"); /* near without clear */
    frame("M,12,1,0,0,0,0,2052,0");  /* empty mixed with zone */
    frame("M,12,1,0,0,0,0,8192,0");  /* drop without a bay */
    frame("M,12,1,1,0,0,16,8197,0"); /* drop mixed with capture target */
    assert(m->ok_cnt == 1);
    frame("M,12,1,0,0,0,0,2048,0");
    assert(m->ok_cnt == 2 && m->flags == MV_MOUTH_EMPTY);
    frame("M,12,2,0,0,0,0,8196,0");
    assert(m->ok_cnt == 3 && m->flags == (MV_ZONE | MV_DROP_OK));
    frame("M,12,3,0,0,0,0,21508,12"); /* hazard mixed with near + clear */
    frame("M,12,3,1,0,0,0,16384,0");  /* hazard with tracked target */
    assert(m->ok_cnt == 3);
    frame("M,12,3,0,0,0,0,16384,0");
    assert(m->ok_cnt == 4 && m->flags == MV_HAZARD);
}

static void test_bay_view_identity(void)
{
    const mission_vision_t *m = k230_get_mission();
    k230_begin_mission(13);
    frame("M,13,0,0,0,0,0,37892,12");
    assert(m->ok_cnt == 1 && m->view == MV_VIEW_ZONE && m->flags == 5124);
    frame("M,13,1,0,0,0,0,65536,0");
    assert(m->ok_cnt == 2 && m->view == MV_VIEW_EMPTY && m->flags == 0);
    frame("M,13,2,0,0,0,0,65540,0"); /* EMPTY view cannot report a bay */
    assert(m->ok_cnt == 2);
    frame("M,13,2,0,0,0,0,106500,0");
    assert(m->ok_cnt == 3 && m->view == MV_VIEW_DROP && m->flags == (MV_ZONE | MV_DROP_OK));
}

static void test_shopb_views(void)
{
    const mission_vision_t *m = k230_get_mission();
    k230_begin_mission(27);
    frame("M,27,0,1,0,40,2500,131073,0");
    frame("M,27,0,1,25,40,2500,131075,0");
    frame("M,27,0,1,25,40,2500,163841,0");
    assert(!m->ok_cnt);
    frame("M,27,0,1,25,40,2500,131073,0");
    assert(m->ok_cnt == 1 && m->flags == (MV_ROW_END | MV_TARGET));
    frame("M,27,1,1,0,-40,15000,262145,0");
    frame("M,27,1,1,0,-40,15000,294915,0");
    frame("M,27,1,1,0,-40,220,262147,0");
    assert(m->ok_cnt == 1);
    frame("M,27,1,1,0,-40,15000,262147,0");
    assert(m->ok_cnt == 2 && m->flags == (MV_DEEP | MV_TARGET | MV_SEATED));
    frame("M,27,2,1,0,28,34999,262147,0");
    frame("M,27,2,1,0,28,53001,262147,0");
    frame("M,27,2,1,33,28,40084,262147,0");
    frame("M,27,2,1,0,86,40084,262147,0");
    assert(m->ok_cnt == 2);
    frame("M,27,2,1,-5,28,40084,262147,0");
    assert(m->ok_cnt == 3 && m->pixels == 40084);
    frame("M,27,3,1,43,-52,32800,262147,0");
    frame("M,27,3,1,12,-52,46001,262147,0");
    assert(m->ok_cnt == 3);
    frame("M,27,3,1,12,-52,32800,262147,0");
    assert(m->ok_cnt == 4);
    frame("M,27,4,1,0,-10,24999,262147,0");
    assert(m->ok_cnt == 4);
    frame("M,27,4,1,0,-10,25000,262147,0");
    assert(m->ok_cnt == 5 && m->pixels == 25000);
    k230_begin_mission(28);
    frame("M,28,0,1,35,100,400,524289,0");
    frame("M,28,0,1,35,406,400,524288,0");
    frame("M,28,0,1,2,0,0,1048576,0");
    assert(!m->ok_cnt);
    frame("M,28,0,1,-45,335,9698,524288,0");
    assert(m->ok_cnt == 1 && m->flags == MV_WING);
    frame("M,28,1,1,-1,0,0,1048576,0");
    assert(m->ok_cnt == 2 && m->flags == MV_OBSTRUCTED);
    frame("M,28,2,0,1,399,0,16384,0");
    assert(m->ok_cnt == 2);
    frame("M,28,2,0,-1,250,0,16384,0");
    assert(m->ok_cnt == 3 && m->flags == MV_HAZARD);
    frame("M,28,3,0,40,120,1000,2097152,0");
    frame("M,28,3,0,40,376,1000,2097280,0");
    frame("M,28,3,0,40,-64,1000,2097280,0");
    frame("M,28,3,1,40,120,1000,2097280,0");
    assert(m->ok_cnt == 3);
    frame("M,28,3,0,40,-120,1000,2097280,0");
    assert(m->ok_cnt == 4 && m->flags == (MV_CLUSTER | MV_SCATTER));
    frame("M,28,4,1,2,0,0,80,0");
    frame("M,28,4,1,-1,1,0,80,0");
    frame("M,28,4,1,1,0,1,80,0");
    frame("M,28,4,0,-1,0,0,80,0");
    assert(m->ok_cnt == 4);
    frame("M,28,4,1,-1,0,0,80,0");
    assert(m->ok_cnt == 5 && m->dx == -1 && m->flags == (MV_WAIT | MV_MULTI));
    frame("M,28,5,1,1,0,0,80,0");
    assert(m->ok_cnt == 6 && m->dx == 1 && m->flags == (MV_WAIT | MV_MULTI));
}

static void test_ground_pickup(void)
{
    const mission_vision_t *m = k230_get_mission();
    k230_begin_mission(29);
    frame("M,29,0,1,-300,45,220,4194305,0");
    assert(m->ok_cnt == 1 && m->flags == (MV_TARGET | MV_PICK));
    assert(m->dx == -300 && m->dy == 45 && m->pixels == 220);
    frame("M,29,1,1,300,650,307200,4194305,0");
    assert(m->ok_cnt == 2 && m->dx == 300 && m->dy == 650);
    frame("M,29,2,1,-301,45,220,4194305,0");
    frame("M,29,2,1,301,45,220,4194305,0");
    frame("M,29,2,1,0,44,220,4194305,0");
    frame("M,29,2,1,0,651,220,4194305,0");
    frame("M,29,2,1,0,200,219,4194305,0");
    frame("M,29,2,1,0,200,307201,4194305,0");
    frame("M,29,2,0,0,200,220,4194305,0");
    frame("M,29,2,1,0,200,220,4194304,0"); /* Missing TARGET */
    frame("M,29,2,1,0,200,220,4194307,0"); /* SEATED */
    frame("M,29,2,1,0,200,220,4227073,0"); /* Delivery view */
    frame("M,29,2,1,0,200,220,4194305,1"); /* Extraneous zone offset */
    frame("M,29,2,1,0,650,220,1,0");       /* Ordinary target still in pixels */
    assert(m->ok_cnt == 2 && m->seq == 1 && m->dy == 650);
    frame("M,29,2,1,0,200,220,4194305,0");
    assert(m->ok_cnt == 3 && m->seq == 2 && m->dy == 200);
    frame("M,29,3,1,0,150,8000,8388609,0");  /* PICK_NEAR without PICK */
    frame("M,29,3,1,0,150,8000,12582912,0"); /* PICK_NEAR without TARGET */
    frame("M,29,3,1,0,150,8000,12582915,0"); /* SEATED */
    frame("M,29,3,1,0,44,8000,12582913,0");
    assert(m->ok_cnt == 3);
    frame("M,29,3,1,0,150,8000,12582913,0");
    assert(m->ok_cnt == 4 && m->flags == (MV_TARGET | MV_PICK | MV_PICK_NEAR));
}

static void test_cut_clear(void)
{
    const mission_vision_t *m = k230_get_mission();
    k230_begin_mission(30);
    /* The clearance token cannot share a target, geometry or a bay view. */
    frame("M,30,0,1,0,0,0,16777216,0");
    frame("M,30,0,0,1,0,0,16777216,0");
    frame("M,30,0,0,0,1,0,16777216,0");
    frame("M,30,0,0,0,0,1,16777216,0");
    frame("M,30,0,0,0,0,0,16777216,1");
    frame("M,30,0,0,0,0,0,16777232,0"); /* WAIT */
    frame("M,30,0,0,0,0,0,16793600,0"); /* HAZARD */
    frame("M,30,0,0,0,0,0,16809984,0"); /* ZONE view */
    frame("M,30,0,1,5,120,7000,20971521,0");
    assert(!m->ok_cnt);
    frame("M,30,0,0,0,0,0,16777216,0");
    assert(m->ok_cnt == 1 && m->flags == MV_CUT_CLEAR && !m->track);
}

int main(void)
{
    k230_init();
    test_legacy();
    test_session_and_sequence();
    test_zone_without_guide();
    test_cluster_frames();
    test_rejected_frames();
    test_bay_frames();
    test_bay_view_identity();
    test_shopb_views();
    test_ground_pickup();
    test_cut_clear();
    puts("PASS K230 UART: legacy ACK, session, sequence, bounds, invalid flags and resync");
    return 0;
}
