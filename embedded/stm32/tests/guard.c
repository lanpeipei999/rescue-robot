/* Host regression: compile this file alone, e.g. zig cc tests/guard.c -o guard.exe */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define BSP_CORE_H
#include <stdint.h>
void mem_zero(void *p,uint32_t n){memset(p,0,n);}
static uint32_t now;
uint32_t hal_millis(void){return now;}
void hal_led_set(uint32_t p,int v){(void)p;(void)v;}
void hal_buzzer_beep_ms(uint32_t ms){(void)ms;}
void dbg_puts(const char *s){(void)s;}
void dbg_put_i32(int32_t x){(void)x;}
#include "../mission_core.c"
#include "../mission_search.c"
#include "../mission_capture.c"
#include "../mission_delivery.c"
#include "../mission_actions.c"
#if defined(EXPECT_GUARD_OFF) && ENABLE_TILT_GUARD
#error Tilt guard must remain disabled in the default firmware
#endif
static mission_vision_t frame;
static vision_state_t vis;
/* Exercise the production I2C driver. The first read has 3 ACKs and
   WHO_AM_I, then 5 writes (3 ACKs each) and 14-byte sensor bursts. */
static unsigned reads, noisy_samples;
static int disconnected;
static struct mock_gpio { unsigned IDR; } pins;
static struct mock_gpio *sample_pin(void)
{
 unsigned i = reads++;
 unsigned bit = 0;
 if (disconnected) bit = 1;
 else if (i >= 3 && i < 11) bit = (0x68U >> (10 - i)) & 1U;
 else if (i >= 26) {
  unsigned sample = (i - 26) / 115;
  /* Alternate gz = 0 and 256 to exceed the bias spread limit. */
  if (sample < noisy_samples && (sample & 1U) && (i - 26) % 115 == 106) bit = 1;
 }
 pins.IDR = bit << MPU_SDA_PIN;
 return &pins;
}
#define GPIOB sample_pin()
#define __NOP() ((void)0)
#define gpio_config_od(port,pin) ((void)0)
#define gpio_write(port,pin,high) ((void)(high))
void hal_wait_10ms(void){now+=10;}
void k230_poll_rx(void){}
#include "../drv_imu.c"
#define imu g_imu
static chassis_telemetry_t ch;
static int speed,turn,odom;
static uint32_t claw,gimbal;
const chassis_telemetry_t *chassis_get_telemetry(void){return &ch;}
void chassis_zero_odom(void){odom=0;}
int32_t chassis_get_odom_mm(void){return odom;}
void chassis_set_vw(int32_t v,int32_t w){speed=v;turn=w;}
void chassis_stop(void){speed=turn=0;}
void chassis_clear_fault(void){ch.fault_wheel=-1;}
void chassis_drive_heading(int32_t v,int32_t h){(void)h; speed=v;}
int chassis_turn_to_yaw(int32_t h){(void)h;return 0;}
void servo_set_claw_target(uint32_t x){claw=x;}
void servo_set_gimbal_target(uint32_t x){gimbal=x;}
uint32_t servo_get_gimbal_target_us(void){return gimbal;}
uint32_t servo_get_claw_us(void){return claw;}
uint32_t servo_get_gimbal_us(void){return gimbal;}
const mission_vision_t *k230_get_mission(void){return &frame;}
const vision_state_t *k230_get_state(void){return &vis;}
int k230_is_fresh(void){return 1;}
void k230_begin_mission(int32_t token){memset(&frame,0,sizeof frame);frame.session=token;}
void k230_send_cmd(const char *cmd,int32_t arg){(void)cmd;(void)arg;}
static void tick(int fresh){
 now+=20;
 if(fresh){frame.ok_cnt++;frame.seq=(frame.seq+1)%10000;frame.rx_tick_ms=now;}
 mission_step_20ms();
}
static void ticks(int n){while(n--)tick(1);}
static void setup(mission_step_t step){
 now=100;mission_init();chassis_clear_fault();
 imu=(imu_state_t){.online=1,.sample_valid=1,.level={0,0,16384},.az=16384};
 mission_enter_mode(MODE_AUTO_MISSION);enter_step(step);
 gimbal=GIMBAL_LOOK_NEAR_US;claw=CLAW_ESCORT_US;
 frame.flags=MV_TARGET|MV_SEATED;frame.track=1;frame.pixels=13000;frame.dy=20;
}
static void slope(void){imu.ax=-4240;imu.az=15826;}
static void imu_guard(void){
 int i;
 noisy_samples=1600;
 assert(!imu_init_and_calibrate() && !imu.online && reads==26+1600*115);
 reads=0;noisy_samples=1400;
 assert(imu_init_and_calibrate() && imu.online && reads==26+1600*115);
 setup(MS_TURN_AWAY);
 stage.delivery.phase_ms=now;
 disconnected=1;
 for(i=0;i<19;i++)imu_update_10ms();
 assert(imu.online && !imu.sample_valid && imu.read_failures==19);
 disconnected=0;imu_update_10ms();
 assert(imu.online && imu.sample_valid && !imu.read_failures);
 disconnected=1;
 for(i=0;i<20;i++)imu_update_10ms();
 assert(!imu.online && !imu.sample_valid && imu.read_failures==20);
 turn=28;tick(1);
 assert(!turn && !speed && g_app.mstep==MS_HOLD && !step_ctx.hold_recheck);
}
static void wheel_guard(void){
 int i;
 setup(MS_SEARCH_GREEN);ch.fault_wheel=DRIVE_RIGHT;tick(1);
 assert(g_app.mstep==MS_UNSTICK && trip.wheel_faults==1);
 for(i=0;i<4;i++)ch.meas_drpm[i]=DRIVE_ACTIVE(i)?380:0;
 ch.running=1;ticks(51);assert(trip.wheel_faults==1);
 start_search();frame.flags=frame.track=0;
 ch.meas_drpm[DRIVE_RIGHT]=0;ticks(60);assert(trip.wheel_faults==1);
 ch.meas_drpm[DRIVE_RIGHT]=380;ticks(49);assert(trip.wheel_faults==1);
 tick(1);assert(!trip.wheel_faults);
 ch.fault_wheel=DRIVE_RIGHT;tick(1);assert(g_app.mstep==MS_UNSTICK);
 memset(&ch,0,sizeof ch);
}
static void stage_lifetime(void){
 setup(MS_VERIFY_SEAT);
 stage.capture.approach.close_seen=1;
 stage.capture.ref_pixels=6200;
 trip.pair_attempts=1;
 step_ctx.evidence=3;
 enter_step(MS_PROBE);
 assert(stage.capture.approach.close_seen && stage.capture.ref_pixels==6200 && !step_ctx.evidence);
 enter_step(MS_SEARCH_GREEN);
 enter_step(MS_ALIGN_APPROACH);
 assert(!stage.capture.approach.close_seen && !stage.capture.ref_pixels && trip.pair_attempts==1);
}
static void independent_actions(void)
{
    low_scan_action_t scan;
    approach_action_t approach_action;
    const push_action_t push = {22, 150, 80, -5};
    mission_vision_t observation = {0};
    int i;

    setup(MS_FIND_ZONE);
    low_scan_start(&scan, CLUSTER_SCAN_PITCH_US);
    gimbal = GIMBAL_HOME_US;
    assert(low_scan_step(&scan, &observation, 1, 20, -1, 1) == SCAN_RUNNING);
    assert(!speed && !turn);
    gimbal = CLUSTER_SCAN_PITCH_US;
    assert(low_scan_step(&scan, &observation, 1, 40, -1, 1) == SCAN_RUNNING);
    assert(!speed && turn == -SCAN_RPM);
    observation.flags = MV_CLUSTER;
    for (i = 0; i < CONFIRM_FRAMES - 1; ++i) {
        assert(low_scan_step(&scan, &observation, 1, 60, -1, 1) == SCAN_RUNNING);
        assert(low_scan_step(&scan, &observation, 0, 80, -1, 1) == SCAN_RUNNING);
    }
    assert(low_scan_step(&scan, &observation, 1, 100, -1, 1) == SCAN_CLUSTER);
    assert(!speed && !turn && g_app.mstep == MS_FIND_ZONE);

    gimbal = GIMBAL_HOME_US;
    approach_start(&approach_action);
    observation.flags = MV_TARGET;
    observation.track = 1;
    observation.dx = 40;
    observation.dy = 0;
    assert(approach_step(&approach_action, &observation, 1, 20, 0) == APPROACH_RUNNING);
    assert(speed == VISION_APPROACH_RPM && turn == vision_dx_to_turn_rpm(40));
    observation.flags = 0;
    observation.track = 0;
    assert(approach_step(&approach_action, &observation, 1, 40, 0) == APPROACH_RUNNING);
    now += RELOCK_MS + 20;
    assert(approach_step(&approach_action, &observation, 0, RELOCK_MS + 60, 0) ==
           APPROACH_LOCK_EXPIRED);
    assert(!speed && !turn && g_app.mstep == MS_FIND_ZONE);

    odom = 79;
    assert(push_step(&push, 1) == PUSH_RUNNING && speed == 22);
    odom = 80;
    assert(push_step(&push, 0) == PUSH_WAITING && !speed);
    assert(push_step(&push, 1) == PUSH_REACHED && !speed);
    odom = -6;
    assert(push_step(&push, 1) == PUSH_REVERSED && !speed);
    assert(g_app.mstep == MS_FIND_ZONE);
}

static void stationary_bay_guard(void){
 int i;
 setup(MS_ESCORT_PUSH);
 g_app.team=TEAM_RED;
 stage.delivery.bay_phase=BAY_APPROACH;
 stage.delivery.delivery_start_ms=now;
 stage.delivery.view.gaze_us=gimbal=LOOK_MID_US;
 frame.track=0;
 frame.dx=frame.dy=frame.pixels=0;
 frame.flags=MV_ZONE|MV_ZONE_CLEAR;
 frame.view=MV_VIEW_ZONE;
 for(i=0;i<501;i++){
  frame.seq=(frame.seq+1)%10000;
  tick(1);
  assert(!speed && !turn);
 }
 assert(g_app.mstep==MS_HOLD && !step_ctx.hold_recheck);
}
int main(void){
 imu_guard();
 wheel_guard();
 stage_lifetime();
 independent_actions();
 stationary_bay_guard();
 setup(MS_PROBE);
 stage.capture.ref_dx=-14;stage.capture.ref_dy=38;stage.capture.ref_pixels=44690;
 frame.dx=13;frame.dy=88;frame.pixels=49000;odom=24;
 ch.meas_drpm[3]=-38;ticks(4);
 assert(!speed && g_app.mstep==MS_PROBE && !step_ctx.evidence);
 ch.meas_drpm[3]=0;ticks(2);assert(g_app.mstep==MS_PROBE);
 tick(1);assert(g_app.mstep==MS_ALIGN_DELIVERY);
 assert(stage_kind==STAGE_DELIVERY && stage.delivery.escort_samples==0);
 odom=0;
 setup(MS_ESCORT_PUSH);
#if ENABLE_TILT_GUARD
 assert(inclination(&imu)==LEVEL);
 imu.ay=3406;imu.az=16026;assert(inclination(&imu)==SLOPE);
 imu.ay=0;slope();assert(inclination(&imu)==CLIMB);
 speed=40;ticks(4);assert(!speed && g_app.mstep==MS_ESCORT_PUSH);
 imu.ax=0;imu.az=16384;tick(1);assert(!step_ctx.tilt_ticks);
 slope();ticks(5);assert(g_app.mstep==MS_TILT_ESCAPE && !speed && claw==CLAW_OPEN_US);
 ticks(21);assert(speed<0);odom=-101;ticks(7);assert(!turn && !speed);
 imu.ax=0;imu.az=16384;ticks(6);assert(turn>0);ticks(29);
 assert(g_app.mstep==MS_SEARCH_GREEN && !speed && !turn && !trip.delivered_cnt);
 setup(MS_FIND_ZONE);slope();ticks(5);ticks(250);assert(g_app.mstep==MS_HOLD && !speed);
 setup(MS_ALIGN_DELIVERY);imu.sample_valid=0;ticks(5);imu.sample_valid=1;ticks(10);
 assert(g_app.mstep==MS_HOLD && !speed);
 setup(MS_ESCORT_PUSH);imu.az=0;imu.ay=16384;tick(1);assert(g_app.mstep==MS_HOLD);
 setup(MS_SEARCH_GREEN);slope();assert(!guard_delivery(now));
#else
 slope();ticks(10);assert(g_app.mstep==MS_ESCORT_PUSH && speed>0);
 imu.sample_valid=0;ticks(10);assert(g_app.mstep==MS_ESCORT_PUSH && speed>0);
#endif
 setup(MS_VERIFY_SEAT);now+=3600;tick(1);assert(g_app.mstep==MS_RELOCATE && claw==CLAW_OPEN_US);
 setup(MS_PROBE);now+=2600;tick(1);assert(g_app.mstep==MS_HOLD && step_ctx.hold_recheck);
 ticks(24);assert(g_app.mstep==MS_HOLD && !speed && !step_ctx.evidence);
 tick(1);tick(0);tick(0);assert(step_ctx.evidence==1);frame.seq++;tick(1);assert(step_ctx.evidence==1);
 ticks(2);assert(g_app.mstep==MS_RETRY_BACKOFF && !speed);ticks(26);assert(speed<0);
 setup(MS_SEPARATE);tick(0);assert(g_app.mstep==MS_HOLD && step_ctx.hold_recheck);ticks(27);assert(g_app.mstep==MS_RETRY_BACKOFF);
 setup(MS_PROBE);now+=2600;tick(1);frame.flags=MV_WAIT;ticks(50);assert(!speed && g_app.mstep==MS_HOLD && step_ctx.hold_recheck);
 ticks(55);assert(g_app.mstep==MS_RETRY_BACKOFF);
 setup(MS_SEPARATE);tick(0);ch.fault_wheel=DRIVE_LEFT;tick(1);ch.fault_wheel=-1;
 ticks(120);assert(g_app.mstep==MS_HOLD && !step_ctx.hold_recheck && !speed);
 mission_handle_keys(1,0);assert(g_app.mode==MODE_IDLE);
 setup(MS_SEPARATE);tick(0);now+=2500;tick(0);
 assert(g_app.mstep==MS_HOLD && !speed && !turn);
 ticks(2);assert(g_app.mstep==MS_HOLD && !speed);tick(1);assert(g_app.mstep==MS_RETRY_BACKOFF);
 setup(MS_ESCORT_PUSH);slope();ticks(5);now+=401;tick(0);assert(!speed && !turn);
 now+=MATCH_MS;tick(1);assert(g_app.mstep==MS_DONE && !speed);
 printf("PASS: tilt=%d, link loss, frame continuity, recheck, hard stops and match end\n", ENABLE_TILT_GUARD);
}


