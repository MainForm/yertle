#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pwm_control.h"
#include "motor_control.h"
#include "position_pid.h"
#include "sensor_task.h"
#include "host_protocol.h"
#include "calibration_store.h"
void calibration_memory_reset(void);
static void seed_calibration(void){calibration_memory_reset();calibration_cache_init();
 const uint8_t zero[2]={0};for(unsigned id=1;id<=12;++id)assert(calibration_cache_observe((uint8_t)id,31,zero,2));}
static uint32_t tick;static unsigned critical,on_count,off_count,write_count,completed;
static unsigned off_verify_calls;
static bool stop_during_off_check, off_read_ok;
static bool pwm_auto_enable;static uint16_t servo_torque_on;
static bool stop_requested,armed,off_ok,mode_ok,feedback_ok,write_ok,cancel_on;
static uint16_t on_mask;static int16_t sent[12];static motor_feedback_set_t feedback;
static uint16_t physical_pwm, missing_modes;
void pwm_test_enter(void){++critical;}void pwm_test_exit(void){assert(critical);--critical;}
uint32_t xTaskGetTickCount(void){return tick;}
host_fsm_state_t host_protocol_get_state(void){return armed?HOST_FSM_ARMED:HOST_FSM_DISARMED;}
bool host_protocol_is_armed(void){return armed;}bool host_protocol_is_stop_requested(void){return stop_requested;}
void host_protocol_request_motor_stop(void){stop_requested=true;armed=false;}
void host_protocol_request_target_timeout(void){host_protocol_request_motor_stop();}
void host_protocol_latch_fault(host_fault_reason_t reason)
{ assert(reason==HOST_FAULT_SERVO); host_protocol_request_motor_stop(); }
motor_device_status_t motor_device_write_targets(const motor_target_set_t *targets)
{assert(!critical && targets);++write_count;return write_ok?MOTOR_DEVICE_OK:MOTOR_DEVICE_UART_ERROR;}
void host_protocol_complete_safe_stop(void){++completed;stop_requested=false;}
bool motor_device_validate_targets(const motor_target_set_t *g){if(!g)return false;for(unsigned i=0;i<12;++i)if(g->motor[i].position>4095||g->motor[i].speed>32767)return false;return true;}
motor_device_status_t motor_device_set_torque(bool on){assert(!critical&&!on);++off_count;if(off_ok)servo_torque_on=0;return off_ok?MOTOR_DEVICE_OK:MOTOR_DEVICE_UART_ERROR;}
motor_device_status_t motor_device_torque_mask(uint16_t mask,bool on){assert(!critical);if(on){++on_count;on_mask=mask;if(cancel_on)motor_control_stop(YPWM_REASON_RELEASE);}else{++off_count;if(off_ok)servo_torque_on&=(uint16_t)~mask;}return off_ok?MOTOR_DEVICE_OK:MOTOR_DEVICE_UART_ERROR;}
bool motor_device_verify_torque_off(uint16_t *unknown)
{
    assert(!critical);
    ++off_verify_calls;
    if (stop_during_off_check) {
        stop_during_off_check=false;
        const unsigned before=completed;
        stop_requested=true;
        motor_control_service();
        assert(completed==before);
    }
    *unknown=off_ok&&off_read_ok?servo_torque_on:YPWM_ALL_MASK;
    return *unknown==0;
}
bool motor_device_verify_modes(uint8_t backend,uint16_t mask,uint16_t *verified){assert(!critical);(void)backend;*verified=mode_ok?mask:0;return mode_ok;}
void motor_device_read_modes(uint16_t *position, uint16_t *pwm)
{
    assert(!critical);
    *position=(uint16_t)(YPWM_ALL_MASK & ~physical_pwm & ~missing_modes);
    *pwm=(uint16_t)(physical_pwm & ~missing_modes);
}
motor_device_status_t motor_device_write_pwm(uint16_t mask,const int16_t values[12]){assert(!critical&&mask);++write_count;if(write_ok){memcpy(sent,values,sizeof sent);if(pwm_auto_enable)servo_torque_on=mask;}return write_ok?MOTOR_DEVICE_OK:MOTOR_DEVICE_UART_ERROR;}
bool sensor_get_motor_feedback_snapshot(motor_feedback_set_t *f){assert(!critical);*f=feedback;return feedback_ok;}
static uint8_t phase(void){uint8_t b[YPWM_STATUS_LENGTH];assert(pwm_control_status(b,true));return b[3];}
static uint8_t reason(void){uint8_t b[YPWM_STATUS_LENGTH];assert(pwm_control_status(b,true));return b[7];}
static void reset(void){
 seed_calibration();pwm_auto_enable=false;servo_torque_on=0;
 off_verify_calls=0;stop_during_off_check=false;off_read_ok=true;
 tick=100;critical=on_count=off_count=write_count=completed=0;on_mask=0;stop_requested=armed=false;
 off_ok=mode_ok=feedback_ok=write_ok=true;cancel_on=false;memset(sent,0,sizeof sent);
 physical_pwm=missing_modes=0;
 memset(&feedback,0,sizeof feedback);feedback.valid_mask=YPWM_ALL_MASK;feedback.uptime_ms=tick;feedback.sequence=1;
 for(unsigned i=0;i<12;++i){feedback.motor[i].position=2048;feedback.motor[i].valid=true;feedback.motor[i].voltage=60;}
 motor_control_init();assert(!motor_control_can_arm());motor_control_service();assert(motor_control_position_ready());motor_control_service();
 assert(phase()==1U); /* Existing PC contract for position READY. */
}
static void change_mode(unsigned id, uint8_t value, motor_register_write_status_t status)
{
    assert(motor_control_set_register_write(true)==YPWM_OK);
    assert(motor_control_register_write_active());
    assert(motor_control_begin_register_write((uint8_t)id));
    assert(!motor_control_can_arm() && !motor_control_accepts_targets());
    motor_register_write_report_t report = motor_register_initial_report();
    report.status = status;
    if (status == MOTOR_WRITE_OK) {
        const uint16_t bit = (uint16_t)(1U << (id - 1U));
        if (value == 2U) physical_pwm |= bit;
        else physical_pwm &= (uint16_t)~bit;
        report.verified_value = value;
    }
    motor_control_finish_register_write(0x21U,&report);
    assert(motor_control_set_register_write(false)==YPWM_OK);
}
static void configure_pwm(void)
{
    for (unsigned id=1; id<=12; ++id) change_mode(id,2,MOTOR_WRITE_OK);
    assert(phase()==MOTOR_CONTROL_READY && motor_control_can_arm());
}
static motor_target_set_t goals(uint16_t mask){motor_target_set_t g={0};for(unsigned i=0;i<12;++i){g.motor[i].position=(uint16_t)((mask&(1U<<i))?2200:2048);g.motor[i].speed=200;}return g;}
static void ready(uint16_t goal_mask){
 configure_pwm(); armed=true;
 motor_target_set_t g=goals(goal_mask);assert(motor_control_submit_targets(&g));motor_control_service();
 assert(phase()==MOTOR_CONTROL_ACTIVE&&on_count==1&&on_mask==YPWM_ALL_MASK);
}
static void advance(void){tick+=20;feedback.uptime_ms=tick;++feedback.sequence;}
static void stopped(uint8_t why){
 if(phase()!=MOTOR_CONTROL_STOPPING||reason()!=why)
  fprintf(stderr,"stop expected reason %u, actual phase %u reason %u\n",(unsigned)why,(unsigned)phase(),(unsigned)reason());
 assert(phase()==MOTOR_CONTROL_STOPPING&&reason()==why);
 for(unsigned attempt=0;attempt<30&&phase()==MOTOR_CONTROL_STOPPING;++attempt){motor_control_service();advance();}
 assert(phase()==MOTOR_CONTROL_READY&&completed==1&&!armed);}
static void current_is_host_owned(int16_t raw,bool all){
 reset();ready(8);
 if(all){for(unsigned i=0;i<12;++i)feedback.motor[i].current=raw;}
 else feedback.motor[3].current=raw;
 const unsigned writes=write_count;advance();motor_control_service();
 assert(phase()==MOTOR_CONTROL_ACTIVE&&armed&&!stop_requested&&write_count==writes+1);
 for(unsigned i=0;i<12;++i)assert(feedback.motor[i].current==((all||i==3)?raw:0));
 /* A PC release still stops PWM and verifies torqueOFF after high telemetry. */
 motor_control_stop(YPWM_REASON_RELEASE);
 stopped(YPWM_REASON_RELEASE);assert(sent[3]==0&&off_count>0);
}
static void register_write_safe_stop_tests(void)
{
    reset();
    assert(motor_control_set_register_write(true)==YPWM_OK);
    const unsigned previous_checks=off_verify_calls, previous_off=off_count;
    stop_requested=true;
    motor_control_service();
    assert(completed==1 && phase()==MOTOR_CONTROL_REGISTER_WRITE && !motor_control_can_arm());
    assert(off_verify_calls==previous_checks && off_count==previous_off && write_count==0);

    reset();
    stop_during_off_check=true;
    assert(motor_control_set_register_write(true)==YPWM_INVALID_STATE);
    assert(completed==0 && phase()==MOTOR_CONTROL_REGISTER_WRITE);
    motor_control_service();
    assert(completed==1 && phase()==MOTOR_CONTROL_REGISTER_WRITE);

    assert(motor_control_begin_register_write(1));
    stop_requested=true;
    motor_control_service();
    assert(completed==1);
    motor_register_write_report_t report=motor_register_initial_report();
    report.status=MOTOR_WRITE_OK;
    motor_control_finish_register_write(0x15U,&report);
    motor_control_service();
    assert(completed==2 && phase()==MOTOR_CONTROL_REGISTER_WRITE);

    assert(motor_control_begin_register_write(1));
    report.status=MOTOR_WRITE_IO_ERROR;
    report.target_write_attempted=true;
    report.torque_off_confirmed=true;
    motor_control_finish_register_write(MOTOR_REGISTER_CALIBRATION_COMMAND,&report);
    stop_requested=true;
    motor_control_service();
    assert(completed==3 && phase()==MOTOR_CONTROL_REGISTER_WRITE);

    assert(motor_control_set_register_write(false)==YPWM_OK);
    configure_pwm();
    assert(motor_control_set_register_write(true)==YPWM_OK);
    assert(motor_control_begin_register_write(1));
    report.torque_off_confirmed=false;
    motor_control_finish_register_write(MOTOR_REGISTER_CALIBRATION_COMMAND,&report);
    servo_torque_on=1;
    pwm_auto_enable=true;
    const unsigned before_recovery=off_count, before_verify=off_verify_calls;
    off_ok=false;
    motor_control_stop(YPWM_REASON_RELEASE);
    assert(phase()==MOTOR_CONTROL_REGISTER_WRITE);
    motor_control_service();
    assert(completed==3 && phase()==MOTOR_CONTROL_REGISTER_WRITE && servo_torque_on);
    assert(off_count==before_recovery+1 && off_verify_calls==before_verify && write_count==0);
    assert(!motor_control_can_arm() && !motor_control_begin_register_write(2));
    assert(motor_control_set_register_write(false)==YPWM_INVALID_STATE);

    off_ok=true;
    off_read_ok=false;
    motor_control_service();
    assert(completed==3 && phase()==MOTOR_CONTROL_REGISTER_WRITE && !servo_torque_on);
    assert(off_count==before_recovery+2 && off_verify_calls==before_verify+1 && write_count==0);

    off_read_ok=true;
    motor_control_service();
    assert(completed==4 && phase()==MOTOR_CONTROL_REGISTER_WRITE && !servo_torque_on);
    assert(off_count==before_recovery+3 && off_verify_calls==before_verify+2 && write_count==0);
    assert(!motor_control_can_arm());
    assert(motor_control_set_register_write(false)==YPWM_OK && motor_control_can_arm());
}
static void uniform_mode_tests(void)
{
    int16_t raw[12]={0};
    motor_target_set_t goal=goals(YPWM_ALL_MASK);
    reset();
    change_mode(1,2,MOTOR_WRITE_OK);
    assert(phase()==MOTOR_CONTROL_FAILED && reason()==YPWM_REASON_MODE_MIXED);
    assert(!motor_control_can_arm() && !motor_control_accepts_targets());
    assert(!motor_control_submit_targets(&goal) && pwm_control_submit_raw(raw,42)==YPWM_PWM_MODE_REQUIRED);
    motor_control_connection_reset();
    assert(physical_pwm==1U && phase()==MOTOR_CONTROL_FAILED);
    motor_control_init(); motor_control_service();
    assert(phase()==MOTOR_CONTROL_FAILED && reason()==YPWM_REASON_MODE_MIXED && !on_count);
    configure_pwm();
    motor_control_init(); motor_control_service();
    assert(phase()==MOTOR_CONTROL_READY && motor_control_can_arm());
    change_mode(4,0,MOTOR_WRITE_IO_ERROR);
    assert(phase()==MOTOR_CONTROL_FAILED && reason()==YPWM_REASON_MODE_UNVERIFIED);
    change_mode(4,2,MOTOR_WRITE_OK);
    assert(motor_control_can_arm());
    missing_modes=4U;
    motor_control_init(); motor_control_service();
    assert(phase()==MOTOR_CONTROL_FAILED && reason()==YPWM_REASON_MODE_UNVERIFIED);
    missing_modes=0;
    change_mode(3,2,MOTOR_WRITE_OK);
    assert(motor_control_can_arm());
    for (unsigned id=1;id<=12;++id) change_mode(id,0,MOTOR_WRITE_OK);
    assert(motor_control_position_ready() && motor_control_can_arm());
    armed=true;
    assert(!motor_control_begin_register_write(1));
}
static void direct_pwm_tests(void){
 int16_t raw[12]={0};uint16_t seq;uint8_t result;
 reset();assert(pwm_control_submit_raw(raw,50)==YPWM_PWM_MODE_REQUIRED);
 configure_pwm();raw[0]=1;assert(pwm_control_submit_raw(raw,51)==YPWM_INVALID_STATE);
 raw[0]=0;const unsigned before_on=on_count;
 assert(pwm_control_submit_raw(raw,52)==0&&!pwm_control_take_raw_result(&seq,&result));
 motor_control_service(); assert(pwm_control_take_raw_result(&seq,&result)&&seq==52&&result==0);
 assert(on_count==before_on&&!motor_control_can_arm()&&phase()==MOTOR_CONTROL_READY);
 reset();configure_pwm();mode_ok=false;
 assert(pwm_control_submit_raw(raw,57)==0);const unsigned no_tx=write_count;
 motor_control_service(); assert(pwm_control_take_raw_result(&seq,&result)&&result==YPWM_PWM_MODE_REQUIRED&&write_count==no_tx);
 reset();ready(YPWM_ALL_MASK);raw[0]=-777;raw[1]=713;raw[11]=-1;advance();
 assert(pwm_control_submit_raw(raw,53)==0); motor_control_service();
 assert(pwm_control_take_raw_result(&seq,&result)&&seq==53&&result==0);
 assert(memcmp(raw,sent,sizeof raw)==0); /* bypass P/I/D and reference profile */
 raw[0]=-1001;assert(pwm_control_submit_raw(raw,54)==YPWM_INVALID_PAYLOAD);raw[0]=-777;
 /* A new position packet switches back to PID with fresh measured history. */
 motor_target_set_t g=goals(YPWM_ALL_MASK);advance();assert(motor_control_submit_targets(&g));
 motor_control_service(); assert(sent[0]!=raw[0]);
 /* Raw output has the same target TTL and stop path. */
 advance();assert(pwm_control_submit_raw(raw,55)==0); motor_control_service();
 assert(pwm_control_take_raw_result(&seq,&result)&&result==0);tick+=MOTOR_CONTROL_TARGET_TIMEOUT_MS;
 motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);stopped(YPWM_REASON_TTL);
 reset();ready(YPWM_ALL_MASK);assert(pwm_control_submit_raw(raw,56)==0);
 motor_control_stop(YPWM_REASON_RELEASE);
 assert(pwm_control_take_raw_result(&seq,&result)&&seq==56&&result==YPWM_INVALID_STATE);
 reset();configure_pwm();armed=true;cancel_on=true;
 assert(pwm_control_submit_raw(raw,58)==0); motor_control_service();
 assert(pwm_control_take_raw_result(&seq,&result)&&result==YPWM_INVALID_STATE&&phase()==MOTOR_CONTROL_STOPPING);
 assert(off_count>0);stopped(YPWM_REASON_RELEASE);
 reset();ready(YPWM_ALL_MASK);advance();write_ok=false;
 for(unsigned i=0;i<3;++i){
  assert(pwm_control_submit_raw(raw,(uint16_t)(59U+i))==0);
  motor_control_service();
  assert(pwm_control_take_raw_result(&seq,&result)&&result==YPWM_MODE_FAILED);
  assert(phase()==(i<2U?MOTOR_CONTROL_ACTIVE:MOTOR_CONTROL_STOPPING));
 }
 assert(reason()==YPWM_REASON_DRIVER);
}
static void calibrated_pid_tests(void){
 const uint16_t offsets[]={3011,1328,1432};
 const int16_t wire[]={1085,3376,3480};
 for(unsigned id=1;id<=3;++id){
  reset();const uint8_t bytes[]={(uint8_t)offsets[id-1],(uint8_t)(offsets[id-1]>>8)};
  assert(calibration_cache_observe((uint8_t)id,31,bytes,2));
  const uint16_t mask=(uint16_t)(1U<<(id-1));
  configure_pwm();
  assert(motor_control_can_arm());armed=true;feedback.motor[id-1].position=wire[id-1];
  motor_target_set_t g=goals(mask);g.motor[id-1].position=2048;
  assert(motor_control_submit_targets(&g)); motor_control_service();
  assert(phase()==MOTOR_CONTROL_ACTIVE&&sent[id-1]==0); /* calibrated current == target */
  assert(feedback.motor[id-1].position==wire[id-1]); /* raw snapshot preserved */
 }
 reset();configure_pwm();
 calibration_memory_reset();calibration_cache_init();assert(!motor_control_can_arm());
 armed=true;motor_target_set_t g=goals(1);const unsigned writes=write_count;
 assert(motor_control_submit_targets(&g)); motor_control_service();
 assert(phase()==MOTOR_CONTROL_STOPPING&&reason()==YPWM_REASON_CALIBRATION&&write_count==writes);
}
static void motor_polarity_service_tests(void){
 const int8_t expected[12]={-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1};
 for(int direction=-1;direction<=1;direction+=2){
  reset();ready(YPWM_ALL_MASK);
  motor_target_set_t target=goals(YPWM_ALL_MASK);
  for(unsigned i=0;i<12;++i){target.motor[i].position=(uint16_t)(2048+direction*100);target.motor[i].speed=30000;}
  advance();assert(motor_control_submit_targets(&target)); motor_control_service();
  for(unsigned i=0;i<12;++i)assert(sent[i]*direction*expected[i]>0);
 }
}
static void pid_trace_tests(void){
 uint8_t b[64],stats[28];reset();ready(YPWM_ALL_MASK);
 assert(pwm_control_pid_detail(b));FILE *fixture=fopen("pid_detail_fixture.bin","wb");assert(fixture);assert(fwrite(b,1,64,fixture)==64);const uint32_t first=ypwm_u32(b+2);
 assert(b[0]==7&&b[1]==2&&b[12]==1&&b[13]==2&&ypwm_u32(b+14)==20);
 for(unsigned j=0;j<2;++j){float reference,error,term;memcpy(&reference,b+18+j*23,4);
  memcpy(&error,b+22+j*23,4);memcpy(&term,b+26+j*23,4);
  assert(reference>2048&&error>0&&term>0&&b[40+j*23]&1);
  assert((int16_t)ypwm_u16(b+38+j*23)==sent[j]);
  assert(b[40+j*23]&32); /* IDs1/2 reversed, P/I/D remain pre-polarity */
  assert(sent[j]<0);}
 pwm_control_pid_detail_result(true);
 advance();motor_control_service();advance();motor_control_service(); /* pending replaced */
 for(unsigned pair=1;pair<6;++pair){assert(pwm_control_pid_detail(b));assert(b[12]==pair*2+1&&ypwm_u32(b+2)==first);assert(fwrite(b,1,64,fixture)==64);pwm_control_pid_detail_result(true);}
 assert(fclose(fixture)==0);
 assert(pwm_control_pid_detail(b)&&ypwm_u32(b+2)==feedback.sequence);pwm_control_pid_detail_result(false);
 assert(!pwm_control_pid_detail(b));tick+=1000;
 assert(pwm_control_pid_stats(stats)&&ypwm_u32(stats+8)==3&&ypwm_u32(stats+12)==1&&ypwm_u32(stats+16)==1&&ypwm_u32(stats+20)==1);
 reset();ready(1);assert(pwm_control_pid_detail(b));assert(b[40]&1);assert(b[63]&1);
 for(unsigned pair=0;pair<6;++pair){assert(pwm_control_pid_detail(b));pwm_control_pid_detail_result(true);}
 advance();write_ok=false;motor_control_service();assert(!pwm_control_pid_detail(b)); /* no fake sent result */
}
static void pid_output_tests(void)
{
    uint8_t b[YPWM_PID_OUTPUT_LENGTH];
    reset();
    assert(!pwm_control_take_pid_output(b));
    ready(YPWM_ALL_MASK);
    assert(pwm_control_take_pid_output(b));
    assert(b[0] == YPWM_PID_OUTPUT_EVENT && b[1] == 1U && b[2] == YPWM_OK);
    assert(ypwm_u32(b + 4) == 1U && ypwm_u32(b + 8) == feedback.sequence);
    assert(ypwm_u32(b + 12) == feedback.uptime_ms && ypwm_u16(b + 18) == YPWM_ALL_MASK);
    assert(ypwm_u32(b + 20) == 20U && ypwm_u32(b + 24) == tick && ypwm_u32(b + 28) == tick);
    for (unsigned i = 0; i < 12; ++i)
        assert((int16_t)ypwm_u16(b + YPWM_PID_OUTPUT_DUTY_OFFSET + 2U * i) == sent[i]);
    motor_control_service(); /* same feedback sample */
    assert(!pwm_control_take_pid_output(b));

    motor_target_set_t target = goals(YPWM_ALL_MASK);
    target.sequence = 42U;
    assert(motor_control_submit_targets(&target));
    write_ok = false;
    advance();
    motor_control_service();
    assert(pwm_control_take_pid_output(b));
    assert(b[2] == YPWM_MODE_FAILED && ypwm_u16(b + 16) == 42U);
    assert((int16_t)ypwm_u16(b + YPWM_PID_OUTPUT_DUTY_OFFSET) < 0);
    pwm_control_pid_output_tx_failed();
    write_ok = true;
    for (unsigned i = 0; i < 5; ++i) { advance(); motor_control_service(); }
    for (unsigned i = 0; i < 4; ++i) {
        assert(pwm_control_take_pid_output(b));
        assert(ypwm_u32(b + 4) == 3U + i && ypwm_u32(b + 32) == 2U);
    }
    assert(!pwm_control_take_pid_output(b));
    advance();
    motor_control_service();
    assert(pwm_control_take_pid_output(b) && ypwm_u32(b + 4) == 8U);
    advance();
    motor_control_service();
    motor_control_connection_reset();
    assert(!pwm_control_take_pid_output(b));
}
static void return_first_tests(void){
 /* Simulate physical encoder progress, not only a goal/reference update. */
 reset();ready(YPWM_ALL_MASK);feedback.motor[0].position=2100;feedback.motor[1].position=1990;advance();motor_control_service();
 motor_control_stop(YPWM_REASON_LINK);const unsigned before_off=off_count;
 motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING&&off_count==before_off);
 const unsigned before_write=write_count;motor_control_service(); assert(write_count==before_write);
 assert(sent[0]==100 && sent[1]==-100 && sent[2]==0); /* start at 10% PWM toward 2048, 0 inside tolerance */
 advance();feedback.motor[0].position=2088;feedback.motor[1].position=1990;motor_control_service();
 assert(sent[0]==75 && sent[1]==-115); /* motor0 overspeed (600 raw/s) reduces PWM; motor1 stalled increases PWM */
 for(unsigned a=0;a<4;++a){advance();feedback.motor[0].position-=4;feedback.motor[1].position+=4;motor_control_service();}
 feedback.motor[0].position=2048;feedback.motor[1].position=2048;
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_READY&&completed==1);
 assert(off_count>before_off&&servo_torque_on==0);
 uint8_t detail[20];assert(pwm_control_stop_detail(detail)&&detail[2]==2&&ypwm_u16(detail+16)==0&&ypwm_u16(detail+18)==0);
 /* New session must reset numerical history after the return has finished. */
 motor_control_on_armed();armed=true;motor_target_set_t g=goals(YPWM_ALL_MASK);advance();
 assert(motor_control_submit_targets(&g)); motor_control_service();
 uint8_t trace[64];assert(pwm_control_pid_detail(trace));assert(trace[40]&64U);

 uint8_t snap[YPWM_STOP_SNAPSHOT_LENGTH], saved[YPWM_STOP_SNAPSHOT_LENGTH];
 while(pwm_control_stop_snapshot(snap)) pwm_control_stop_snapshot_result(true);
 /* Return path must permit 4.1V and fall back to OFF at 4.0V. */
 reset();ready(YPWM_ALL_MASK);feedback.motor[0].position=2100;feedback.motor[0].voltage=41;
 motor_control_stop(YPWM_REASON_RELEASE);motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 feedback.motor[0].voltage=40;advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_READY);
 assert(pwm_control_stop_detail(detail)&&detail[2]==5&&servo_torque_on==0);
 assert(pwm_control_stop_snapshot(snap) && snap[0]==9 && snap[1]==2 && snap[2]==5);
 memcpy(saved,snap,sizeof snap); pwm_control_stop_snapshot_result(false);
 assert(pwm_control_stop_snapshot(snap) && memcmp(saved,snap,sizeof snap)==0);
 for(unsigned part=0;part<3;++part){assert(pwm_control_stop_snapshot(snap)&&snap[3]==part);pwm_control_stop_snapshot_result(true);}
 assert(!pwm_control_stop_snapshot(snap));
 /* Failed OFF attempts must not send PWM0 again and re-enable the servo. */
 reset();ready(YPWM_ALL_MASK);pwm_auto_enable=true;off_ok=false;
 motor_control_stop(YPWM_REASON_RELEASE);
 const unsigned writes_at_stop=write_count;
 for(unsigned i=0;i<3;++i){advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);}
 const unsigned writes_at_off=write_count;
 assert(writes_at_off>writes_at_stop&&completed==0U);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING&&write_count==writes_at_off);
 off_ok=true;advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_READY&&completed==1U);
 assert(write_count==writes_at_off&&servo_torque_on==0U);
 /* A mechanically stalled motor ramps to 500 PWM first, then stalls after 500ms at 500. */
 reset();ready(YPWM_ALL_MASK);feedback.motor[0].position=2100;motor_control_stop(YPWM_REASON_RELEASE);
 for(unsigned a=0;a<26;++a){advance();motor_control_service();assert(phase()==MOTOR_CONTROL_STOPPING);} /* < 500 PWM: no stall yet */
 for(unsigned a=0;a<40&&phase()==MOTOR_CONTROL_STOPPING;++a){advance();motor_control_service();}
 assert(phase()==MOTOR_CONTROL_READY&&completed==1);
 assert(pwm_control_stop_detail(detail)&&detail[2]==7);
 assert(pwm_control_stop_snapshot(snap)&&snap[0]==9&&snap[1]==2&&snap[2]==7&&snap[3]==0&&snap[4]==1&&snap[5]==1);
 assert(ypwm_u16(snap+10)>=1000 && ypwm_u16(snap+16)==2100 && ypwm_u16(snap+18)==52 && ypwm_u16(snap+20)>=500 && ypwm_u16(snap+22)==UINT16_MAX && (int16_t)ypwm_u16(snap+24)==500);
 for(unsigned part=0;part<3;++part){assert(pwm_control_stop_snapshot(snap)&&snap[3]==part);pwm_control_stop_snapshot_result(true);}
 assert(!pwm_control_stop_snapshot(snap));
 /* Read failures count once per 20ms, recover on a good sample. */
 reset();ready(YPWM_ALL_MASK);feedback.motor[0].position=2100;
 motor_control_stop(YPWM_REASON_SENSOR);const unsigned off_before=off_count;feedback_ok=false;
 motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING&&off_count==off_before);
 motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 feedback_ok=true;advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 assert(sent[0] == 100); /* starts at 10% return PWM */
 assert(sent[1] == 0); /* within tolerance: no bang-bang PWM */
 feedback_ok=false;advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_READY&&servo_torque_on==0);
 assert(pwm_control_stop_detail(detail)&&detail[2]==4);
 /* Incomplete samples also need three failed opportunities. */
 reset();ready(YPWM_ALL_MASK);feedback.motor[0].position=2100;motor_control_stop(YPWM_REASON_RELEASE);
 feedback.valid_mask=0;motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_READY&&servo_torque_on==0);
 /* A frozen sequence is eventually a failure. */
 reset();ready(YPWM_ALL_MASK);feedback.motor[0].position=2100;motor_control_stop(YPWM_REASON_RELEASE);
 motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 for(unsigned i=0;i<2;++i){tick+=20;motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);}
 tick+=20;motor_control_service(); assert(phase()==MOTOR_CONTROL_READY&&servo_torque_on==0);
 /* Nonzero calibration must be removed before checking the raw2048 center. */
 reset();ready(YPWM_ALL_MASK);const uint8_t offset[2]={100,0};
 assert(calibration_cache_observe(1,31,offset,2));feedback.motor[0].position=2148;
 motor_control_stop(YPWM_REASON_RELEASE);stopped(YPWM_REASON_RELEASE);
}
static void speed_acc_do_not_shape_pwm(void){
 const uint16_t speeds[]={0,1,200,3000,32767};
 const uint8_t accs[]={0,10,100,255};int16_t expected[12]={0};
 for(unsigned v=0;v<sizeof speeds/sizeof speeds[0];++v)for(unsigned a=0;a<sizeof accs/sizeof accs[0];++a){
  reset();ready(YPWM_ALL_MASK);advance();motor_target_set_t g=goals(YPWM_ALL_MASK);
  for(unsigned i=0;i<12;++i){g.motor[i].position=2148;g.motor[i].speed=speeds[v];g.motor[i].acceleration=accs[a];}
  assert(motor_control_submit_targets(&g));motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
  if(!v&&!a)memcpy(expected,sent,sizeof sent);else assert(memcmp(expected,sent,sizeof sent)==0);
 }
}
static void removed_time_limits_and_retained_target_ttl(void){
 motor_target_set_t g;uint8_t b[64];
 /* Same-valued target packets keep the target TTL alive beyond500ms. */
 reset();ready(8);g=goals(8);
 for(unsigned j=0;j<60;++j){advance();assert(motor_control_submit_targets(&g)); motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);}
 /* Fresh feedback alone DOES NOT refresh accepted target time. */
 reset();ready(8);
 for(unsigned j=0;j<24;++j){advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);}
 advance();motor_control_service();stopped(YPWM_REASON_TTL);
 /* No service-gap/feedback-dt ceiling; retain current target packets. */
 const unsigned gaps[]={31,51,100,300,1000};
 for(unsigned j=0;j<sizeof gaps/sizeof gaps[0];++j){
  reset();ready(8);tick+=gaps[j];++feedback.sequence;feedback.uptime_ms=tick;g=goals(8);
  assert(motor_control_submit_targets(&g)); motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
  assert(pwm_control_pid_detail(b)&&ypwm_u32(b+14)==gaps[j]);
 }
 /* An old but otherwise complete, advancing sample is not an age stop. */
 reset();ready(8);tick+=100;++feedback.sequence;feedback.uptime_ms+=20;
 motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 /* Direct PWM also ignores old service/feedback age while targets refresh. */
 reset();ready(8);tick+=100;
 {int16_t raw[12]={0};uint16_t sequence;uint8_t result;raw[3]=100;
  assert(pwm_control_submit_raw(raw,77)==0); motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
  assert(pwm_control_take_raw_result(&sequence,&result)&&sequence==77&&result==0&&sent[3]==100);}
 /* Duplicate samples do not integrate, zero/backward dt stays invalid. */
 reset();ready(8);++feedback.sequence;tick+=20;
 motor_control_service();stopped(YPWM_REASON_SENSOR);
 reset();ready(8);++feedback.sequence;--feedback.uptime_ms;tick+=20;
 motor_control_service();stopped(YPWM_REASON_SENSOR);
 /* Return PID also accepts a300ms gap, still bounded by return progress. */
 reset();ready(YPWM_ALL_MASK);feedback.motor[0].position=2100;motor_control_stop(YPWM_REASON_RELEASE);
 motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);tick+=300;++feedback.sequence;feedback.uptime_ms=tick;
 motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);
 /* Three consecutive hot sequences still trip even100ms apart. */
 reset();ready(8);feedback.motor[3].temperature=60;
 for(unsigned j=0;j<2;++j){tick+=100;++feedback.sequence;feedback.uptime_ms=tick;motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);}
 tick+=100;++feedback.sequence;feedback.uptime_ms=tick;motor_control_service();stopped(YPWM_REASON_THERMAL_VOLTAGE);
}
static void common_position_lifecycle_test(void)
{
 reset();
 armed=true;
 motor_control_on_armed();
 const motor_target_set_t target=goals(YPWM_ALL_MASK);
 assert(motor_control_submit_targets(&target));
 motor_control_service();
 assert(on_count==1U && !motor_control_position_ready() && phase()==1U);

 write_ok=false;
 for(unsigned i=0U;i<3U;++i){
  advance();
  motor_control_service();
  assert(phase()==(i<2U?1U:MOTOR_CONTROL_STOPPING));
 }
 assert(reason()==YPWM_REASON_DRIVER);
 write_ok=true;
 for(unsigned i=0U;i<4U;++i){advance();motor_control_service();}
 assert(motor_control_position_ready() && completed==1U && !armed);
 const unsigned writes_at_stop=write_count;
 armed=true;
 motor_control_on_armed();
 motor_control_service();
 assert(write_count==writes_at_stop && on_count==1U);

 feedback.motor[0].voltage=40U;
 assert(motor_control_submit_targets(&target));
 motor_control_service();
 assert(phase()==MOTOR_CONTROL_STOPPING && reason()==YPWM_REASON_THERMAL_VOLTAGE);
 assert(write_count==writes_at_stop && on_count==1U);
}

int main(void){
 register_write_safe_stop_tests();common_position_lifecycle_test();uint8_t b[YPWM_STATUS_LENGTH];
 removed_time_limits_and_retained_target_ttl();
 speed_acc_do_not_shape_pwm();
 return_first_tests();motor_polarity_service_tests();pid_trace_tests();pid_output_tests();calibrated_pid_tests();uniform_mode_tests();direct_pwm_tests();
 reset();ready(8);assert(sent[3]<0&&sent[0]==0);unsigned writes=write_count;tick+=10;motor_control_service(); assert(write_count==writes); /* duplicate sample */
 advance();motor_control_service();assert(sent[3]<0); /* updated sample */
 tick+=500;motor_control_service();stopped(YPWM_REASON_TTL);
 reset();ready(8);feedback.motor[3].position=1000;advance();
 motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE&&!stop_requested);
 assert(sent[3]>=-YPWM_DUTY_LIMIT&&sent[3]<=YPWM_DUTY_LIMIT); /* large error does not stop */
 current_is_host_owned(307,false);current_is_host_owned(308,false);current_is_host_owned(309,false);
 current_is_host_owned(-308,false);current_is_host_owned(INT16_MIN,false);current_is_host_owned(INT16_MAX,false);
 current_is_host_owned(77,true);current_is_host_owned(-77,true); /* absolute sum924raw */
 reset();ready(8);feedback.valid_mask=0;advance();motor_control_service();stopped(YPWM_REASON_SENSOR);
 reset();ready(8);feedback.motor[3].current=308;feedback.motor[3].servo_error=1;advance();motor_control_service();stopped(YPWM_REASON_SENSOR);
 /* Same ID, three consecutive fresh complete snapshots. Duplicates do not count. */
 reset();ready(8);feedback.motor[3].temperature=60;
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 advance();motor_control_service();stopped(YPWM_REASON_THERMAL_VOLTAGE);
 /* A cold sample, missing sequence, or another motor breaks the streak. */
 reset();ready(8);feedback.motor[3].temperature=60;advance();motor_control_service();
 feedback.motor[3].temperature=59;advance();motor_control_service();
 feedback.motor[3].temperature=60;advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 advance();++feedback.sequence;motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 feedback.motor[3].temperature=20;feedback.motor[4].temperature=60;
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 advance();motor_control_service();stopped(YPWM_REASON_THERMAL_VOLTAGE);
 /* 4.1V remains active; 4.0V or below triggers shutdown. */
 reset();ready(8);feedback.motor[3].voltage=41;advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_ACTIVE);
 reset();ready(8);feedback.motor[3].voltage=40;advance();motor_control_service();stopped(YPWM_REASON_THERMAL_VOLTAGE);
 reset();ready(8);feedback.motor[3].voltage=39;advance();motor_control_service();stopped(YPWM_REASON_THERMAL_VOLTAGE);
 reset();ready(8);feedback.motor[3].voltage=75;advance();motor_control_service();stopped(YPWM_REASON_THERMAL_VOLTAGE);
 reset();ready(8);write_ok=false;
 for(unsigned i=0;i<3;++i){
  advance();motor_control_service();
  assert(phase()==(i<2U?MOTOR_CONTROL_ACTIVE:MOTOR_CONTROL_STOPPING));
 }
 write_ok=true;stopped(YPWM_REASON_DRIVER);
 reset();ready(8);motor_control_stop(YPWM_REASON_RELEASE);off_ok=false;
 for(unsigned a=0;a<4;++a){advance();motor_control_service(); assert(phase()==MOTOR_CONTROL_STOPPING);}assert(pwm_control_status(b,true)&&ypwm_u16(b+18)==YPWM_ALL_MASK);off_ok=true;stopped(YPWM_REASON_RELEASE);
 reset();configure_pwm();armed=true;
 motor_target_set_t g=goals(8);assert(motor_control_submit_targets(&g));cancel_on=true;motor_control_service();stopped(YPWM_REASON_RELEASE);
 reset();ready(YPWM_ALL_MASK);for(unsigned i=0;i<12;++i)
  assert(sent[i]*position_pid_motor_polarity((uint8_t)(i+1U))>0);
 for(unsigned i=0;i<80;++i){advance();g=goals(YPWM_ALL_MASK);for(unsigned j=0;j<12;++j)g.motor[j].position=2048;
  assert(motor_control_submit_targets(&g));motor_control_service();assert(phase()==MOTOR_CONTROL_ACTIVE);}
 assert(tick>1000); /* no obsolete one-second bench cutoff */
 reset();motor_control_stop(YPWM_REASON_RELEASE);motor_control_service();assert(phase()==1U&&write_count==0&&on_count==0);
 reset();configure_pwm();armed=true;
 g=goals(YPWM_ALL_MASK);g.motor[0].speed=0;assert(motor_control_submit_targets(&g)); /* ignored in PWM backend */
 puts("F103 PID service: uniform modes, EEPROM boot, host-only current and remaining guards passed");return 0;
}

bool sensor_get_extended_feedback_snapshot(motor_feedback_set_t *m, imu_feedback_t *i, pmw3901_feedback_t *f){memset(i,0,sizeof *i);memset(f,0,sizeof *f);return sensor_get_motor_feedback_snapshot(m);}
