#include "app.h"
#include "util.h"
#include "timer.h"
#include "horn.h"

const int touch_sensor = EV3_PORT_1;
const int touch_sensor2 = EV3_PORT_2;
const int color_sensor = EV3_PORT_3;
const int sonar_sensor = EV3_PORT_4;
const int left_motor = EV3_PORT_A;
const int right_motor = EV3_PORT_C;

#define DR_POWER 20
int dr_power = DR_POWER;

void driver_turn_left(void) {
  ev3_motor_set_power(left_motor, 0);
  ev3_motor_set_power(right_motor, dr_power);
}

void driver_turn_right(void) {
  ev3_motor_set_power(left_motor, dr_power);
  ev3_motor_set_power(right_motor, 0);
}

void driver_stop(void) {
  ev3_motor_stop(left_motor, false);
  ev3_motor_stop(right_motor, false);
}

void driver_init(void) {
  ev3_motor_config(left_motor, LARGE_MOTOR);
  ev3_motor_config(right_motor, LARGE_MOTOR);
}

#define LM_THRESHOLD 20
int lm_threshold = LM_THRESHOLD;

void linemon_init(void) {
  ev3_sensor_config(color_sensor, COLOR_SENSOR);
}

int linemon_is_online(void) {
  return( ev3_color_sensor_get_reflect(color_sensor)
    < lm_threshold );
}

void bumper_init(void) {
  ev3_sensor_config(touch_sensor, TOUCH_SENSOR);
}

int bumper_is_pushed(void) {
  return ev3_touch_sensor_is_pressed(touch_sensor);
}

void carrier_init(void) {
  ev3_sensor_config(touch_sensor2, TOUCH_SENSOR);
}

int carrier_cargo_is_loaded(void) {
  return ev3_touch_sensor_is_pressed(touch_sensor2);
}

#define WD_THRESHOLD 10
int wd_threshold = WD_THRESHOLD;

void wall_detector_init(void) {
  ev3_sensor_config(sonar_sensor, ULTRASONIC_SENSOR);
}

int wall_detector_is_detected( void ) {
  int distance = ev3_ultrasonic_sensor_get_distance( sonar_sensor );
  if( 2 <= distance && distance <= wd_threshold ) {
    return true;
  }
  return false;
}

void tracer_init(void) {
  linemon_init();
  driver_init();
}

void tracer_stop(void) {
  driver_stop();
}

void tracer_run(void) {
  if( linemon_is_online() ) {
    driver_turn_left();
  } else {
    driver_turn_right();
  }
}

typedef enum {
  P_WAIT_FOR_LOADING, P_TRANSPORTING,
  P_TIMED_OUT, P_CARGO_SHIFTING,
  P_WAIT_FOR_UNLOADING, P_RETURNING, P_ARRIVED
} porter_state;

static porter_state p_state;
static int p_is_entry;

void porter_init(void) {
  tracer_init();
  bumper_init();
  carrier_init();
  wall_detector_init();
  p_state = P_WAIT_FOR_LOADING;
  p_is_entry = true;
}

#define ENTRY if(p_is_entry){p_is_entry=false;
#define DO }{
#define EVTCHK(f,s) if((f)){p_state=(s);p_is_entry=true;}
#define EXIT }if(p_is_entry){
#define END }

void porter_transport(void) {
  num_f( p_state, 2 );
  switch( p_state ) {
  case P_WAIT_FOR_LOADING:
    ENTRY
      timer_start( 10000 * 1000 );
    DO
    EVTCHK(timer_is_timedout(),P_TIMED_OUT)
    EVTCHK(carrier_cargo_is_loaded(),P_TRANSPORTING)
    EXIT
      timer_stop();
    END
    break;
  case P_TIMED_OUT:
    ENTRY
      horn_confirmation();
    DO
    EVTCHK(true,P_WAIT_FOR_LOADING)
    EXIT
    END
    break;
  case P_TRANSPORTING:
    ENTRY
    DO
      tracer_run();
    EVTCHK(wall_detector_is_detected(),P_WAIT_FOR_UNLOADING)
    EVTCHK(!carrier_cargo_is_loaded(),P_CARGO_SHIFTING)
    EXIT
      tracer_stop();
    END
    break;
  case P_CARGO_SHIFTING:
    ENTRY
      timer_start(5000 * 1000);
      horn_warning();
    DO
    EVTCHK(carrier_cargo_is_loaded(),P_TRANSPORTING)
    EVTCHK(timer_is_timedout(),P_CARGO_SHIFTING)
    EXIT
      timer_stop();
    END
    break;
  case P_WAIT_FOR_UNLOADING:
    ENTRY
      timer_start(10000 *1000 );
      horn_arrived();
    DO
    EVTCHK(!carrier_cargo_is_loaded(),P_RETURNING)
    EVTCHK(timer_is_timedout(),P_WAIT_FOR_UNLOADING)
    EXIT
      timer_stop();
    END
    break;
  case P_RETURNING:
    ENTRY
    DO
      tracer_run();
    EVTCHK(bumper_is_pushed(),P_ARRIVED)
    EXIT
      tracer_stop();
    END
    break;
  case P_ARRIVED:
    ENTRY
      horn_arrived();
    DO
    EXIT
    END
    break;
  }
}

void main_task(intptr_t unused) {
  static int is_initialized = false;
  if(! is_initialized ) {
    is_initialized = true;
    init_f("sample04-02");
    porter_init();
  }

  porter_transport();

  ext_tsk();
}
