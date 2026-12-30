/***********************************************************************************
 * FILE ID         : gcs_link.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Simple ground-station link over the USB serial port (UART0)
 *
 * A small, plain-text protocol so a PC program (tools/lattice_gcs.py) can see
 * that the flight controller is connected, read the sensors and receiver, and
 * spin single motors for a props-off test. It is NOT MAVLink; it is a stepping
 * stone until MAVLink and Mission Planner support are added.
 *
 * Board -> PC, one line each, NMEA style:  $TYPE,field,field,...*CS\r\n
 *   (CS = XOR of every character between '$' and '*', two hex digits)
 *   $HB,state,uptime_s,version                       2 Hz  heartbeat
 *   $SYS,esc,imu,imu_name,baro,rc_link,gps,compass   2 Hz  1 = OK, 0 = fault,
 *                                                          compass 2 = off while armed
 *   $ATT,roll_cdeg,pitch_cdeg,gx,gy,gz,ax,ay,az      10 Hz gyro 0.1 dps, accel mg
 *   $BAR,pressure_pa,temp_cdegC,alt_cm               2 Hz
 *   $RC,link,ch1,ch2,ch3,ch4,ch5,ch6                 10 Hz us
 *   $GPS,fix,fix_ok,sats,lat_e7,lon_e7,alt_mm,hacc_mm,speed_mms   2 Hz
 *   $MAG,heading_cdeg,mx_mg,my_mg,mz_mg              2 Hz  level heading, FRD mG
 *   $MOT,m1,m2,m3,m4,test_motor                      5 Hz  us actually sent to ESCs
 *   $ACK,command  /  $NAK,command,reason                   replies
 *
 * PC -> board, plain text lines (also easy to type in minicom):
 *   HELLO          start the link; quiets the orchestrator's text status
 *   PING           -> $ACK,PING
 *   MOTOR n us     spin motor n (1..4) at us (1000..1300), props OFF
 *                  repeat at least every 2 s or it stops by itself
 *   STOP           all motors to 1000 us
 *   TEXT ON|OFF    orchestrator text status lines on/off
 *   HELP           list of commands
 ***********************************************************************************/
#ifndef LATTICE_GCS_LINK_H
#define LATTICE_GCS_LINK_H

#include <stdint.h>
#include <stdbool.h>

void gcs_link_init(void);

/* Standalone mode: flight control is NOT running (the pre-flight check
 * failed). The link then reads the IMU, barometer and receiver itself so the
 * PC app still shows live data, reports state "NOT_SAFE", and works out
 * roll/pitch straight from the accelerometer (FRD frame, like the flight
 * code: a sensor with Z up will show about 180 deg of roll here). */
void gcs_link_set_standalone(bool on);

/* True once the PC app has sent HELLO.  Other code then stops printing free
 * text on UART0, which would cut the GCS lines in half. */
bool gcs_link_pc_connected(void);

/* Call every main-loop pass, after orchestrator_step(). Never blocks for
 * more than a few bytes of UART output. */
void gcs_link_service(void);

#endif
