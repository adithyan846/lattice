/***********************************************************************************
 * FILE ID         : mav_link.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Two-way MAVLink v2 link over a plain UART telemetry radio
 *
 * UART2, 57600 8N1, raw MAVLink packets, no wrapper (board.h: BOARD_UART2_RADIO;
 * in any other build every function here does nothing).  Made for Mission
 * Planner: the board says it is an ArduPilot quadcopter, because only then do
 * mode names and mission upload work there.
 *
 * WHAT THE GROUND STATION CAN DO
 *   mission   upload, download, clear, set the current item
 *   commands  start mission, return home, land, abort (stop and hold)
 *   ask for   parameters (three, read-only), the autopilot version
 * WHAT IT CAN NEVER DO: arm, disarm, spin a motor, change a setting, or give a
 * stick input.  Those requests are refused.  There is no password: anyone with
 * the same radio settings can send commands.
 *
 * MISSION ON THE WIRE.  As in ArduPilot, item 0 is "home" and the waypoints
 * start at 1.  Home is only stored to be sent back; the real home is where the
 * drone took off.  Only plain waypoints with a height above home are accepted;
 * takeoff, land and return items are refused with a text that says which item.
 * Items are collected in a separate buffer and go to mission_replace() in one
 * step, so a lost link, a bad item or a cancelled upload leaves the old mission.
 * While a mission is being flown it cannot be changed.
 *
 * HALF-DUPLEX.  Only one radio can talk at a time.  So the board waits for a
 * quiet moment, sends one packet, leaves a gap, and during a transfer sends
 * nothing but the answers and the heartbeat.
 *
 * NOT CONNECTED YET.  The navigation and the battery monitor call the functions
 * below.  Until a command handler is set, start / return / land / abort are
 * answered "unsupported", never "accepted".
 ***********************************************************************************/
#ifndef LATTICE_MAV_LINK_H
#define LATTICE_MAV_LINK_H

#include <stdint.h>
#include <stdbool.h>

/* Brings up UART2.  Safe to call more than once. */
void mav_link_init(void);

/* Once per main-loop pass (and in the self-test's waits).  Never blocks. */
void mav_link_service(void);

/* ---- commands: link -> navigation ---- */
typedef enum
{
    MAV_LINK_START = 0,     /* fly the stored mission from mission_current() */
    MAV_LINK_RTL,           /* return to where it took off, then land        */
    MAV_LINK_LAND,          /* land here                                     */
    MAV_LINK_ABORT,         /* stop the mission and hold position            */
} mav_link_command_t;

/* Return true only if it is really being done: the ground station is told so.
 * Called from mav_link_service(), only while armed, and for START only with a
 * valid mission.  The same command may come several times (Mission Planner
 * sends a mode three times): that must do no harm.  Must not arm. */
typedef bool (*mav_link_handler_t)(mav_link_command_t command);
void mav_link_set_handler(mav_link_handler_t handler);

/* ---- status: navigation and battery -> link ---- */
typedef enum
{
    MAV_LINK_NAV_OFF = 0,   /* the pilot flies: mode name from the flight loop */
    MAV_LINK_NAV_MISSION,   /* "Auto"                                          */
    MAV_LINK_NAV_DONE,      /* mission finished, holding: "Brake"              */
    MAV_LINK_NAV_HOLD,      /* aborted, holding: "Brake"                       */
    MAV_LINK_NAV_RTL,       /* "RTL"                                           */
    MAV_LINK_NAV_LAND,      /* "Land"                                          */
} mav_link_nav_t;

/* Set at every change.  Ignored while disarmed. */
void mav_link_set_nav(mav_link_nav_t nav);

/* Item `index` (0 = first waypoint) was reached.  The item being flown to is
 * read from mission_current(). */
void mav_link_mission_reached(uint16_t index);

/* Call at least once a second; after 3 s without a call the battery is shown as
 * unknown.  current_ca: 10 mA units, -1 = not measured.  percent: -1 = unknown. */
void mav_link_set_battery(uint16_t millivolt, int16_t current_ca, int8_t percent);

#endif
