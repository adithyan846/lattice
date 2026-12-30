#ifndef LATTICE_RC_CONFIG_H
#define LATTICE_RC_CONFIG_H

/* ============================================================================
 * RECEIVER SETTINGS: which channel is what, and which way round
 *
 * RC_MAP_x  the receiver's channel number, 1 = CH1.
 * RC_REV_x  1 = turn it round (1000 <-> 2000).  After this the firmware expects:
 *             roll      right   = 2000        throttle  up    = 2000
 *             pitch     forward = 2000        switches  on    = 2000
 *             yaw       right   = 2000
 *
 * Change them here, or for one build:
 *   make clean && make RC=ppm EXTRA_CFLAGS="-DRC_MAP_THROTTLE=1 -DRC_MAP_ROLL=3"
 *
 * They are fixed in the build on purpose: a wrong value sent over the radio
 * could swap throttle and arm in the air.
 *
 *   >>> The order and directions of the REC BT-101 are NOT known yet.  Find them
 *       with `make flash TEST=ppm_rx`, props off, before the first arming. <<<
 * ========================================================================== */

#ifndef RC_MAP_ROLL
#define RC_MAP_ROLL             1
#endif
#ifndef RC_MAP_PITCH
#define RC_MAP_PITCH            2
#endif
#ifndef RC_MAP_THROTTLE
#define RC_MAP_THROTTLE         3
#endif
#ifndef RC_MAP_YAW
#define RC_MAP_YAW              4
#endif
#ifndef RC_MAP_ARM
#define RC_MAP_ARM              5
#endif
#ifndef RC_MAP_MODE
#define RC_MAP_MODE             6
#endif
#ifndef RC_MAP_MISSION
#define RC_MAP_MISSION          7
#endif
#ifndef RC_MAP_RTL
#define RC_MAP_RTL              8
#endif

#ifndef RC_REV_ROLL
#define RC_REV_ROLL             0
#endif
#ifndef RC_REV_PITCH
#define RC_REV_PITCH            0
#endif
#ifndef RC_REV_THROTTLE
#define RC_REV_THROTTLE         0
#endif
#ifndef RC_REV_YAW
#define RC_REV_YAW              0
#endif
#ifndef RC_REV_ARM
#define RC_REV_ARM              0
#endif
#ifndef RC_REV_MODE
#define RC_REV_MODE             0
#endif
#ifndef RC_REV_MISSION
#define RC_REV_MISSION          0
#endif
#ifndef RC_REV_RTL
#define RC_REV_RTL              0
#endif

#endif
