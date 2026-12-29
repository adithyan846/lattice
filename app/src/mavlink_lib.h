/***********************************************************************************
 * FILE ID         : mavlink_lib.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : One set-up of the MAVLink C library for all files that use it
 *
 * Include this, then the mavlink_msg_*.h headers you need.
 *
 * The library is header-only, so by default every .c file gets its own copy of
 * the packet sequence counter.  Two files sending on one link would then count
 * separately and the ground station would report lost packets.  So the channel
 * status is one shared object, defined in mavlink_out.c.
 *
 * Left out: the float helper functions, and packet signing (SHA-256).
 ***********************************************************************************/
#ifndef LATTICE_MAVLINK_LIB_H
#define LATTICE_MAVLINK_LIB_H

#define MAVLINK_COMM_NUM_BUFFERS        1
#define MAVLINK_NO_CONVERSION_HELPERS
#define MAVLINK_NO_SIGN_PACKET
#define MAVLINK_NO_SIGNATURE_CHECK

#include "mavlink_types.h"

#define MAVLINK_GET_CHANNEL_STATUS
mavlink_status_t *mavlink_get_channel_status(uint8_t chan);

/* Messages the parser accepts, SORTED BY ID (the library searches by halves).
 * X(name, id, checksum seed "CRC_EXTRA", shortest, longest payload)
 * mav_link.c checks every line against the official headers when it is
 * compiled.  Any other message fails its checksum and is dropped. */
#define MAVLINK_LIB_RX(X)                           \
    X(HEARTBEAT,                   0,  50,  9,  9)  \
    X(SET_MODE,                   11,  89,  6,  6)  \
    X(PARAM_REQUEST_READ,         20, 214, 20, 20)  \
    X(PARAM_REQUEST_LIST,         21, 159,  2,  2)  \
    X(PARAM_SET,                  23, 168, 23, 23)  \
    X(MISSION_REQUEST,            40, 230,  4,  5)  \
    X(MISSION_SET_CURRENT,        41,  28,  4,  4)  \
    X(MISSION_REQUEST_LIST,       43, 132,  2,  3)  \
    X(MISSION_COUNT,              44, 221,  4,  9)  \
    X(MISSION_CLEAR_ALL,          45, 232,  2,  3)  \
    X(MISSION_ACK,                47, 153,  3,  8)  \
    X(MISSION_REQUEST_INT,        51, 196,  4,  5)  \
    X(MISSION_ITEM_INT,           73,  38, 37, 38)  \
    X(COMMAND_INT,                75, 158, 35, 35)  \
    X(COMMAND_LONG,               76, 152, 33, 33)  \
    X(AUTOPILOT_VERSION_REQUEST, 183,  85,  2,  2)

#define MAVLINK_LIB_ENTRY(name, id, crc, shortest, longest) \
    { id, crc, shortest, longest, 0, 0, 0 },
#define MAVLINK_MESSAGE_CRCS { MAVLINK_LIB_RX(MAVLINK_LIB_ENTRY) }

#include "minimal/mavlink.h"

#endif
