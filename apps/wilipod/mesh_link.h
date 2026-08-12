/* Link protocol carrying mesh chat traffic between the two CPUs.
 *
 * The CC1101 radios are main-CPU-only (bsp/main_cpu/radio/, bsp/main_cpu/
 * mesh/); the LCD and buttons are display-CPU-only. This is the wire format
 * that lets the display show what main's radio hears, and tell main what to
 * send -- there is no other path between them for this.
 *
 * Type range: bsp/common/link/link_frame.h reserves 0x01-0x1F for the
 * bootloader; common/link/io_proto.h already owns 0x20-0x22;
 * apps/spectest/spec_link.h owns 0x30-0x31. This is the next free range.
 *
 * Packed and memcpy'd on both ends, like io_proto.h's and spec_link.h's
 * structs -- both CPUs are little-endian Cortex-M0+, no serialization step.
 *
 * MESH_LINK_TEXT_LEN is a LITERAL 57, not a reference to bsp/main_cpu/mesh/
 * mesh.h's MESH_MAX_PAYLOAD: this header is included by the DISPLAY app,
 * which has no include path into bsp/main_cpu/ at all (mesh.h lives in
 * fwog_main_bsp, display links fwog_display_bsp). apps/mesh/main/main.c
 * -- the one side that can see both -- carries a _Static_assert tying the
 * two together, so a change to MESH_MAX_PAYLOAD can't silently drift out of
 * sync with this wire format without a build failure on that side. */
#ifndef MESH_LINK_H
#define MESH_LINK_H
#include <stdint.h>

#define MESH_LINK_MSG_SEND_REQ  0x40u   /* display -> main: please send this */
#define MESH_LINK_MSG_IN_MSG    0x41u   /* main -> display: delivered to us */
#define MESH_LINK_MSG_NODE_SNAP 0x42u   /* main -> display: registry snapshot */

/* display -> main: retune the radio to freq_hz. See apps/mesh/main/main.c's
   handling for the retune sequence (SIDLE -> cc1101_set_frequency() ->
   RX again -- a running radio can't just have FREQ2/1/0 rewritten under it,
   see cc1101.h's own datasheet-strobe requirements) and this header's
   radio_ok/freq_hz fields on mesh_link_node_snap_t for how the display
   learns whether it took. */
#define MESH_LINK_MSG_SET_FREQ  0x4Au

/* display -> main: send a beacon right now instead of waiting for
   MESH_BEACON_INTERVAL_MS -- the NODES screen's YELLOW button, a manual
   "refresh"/"announce myself" action for when a peer hasn't shown up yet
   and the user doesn't want to wait out the periodic interval. Bare 1-byte
   frame (type only, see mesh_link_beacon_req_t below) -- there is nothing
   else to say. apps/wilipod/main/main.c handles this by fast-forwarding its
   own periodic beacon timer to "due now", so it's the SAME beacon send path
   as the automatic one, not a separate one-off. */
#define MESH_LINK_MSG_BEACON_REQ 0x4Bu

/* See the header comment above: kept in sync with bsp/main_cpu/mesh/mesh.h's
 * MESH_MAX_PAYLOAD by a _Static_assert on the main-CPU side only. */
#define MESH_LINK_TEXT_LEN 57u

/* MESH_BROADCAST from mesh.h, duplicated for the same reason
 * MESH_LINK_TEXT_LEN is: this header must build standalone on the display
 * side, which cannot include mesh.h. */
#define MESH_LINK_BROADCAST 0xFFu

#define MESH_LINK_MAX_NODES 12u

typedef struct __attribute__((packed)) {
    uint8_t type;                        /* MESH_LINK_MSG_SEND_REQ */
    uint8_t dest;                        /* node id, or MESH_LINK_BROADCAST */
    uint8_t text_len;
    char text[MESH_LINK_TEXT_LEN];
} mesh_link_send_req_t;
_Static_assert(sizeof(mesh_link_send_req_t) == 60,
               "mesh_link_send_req_t goes on the wire unserialized");

typedef struct __attribute__((packed)) {
    uint8_t type;                        /* MESH_LINK_MSG_IN_MSG */
    uint8_t src;
    uint8_t dest;                        /* MESH_LINK_BROADCAST if broadcast */
    uint8_t text_len;
    char text[MESH_LINK_TEXT_LEN];
} mesh_link_in_msg_t;
_Static_assert(sizeof(mesh_link_in_msg_t) == 61,
               "mesh_link_in_msg_t goes on the wire unserialized");

typedef struct __attribute__((packed)) {
    uint8_t node_id;
    uint16_t seconds_ago;                /* how long since this node was heard */
    int16_t rssi_dbm;
} mesh_link_node_entry_t;
_Static_assert(sizeof(mesh_link_node_entry_t) == 5,
               "mesh_link_node_entry_t goes on the wire unserialized");

typedef struct __attribute__((packed)) {
    uint8_t type;                        /* MESH_LINK_MSG_NODE_SNAP */
    uint8_t my_node_id;                  /* how the display CPU learns its
                                             own node id -- it has its own
                                             flash unique ID, separate from
                                             main's, so it cannot compute
                                             this itself */
    uint32_t freq_hz;                    /* radio's current carrier -- what
                                             MESH_LINK_MSG_SET_FREQ last set,
                                             or the MESH_RADIO_FREQ_HZ
                                             build-time default before any
                                             SET_FREQ has been sent */
    uint8_t radio_ok;                    /* 1 = radio bring-up/last retune
                                             succeeded and it's actually
                                             listening; 0 = it isn't -- e.g.
                                             a SET_FREQ retune failed */
    uint8_t count;                       /* valid entries in nodes[], <= MESH_LINK_MAX_NODES */
    mesh_link_node_entry_t nodes[MESH_LINK_MAX_NODES];
} mesh_link_node_snap_t;
_Static_assert(sizeof(mesh_link_node_snap_t) == 68,
               "mesh_link_node_snap_t goes on the wire unserialized");

typedef struct __attribute__((packed)) {
    uint8_t type;                        /* MESH_LINK_MSG_SET_FREQ */
    uint32_t freq_hz;
} mesh_link_set_freq_t;
_Static_assert(sizeof(mesh_link_set_freq_t) == 5,
               "mesh_link_set_freq_t goes on the wire unserialized");

typedef struct __attribute__((packed)) {
    uint8_t type;                        /* MESH_LINK_MSG_BEACON_REQ */
} mesh_link_beacon_req_t;
_Static_assert(sizeof(mesh_link_beacon_req_t) == 1,
               "mesh_link_beacon_req_t goes on the wire unserialized");

#endif
