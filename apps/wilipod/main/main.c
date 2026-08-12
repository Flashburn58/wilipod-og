#include "fwog_main.h"
#include "mesh_link.h"
#include "common/crc.h"
#include "pico/stdlib.h"
#include "pico/rand.h"
#include "pico/unique_id.h"
#include <stdio.h>
#include <string.h>

/* Flood-mesh chat tying bsp/main_cpu/mesh/mesh.h's routing logic to one
   on-board CC1101 (CC1101_RADIO_CS0), with a chat UI on the paired display
   app (../display/main.c) reachable over mesh_link.h's inter-CPU protocol.
   See mesh.h's header comment for what this can and can't do relative to
   Meshtastic.

   NOT done here, on purpose:
     - The second radio (CC1101_RADIO_CS1) -- this is a single-radio scaffold.
       Binding a second cc1101_t the same way CS0 is bound below is the
       natural extension (band diversity or redundancy), not added here to
       keep the first cut simple.
     - RF front-end antenna-path steering for whichever band MESH_RADIO_FREQ_HZ
       selects. See the display half's comment: that's a PCAL6416 write over
       the inter-CPU link, unimplemented, and the driver header (cc1101.h)
       says nobody has confirmed those bits switch anything. This app tunes
       and packetizes correctly; whether the signal reaches an antenna on a
       non-default band is unverified. */

FWOG_WATCHDOG_DEFAULT();

/* mesh_link.h can't include mesh.h (the display CPU has no include path into
   bsp/main_cpu/), so its text-length constant is a literal duplicate. This is
   the one place that can see both -- catch drift at compile time instead of
   on the wire. */
_Static_assert(MESH_LINK_TEXT_LEN == MESH_MAX_PAYLOAD,
               "mesh_link.h's wire text length must track mesh.h's payload cap");
_Static_assert(MESH_LINK_BROADCAST == MESH_BROADCAST,
               "mesh_link.h's broadcast address must track mesh.h's");

/* 433.92 MHz and 915 MHz are both legal CC1101 bands on this board (see
   cc1101.h's CC1101_BAND_* -- 387-464 MHz and 779-928 MHz respectively).
   433.92 MHz is the default, not 915 -- it's the CC1101's own power-on-reset
   frequency AND the class default the original FreeWili firmware's
   reference code (rpCC1101 / ELECHOUSE_CC1101) used, which makes it the one
   band this board's RF front-end / antenna matching network was actually
   likely designed around. 915 MHz falls in a different CC1101 band entirely
   (779-928 MHz vs. 433's 387-464 MHz) -- a matching network tuned for one
   radiates poorly to not at all on the other, independent of the
   antenna-path/PCAL6416 question above. An earlier build of this app
   defaulted to 915 MHz with no such reasoning behind the choice; two boards
   on that default not hearing each other at close range, even before the
   antenna-path question is resolved, is consistent with exactly this.
   Override at configure time, e.g. -DMESH_RADIO_FREQ_HZ=915000000u. */
#ifndef MESH_RADIO_FREQ_HZ
#define MESH_RADIO_FREQ_HZ 433920000u
#endif

/* Which of the board's two CC1101 chips this app drives -- this app is a
   deliberate single-radio scaffold (see the top comment), driving only one
   chip at a time. CS1, not CS0: confirmed against real hardware -- a CS0
   build showed a flat noise-floor RSSI (-92 to -96 dBm) that never moved
   even with two boards' antennas touching, while the identical setup
   rebuilt for CS1 immediately produced real, decodable packets (RSSI
   jumping to -45 dBm, "ping #N from 0x.." readable in a raw capture). The
   antenna ports on this hardware are wired to CS1, not CS0 -- this is now
   an evidenced board fact, not a guess. Override at configure time if
   testing the other chip again, e.g. -DMESH_RADIO_WHICH=CC1101_RADIO_CS0.
   Whichever one this ISN'T still gets nothing done to it anywhere in this
   file -- no bind, no bringup, no antenna-path implication either way
   beyond fwog_ioexp_default()'s own board-wide default (both radios' paths
   get configured the same way regardless of which one this app talks to). */
#ifndef MESH_RADIO_WHICH
#define MESH_RADIO_WHICH CC1101_RADIO_CS1
#endif

/* 7, not 10 -- cc1101_patable_lookup()'s mid-band table (387-464 MHz, which
   covers our 433.92 MHz default) only has explicitly calibrated entries up
   to dbm<=7 (0xC8); asking for 10 falls through to that function's generic
   `else` catch-all (0xC0), a byte never validated against any specific dBm
   for THIS band -- unlike the 915 MHz bands, which do have a real dbm<=10
   entry. An under-characterized TX power is a plausible match for what was
   observed on real hardware: a link that only sometimes works and is
   sensitive to small physical changes (antenna twist), rather than a clean
   pass/fail -- consistent with inconsistent actual output power, not just
   "weak signal". 7 is the highest value every band's table (all four) has
   an explicit, real entry for. */
#define MESH_TX_POWER_DBM 7
#define MESH_DEFAULT_TTL 4u
#define MESH_SEEN_CACHE_LEN 16
#define MESH_SEEN_WINDOW_MS 30000u
#define MESH_BEACON_INTERVAL_MS 5000u
#define MESH_NODE_SNAP_INTERVAL_MS 2000u
#define MESH_RELAY_JITTER_MIN_MS 20u
#define MESH_RELAY_JITTER_MAX_MS 150u
/* Cheap listen-before-talk threshold for mesh_channel_clear() -- comfortably
   above the CC1101's typical FSK noise floor, not measured against this
   board's actual RF front end. Tune once real hardware range testing
   happens. */
#define MESH_CCA_THRESHOLD_DBM (-85)

/* How many consecutive "channel busy" checks a staged send will wait
 * through before giving up on CCA and sending anyway. Found necessary on
 * real hardware: service_chat_redundancy()'s "channel busy -> reschedule
 * 20ms later" branch never incremented its own attempt counter, so a
 * channel that STAYS busy (this app's own chat/relay/beacon traffic all
 * competing is plausibly enough to cause that on its own, not necessarily
 * external interference) meant the retry budget's "give up" condition
 * could never be reached --
 * the send just silently never happened, forever, with nothing else able
 * to use that pending slot either. 10 * 20ms = 200ms of patience for the
 * channel to actually clear before forcing the send through regardless --
 * CCA is a courtesy against self-collision, not a correctness requirement
 * this app can afford to block on indefinitely, especially once every
 * send already has its own ack+retry as a safety net for exactly the
 * collision case CCA exists to avoid. */
#define MESH_CCA_MAX_STALL 10u

/* ---- Chat reliability ----
 * Two different redundancy strategies, because "the recipient" means two
 * different things for a unicast message vs. a broadcast one:
 *
 *   UNICAST: ack + bounded retry, using bsp/main_cpu/mesh/mesh.h's
 *   MESH_FLAG_ACK_REQUESTED/MESH_FLAG_IS_ACK -- finally given a real job
 *   after sitting unused this whole build. Retries resend the SAME
 *   packet_id (never a fresh one), which is what makes this safe against
 *   double delivery: if the original actually arrived and only the ack
 *   going back was what got lost, the receiver's EXISTING
 *   mesh_seen_recently() dedup collapses the retry before it ever reaches
 *   the application a second time. See mesh.h's own comment on these flags
 *   for the full reasoning.
 *
 *   BROADCAST: there is no single "the recipient" to ack, so instead this
 *   just sends the SAME packet a few extra times, spaced out, and leans on
 *   every receiver's own dedup to silently collapse the duplicates into one
 *   visible message. Cruder than an ack, but it's the only shape that makes
 *   sense for a one-to-many send.
 *
 * Single in-flight slot (pending_chat_send_t / s_pending_chat below) --
 * same scope limit as pending_relay_t already accepts: a message sent
 * while an earlier one is still mid-retry/repeat
 * abandons that older message's FOLLOW-UP tracking, not its delivery (that
 * copy already went out over the air). Fine for a human sending chat
 * messages one at a time. */
#define MESH_CHAT_ACK_TIMEOUT_MS 400u      /* generous enough for one relay hop
                                               plus the ack's own hop back */
/* 3 -> 5: raised after real-hardware testing showed FEC alone (see
   cc1101_set_fec() in bring-up) wasn't moving the needle much -- more
   attempts at whatever the per-attempt odds actually are was the next
   lever. Diminishing returns arrive fast past this, though: for
   independent per-attempt success probability p, N attempts succeed with
   probability 1-(1-p)^N -- each additional attempt buys roughly HALF the
   remaining failure probability while costing a proportional chunk of
   extra airtime/latency. At a rough p=0.5, 3->5 attempts is 87.5%->96.9%
   (a real gain for +67% airtime); 5->7 would only be 96.9%->99.2% for
   another +40% -- not obviously worth it without measuring first. Raise
   further only against actual observed loss-rate data, not by feel. */
#define MESH_CHAT_ACK_RETRIES 5u           /* initial send + up to 4 retries */
#define MESH_CHAT_BROADCAST_REPEATS 5u     /* initial send + 4 extra repeats */
#define MESH_CHAT_REPEAT_GAP_MS 400u       /* spacing between broadcast repeats */

/* Single-slot pending relay: this scaffold can hold back and jitter-delay
   ONE relay at a time. A second relay-worthy packet arriving while one is
   already pending is dropped (logged, not queued) -- seen_recently() will
   still stop it from looping the mesh forever once whoever relays it first
   gets there, so nothing is silently lost mesh-wide, just not relayed by
   THIS node on this occasion. A production node would queue more than one. */
typedef struct {
    bool pending;
    mesh_header_t hdr;
    uint8_t payload[MESH_MAX_PAYLOAD];
    uint8_t payload_len;
    uint32_t due_ms;
} pending_relay_t;

/* fwog_link_rx_t embeds a 4160-byte buffer (~4.2 KB with its other fields) --
   the SDK's default stack is 2 KB, so this must be static, never a local.
   Same reasoning as bsp/main_cpu/gpio/breakout.c's s_ack_rx and
   apps/spectest/display/main.c's s_link_rx. */
static fwog_link_rx_t s_disp_rx;

/* Chat reliability -- see the MESH_CHAT_* constants' comment above for the
 * unicast-vs-broadcast strategy split this drives. `broadcast` picks which
 * one applies; `packet_id` is reused unchanged across every retry/repeat,
 * never reassigned, which is the whole safety property this depends on
 * (see mesh.h). `attempt` counts sends including the first, so the
 * relevant retry-budget constant is compared against it directly rather
 * than needing a separate "retries so far" counter. */
typedef struct {
    bool pending;
    bool broadcast;
    uint8_t dest;
    uint8_t packet_id;
    uint8_t payload[MESH_MAX_PAYLOAD];
    uint8_t payload_len;
    uint8_t attempt;
    uint8_t cca_stall;      /* see MESH_CCA_MAX_STALL's comment */
    uint32_t next_action_ms;
} pending_chat_send_t;
static pending_chat_send_t s_pending_chat;

/* Was `uid.id[PICO_UNIQUE_BOARD_ID_SIZE_BYTES - 1]` -- the flash's unique ID
 * is genuinely unique across its full 8 bytes, but flash chips from the same
 * manufacturing batch/reel are often assigned IDs that are close to
 * sequential, which tends to show up in the LOW-order bytes specifically
 * (the ones most likely to differ between "the next chip off the same
 * reel") -- exactly where the discarded high bytes and kept last byte don't
 * help. Two boards bought together landing on the same last byte was an
 * observed collision, not a hypothetical one.
 *
 * Folding the WHOLE id through a real mixing function instead of keeping
 * one raw byte spreads that near-sequential structure across the output --
 * fwog_crc16_xmodem() is already host-tested and linked in via fwog_common,
 * so this reuses it rather than hand-rolling a hash. XORing the two result
 * bytes together folds 16 mixed bits down to the 8-bit ID space mesh.h's
 * wire format actually has room for (src/dest/packet_id are each one byte).
 *
 * This does NOT make a collision impossible -- it's still an 8-bit space,
 * 256 values, birthday-paradox odds apply same as before -- it only removes
 * the SYSTEMATIC bias that made same-batch collisions likely. True collision
 * avoidance would need a runtime handshake (claim an ID, listen for a
 * conflicting claim, re-roll) that nothing here implements. */
static uint8_t node_id_from_flash(void) {
    pico_unique_board_id_t uid;
    pico_get_unique_board_id(&uid);
    uint16_t crc = fwog_crc16_xmodem(uid.id, PICO_UNIQUE_BOARD_ID_SIZE_BYTES);
    uint8_t id = (uint8_t)((crc >> 8) ^ (crc & 0xFFu));
    return (id == MESH_BROADCAST) ? 0x00u : id;
}

static void log_text_payload(uint8_t src, const uint8_t *payload, uint8_t len) {
    char text[MESH_MAX_PAYLOAD + 1];
    uint8_t n = len < MESH_MAX_PAYLOAD ? len : MESH_MAX_PAYLOAD;
    for (uint8_t i = 0; i < n; i++) text[i] = (char)payload[i];
    text[n] = '\0';
    DIAG("[wilipod_main] msg from 0x%02X (%u bytes): %s\n", (unsigned)src, (unsigned)len, text);
}

/* Forwards a delivered message to the display so its conversation screens
   can show it -- see mesh_link.h. `dest` lets the display file it under
   Broadcast vs. a specific peer. */
static void forward_to_display(uint8_t src, uint8_t dest, const uint8_t *payload, uint8_t len) {
    mesh_link_in_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.type = MESH_LINK_MSG_IN_MSG;
    msg.src = src;
    msg.dest = dest;
    msg.text_len = len < MESH_LINK_TEXT_LEN ? len : MESH_LINK_TEXT_LEN;
    memcpy(msg.text, payload, msg.text_len);
    fwog_link_uart_send_frame(&msg, sizeof(msg));
}

/* Replies to a unicast message that arrived with MESH_FLAG_ACK_REQUESTED
   set. The ack is an ordinary mesh packet -- dest = whoever sent the
   original, flags = MESH_FLAG_IS_ACK, one payload byte carrying the
   original packet_id -- so it rides the SAME dedup/relay path as anything
   else and a multi-hop ack-and-back needs no special handling here at all
   (mesh_decide() already relays anything not addressed to the current
   node, regardless of these flags). */
static void send_chat_ack(cc1101_t *radio, uint8_t dest, uint8_t original_packet_id,
                           uint8_t my_node_id, mesh_seen_entry_t *seen_cache, size_t *seen_next,
                           uint8_t *next_packet_id, uint32_t now) {
    mesh_header_t ack_hdr = {
        .src = my_node_id,
        .dest = dest,
        .packet_id = (*next_packet_id)++,
        .ttl = MESH_DEFAULT_TTL,
        .flags = MESH_FLAG_IS_ACK,
        .payload_len = 1u,
    };
    uint8_t ack_payload[1] = { original_packet_id };
    mesh_seen_remember(seen_cache, MESH_SEEN_CACHE_LEN, seen_next, ack_hdr.src, ack_hdr.packet_id, now);
    mesh_send(radio, &ack_hdr, ack_payload, 1u);
    cc1101_rx(radio);
}

/* A packet arrived with MESH_FLAG_IS_ACK set -- if it matches our one
   in-flight unicast send (same source, same packet_id in the payload),
   that send is confirmed delivered and s_pending_chat's retry loop stops.
   Anything that doesn't match (a stale ack for a message we've already
   given up on, or one for a different send entirely) is just ignored --
   not an error, the retry/timeout path already handles that case on its
   own. */
static void handle_chat_ack(uint8_t from, const uint8_t *payload, uint8_t len) {
    if (len < 1u) return;
    if (!s_pending_chat.pending || s_pending_chat.broadcast) return;
    if (from != s_pending_chat.dest || payload[0] != s_pending_chat.packet_id) return;

    DIAG("[wilipod_main] chat to 0x%02X acked (packet %u, attempt %u)\n",
         (unsigned)from, (unsigned)payload[0], (unsigned)s_pending_chat.attempt);
    s_pending_chat.pending = false;
}

/* Polled once per main-loop pass. Drives whichever of the two chat
   reliability strategies s_pending_chat.broadcast selects -- see the
   MESH_CHAT_* constants' comment for why they differ. Retries/repeats
   always resend the SAME packet_id (mesh.h's own comment explains why that
   matters) and are gated by mesh_channel_clear() like every other send
   this app originates itself, not just relays. */
static void service_chat_redundancy(cc1101_t *radio, uint8_t my_node_id,
                                     mesh_seen_entry_t *seen_cache, size_t *seen_next,
                                     uint8_t *next_packet_id, uint32_t now) {
    if (!s_pending_chat.pending) return;
    if (now < s_pending_chat.next_action_ms) return;

    uint8_t budget = s_pending_chat.broadcast ? MESH_CHAT_BROADCAST_REPEATS : MESH_CHAT_ACK_RETRIES;
    if (s_pending_chat.attempt >= budget) {
        if (!s_pending_chat.broadcast) {
            DIAG("[wilipod_main] chat to 0x%02X never acked after %u attempts -- giving up\n",
                 (unsigned)s_pending_chat.dest, (unsigned)s_pending_chat.attempt);
        }
        s_pending_chat.pending = false;
        return;
    }

    /* MESH_CCA_MAX_STALL bounds this: past that many consecutive busy
       checks, send anyway rather than let a channel that never reports
       clear (this app's own traffic competing is plausible enough on its
       own) stall this slot forever with the attempt budget above never
       even being reached -- see that constant's comment for how this was
       found on real hardware. */
    if (!mesh_channel_clear(radio, MESH_CCA_THRESHOLD_DBM) && s_pending_chat.cca_stall < MESH_CCA_MAX_STALL) {
        s_pending_chat.cca_stall++;
        s_pending_chat.next_action_ms = now + 50u;   /* channel busy, try again shortly */
        return;
    }
    s_pending_chat.cca_stall = 0u;

    mesh_header_t hdr = {
        .src = my_node_id,
        .dest = s_pending_chat.dest,
        .packet_id = s_pending_chat.packet_id,   /* SAME id every attempt, on purpose -- see mesh.h */
        .ttl = MESH_DEFAULT_TTL,
        .flags = s_pending_chat.broadcast ? 0u : MESH_FLAG_ACK_REQUESTED,
        .payload_len = s_pending_chat.payload_len,
    };
    mesh_seen_remember(seen_cache, MESH_SEEN_CACHE_LEN, seen_next, hdr.src, hdr.packet_id, now);
    mesh_send(radio, &hdr, s_pending_chat.payload, s_pending_chat.payload_len);
    cc1101_rx(radio);
    s_pending_chat.attempt++;

    DIAG("[wilipod_main] chat %s attempt %u to 0x%02X\n",
         s_pending_chat.broadcast ? "repeat" : "retry",
         (unsigned)s_pending_chat.attempt, (unsigned)s_pending_chat.dest);

    s_pending_chat.next_action_ms =
        now + (s_pending_chat.broadcast ? MESH_CHAT_REPEAT_GAP_MS : MESH_CHAT_ACK_TIMEOUT_MS);
}

/* Sends the display a snapshot of who's been heard recently -- see
   mesh_link.h. Also how the display learns its own node id, which it cannot
   compute itself (separate flash unique ID from main's), and now the radio's
   current frequency/health, which MESH_LINK_MSG_SET_FREQ can change out from
   under whatever the display last showed. */
static void send_node_snapshot(const mesh_node_t *reg, uint8_t my_node_id,
                                uint32_t freq_hz, bool radio_ok, uint32_t now) {
    mesh_link_node_snap_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.type = MESH_LINK_MSG_NODE_SNAP;
    snap.my_node_id = my_node_id;
    snap.freq_hz = freq_hz;
    snap.radio_ok = radio_ok ? 1u : 0u;

    uint8_t count = 0;
    for (size_t i = 0; i < MESH_LINK_MAX_NODES; i++) {
        if (!reg[i].used) continue;
        uint32_t age_ms = now - reg[i].last_seen_ms;
        uint32_t age_s = age_ms / 1000u;
        snap.nodes[count].node_id = reg[i].node_id;
        snap.nodes[count].seconds_ago = (uint16_t)(age_s > 0xFFFFu ? 0xFFFFu : age_s);
        snap.nodes[count].rssi_dbm = reg[i].last_rssi_dbm;
        count++;
    }
    snap.count = count;
    fwog_link_uart_send_frame(&snap, sizeof(snap));
}

/* Drains any MESH_LINK_MSG_SEND_REQ frames from the display and originates
   them on the mesh. Non-blocking -- a main-loop app with a watchdog to kick
   cannot block here (see AGENTS.md's watchdog invariant), so this only ever
   drains what's already arrived, same shape as
   apps/spectest/display/main.c's service_link().

   `radio_ok` is now a POINTER (was by-value): MESH_LINK_MSG_SET_FREQ below
   can flip it, and every other branch in here needs to see that updated
   value on the SAME call (a retune and a send request can arrive back to
   back in one drain pass), not just on the next one. `next_beacon` is also
   a pointer for the same reason MESH_LINK_MSG_BEACON_REQ needs it: fast-
   forwarding the shared periodic-beacon timer to "due now" here means the
   main loop's OWN existing `if (time_reached(next_beacon))` block (below,
   in main()) fires the send -- same code path as the automatic beacon,
   not a duplicate one-off send here. */
static void service_display_link(cc1101_t *radio, bool *radio_ok, uint8_t my_node_id,
                                  mesh_seen_entry_t *seen_cache, size_t *seen_next,
                                  uint8_t *next_packet_id, absolute_time_t *next_beacon,
                                  uint32_t now) {
    uint8_t b;
    while (fwog_link_uart_read(&b)) {
        size_t len = 0u;
        if (!fwog_link_rx_byte(&s_disp_rx, b, &len)) continue;
        if (len == 0u) continue;
        const uint8_t msg_type = s_disp_rx.buf[0];

        /* Copied out rather than cast onto s_disp_rx.buf -- the safer
           default bl_proto.h documents (fwog_link_rx_t.buf has no alignment
           guarantee), same choice apps/spectest/display/main.c makes and for
           the same reason: no per-message rate pressure here that would make
           the copy worth avoiding. */

        if (msg_type == MESH_LINK_MSG_SET_FREQ && len == sizeof(mesh_link_set_freq_t)) {
            mesh_link_set_freq_t req;
            memcpy(&req, s_disp_rx.buf, sizeof(req));

            /* A running radio can't just have FREQ2/1/0 rewritten under it --
               cc1101_set_frequency() strobes SCAL (calibrate), which the
               datasheet only allows from IDLE, and it was left in RX by the
               bring-up/last cc1101_rx() call below. SIDLE first, retune,
               then RX again -- same sequence cc1101_bringup()'s own caller
               already uses once at startup, just repeated here on demand. */
            bool ok = cc1101_freq_in_band(req.freq_hz);
            ok = ok && cc1101_strobe(radio, CC1101_STROBE_SIDLE).ok;
            ok = ok && cc1101_set_frequency(radio, req.freq_hz);
            ok = ok && cc1101_set_power(radio, MESH_TX_POWER_DBM);
            ok = ok && cc1101_rx(radio);
            *radio_ok = ok;
            DIAG("[wilipod_main] retune to %lu Hz: %s\n",
                 (unsigned long)req.freq_hz, ok ? "ok" : "FAILED");
            /* NOTE: this does not steer the PCAL6416 RF front-end antenna
               path -- see cc1101.h's "Antenna path / PCAL6416 dependency"
               note. The synthesizer and packet engine are correctly tuned
               either way; whether the signal actually reaches the antenna
               on a non-default band is unverified on this board. */
            continue;
        }

        if (msg_type == MESH_LINK_MSG_SEND_REQ && len == sizeof(mesh_link_send_req_t)) {
            mesh_link_send_req_t req;
            memcpy(&req, s_disp_rx.buf, sizeof(req));

            if (!*radio_ok) {
                DIAG("[wilipod_main] chat send to 0x%02X ignored -- radio not ready\n", (unsigned)req.dest);
                continue;
            }
            uint8_t send_len = req.text_len < MESH_LINK_TEXT_LEN ? req.text_len : MESH_LINK_TEXT_LEN;
            bool broadcast = (req.dest == MESH_BROADCAST);
            uint8_t pid = (*next_packet_id)++;
            mesh_header_t out_hdr = {
                .src = my_node_id,
                .dest = req.dest,
                .packet_id = pid,
                .ttl = MESH_DEFAULT_TTL,
                .flags = broadcast ? 0u : MESH_FLAG_ACK_REQUESTED,
                .payload_len = send_len,
            };
            mesh_seen_remember(seen_cache, MESH_SEEN_CACHE_LEN, seen_next,
                                out_hdr.src, out_hdr.packet_id, now);
            bool sent = mesh_send(radio, &out_hdr, (const uint8_t *)req.text, send_len);
            cc1101_rx(radio);
            DIAG("[wilipod_main] chat send to 0x%02X: %s\n", (unsigned)req.dest, sent ? "ok" : "FAILED");

            /* Stage the follow-up (ack-wait for unicast, repeats for
               broadcast) -- see MESH_CHAT_* and pending_chat_send_t's
               comments. Single slot: an earlier still-pending message's
               follow-up tracking is simply abandoned here, not its
               delivery (see the same comment). Only staged on a
               successful first send -- a send that failed outright
               (GDO0 edges never seen, see cc1101_send_packet()) has
               nothing to retry from. */
            memset(&s_pending_chat, 0, sizeof(s_pending_chat));
            if (sent) {
                s_pending_chat.pending = true;
                s_pending_chat.broadcast = broadcast;
                s_pending_chat.dest = req.dest;
                s_pending_chat.packet_id = pid;
                s_pending_chat.payload_len = send_len;
                memcpy(s_pending_chat.payload, req.text, send_len);
                s_pending_chat.attempt = 1u;
                s_pending_chat.next_action_ms =
                    now + (broadcast ? MESH_CHAT_REPEAT_GAP_MS : MESH_CHAT_ACK_TIMEOUT_MS);
            }
        }

        if (msg_type == MESH_LINK_MSG_BEACON_REQ && len == sizeof(mesh_link_beacon_req_t)) {
            *next_beacon = get_absolute_time();
            DIAG("[wilipod_main] beacon requested by display -- sending now\n");
        }
    }
}

int main(void) {
    board_init();
    fwog_display_result_t d = fwog_display_update_run();
    DIAG("[wilipod_main] display: %s\n", fwog_display_result_text(d));

    const uint8_t my_node_id = node_id_from_flash();

    cc1101_bus_init(1000000);
    cc1101_t radio;
    cc1101_bind(&radio, MESH_RADIO_WHICH);

    bool radio_ok = cc1101_probe(&radio);
    if (!radio_ok) DIAG("[wilipod_main] cc1101 probe failed -- radio absent or unresponsive\n");
    radio_ok = radio_ok && cc1101_bringup(&radio);
    /* Hardware forward error correction (MDMCFG1.FEC_EN) -- cc1101_bringup()
       leaves this off (its RegConfigSettings writes MDMCFG1=0x02, bit 7
       clear), and nothing here ever turned it on before. A rate-1/2
       convolutional code: roughly doubles on-air time per packet (same
       order of cost as one extra retry), but unlike a retry it raises the
       per-attempt success probability itself -- the receiver can correct a
       bounded number of bit errors within ONE transmission instead of
       needing a clean retransmission -- which is what actually helps
       app-layer redundancy (MESH_CHAT_ACK_RETRIES etc.) work harder rather
       than just repeating the same odds more times. Must match on every
       board: FEC is a symmetric modem setting, not autodetected, but every
       board runs this same firmware so that's automatic here. Set once
       during bring-up, not touched by cc1101_set_frequency() (that only
       writes FREQ2/1/0 and calibration registers, never MDMCFG1), so it
       stays enabled across a live SET_FREQ retune with no extra call
       needed there. */
    radio_ok = radio_ok && cc1101_set_fec(&radio, true);
    radio_ok = radio_ok && cc1101_set_frequency(&radio, MESH_RADIO_FREQ_HZ);
    radio_ok = radio_ok && cc1101_set_modulation(&radio, CC1101_MOD_GFSK);
    radio_ok = radio_ok && cc1101_set_power(&radio, MESH_TX_POWER_DBM);
    radio_ok = radio_ok && cc1101_rx(&radio);

    DIAG("[wilipod_main] node id 0x%02X, radio %s, freq %lu Hz, cs=%u (%s)\n",
         (unsigned)my_node_id, radio_ok ? "ready" : "FAILED",
         (unsigned long)MESH_RADIO_FREQ_HZ, (unsigned)radio.cs_pin,
         MESH_RADIO_WHICH == CC1101_RADIO_CS0 ? "CS0" : "CS1");
    if (!radio_ok) {
        DIAG("[wilipod_main] radio bring-up failed -- mesh is inert, "
             "board stays alive and kicks the watchdog only\n");
    }

    mesh_seen_entry_t seen_cache[MESH_SEEN_CACHE_LEN];
    memset(seen_cache, 0, sizeof(seen_cache));
    size_t seen_next = 0;
    uint8_t next_packet_id = 0;

    mesh_node_t registry[MESH_LINK_MAX_NODES];
    memset(registry, 0, sizeof(registry));

    pending_relay_t relay;
    memset(&relay, 0, sizeof(relay));

    fwog_link_rx_init(&s_disp_rx);

    absolute_time_t next_beacon = make_timeout_time_ms(MESH_BEACON_INTERVAL_MS);
    absolute_time_t next_snapshot = make_timeout_time_ms(MESH_NODE_SNAP_INTERVAL_MS);
    uint32_t beacon_count = 0;

    while (true) {
        board_watchdog_kick();
        const uint32_t now = to_ms_since_boot(get_absolute_time());

        /* Always drained, radio or not -- otherwise the display's link would
           back up waiting for a main that will never answer. &radio_ok, not
           radio_ok: MESH_LINK_MSG_SET_FREQ inside can flip it. */
        service_display_link(&radio, &radio_ok, my_node_id,
                              seen_cache, &seen_next, &next_packet_id, &next_beacon, now);

        if (radio_ok) {
            mesh_header_t in_hdr;
            uint8_t in_payload[MESH_MAX_PAYLOAD];
            int n = mesh_recv(&radio, &in_hdr, in_payload, sizeof(in_payload));
            int16_t rssi = cc1101_get_rssi(&radio);
            cc1101_rx(&radio);   /* cc1101_receive_packet() leaves the chip in
                                     IDLE (SFRX); re-arm listening every pass,
                                     success or not -- see cc1101.h. */

            /* src == my_node_id means this is OUR OWN packet coming back --
               in a working flood mesh, once relay actually works (as of the
               antenna-chip and length-prefix fixes, it now does), a
               broadcast we sent can return to us after another node relays
               it: we send, a neighbour hears and relays, that relay reaches
               us again. Proof relay is functioning, not a new peer -- and
               without this check, mesh_registry_touch() below added US to
               OUR OWN node list on every such echo (observed on real
               hardware: "some boards are listing their own connections"
               once packets started actually decoding correctly). Skip the
               whole block: nothing here is useful for a self-echo -- not
               registry-worthy, not re-deliverable (send_composed()'s own
               optimistic local echo already put our sent message in our
               log), and mesh_seen_recently()'s existing dedup already
               stops it being re-relayed even without this, so this is
               about correctness of the registry specifically, not a
               routing-loop risk that was already unhandled. */
            if (n >= 0 && in_hdr.src != my_node_id) {
                /* Touch the registry for EVERY valid packet, dedup or not --
                   this is "who is nearby", a different question from "have I
                   already routed this exact packet". A duplicate beacon
                   still proves the sender is alive and gives a fresh RSSI. */
                mesh_registry_touch(registry, MESH_LINK_MAX_NODES, in_hdr.src, now, rssi);

                if (!mesh_seen_recently(seen_cache, MESH_SEEN_CACHE_LEN,
                                         in_hdr.src, in_hdr.packet_id, now, MESH_SEEN_WINDOW_MS)) {
                    mesh_seen_remember(seen_cache, MESH_SEEN_CACHE_LEN, &seen_next,
                                        in_hdr.src, in_hdr.packet_id, now);

                    mesh_action_t action = mesh_decide(&in_hdr, my_node_id);
                    if (action == MESH_ACTION_DELIVER || action == MESH_ACTION_DELIVER_AND_RELAY) {
                        if (in_hdr.flags & MESH_FLAG_BEACON) {
                            /* Registry touch above already recorded this
                               sender as a known peer -- that's the whole
                               point of a beacon. What it does NOT get is
                               forwarded to display as a visible chat
                               message: "ping #N from 0x.." every
                               MESH_BEACON_INTERVAL_MS from every node would
                               spam the Broadcast conversation forever. Still
                               logged to the console -- that's been
                               genuinely useful for this exact bring-up. */
                            log_text_payload(in_hdr.src, in_payload, (uint8_t)n);
                        } else if (in_hdr.flags & MESH_FLAG_IS_ACK) {
                            /* Purely internal to this node's own
                               s_pending_chat -- never forwarded to display,
                               there is nothing a human needs to see here
                               beyond what the DIAG line inside already
                               logs. */
                            handle_chat_ack(in_hdr.src, in_payload, (uint8_t)n);
                        } else {
                            log_text_payload(in_hdr.src, in_payload, (uint8_t)n);
                            forward_to_display(in_hdr.src, in_hdr.dest, in_payload, (uint8_t)n);
                            if (in_hdr.flags & MESH_FLAG_ACK_REQUESTED) {
                                send_chat_ack(&radio, in_hdr.src, in_hdr.packet_id, my_node_id,
                                              seen_cache, &seen_next, &next_packet_id, now);
                            }
                        }
                    }
                    if (action == MESH_ACTION_RELAY || action == MESH_ACTION_DELIVER_AND_RELAY) {
                        if (relay.pending) {
                            DIAG("[wilipod_main] relay slot busy, dropping relay of packet "
                                 "%u from 0x%02X\n", (unsigned)in_hdr.packet_id, (unsigned)in_hdr.src);
                        } else {
                            relay.hdr = in_hdr;
                            relay.hdr.ttl--;
                            relay.payload_len = (uint8_t)n;
                            memcpy(relay.payload, in_payload, relay.payload_len);
                            uint32_t jitter = mesh_relay_jitter_ms(
                                get_rand_32(), MESH_RELAY_JITTER_MIN_MS, MESH_RELAY_JITTER_MAX_MS);
                            relay.due_ms = now + jitter;
                            relay.pending = true;
                        }
                    }
                }
            }

            service_chat_redundancy(&radio, my_node_id, seen_cache, &seen_next, &next_packet_id, now);

            if (relay.pending && now >= relay.due_ms) {
                if (mesh_channel_clear(&radio, MESH_CCA_THRESHOLD_DBM)) {
                    mesh_send(&radio, &relay.hdr, relay.payload, relay.payload_len);
                    cc1101_rx(&radio);
                    relay.pending = false;
                } else {
                    /* Channel busy: back off once more rather than stall the
                       slot forever. No retry cap -- acceptable for a demo,
                       not for production (see the single-slot note above). */
                    relay.due_ms = now + mesh_relay_jitter_ms(
                        get_rand_32(), MESH_RELAY_JITTER_MIN_MS, MESH_RELAY_JITTER_MAX_MS);
                }
            }

            if (time_reached(next_beacon)) {
                next_beacon = make_timeout_time_ms(MESH_BEACON_INTERVAL_MS);
                char text[32];
                int len = snprintf(text, sizeof(text), "ping #%lu from 0x%02X",
                                    (unsigned long)beacon_count++, (unsigned)my_node_id);
                if (len > (int)MESH_MAX_PAYLOAD) len = MESH_MAX_PAYLOAD;

                mesh_header_t out_hdr = {
                    .src = my_node_id,
                    .dest = MESH_BROADCAST,
                    .packet_id = next_packet_id++,
                    .ttl = MESH_DEFAULT_TTL,
                    .flags = MESH_FLAG_BEACON,
                    .payload_len = (uint8_t)len,
                };
                /* Remember our own beacon so we don't "relay" it back to
                   ourselves if it echoes off a neighbour. */
                mesh_seen_remember(seen_cache, MESH_SEEN_CACHE_LEN, &seen_next,
                                    out_hdr.src, out_hdr.packet_id, now);
                if (mesh_send(&radio, &out_hdr, (const uint8_t *)text, (uint8_t)len)) {
                    DIAG("[wilipod_main] beacon sent: %s\n", text);
                } else {
                    DIAG("[wilipod_main] beacon send failed\n");
                }
                cc1101_rx(&radio);
            }
        }

        if (time_reached(next_snapshot)) {
            next_snapshot = make_timeout_time_ms(MESH_NODE_SNAP_INTERVAL_MS);
            const uint32_t freq_hz = (uint32_t)(radio.mhz * 1000000.0f + 0.5f);
            send_node_snapshot(registry, my_node_id, freq_hz, radio_ok, now);
        }

        sleep_ms(20);
    }
}
