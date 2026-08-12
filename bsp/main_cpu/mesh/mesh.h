/* Minimal flood-mesh layer over the board's CC1101 packet radios.
 *
 * This is NOT Meshtastic and does not interoperate with it: Meshtastic's
 * range comes from LoRa's chirp spread-spectrum PHY, and CC1101 has no such
 * mode (FSK/GFSK/ASK/OOK/4FSK/MSK only -- see radio/cc1101.h). What CC1101
 * DOES give us is addressed packet TX/RX, RSSI and LQI, which is everything
 * a flood-routing mesh needs at the protocol layer -- the mesh behaviour
 * (multi-hop delivery, dedup, hop limits) is radio-agnostic logic sitting on
 * top of that, not something LoRa uniquely provides.
 *
 * ---- Split, same shape as radio/cc1101.h ----
 * Header packing, dedup-cache lookup, routing decisions and jitter mapping
 * are pure arithmetic with no SPI call inside them -- host-tested in
 * tests/test_mesh.c, same split cc1101.c/test_cc1101.c uses. Only sending,
 * receiving and the RSSI-gated clear-channel check touch the radio, and are
 * therefore under #ifndef HOST_TEST like the rest of cc1101.h's
 * hardware-bound half.
 *
 * ---- Why explicit encode/decode instead of casting a packed struct ----
 * cc1101.h's cc1101_decode_status() comment already makes this case for the
 * CC1101 status byte: "C bitfield packing order is implementation-defined,
 * so reinterpreting a wire byte through a bitfield struct is not portable."
 * The same reasoning applies here to struct layout in general, not just
 * bitfields -- padding and member order are also implementation-defined.
 * mesh_header_encode()/mesh_header_decode() below write and read explicit
 * byte positions; mesh_header_t itself is only ever an in-memory value, never
 * cast onto wire bytes.
 *
 * ---- No hidden singletons ----
 * Every cache and counter here is caller-owned and passed in explicitly
 * (seen-cache array + cursor, node ID, packet-ID counter), matching
 * cc1101_t's own per-instance design ("nothing in this driver is a hidden
 * singleton" -- cc1101.h). A caller running two independent mesh contexts
 * (one per on-board radio, say) can do so with two sets of state and no
 * cross-talk.
 *
 * ---- Collision avoidance, and why it's the caller's job to schedule ----
 * CC1101 exposes no clear-channel-assessment strobe through this driver, so
 * "listen before talk" here is just an RSSI threshold check
 * (mesh_channel_clear()) plus a random jitter delay
 * (mesh_relay_jitter_ms()) before a relay retransmits. Without the jitter,
 * every node that hears a broadcast rebroadcasts in the same instant and the
 * mesh collides with itself. This module computes the jitter value; it does
 * NOT sleep or schedule anything itself -- a main-loop app with a
 * watchdog to kick cannot block in here (see AGENTS.md's watchdog
 * invariant), so the caller is the one who owns a non-blocking timer and
 * calls mesh_send() only once that timer expires.
 */
#ifndef FWOG_MESH_H
#define FWOG_MESH_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* Wire format (network order, sent as the CC1101 packet body):
 *   byte 0: src
 *   byte 1: dest        (MESH_BROADCAST = no single recipient)
 *   byte 2: packet_id    (originator-assigned; src+packet_id is the dedup key)
 *   byte 3: ttl          (hop budget; a relay decrements before resending)
 *   byte 4: flags        (bit 0: ACK requested, bit 1: this packet IS an ACK,
 *                          bit 3: this packet is a presence beacon, not a
 *                          chat message -- see apps/wilipod/main/main.c)
 *   byte 5: payload_len
 *   byte 6..: payload, payload_len bytes
 */
#define MESH_HEADER_WIRE_LEN 6u

#define MESH_BROADCAST 0xFFu

/* Chat reliability: apps/wilipod/main/main.c sets ACK_REQUESTED on outbound
 * UNICAST chat messages (never broadcast -- there is no single "the"
 * recipient to ack a broadcast, so those get blind repetition instead, see
 * that file's pending_chat_send_t) and retries the SAME packet_id (not a
 * fresh one) until either a matching IS_ACK packet arrives or a retry
 * budget is spent. Reusing the original packet_id on every retry is what
 * makes this safe against double-delivery: a receiver that already saw
 * that (src, packet_id) -- because the first attempt actually arrived and
 * only the ACK going back was what got lost -- deduplicates the retry via
 * the EXISTING mesh_seen_recently() mechanism below, so it is never
 * delivered to the application twice. An ACK is just an ordinary packet
 * with a 1-byte payload (the packet_id being acknowledged) addressed back
 * to the original sender -- it rides the SAME dedup/relay path as anything
 * else, so a multi-hop ack-and-back needs no special-casing here at all. */
#define MESH_FLAG_ACK_REQUESTED 0x01u
#define MESH_FLAG_IS_ACK        0x02u
/* Application-layer discriminator ONLY -- mesh.c's routing (mesh_decide(),
 * dedup, relay) is dest/ttl-based and never inspects this bit, exactly as
 * it never inspects `dest` beyond the broadcast/unicast split. Kept here
 * rather than in mesh_link.h because it travels on the RADIO wire, not the
 * inter-CPU one -- mesh_link.h's own message types are a different,
 * inter-CPU-only framing it has no relationship to on the wire. */
#define MESH_FLAG_BEACON        0x08u   /* payload is a presence beacon ("ping #N from
                                            0x..") -- still flows through the SAME
                                            dedup/relay/registry-touch path as any other
                                            packet (this is how node discovery works at
                                            all), but the app layer skips forwarding it
                                            to the display's visible chat log, so it
                                            doesn't spam the Broadcast conversation every
                                            beacon interval */

/* CC1101's TX/RX FIFO is 64 bytes (datasheet Table 22). cc1101_send_packet()
 * (cc1101.c) writes one length-prefix byte into that FIFO ahead of the
 * caller's `len` data bytes, so the data portion is bounded to 63 bytes --
 * of which this header claims MESH_HEADER_WIRE_LEN. Not yet confirmed against
 * an actual over-the-air max in this port; it is the datasheet FIFO bound
 * minus the two known fixed costs, nothing more. */
#define MESH_MAX_PAYLOAD (64u - 1u - MESH_HEADER_WIRE_LEN)

typedef struct {
    uint8_t src;
    uint8_t dest;
    uint8_t packet_id;
    uint8_t ttl;
    uint8_t flags;
    uint8_t payload_len;
} mesh_header_t;

/* One dedup-cache slot. Plain array of these, owned and sized by the caller
 * -- no fixed-size global table here, so a caller can size the cache to
 * its own RAM budget / expected mesh density. `used` distinguishes a slot
 * that has never been written from one that legitimately holds src=0,
 * packet_id=0. */
typedef struct {
    uint8_t src;
    uint8_t packet_id;
    uint32_t seen_at_ms;
    bool used;
} mesh_seen_entry_t;

typedef enum {
    MESH_ACTION_DROP = 0,             /* not for us, not to relay (TTL spent) */
    MESH_ACTION_DELIVER,              /* addressed to us, do not relay */
    MESH_ACTION_RELAY,                /* not for us, relay onward */
    MESH_ACTION_DELIVER_AND_RELAY,    /* broadcast: consume locally AND relay */
} mesh_action_t;

/* One known-peer slot: "who have we heard, and how recently/strongly". A
 * caller-owned array, sized and placed exactly like mesh_seen_entry_t above
 * -- this is a second small cache, not a reason to grow this module's own
 * state. `used` distinguishes a never-written slot from a legitimate
 * node_id=0 entry, same reason mesh_seen_entry_t has one. */
typedef struct {
    uint8_t node_id;
    uint32_t last_seen_ms;
    int16_t last_rssi_dbm;
    bool used;
} mesh_node_t;

/* ============================================================
 * Pure / host-testable (tests/test_mesh.c)
 * ============================================================ */

/* Packs `hdr` into `out[MESH_HEADER_WIRE_LEN]`. Field order matches the wire
 * format comment above exactly. */
void mesh_header_encode(const mesh_header_t *hdr, uint8_t out[MESH_HEADER_WIRE_LEN]);

/* Unpacks a header from `in`. Returns false (leaving *hdr untouched) if
 * in_len < MESH_HEADER_WIRE_LEN -- a caller must check this before trusting
 * hdr->payload_len against the bytes that actually follow. */
bool mesh_header_decode(const uint8_t *in, size_t in_len, mesh_header_t *hdr);

/* True if (src, packet_id) was remembered within the last window_ms,
 * relative to now_ms. Linear scan over `cache[0..len)` -- fine at the small
 * cache sizes a hop-limited mesh needs (tens of entries, not thousands). */
bool mesh_seen_recently(const mesh_seen_entry_t *cache, size_t len,
                         uint8_t src, uint8_t packet_id,
                         uint32_t now_ms, uint32_t window_ms);

/* Records (src, packet_id) into cache[*next_slot], then advances *next_slot
 * modulo len -- a simple ring buffer, oldest entry evicted first regardless
 * of window_ms. Caller owns *next_slot (starts at 0) exactly as it owns the
 * cache array itself. */
void mesh_seen_remember(mesh_seen_entry_t *cache, size_t len, size_t *next_slot,
                         uint8_t src, uint8_t packet_id, uint32_t now_ms);

/* Upserts `node_id` into `reg[0..len)`: refreshes last_seen_ms/last_rssi_dbm
 * if the node is already present, else fills the first unused slot, else --
 * registry full and node not present -- evicts and reuses whichever slot has
 * the OLDEST last_seen_ms (a linear scan, fine at the small sizes a 5-button
 * display can usefully list). A no-op if len == 0, matching
 * mesh_seen_remember()'s guard for the same case. Call this for every peer
 * heard, not just ones addressed to us -- unlike the dedup cache, this is
 * "who is nearby", so it should be touched before mesh_decide() would drop
 * or relay the packet, not after. */
void mesh_registry_touch(mesh_node_t *reg, size_t len, uint8_t node_id,
                          uint32_t now_ms, int16_t rssi_dbm);

/* Routing policy for a header already known not to be a recent duplicate
 * (call mesh_seen_recently() first -- this function does not consult the
 * cache itself, so it cannot make that call on its own). `my_node_id` is
 * this node's address. */
mesh_action_t mesh_decide(const mesh_header_t *hdr, uint8_t my_node_id);

/* Maps a caller-supplied random value onto [min_ms, max_ms] -- pure so the
 * mapping is testable independent of the random source. The caller is
 * expected to seed `rand_value` from something like the SDK's get_rand_32();
 * this function does not generate randomness itself. */
uint32_t mesh_relay_jitter_ms(uint32_t rand_value, uint32_t min_ms, uint32_t max_ms);

#ifndef HOST_TEST
/* ============================================================
 * Hardware-bound: wraps radio/cc1101.h's packet TX/RX and RSSI.
 * ============================================================ */
#include "radio/cc1101.h"

/* Encodes `hdr` + `payload` and sends it as one CC1101 packet. Returns false
 * without touching the radio if payload_len != hdr->payload_len or
 * payload_len > MESH_MAX_PAYLOAD (logged via DIAG(), same as this driver's
 * other rejected-input paths -- e.g. cc1101_set_frequency() on an
 * out-of-band frequency), or false if cc1101_send_packet() itself reports
 * failure (a GDO0 edge that never arrived -- see cc1101.h's "bugs found"
 * note 4). */
bool mesh_send(cc1101_t *radio, const mesh_header_t *hdr,
                const uint8_t *payload, uint8_t payload_len);

/* Receives one CC1101 packet and decodes it as a mesh header + payload.
 * Reads the pending byte count from cc1101_rx_bytes_available() first --
 * cc1101_receive_packet() does not discover its own length, see cc1101.h --
 * and flushes and bails with -1 if the overflow flag is set on that status
 * byte, or returns -1 immediately if it's zero (nothing pending -- the
 * common case at normal polling rates, and NOT the same thing the CRC/LQI
 * check below exists to catch: that check reads a status register carrying
 * whatever the chip last actually received, so evaluating it with nothing
 * newly arrived would report a stale result on every idle poll, forever,
 * looking exactly like a noise flood in a DIAG log without being one).
 * `payload_cap` bounds how much of the decoded payload is copied into
 * `payload_out`. Returns the decoded payload length on success, -1 on any
 * SPI timeout, RXFIFO overflow, or nothing pending, -2 if fewer bytes arrived than
 * MESH_HEADER_WIRE_LEN OR the CC1101's own CRC check on the received bytes
 * failed (either way, not a trustworthy mesh packet -- see cc1101_get_lqi()'s
 * crc_ok output, read via the LQI status register, not the RXFIFO, so this
 * costs one extra SPI status read per packet and never touches FIFO framing).
 * The CC1101 itself does NOT discard a bad-CRC frame in hardware here --
 * cc1101_bringup() enables CRC computation (PKTCTRL0 CRC_EN) but not
 * CRC_AUTOFLUSH (PKTCTRL1), and address filtering is off too -- so without
 * this check, mesh_recv() would hand up literally whatever bytes triggered a
 * sync-word lock, CRC-valid or not. That is a real, observed failure mode:
 * an unterminated/no antenna RX input is noisier than a matched one and
 * occasionally locks sync on pure noise, which this check now rejects
 * before it ever reaches mesh_header_decode(). */
int mesh_recv(cc1101_t *radio, mesh_header_t *hdr_out,
              uint8_t *payload_out, uint8_t payload_cap);

/* Cheap listen-before-talk: true if the last RSSI reading is below
 * threshold_dbm, i.e. the channel looks idle. Not a hardware CCA strobe --
 * see the header comment above for why this driver has no such primitive --
 * just cc1101_get_rssi() thresholded. */
bool mesh_channel_clear(cc1101_t *radio, int16_t threshold_dbm);

#endif /* HOST_TEST */

#endif /* FWOG_MESH_H */
