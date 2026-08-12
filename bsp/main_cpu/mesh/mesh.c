#include "mesh/mesh.h"

void mesh_header_encode(const mesh_header_t *hdr, uint8_t out[MESH_HEADER_WIRE_LEN]) {
    out[0] = hdr->src;
    out[1] = hdr->dest;
    out[2] = hdr->packet_id;
    out[3] = hdr->ttl;
    out[4] = hdr->flags;
    out[5] = hdr->payload_len;
}

bool mesh_header_decode(const uint8_t *in, size_t in_len, mesh_header_t *hdr) {
    if (in_len < MESH_HEADER_WIRE_LEN) return false;
    hdr->src = in[0];
    hdr->dest = in[1];
    hdr->packet_id = in[2];
    hdr->ttl = in[3];
    hdr->flags = in[4];
    hdr->payload_len = in[5];
    return true;
}

bool mesh_seen_recently(const mesh_seen_entry_t *cache, size_t len,
                         uint8_t src, uint8_t packet_id,
                         uint32_t now_ms, uint32_t window_ms) {
    for (size_t i = 0; i < len; i++) {
        if (!cache[i].used) continue;
        if (cache[i].src != src || cache[i].packet_id != packet_id) continue;
        /* now_ms wraps like any millisecond tick; unsigned subtraction gives
         * the correct elapsed time across that wrap as long as the entry is
         * not older than one full wrap period, exactly like the rest of this
         * BSP's now_ms-delta comparisons. */
        if ((uint32_t)(now_ms - cache[i].seen_at_ms) <= window_ms) return true;
    }
    return false;
}

void mesh_seen_remember(mesh_seen_entry_t *cache, size_t len, size_t *next_slot,
                         uint8_t src, uint8_t packet_id, uint32_t now_ms) {
    if (len == 0) return;
    size_t slot = *next_slot % len;
    cache[slot].src = src;
    cache[slot].packet_id = packet_id;
    cache[slot].seen_at_ms = now_ms;
    cache[slot].used = true;
    *next_slot = (slot + 1) % len;
}

void mesh_registry_touch(mesh_node_t *reg, size_t len, uint8_t node_id,
                          uint32_t now_ms, int16_t rssi_dbm) {
    if (len == 0) return;

    size_t free_slot = len;    /* len == "none found yet" sentinel */
    size_t oldest_slot = 0;
    uint32_t oldest_seen_ms = 0;
    bool have_oldest = false;

    for (size_t i = 0; i < len; i++) {
        if (reg[i].used && reg[i].node_id == node_id) {
            reg[i].last_seen_ms = now_ms;
            reg[i].last_rssi_dbm = rssi_dbm;
            return;
        }
        if (!reg[i].used && free_slot == len) {
            free_slot = i;
        }
        if (reg[i].used && (!have_oldest || reg[i].last_seen_ms < oldest_seen_ms)) {
            oldest_slot = i;
            oldest_seen_ms = reg[i].last_seen_ms;
            have_oldest = true;
        }
    }

    size_t slot = (free_slot != len) ? free_slot : oldest_slot;
    reg[slot].node_id = node_id;
    reg[slot].last_seen_ms = now_ms;
    reg[slot].last_rssi_dbm = rssi_dbm;
    reg[slot].used = true;
}

mesh_action_t mesh_decide(const mesh_header_t *hdr, uint8_t my_node_id) {
    bool for_me = (hdr->dest == my_node_id) || (hdr->dest == MESH_BROADCAST);
    bool can_relay = hdr->ttl > 0;

    if (hdr->dest == MESH_BROADCAST) {
        return can_relay ? MESH_ACTION_DELIVER_AND_RELAY : MESH_ACTION_DELIVER;
    }
    if (for_me) return MESH_ACTION_DELIVER;
    return can_relay ? MESH_ACTION_RELAY : MESH_ACTION_DROP;
}

uint32_t mesh_relay_jitter_ms(uint32_t rand_value, uint32_t min_ms, uint32_t max_ms) {
    if (max_ms <= min_ms) return min_ms;
    return min_ms + (rand_value % (max_ms - min_ms + 1u));
}

#ifndef HOST_TEST
#include "common/diag.h"

bool mesh_send(cc1101_t *radio, const mesh_header_t *hdr,
                const uint8_t *payload, uint8_t payload_len) {
    if (payload_len != hdr->payload_len) {
        DIAG("[mesh] send: payload_len %u != header %u\n",
             (unsigned)payload_len, (unsigned)hdr->payload_len);
        return false;
    }
    if (payload_len > MESH_MAX_PAYLOAD) {
        DIAG("[mesh] send: payload_len %u exceeds MESH_MAX_PAYLOAD %u\n",
             (unsigned)payload_len, (unsigned)MESH_MAX_PAYLOAD);
        return false;
    }

    uint8_t buf[MESH_HEADER_WIRE_LEN + MESH_MAX_PAYLOAD];
    mesh_header_encode(hdr, buf);
    if (payload_len > 0) {
        for (uint8_t i = 0; i < payload_len; i++) buf[MESH_HEADER_WIRE_LEN + i] = payload[i];
    }

    return cc1101_send_packet(radio, buf, (uint8_t)(MESH_HEADER_WIRE_LEN + payload_len));
}

int mesh_recv(cc1101_t *radio, mesh_header_t *hdr_out,
              uint8_t *payload_out, uint8_t payload_cap) {
    /* cc1101_receive_packet() pulls exactly the byte count it is told to --
     * it does not discover packet length on its own (see cc1101.h: "the
     * only number that can be true is the requested length itself"). RXBYTES
     * (cc1101_rx_bytes_available()) is where that count actually comes from;
     * bit 7 of the raw status byte is RXFIFO_OVERFLOW, ported unmasked. */
    int raw = cc1101_rx_bytes_available(radio);
    if (raw < 0) return -1;
    if (raw & 0x80) {
        /* RSSI here is diagnostic, not decision-making: a receiver that is
         * genuinely hearing another node's ~25-byte beacon should overflow
         * rarely if ever (mesh_main polls ~50x/sec, comfortably faster than
         * one short packet arriving). Repeated overflow paired with an RSSI
         * near the noise floor points at continuous noise the front end is
         * picking up, not a real, just-too-slow-to-read packet -- see the
         * antenna-path note in cc1101.h. A strong RSSI here instead would be
         * a different, more interesting signal (something IS radiating
         * nearby) worth chasing separately from the antenna-path question. */
        DIAG("[mesh] recv: RXFIFO overflow, flushing (rssi=%d dBm)\n",
             (int)cc1101_get_rssi(radio));
        cc1101_flush_rx(radio);
        return -1;
    }
    /* Nothing pending -- the overwhelmingly common case at ~50 polls/sec of
     * idle air. Must return here, before the CRC/LQI check below: that check
     * reads a STATUS REGISTER left over from whatever the chip last actually
     * received (or its power-up default if nothing ever has), completely
     * independent of whether THIS poll found anything in the FIFO. Falling
     * through with raw==0 logged "CRC failed" on literally every idle poll,
     * forever, regardless of RF conditions -- indistinguishable from a
     * genuine noise flood in the DIAG log, but not the same thing this
     * check exists to catch (see mesh.h's comment: bytes that triggered a
     * real sync-word lock). Found by a flooded console on real hardware
     * where "radio: ready" on all boards should have made this rare, not
     * constant. */
    if (raw == 0) return -1;

    uint8_t count = (uint8_t)(raw & 0x7F);
    /* +1: cc1101_send_packet() writes an on-air LENGTH PREFIX byte ahead of
     * the header+payload (see mesh.h's MESH_MAX_PAYLOAD derivation, which
     * already accounts for this on the SEND side) -- the receiving chip's
     * FIFO carries that same prefix byte back out to us, and it was NOT
     * being consumed here, which shifted every single field of every
     * received packet by one byte, silently, always. Found on real
     * hardware: a hex dump of a "CRC failed" capture spelled out
     * "...ping #21 from 0" in plain ASCII starting at buf[7], not buf[0] --
     * a real packet, correctly received, misread. 64 = 1 (prefix) +
     * MESH_HEADER_WIRE_LEN + MESH_MAX_PAYLOAD, i.e. exactly the CC1101's
     * FIFO depth (datasheet Table 22) -- this chip can never hand back more
     * than that in one packet regardless. */
    uint8_t buf[1u + MESH_HEADER_WIRE_LEN + MESH_MAX_PAYLOAD];
    if (count > sizeof(buf)) count = (uint8_t)sizeof(buf);   /* clamp, defensive */

    int n = cc1101_receive_packet(radio, buf, count);
    if (n < 1) return -1;   /* not even the length prefix arrived */

    uint8_t declared_len = buf[0];      /* header+payload bytes that follow */
    uint8_t got = (uint8_t)(n - 1);
    if (got < declared_len) {
        /* Polled mid-transmission: the length prefix (and however much of
         * the rest) arrived, but not all of it yet. cc1101_receive_packet()
         * already strobed SFRX (see its own doc comment) before we can
         * check this, so whatever's missing is gone -- there is no partial
         * state to resume next poll, only a clean drop. Expected to be RARE
         * once the off-by-one above is fixed: this app's packets top out
         * around 5ms of air time (64 bytes at ~100kbps), well under the
         * ~20ms this main loop polls at, so most captures land after the
         * full packet has already arrived. */
        DIAG("[mesh] recv: truncated, got %u of %u declared bytes (rssi=%d dBm)\n",
             (unsigned)got, (unsigned)declared_len, (int)cc1101_get_rssi(radio));
        return -2;
    }

    /* CC1101_STATUS_LQI, not the FIFO -- independent of however
     * cc1101_receive_packet() just framed `buf`, so this is safe to check
     * after the fact. See mesh.h's mesh_recv() comment for why this check
     * exists at all: nothing else here rejects a bad-CRC or address-
     * mismatched frame, and a floating/no antenna RX input reliably
     * produces a few of these from noise alone. */
    bool crc_ok = false;
    cc1101_get_lqi(radio, &crc_ok);
    if (!crc_ok) {
        /* RSSI + byte count are already logged above this point in the
         * driver's own history, but the actual bytes are the more direct
         * question during antenna bring-up: does this contain ANY trace of
         * a real packet (mesh_header_encode()'s layout, or ASCII from a
         * beacon's "ping #N from 0x.." text -- see log_text_payload() in
         * apps/wilipod/main/main.c), or is it structureless noise? A hex +
         * printable-ASCII dump answers that by eye where a byte count alone
         * cannot -- this is NOT bypassing the CRC check (nothing here feeds
         * `buf` back into mesh_header_decode() or up to the caller; `return
         * -2` below still stands), just surfacing what the check is
         * REJECTING instead of only that it rejected something. Dumps
         * buf[1..n) -- the actual header+payload, prefix byte excluded --
         * since that's what a reader is actually trying to recognize. */
        char hex[3 * (MESH_HEADER_WIRE_LEN + MESH_MAX_PAYLOAD) + 1];
        char ascii[MESH_HEADER_WIRE_LEN + MESH_MAX_PAYLOAD + 1];
        size_t hx = 0u;
        int dump_n = (got <= sizeof(ascii) - 1u) ? (int)got : 0;
        for (int i = 0; i < dump_n; i++) {
            hx += (size_t)snprintf(hex + hx, sizeof(hex) - hx, "%02X ", buf[1 + i]);
            ascii[i] = (buf[1 + i] >= 0x20u && buf[1 + i] < 0x7Fu) ? (char)buf[1 + i] : '.';
        }
        hex[hx] = '\0';
        ascii[dump_n] = '\0';

        DIAG("[mesh] recv: CRC failed, dropping %u bytes (rssi=%d dBm)\n"
             "  hex: %s\n  txt: %s\n",
             (unsigned)declared_len, (int)cc1101_get_rssi(radio), hex, ascii);
        return -2;
    }

    if (!mesh_header_decode(buf + 1, (size_t)declared_len, hdr_out)) return -2;

    uint8_t avail = (uint8_t)(declared_len - MESH_HEADER_WIRE_LEN);
    uint8_t to_copy = avail < payload_cap ? avail : payload_cap;
    for (uint8_t i = 0; i < to_copy; i++) payload_out[i] = buf[1 + MESH_HEADER_WIRE_LEN + i];
    return to_copy;
}

bool mesh_channel_clear(cc1101_t *radio, int16_t threshold_dbm) {
    return cc1101_get_rssi(radio) < threshold_dbm;
}

#endif /* HOST_TEST */
