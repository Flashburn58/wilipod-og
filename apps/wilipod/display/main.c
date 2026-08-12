#include "fwog_display.h"
#include "mesh_link.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include <string.h>

/* Mesh chat UI: five screens over mesh_link.h's protocol to mesh_main
   (../main/main.c), which owns the actual CC1101 radio.

   SCR_NODES    -- "Broadcast" pinned first, then every peer heard recently
                   (from the latest MESH_LINK_MSG_NODE_SNAP). Green opens it;
                   yellow fires an immediate beacon (MESH_LINK_MSG_BEACON_REQ)
                   instead of waiting out mesh_main's periodic interval.
   SCR_CONVO    -- that peer's (or Broadcast's) message log. Blue opens
                   compose (not green, unlike every other screen's
                   convention -- see input_convo()); yellow goes back.
   SCR_PRESET   -- a canned-message list plus a "Custom message..." row that
                   opens the keyboard. Green sends/opens immediately; yellow
                   goes back.
   SCR_KEYBOARD -- free text, one character at a time, off a fixed grid --
                   see its own comment below for why its button mapping is
                   the one deliberate exception to gray/red/green/yellow.
   SCR_SETTINGS -- pick which of the kit's three antenna frequencies
                   (915/433/315 MHz) mesh_main's radio should use. Blue opens
                   it from SCR_NODES (the only screen with a free button --
                   see input_nodes()). Gray/red move, green sends
                   MESH_LINK_MSG_SET_FREQ and returns, yellow cancels and
                   returns without sending.

   NOT done here, on purpose:
     - Antenna-path steering for whichever band mesh_main tuned to. See
       bsp/main_cpu/radio/cc1101.h -- that's a PCAL6416 write nobody has
       confirmed switches anything, and it's out of scope for a chat UI.
       SCR_SETTINGS retunes the synthesizer correctly either way; whether
       the signal actually reaches the antenna on a non-default band is
       unverified on this board regardless of what this screen does.
     - Friendly names. Nodes are shown by their raw hex id; there is no
       naming/pairing protocol here.
     - A second radio, more than a 6-message-per-conversation history, or
       reliable delivery beyond what mesh.h's flood routing already gives --
       see mesh.h's own header comment for what this can and can't do
       relative to Meshtastic.
     - Voice messages. An earlier build had them (record, ADPCM-compress,
       chunk over the mesh, play back on selection); real-hardware testing
       never got delivery reliable enough, so the feature was removed rather
       than shipped half-working. */

FWOG_POWER_DEFAULT();

/* mesh_link.h can't include mesh.h (this CPU has no include path into
   bsp/main_cpu/), so MESH_LINK_BROADCAST is a literal duplicate of
   mesh.h's MESH_BROADCAST -- apps/mesh/main/main.c carries the
   _Static_assert that keeps the two in sync; this side just uses the local
   constant. */

/* One retained conversation slot per possible peer, plus index 0 reserved
   for the Broadcast channel -- a 1:1 cap with mesh_main's own registry size
   (MESH_LINK_MAX_NODES), so find_or_create_convo() below should never
   actually hit its "registry full" fallback in practice. */
#define MESH_UI_MAX_CONVOS (MESH_LINK_MAX_NODES + 1u)
#define MESH_UI_LOG_LEN 6u   /* deliberately small: chosen so the WHOLE log
                                 fits on one screen with no scrolling code
                                 needed -- see render_convo(). */

#define INPUT_COOLDOWN_MS 150u

/* Backlight idle-dim: the LCD backlight was otherwise pinned at full
   brightness for the app's entire runtime, a real, avoidable battery cost
   on a handheld device -- chosen over touching CC1101's RX duty cycle
   because it carries zero risk to mesh delivery reliability. Dimmed, not
   OFF: a fully blank screen reads as "the device died", where a dim one
   still shows it's alive at a glance. Any button press -- checked via the
   RAW (pre-debounce) state below, not the app-level p_* edges, so backlight
   wakes on the exact press that also gets debounced/ignored for input
   purposes -- restores full brightness immediately and resets the timer. */
#define BACKLIGHT_FULL 255u
#define BACKLIGHT_DIM 12u
#define BACKLIGHT_IDLE_TIMEOUT_MS 20000u

typedef enum {
    SCR_NODES = 0,
    SCR_CONVO,
    SCR_PRESET,
    SCR_KEYBOARD,
    SCR_SETTINGS,
} screen_t;

typedef struct {
    bool used;
    bool mine;
    uint8_t from_id;                       /* sender, even for our own (== s_my_node_id) */
    char text[MESH_LINK_TEXT_LEN + 1];
} chat_msg_t;

typedef struct {
    bool used;
    uint8_t node_id;                       /* MESH_LINK_BROADCAST for slot 0 */
    uint16_t seconds_ago;                  /* from the latest NODE_SNAP; kept
                                               for diagnostics but no longer
                                               shown on the node list (see
                                               render_nodes()) -- unread
                                               status is more useful there
                                               than a ticking age */
    int16_t rssi_dbm;
    bool has_unread;                       /* a real (non-beacon) message has
                                               arrived since this conversation
                                               was last opened -- see
                                               handle_in_msg() (sets it) and
                                               input_nodes() (clears it) */
    chat_msg_t log[MESH_UI_LOG_LEN];
    uint8_t log_next;
    uint8_t log_count;
} conversation_t;

static const char *s_presets[] = {
    "Hello!", "On my way", "Here", "All clear", "Need help", "Copy that",
    "Custom message...",
};
#define PRESET_COUNT (sizeof(s_presets) / sizeof(s_presets[0]))
#define PRESET_CUSTOM_ROW (PRESET_COUNT - 1u)

static const char s_kb_chars[36] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
#define KB_COLS 6u
#define KB_ROWS 6u                          /* letter/digit grid rows */
#define KB_SPECIAL_ROW KB_ROWS              /* the 7th row: SPACE/BKSP/SEND/CANCEL */
static const char *s_kb_special[4] = { "SPACE", "BKSP", "SEND", "CANCEL" };

static screen_t s_screen = SCR_NODES;
static bool s_dirty = true;
static bool s_lcd_ready;
static bool s_link_up;
static fwog_link_rx_t s_link_rx;

static uint8_t s_my_node_id;
static bool s_have_my_id;

/* ---- Frequency picker ----
 * The three antenna frequencies this board's kit actually ships (confirmed
 * against the physical antennas, not the driver's full legal range --
 * cc1101.h supports more). Index 0 stays 433 MHz to match
 * apps/mesh/main/main.c's own MESH_RADIO_FREQ_HZ default (433.92 MHz --
 * the CC1101's own power-on-reset frequency, see main.c's comment for why),
 * so a freshly booted pair (nobody has picked anything yet) already agrees
 * without either side sending SET_FREQ. This initial guess is cosmetic
 * either way -- s_radio_freq_hz self-corrects from main's own NODE_SNAP
 * within one MESH_NODE_SNAP_INTERVAL_MS of boot regardless of what it
 * starts at. */
static const uint32_t s_freq_options_hz[] = { 433920000u, 915000000u, 315000000u };
static const char *s_freq_labels[] = { "433 MHz", "915 MHz", "315 MHz" };
#define FREQ_OPTION_COUNT (sizeof(s_freq_options_hz) / sizeof(s_freq_options_hz[0]))
static int s_freq_sel;                       /* cursor in SCR_SETTINGS */
static uint32_t s_radio_freq_hz = 433920000u; /* last value a NODE_SNAP reported --
                                                  matches main's own default until
                                                  the first snapshot arrives */
static bool s_radio_ok;
static bool s_have_radio_status;

static conversation_t s_convos[MESH_UI_MAX_CONVOS];
static int s_node_sel;                      /* cursor into the compacted visible list */
static uint8_t s_active_convo;               /* index into s_convos */
static int s_preset_sel;

static char s_kb_text[MESH_LINK_TEXT_LEN + 1];
static uint8_t s_kb_len;
static unsigned s_kb_row, s_kb_col;

static uint16_t g_bg, g_fg, g_dim, g_sel, g_mine;

/* One color per sender, so a busy Broadcast conversation (everyone's
   messages interleaved in one log) is readable at a glance instead of every
   non-mine line being the same flat foreground color. A small fixed palette,
   not a procedural hash: only ever a handful of distinct senders are
   realistically visible at once (MESH_UI_LOG_LEN caps a single conversation
   at 6 messages, and there are at most MESH_LINK_MAX_NODES peers total), so
   a curated, readable, mutually-distinct set of colors beats an
   unboundedly-generated one that risks landing on something unreadable
   against g_bg. Populated at runtime in main() (RGB565 packing is a
   function call, st7789_rgb565(), not a compile-time constant, matching
   how g_bg/g_fg/etc. are already set up below). Deliberately avoids
   anything close to g_mine's green, which stays reserved for "mine" and
   "NEW" specifically -- reusing it here would blur that meaning. */
#define NODE_COLOR_PALETTE_SIZE 8u
static uint16_t g_node_palette[NODE_COLOR_PALETTE_SIZE];

/* node_id is close enough to a uniformly random byte (see
   node_id_from_flash() in apps/wilipod/main/main.c) that a plain modulo is
   a fine hash here -- no need for anything fancier at this palette size.
   Two peers landing on the same color is an acceptable, expected tradeoff
   at only 8 entries; it just needs to be a bounded, low-probability
   coincidence, not a systematic collision, and a random byte mod 8 is
   exactly that. */
static uint16_t node_color(uint8_t node_id) {
    return g_node_palette[node_id % NODE_COLOR_PALETTE_SIZE];
}

static uint32_t s_last_input_ms;

static uint32_t s_last_activity_ms;   /* last RAW button activity, for backlight idle-dim */
static bool s_backlight_dim;

/* Confirmation flash for YELLOW's beacon request on SCR_NODES -- the send
   itself has no OTHER visible effect on this device (see input_nodes()'s
   comment: it changes what OTHER nodes see, not this screen), so without
   this a press looks like it did nothing. Timed off via an explicit check
   in the main loop (below), not a per-frame redraw -- s_dirty only flips
   twice per flash (on, then off), matching how every other timed UI state
   in this app already avoids repainting every pass. */
#define BEACON_FLASH_MS 1200u
static bool s_beacon_flash;
static uint32_t s_beacon_flash_until_ms;

/* ---- Small drawing helpers, same shape as apps/alarmclock/display/main.c's
   draw_centered() ---- */

static void draw_centered(uint16_t y, const char *s, unsigned scale, uint16_t fg, uint16_t bg) {
    const unsigned w = lcd_text_width_px((unsigned)strlen(s), scale);
    const uint16_t x = (w < ST7789_W) ? (uint16_t)((ST7789_W - w) / 2u) : 0u;
    lcd_text_draw(x, y, s, scale, fg, bg);
}

/* ---- Conversation storage ---- */

static void reset_convo_log(conversation_t *c) {
    memset(c->log, 0, sizeof(c->log));
    c->log_next = 0;
    c->log_count = 0;
}

/* Returns the s_convos index for `node_id`, creating a slot if this peer
   hasn't been seen before. Falls back to the Broadcast slot (index 0) if
   every peer slot is already taken -- bounded and safe rather than an
   out-of-bounds write, even though MESH_UI_MAX_CONVOS's 1:1 sizing against
   mesh_main's registry means this should not be reachable in practice. */
static uint8_t find_or_create_convo(uint8_t node_id) {
    if (node_id == MESH_LINK_BROADCAST) return 0u;
    for (uint8_t i = 1u; i < MESH_UI_MAX_CONVOS; i++) {
        if (s_convos[i].used && s_convos[i].node_id == node_id) return i;
    }
    for (uint8_t i = 1u; i < MESH_UI_MAX_CONVOS; i++) {
        if (!s_convos[i].used) {
            s_convos[i].used = true;
            s_convos[i].node_id = node_id;
            reset_convo_log(&s_convos[i]);
            return i;
        }
    }
    return 0u;
}

static void append_msg(uint8_t convo_idx, bool mine, uint8_t from_id,
                        const char *text, uint8_t len) {
    conversation_t *c = &s_convos[convo_idx];
    chat_msg_t *m = &c->log[c->log_next];

    uint8_t n = len < MESH_LINK_TEXT_LEN ? len : MESH_LINK_TEXT_LEN;
    m->used = true;
    m->mine = mine;
    m->from_id = from_id;
    memcpy(m->text, text, n);
    m->text[n] = '\0';
    c->log_next = (uint8_t)((c->log_next + 1u) % MESH_UI_LOG_LEN);
    if (c->log_count < MESH_UI_LOG_LEN) c->log_count++;
}

/* Builds the visible node-list order into `out` (capacity MESH_UI_MAX_CONVOS)
   and returns how many entries it wrote: Broadcast always first, then every
   other used conversation. Cheap enough (<=13 entries) to just recompute
   wherever it's needed rather than caching it. */
static uint8_t build_node_list(uint8_t *out) {
    uint8_t n = 0u;
    out[n++] = 0u;
    for (uint8_t i = 1u; i < MESH_UI_MAX_CONVOS; i++) {
        if (s_convos[i].used) out[n++] = i;
    }
    return n;
}

static void send_composed(uint8_t dest, const char *text, uint8_t len) {
    mesh_link_send_req_t req;
    memset(&req, 0, sizeof(req));
    req.type = MESH_LINK_MSG_SEND_REQ;
    req.dest = dest;
    req.text_len = len < MESH_LINK_TEXT_LEN ? len : MESH_LINK_TEXT_LEN;
    memcpy(req.text, text, req.text_len);
    fwog_link_uart_send_frame(&req, sizeof(req));

    /* Optimistic local echo -- mesh_main will never send this back to us
       (it remembers its own originated packet_id in its dedup cache before
       this frame even reaches the radio), so if we don't append it here it
       never appears in our own log at all. */
    uint8_t idx = (dest == MESH_LINK_BROADCAST) ? 0u : find_or_create_convo(dest);
    append_msg(idx, true, s_my_node_id, text, req.text_len);
}

/* ---- Link: incoming from mesh_main ---- */

static void handle_in_msg(const mesh_link_in_msg_t *msg) {
    uint8_t idx = (msg->dest == MESH_LINK_BROADCAST) ? 0u : find_or_create_convo(msg->src);
    append_msg(idx, false, msg->src, msg->text, msg->text_len);
    /* Not marked unread if the user is already looking at this exact
       conversation -- s_dirty below repaints it immediately either way, so
       they see the new line directly and the node-list indicator (which is
       what has_unread actually drives) would have nothing to add. */
    if (!(s_screen == SCR_CONVO && s_active_convo == idx)) {
        s_convos[idx].has_unread = true;
    }
    s_dirty = true;
}

/* mesh_main pushes a snapshot every MESH_NODE_SNAP_INTERVAL_MS regardless of
   whether anything actually changed (see its own comment), so this must be
   the one deciding whether a redraw is warranted -- naively marking
   s_dirty on every arrival redraws whatever screen happens to be showing,
   node list or not, every couple of seconds, which is a full st7789_clear()
   each time.

   seconds_ago and rssi_dbm are DELIBERATELY EXCLUDED from the change check
   below, even though they do change almost every snapshot once real peers
   exist -- an earlier version of this function treated that as "real
   content worth redrawing for" (the "Ns ago" readout going stale
   otherwise), which was correct in the narrow sense that the number really
   was changing, but wrong about the tradeoff: once the mesh actually works
   and peers are reliably heard, that turns into a full-screen flash every
   ~2s indefinitely, for a readout whose precision to the second was never
   the point. Only a STRUCTURAL change -- a new peer appearing, or this
   node's own id being learned -- redraws the node list now. The underlying
   s_convos[] fields are still updated unconditionally below regardless of
   whether they trigger a redraw, so "Ns ago" is never actually wrong when
   you ARE looking at a freshly (re)drawn screen -- it just doesn't
   repaint itself every single tick while you sit on it. */
static void handle_node_snap(const mesh_link_node_snap_t *snap) {
    bool changed = !s_have_my_id || (s_my_node_id != snap->my_node_id);
    s_my_node_id = snap->my_node_id;
    s_have_my_id = true;

    bool radio_status_changed = !s_have_radio_status ||
        s_radio_freq_hz != snap->freq_hz || s_radio_ok != (snap->radio_ok != 0u);
    s_radio_freq_hz = snap->freq_hz;
    s_radio_ok = (snap->radio_ok != 0u);
    s_have_radio_status = true;
    if (radio_status_changed && s_screen == SCR_SETTINGS) s_dirty = true;

    for (uint8_t i = 0u; i < snap->count && i < MESH_LINK_MAX_NODES; i++) {
        bool already_known = false;
        for (uint8_t j = 1u; j < MESH_UI_MAX_CONVOS; j++) {
            if (s_convos[j].used && s_convos[j].node_id == snap->nodes[i].node_id) {
                already_known = true;
                break;
            }
        }
        uint8_t idx = find_or_create_convo(snap->nodes[i].node_id);
        if (!already_known) changed = true;   /* structural: a new peer, always worth a redraw */
        /* seconds_ago/rssi_dbm still tracked every snapshot -- just not a
           redraw trigger on their own, see the header comment above. */
        s_convos[idx].seconds_ago = snap->nodes[i].seconds_ago;
        s_convos[idx].rssi_dbm = snap->nodes[i].rssi_dbm;
    }

    if (changed && s_screen == SCR_NODES) s_dirty = true;
}

static void service_link(void) {
    uint8_t b;
    while (s_link_up && fwog_link_uart_read(&b)) {
        size_t len = 0u;
        if (!fwog_link_rx_byte(&s_link_rx, b, &len)) continue;
        if (len < 1u) continue;

        /* Copied out rather than cast onto s_link_rx.buf -- the safer
           default bl_proto.h documents (fwog_link_rx_t.buf has no alignment
           guarantee), same choice apps/spectest/display/main.c makes. Both
           message structs here carry uint16_t/int16_t fields, unlike
           mesh_link_send_req_t on the main-CPU side, so this matters more
           here, not less. */
        switch (s_link_rx.buf[0]) {
        case MESH_LINK_MSG_IN_MSG: {
            if (len != sizeof(mesh_link_in_msg_t)) break;
            mesh_link_in_msg_t msg;
            memcpy(&msg, s_link_rx.buf, sizeof(msg));
            handle_in_msg(&msg);
            break;
        }
        case MESH_LINK_MSG_NODE_SNAP: {
            if (len != sizeof(mesh_link_node_snap_t)) break;
            mesh_link_node_snap_t snap;
            memcpy(&snap, s_link_rx.buf, sizeof(snap));
            handle_node_snap(&snap);
            break;
        }
        default:
            break;
        }
    }
}

/* ---- Rendering ---- */

static void render_nodes(void) {
    st7789_clear(g_bg);
    draw_centered(4u, "NODES", 3u, g_fg, g_bg);

    uint8_t list[MESH_UI_MAX_CONVOS];
    uint8_t n = build_node_list(list);
    if (s_node_sel >= (int)n) s_node_sel = (int)n - 1;
    if (s_node_sel < 0) s_node_sel = 0;

    for (uint8_t row = 0u; row < n; row++) {
        char text[40];
        const conversation_t *c = &s_convos[list[row]];
        if (c->node_id == MESH_LINK_BROADCAST) {
            snprintf(text, sizeof(text), "Broadcast (all)");
        } else {
            /* Connection info only here -- no "Ns ago" (see below) and no
               NEW baked into the string: NEW is drawn as its own colored
               segment right after this, not part of this text at all. A
               ticking age was both less useful (mesh_main pushes a
               snapshot every 2s regardless of activity, so "5s ago" mostly
               just meant "the link to main is alive", not "this peer is
               nearby right now") and was the direct cause of this screen
               repainting itself every 2 seconds; see handle_node_snap()'s
               change-detection, which no longer treats seconds_ago as
               dirty-worthy for the same reason. RSSI stays -- that one IS
               a live signal-quality read, not just a clock. */
            snprintf(text, sizeof(text), "0x%02X  %ddBm", (unsigned)c->node_id, (int)c->rssi_dbm);
        }
        const uint16_t y = (uint16_t)(46u + row * 21u);
        const bool sel = ((int)row == s_node_sel);
        const uint16_t row_bg = sel ? g_sel : g_bg;
        if (sel) st7789_fill_rect(20u, y, 280u, 20u, g_sel);
        /* Not lcd_text_draw_padded(): this whole screen is st7789_clear()'d
           from scratch above on every render (no incremental redraw), and
           a selected row's full width is already filled with row_bg by the
           fill_rect just above -- there's no stale-tail risk padding would
           otherwise guard against, so a plain draw is enough here. That's
           what makes drawing NEW as a second, differently-colored segment
           straightforward: connection info first in the normal
           foreground, then NEW -- if unread -- in green right after it. */
        lcd_text_draw(28u, (uint16_t)(y + 2u), text, 2u, g_fg, row_bg);
        if (c->has_unread) {
            unsigned text_w = lcd_text_width_px((unsigned)strlen(text), 2u);
            lcd_text_draw((uint16_t)(28u + text_w + 12u), (uint16_t)(y + 2u), "NEW", 2u, g_mine, row_bg);
        }
    }

    if (n == 1u) {
        draw_centered(120u, "no other nodes heard yet", 1u, g_dim, g_bg);
    }

    if (s_beacon_flash) {
        draw_centered(206u, "beacon sent!", 1u, g_mine, g_bg);
    } else {
        char id_line[24];
        if (s_have_my_id) {
            snprintf(id_line, sizeof(id_line), "this node: 0x%02X", (unsigned)s_my_node_id);
        } else {
            snprintf(id_line, sizeof(id_line), "this node: waiting...");
        }
        draw_centered(206u, id_line, 1u, g_dim, g_bg);
    }
    draw_centered(224u, "GRAY/RED move  GREEN open  BLUE=freq  YELLOW=beacon", 1u, g_dim, g_bg);
}

static void render_convo(void) {
    st7789_clear(g_bg);
    const conversation_t *c = &s_convos[s_active_convo];
    char title[24];
    if (c->node_id == MESH_LINK_BROADCAST) snprintf(title, sizeof(title), "BROADCAST");
    else snprintf(title, sizeof(title), "0x%02X", (unsigned)c->node_id);
    draw_centered(4u, title, 3u, g_fg, g_bg);

    /* Whole retained log, oldest first -- no scrolling: MESH_UI_LOG_LEN is
       deliberately small enough that it always fits below the title. */
    uint16_t y = 40u;
    for (uint8_t row = 0u; row < c->log_count; row++) {
        uint8_t idx = (uint8_t)((c->log_next + MESH_UI_LOG_LEN - c->log_count + row) % MESH_UI_LOG_LEN);
        const chat_msg_t *m = &c->log[idx];
        if (!m->used) continue;

        char line[8 + MESH_LINK_TEXT_LEN];
        if (m->mine) {
            snprintf(line, sizeof(line), "me: %s", m->text);
        } else {
            snprintf(line, sizeof(line), "0x%02X: %s", (unsigned)m->from_id, m->text);
        }

        /* Mine stays g_mine regardless of sender palette -- that color's
           whole job is "spot your own messages instantly", which a
           per-sender color would blur. Everyone else gets node_color(),
           the same color every time a given sender's messages appear,
           anywhere -- what actually makes a busy Broadcast log readable at
           a glance instead of every non-mine line looking identical. */
        const uint16_t fg = m->mine ? g_mine : node_color(m->from_id);
        lcd_text_draw_padded(8u, y, line, 38u, 1u, fg, g_bg);
        y = (uint16_t)(y + 16u);
    }
    if (c->log_count == 0u) {
        draw_centered(110u, "no messages yet", 1u, g_dim, g_bg);
    }

    draw_centered(224u, "BLUE=compose  YELLOW=back", 1u, g_dim, g_bg);
}

static void render_preset(void) {
    st7789_clear(g_bg);
    const conversation_t *c = &s_convos[s_active_convo];
    char title[24];
    if (c->node_id == MESH_LINK_BROADCAST) snprintf(title, sizeof(title), "SEND: BROADCAST");
    else snprintf(title, sizeof(title), "SEND: 0x%02X", (unsigned)c->node_id);
    draw_centered(4u, title, 2u, g_fg, g_bg);

    for (uint8_t i = 0u; i < PRESET_COUNT; i++) {
        const uint16_t y = (uint16_t)(40u + i * 24u);
        const bool sel = ((int)i == s_preset_sel);
        if (sel) st7789_fill_rect(20u, y, 280u, 22u, g_sel);
        /* Plain draw, not lcd_text_draw_padded(): padding to a fixed 24
           columns (288px at this scale) overhangs the 280px-wide rect
           above by ~16px on the right -- past the rect's own edge, only
           the padded glyphs' OWN (shorter, 16px-tall) background shows
           instead of the rect's full 22px height, which is exactly the
           "blue bar shrinks on the right, flush on the left" artifact
           reported on real hardware. No stale-tail risk from dropping the
           padding: this screen is st7789_clear()'d from scratch above on
           every render, same reasoning as render_nodes()'s identical fix. */
        lcd_text_draw(28u, (uint16_t)(y + 3u), s_presets[i], 2u, g_fg, sel ? g_sel : g_bg);
    }

    draw_centered(224u, "GRAY/RED move  GREEN send  YELLOW back", 1u, g_dim, g_bg);
}

#define KB_GRID_Y0 64u
#define KB_CELL_W (ST7789_W / KB_COLS)
#define KB_CELL_H 22u
#define KB_SPECIAL_CELL_W (ST7789_W / 4u)

static void render_keyboard(void) {
    st7789_clear(g_bg);
    draw_centered(4u, "COMPOSE", 2u, g_fg, g_bg);

    /* Live text buffer, padded so a shorter edit doesn't leave the previous
       longer draw's tail on screen (lcd_text.h's own documented reason for
       lcd_text_draw_padded() existing). */
    lcd_text_draw_padded(8u, 28u, s_kb_text, MESH_LINK_TEXT_LEN, 1u, g_fg, g_bg);

    for (unsigned row = 0u; row < KB_ROWS; row++) {
        for (unsigned col = 0u; col < KB_COLS; col++) {
            char ch[2] = { s_kb_chars[row * KB_COLS + col], '\0' };
            uint16_t x = (uint16_t)(col * KB_CELL_W);
            uint16_t y = (uint16_t)(KB_GRID_Y0 + row * KB_CELL_H);
            bool sel = (s_kb_row == row && s_kb_col == col);
            if (sel) st7789_fill_rect(x, y, (uint16_t)KB_CELL_W, KB_CELL_H, g_sel);
            lcd_text_draw(x + 8u, y + 3u, ch, 2u, g_fg, sel ? g_sel : g_bg);
        }
    }

    uint16_t special_y = (uint16_t)(KB_GRID_Y0 + KB_ROWS * KB_CELL_H + 4u);
    for (unsigned col = 0u; col < 4u; col++) {
        uint16_t x = (uint16_t)(col * KB_SPECIAL_CELL_W);
        bool sel = (s_kb_row == KB_SPECIAL_ROW && s_kb_col == col);
        if (sel) st7789_fill_rect(x, special_y, (uint16_t)KB_SPECIAL_CELL_W, 20u, g_sel);
        const unsigned w = lcd_text_width_px((unsigned)strlen(s_kb_special[col]), 1u);
        uint16_t tx = (uint16_t)(x + (KB_SPECIAL_CELL_W > w ? (KB_SPECIAL_CELL_W - w) / 2u : 0u));
        lcd_text_draw(tx, (uint16_t)(special_y + 5u), s_kb_special[col], 1u, g_fg, sel ? g_sel : g_bg);
    }

    draw_centered(224u, "GRAY/RED/YELLOW/BLUE move  GREEN pick", 1u, g_dim, g_bg);
}

static void render_settings(void) {
    st7789_clear(g_bg);
    draw_centered(4u, "RADIO FREQUENCY", 2u, g_fg, g_bg);

    for (unsigned i = 0u; i < FREQ_OPTION_COUNT; i++) {
        const uint16_t y = (uint16_t)(50u + i * 32u);
        const bool sel = ((int)i == s_freq_sel);
        const bool active = s_have_radio_status && s_radio_freq_hz == s_freq_options_hz[i];
        if (sel) st7789_fill_rect(60u, y, 200u, 26u, g_sel);
        char label[24];
        snprintf(label, sizeof(label), "%s%s", s_freq_labels[i], active ? "  (active)" : "");
        draw_centered((uint16_t)(y + 4u), label, 2u, g_fg, sel ? g_sel : g_bg);
    }

    char status[32];
    if (!s_have_radio_status) {
        snprintf(status, sizeof(status), "waiting for radio status...");
    } else {
        snprintf(status, sizeof(status), "radio: %s", s_radio_ok ? "ready" : "NOT ready");
    }
    draw_centered(170u, status, 1u, s_have_radio_status && !s_radio_ok ? g_mine : g_dim, g_bg);

    /* Antenna-path steering isn't done anywhere in this app -- see this
       file's top comment. Surfacing that here, not just in a code comment,
       so picking ANY of these three -- including the 433 MHz default --
       doesn't read as a guarantee it radiates: nobody has confirmed any of
       them against this board's actual RF front end yet, default or not. */
    draw_centered(192u, "match your antenna's printed", 1u, g_dim, g_bg);
    draw_centered(204u, "frequency to what you pick here", 1u, g_dim, g_bg);
    draw_centered(224u, "GRAY/RED move  GREEN set  YELLOW back", 1u, g_dim, g_bg);
}

static void render(void) {
    switch (s_screen) {
    case SCR_NODES:         render_nodes();         break;
    case SCR_CONVO:          render_convo();         break;
    case SCR_PRESET:         render_preset();        break;
    case SCR_KEYBOARD:       render_keyboard();      break;
    case SCR_SETTINGS:       render_settings();      break;
    }
}

/* ---- Input. Three screens share gray=up, red=down, green=select,
   yellow=back -- see AGENTS.md's recommended D-pad and
   apps/alarmclock/display/main.c's existing use of it. The keyboard screen
   is the one deliberate exception: it needs 4-way movement, not a single
   up/down list cursor, so there gray/red/yellow/blue become up/down/left/
   right and green activates the highlighted cell -- also straight out of
   AGENTS.md's D-pad recommendation, just the OTHER mode it describes. ---- */

/* YELLOW: fires MESH_LINK_MSG_BEACON_REQ -- a manual "announce myself now"
   instead of waiting out MESH_BEACON_INTERVAL_MS, for when a peer hasn't
   shown up yet and the user wants an immediate retry rather than a fixed
   wait. Fire-and-forget: mesh_main handles rate-limiting by construction
   (it just fast-forwards its own periodic timer, see mesh_link.h's own
   comment). The actual beacon's effect is on OTHER nodes' screens, not this
   one -- BEACON_FLASH_MS's confirmation flash is purely local reassurance
   that the press registered, not a report that anyone heard it. */
static void input_nodes(bool green, bool blue, bool yellow, bool gray, bool red, uint32_t now) {
    uint8_t list[MESH_UI_MAX_CONVOS];
    uint8_t n = build_node_list(list);
    if (gray) { s_node_sel = (s_node_sel + (int)n - 1) % (int)n; s_dirty = true; }
    if (red)  { s_node_sel = (s_node_sel + 1) % (int)n; s_dirty = true; }
    if (green) {
        s_active_convo = list[s_node_sel];
        s_convos[s_active_convo].has_unread = false;
        s_screen = SCR_CONVO;
        s_dirty = true;
    }
    if (yellow) {
        mesh_link_beacon_req_t req = { .type = MESH_LINK_MSG_BEACON_REQ };
        fwog_link_uart_send_frame(&req, sizeof(req));
        s_beacon_flash = true;
        s_beacon_flash_until_ms = now + BEACON_FLASH_MS;
        s_dirty = true;
    }
    if (blue) {
        /* Default the cursor to whatever's currently active, if known, so
           opening this screen doesn't reset a deliberate earlier choice back
           to index 0. */
        s_freq_sel = 0;
        if (s_have_radio_status) {
            for (unsigned i = 0u; i < FREQ_OPTION_COUNT; i++) {
                if (s_freq_options_hz[i] == s_radio_freq_hz) { s_freq_sel = (int)i; break; }
            }
        }
        s_screen = SCR_SETTINGS;
        s_dirty = true;
    }
}

/* Maps a carrier frequency to the PCAL6416 antenna-path filter band it
   needs (bsp/common/io_cfg.h's fwog_ant_t) -- same three ranges as
   cc1101.h's CC1101_BAND_*. Returns FWOG_ANT_ISOLATION ("connected to
   nothing", io_cfg.h's own documented safe fallback) for anything outside
   all three, which s_freq_options_hz should never actually produce. */
static fwog_ant_t antenna_path_for_freq(uint32_t freq_hz) {
    if (freq_hz >= 300000000u && freq_hz <= 348000000u) return FWOG_ANT_200MHZ;
    if (freq_hz >= 387000000u && freq_hz <= 464000000u) return FWOG_ANT_400MHZ;
    if (freq_hz >= 779000000u && freq_hz <= 928000000u) return FWOG_ANT_900MHZ;
    return FWOG_ANT_ISOLATION;
}

static void input_settings(bool green, bool yellow, bool gray, bool red) {
    if (gray) { s_freq_sel = (s_freq_sel + (int)FREQ_OPTION_COUNT - 1) % (int)FREQ_OPTION_COUNT; s_dirty = true; }
    if (red)  { s_freq_sel = (s_freq_sel + 1) % (int)FREQ_OPTION_COUNT; s_dirty = true; }
    if (yellow) { s_screen = SCR_NODES; s_dirty = true; }
    if (green) {
        uint32_t new_freq = s_freq_options_hz[s_freq_sel];
        mesh_link_set_freq_t req = {
            .type = MESH_LINK_MSG_SET_FREQ,
            .freq_hz = new_freq,
        };
        fwog_link_uart_send_frame(&req, sizeof(req));

        /* Steer the antenna-path switch to match -- previously missing
           entirely (see this app's top comment history): SET_FREQ retunes
           the CC1101 synthesizer but was never paired with the matching
           RF front-end filter change, so picking anything but the board's
           default band left the chip correctly tuned while the antenna
           switch stayed parked on the OLD band's filter -- a real
           mismatch, not just "no antenna verified yet".

           radio2_ant is CS1's path, not radio1_ant's -- derived by cross-
           referencing two independent comments in this codebase rather
           than one direct statement, since this exact class of "radio 1
           vs radio 2 vs CS0 vs CS1" numbering has ALREADY disagreed with
           itself once in the reference this was ported from (see
           cc1101.h's own trap note): cc1101.h says schematic "radio 2"
           drives the CS1 pin bundle; pcal6416.c's own inline comments
           label the V1_2/V2_2 bits (radio2_ant) as "radio 2". Chaining
           those two gives radio2_ant -> CS1. Consistent with what's
           already been observed on hardware: board_init()'s default sets
           radio2_ant to FWOG_ANT_400MHZ, matching the 433.92 MHz CS1 has
           actually been working at. Still a DERIVED mapping, not an
           independently hardware-verified one -- if switching bands here
           doesn't help despite a correctly matched antenna, swapping which
           argument gets `band` below is the first thing to try. radio1_ant
           (CS0, never used by this app) is read back and passed through
           unchanged rather than guessed at, since this call writes both
           fields together. */
        fwog_ant_t band = antenna_path_for_freq(new_freq);
        const fwog_ioexp_cfg_t *cur = fwog_ioexp_link_cfg();
        fwog_ioexp_link_set_antennas(cur->radio1_ant, band);

        s_screen = SCR_NODES;
        s_dirty = true;
    }
}

static void input_convo(bool blue, bool yellow) {
    if (yellow) { s_screen = SCR_NODES; s_dirty = true; }
    if (blue) { s_preset_sel = 0; s_screen = SCR_PRESET; s_dirty = true; }
}

static void input_preset(bool green, bool yellow, bool gray, bool red) {
    if (gray) { s_preset_sel = (s_preset_sel + (int)PRESET_COUNT - 1) % (int)PRESET_COUNT; s_dirty = true; }
    if (red)  { s_preset_sel = (s_preset_sel + 1) % (int)PRESET_COUNT; s_dirty = true; }
    if (yellow) { s_screen = SCR_CONVO; s_dirty = true; }
    if (green) {
        if ((uint8_t)s_preset_sel == PRESET_CUSTOM_ROW) {
            s_kb_len = 0u;
            s_kb_text[0] = '\0';
            s_kb_row = 0u;
            s_kb_col = 0u;
            s_screen = SCR_KEYBOARD;
        } else {
            const char *msg = s_presets[s_preset_sel];
            send_composed(s_convos[s_active_convo].node_id, msg, (uint8_t)strlen(msg));
            s_screen = SCR_CONVO;
        }
        s_dirty = true;
    }
}

static void input_keyboard(bool green, bool gray, bool red, bool yellow, bool blue) {
    unsigned max_col = (s_kb_row == KB_SPECIAL_ROW) ? 3u : (KB_COLS - 1u);
    if (gray)  { if (s_kb_row > 0u) s_kb_row--; s_dirty = true; }
    if (red)   { if (s_kb_row < KB_SPECIAL_ROW) s_kb_row++; s_dirty = true; }
    if (yellow) { if (s_kb_col > 0u) s_kb_col--; s_dirty = true; }
    if (blue)  { if (s_kb_col < max_col) s_kb_col++; s_dirty = true; }
    if (s_kb_col > max_col) s_kb_col = max_col;   /* row just changed under us */

    if (green) {
        if (s_kb_row < KB_SPECIAL_ROW) {
            if (s_kb_len < MESH_LINK_TEXT_LEN) {
                s_kb_text[s_kb_len++] = s_kb_chars[s_kb_row * KB_COLS + s_kb_col];
                s_kb_text[s_kb_len] = '\0';
            }
        } else {
            switch (s_kb_col) {
            case 0u:   /* SPACE */
                if (s_kb_len < MESH_LINK_TEXT_LEN) {
                    s_kb_text[s_kb_len++] = ' ';
                    s_kb_text[s_kb_len] = '\0';
                }
                break;
            case 1u:   /* BKSP */
                if (s_kb_len > 0u) s_kb_text[--s_kb_len] = '\0';
                break;
            case 2u:   /* SEND */
                if (s_kb_len > 0u) {
                    send_composed(s_convos[s_active_convo].node_id, s_kb_text, s_kb_len);
                }
                s_screen = SCR_CONVO;
                break;
            case 3u:   /* CANCEL */
            default:
                s_screen = SCR_PRESET;
                break;
            }
        }
        s_dirty = true;
    }
}

int main(void) {
    board_init();

    /* No blocking wait for a USB host here on purpose -- there used to be
       one (up to 2s stalling LCD/buttons/link init just so early DIAG output
       had a chance of a listener), which is now redundant: the repeated
       ioexp announce in the main loop below already solves "catch early
       output" without blocking startup at all. Removed once the antenna-path
       bring-up this existed for was actually confirmed working, since a
       fixed reflash-and-reboot delay is pure friction during iteration and
       was never needed for anything but that. */

    DIAG("\n[wilipod_display] alive\n");
    /* PCAL6416 antenna-path expander: board_init() already logged this once,
       internally, before this point -- likely lost the same way every other
       early line here can be (USB CDC drops anything written before a host
       has actually opened the port). One-shot re-log, not repeated: this
       used to repeat once a second for 15s specifically to help pin down
       whether the antenna path was even the problem -- it was, and that's
       now fixed and confirmed on hardware (CS1, not CS0), so the repeat's
       job is done. board_ioexp_ok() is a cached result (board.c), not a
       fresh I2C read, so this costs nothing either way. */
    DIAG("init ioexp=%s (PCAL6416 at 0x21, antenna path for both CC1101 radios)\n",
         board_ioexp_ok() ? "ok" : "FAILED");

    g_bg   = st7789_rgb565(8, 10, 20);
    g_fg   = st7789_rgb565(230, 230, 230);
    g_dim  = st7789_rgb565(120, 120, 130);
    g_sel  = st7789_rgb565(0, 90, 170);
    g_mine = st7789_rgb565(80, 220, 120);

    /* Per-sender palette for message text -- see node_color()'s comment.
       Chosen to read clearly against g_bg and stay clear of g_mine's green. */
    g_node_palette[0] = st7789_rgb565(90, 200, 230);   /* cyan */
    g_node_palette[1] = st7789_rgb565(235, 155, 60);   /* orange */
    g_node_palette[2] = st7789_rgb565(225, 110, 185);  /* pink */
    g_node_palette[3] = st7789_rgb565(225, 205, 70);   /* yellow */
    g_node_palette[4] = st7789_rgb565(170, 130, 230);  /* purple */
    g_node_palette[5] = st7789_rgb565(110, 155, 235);  /* light blue */
    g_node_palette[6] = st7789_rgb565(235, 105, 95);   /* red-orange */
    g_node_palette[7] = st7789_rgb565(70, 190, 160);   /* teal */

    st7789_init_begin();
    const absolute_time_t lcd_deadline = make_timeout_time_ms(500);
    while (!st7789_ready() && !time_reached(lcd_deadline)) st7789_init_step();
    s_lcd_ready = st7789_ready();
    DIAG("init st7789=%s\n", s_lcd_ready ? "ok" : "fail");
    if (s_lcd_ready) {
        st7789_clear(g_bg);
        board_backlight(255u);
    }

    fwog_buttons_init();

    /* pio0 sm0 for WS2812 -- this app has no other PIO consumer (mic/i2s
       were removed with voice messages, see this file's top comment), so
       sm0 is free; same slot apps/alarmclock/display/main.c uses. Not read
       or acted on here beyond the DIAG line: fwog_power_poll() below already
       drives the red-hold ship-mode countdown on the LED bar entirely on
       its own once ws2812_ready() is true (bsp/display_cpu/power/
       power_poll.c) -- this app was simply never calling ws2812_init(), so
       that existing countdown was silently a no-op the whole time. */
    bool have_ws2812 = ws2812_init(pio0, 0);
    DIAG("init ws2812=%s\n", have_ws2812 ? "ok" : "fail");

    /* The bootloader deinits the link before jumping here; this app must
       bring it back up itself, same as apps/spectest/display/main.c. */
    s_link_up = fwog_link_uart_init(FWOG_LINK_BAUD);
    fwog_link_rx_init(&s_link_rx);
    DIAG("init link=%s\n", s_link_up ? "ok" : "fail");

    memset(s_convos, 0, sizeof(s_convos));
    s_convos[0].used = true;
    s_convos[0].node_id = MESH_LINK_BROADCAST;

    while (true) {
        const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        const fwog_power_t pwr = fwog_power_poll(now_ms);
        const fwog_buttons_t btn = pwr.buttons;

        /* Backlight idle-dim -- see BACKLIGHT_IDLE_TIMEOUT_MS's comment.
           RAW activity (pressed OR held), not the debounced p_* edges below:
           a held button should not let the screen go dark out from under
           it, and this must fire on the same press INPUT_COOLDOWN_MS would
           otherwise swallow. */
        if (s_lcd_ready) {
            if ((btn.pressed | btn.down) != 0u) {
                s_last_activity_ms = now_ms;
                if (s_backlight_dim) {
                    board_backlight(BACKLIGHT_FULL);
                    s_backlight_dim = false;
                }
            } else if (!s_backlight_dim && now_ms - s_last_activity_ms >= BACKLIGHT_IDLE_TIMEOUT_MS) {
                board_backlight(BACKLIGHT_DIM);
                s_backlight_dim = true;
            }
        }

        bool p_green  = (btn.pressed & FWOG_BTN_BIT(FWOG_BTN_GREEN))  != 0u;
        bool p_yellow = (btn.pressed & FWOG_BTN_BIT(FWOG_BTN_YELLOW)) != 0u;
        bool p_blue   = (btn.pressed & FWOG_BTN_BIT(FWOG_BTN_BLUE))   != 0u;
        bool p_gray   = (btn.pressed & FWOG_BTN_BIT(FWOG_BTN_GRAY))   != 0u;
        bool p_red    = (btn.pressed & FWOG_BTN_BIT(FWOG_BTN_RED))    != 0u;

        /* App-level debounce on top of the BSP's own 5 ms contact debounce --
           same rationale and shape as apps/alarmclock/display/main.c's. */
        if (p_green || p_yellow || p_blue || p_gray || p_red) {
            if (now_ms - s_last_input_ms < INPUT_COOLDOWN_MS) {
                p_green = p_yellow = p_blue = p_gray = p_red = false;
            } else {
                s_last_input_ms = now_ms;
            }
        }

        /* Turns the beacon-sent flash back off exactly once, at expiry --
           signed-difference wrap comparison, the same idiom
           bsp/display_cpu/power/power_poll.c's own countdown render uses
           for uint32_t millisecond deadlines. */
        if (s_beacon_flash && (int32_t)(now_ms - s_beacon_flash_until_ms) >= 0) {
            s_beacon_flash = false;
            s_dirty = true;
        }

        service_link();

        switch (s_screen) {
        case SCR_NODES:    input_nodes(p_green, p_blue, p_yellow, p_gray, p_red, now_ms); break;
        case SCR_CONVO:    input_convo(p_blue, p_yellow); break;
        case SCR_PRESET:   input_preset(p_green, p_yellow, p_gray, p_red); break;
        case SCR_KEYBOARD: input_keyboard(p_green, p_gray, p_red, p_yellow, p_blue); break;
        case SCR_SETTINGS: input_settings(p_green, p_yellow, p_gray, p_red); break;
        }

        if (s_dirty) {
            render();
            s_dirty = false;
        }

        sleep_ms(5);
    }
}
