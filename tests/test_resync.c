/* Focused test of the peer-reboot resync rule in accept().
 *
 * accept() cannot be called directly (static), so this exercises it through the
 * public API: we drive ONE transport instance as the receiver (tx = false) and
 * hand it synthesised 9-fragment groups carrying an explicit sequence number.
 *
 * This is the regression test for the bug that was found in review:
 *   "peer reboots, seq restarts at 0, receiver still inside its 150ms window
 *    -> old code rejected it as a duplicate and the link stalled for minutes".
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

static uint32_t g_ms;
static uint32_t g_primask;
uint32_t mock_now(void) { return g_ms; }
uint32_t host_primask_get(void) { return g_primask; }
void host_primask_disable(void) { g_primask = 1; }
void host_primask_set(uint32_t m) { g_primask = m; }

#include "LinkTransport.h"
#include "LinkProtocol.h"

#define ID 0x511

static int g_fail;
#define CHECK(cond, ...) do { \
    if (cond) { printf("  PASS  "); } else { printf("  FAIL  "); g_fail++; } \
    printf(__VA_ARGS__); printf("\n"); \
} while (0)

static c2c_send_result_t sink_send(uint8_t bus, uint16_t id, const uint8_t d[8])
{
    (void)bus; (void)id; (void)d;
    return C2C_SEND_OK;
}

/* Build one complete 9-fragment group for a 32-byte payload with a given seq,
 * using the same wire format the transmitter produces, CRC included. */
static void make_group(uint16_t seq, const uint8_t payload[32], uint8_t frames[9][8])
{
    static const unsigned parts = (32 + 2 + 3) / 4;   /* 9 */
    uint8_t packet[34];
    memcpy(packet, payload, 32);

    /* CRC16/CCITT-FALSE over the 32-byte payload, matches LinkTransport.c */
    uint16_t crc = 0xFFFF;
    for (unsigned i = 0; i < 32; i++)
    {
        crc ^= (uint16_t)packet[i] << 8;
        for (unsigned b = 0; b < 8; b++)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    packet[32] = (uint8_t)crc;
    packet[33] = (uint8_t)(crc >> 8);

    for (unsigned part = 0; part < parts; part++)
    {
        memset(frames[part], 0, 8);
        frames[part][0] = (uint8_t)seq;
        frames[part][1] = (uint8_t)(seq >> 8);
        frames[part][2] = (uint8_t)part;
        frames[part][3] = 32;
        for (unsigned j = 0; j < 4; j++)
        {
            unsigned at = 4 * part + j;
            if (at < 34) frames[part][4 + j] = packet[at];
        }
    }
}

static void feed(uint8_t frames[9][8])
{
    for (int i = 0; i < 9; i++)
        C2C_OnCanFrame(1, ID, frames[i], 8, g_ms);
    C2C_Service(g_ms);
}

int main(void)
{
    c2c_route_t r = { .bus = 1, .id = ID, .tx = false, .short_frame = false,
                      .timeout_ms = LINK_CHANNEL_TIMEOUT_MS };
    uint8_t payload[32];
    for (unsigned i = 0; i < 32; i++) payload[i] = (uint8_t)(i + 10);

    uint8_t frames[9][8];

    /* ---------- baseline: accept a high sequence number ---------- */
    printf("\n[A] Prime the receiver with sequence 5000\n");
    C2C_Init(&r, 1, sink_send);
    g_ms = 5000;
    make_group(5000, payload, frames);
    feed(frames);

    c2c_snapshot_t snap;
    c2c_stats_t st;
    bool on = C2C_GetSnapshot(0, &snap, g_ms);
    CHECK(on && snap.sequence == 5000, "accepted seq 5000, online=%d seq=%u", on, snap.sequence);

    /* ---------- the reboot case: seq restarts at 0, gap > resync window ------- */
    printf("\n[B] Peer rebooted: seq restarts at 0, gap = LINK_RESYNC_MS + 20\n");
    g_ms += LINK_RESYNC_MS + 20;      /* quiet gap, but still < channel timeout? no */
    C2C_GetStats(0, &st);
    uint32_t msgs_before = st.rx_messages, dups_before = st.rx_duplicates;

    make_group(0, payload, frames);
    feed(frames);
    C2C_GetStats(0, &st);
    on = C2C_GetSnapshot(0, &snap, g_ms);
    CHECK(on && snap.sequence == 0, "rebooted seq 0 ACCEPTED (online=%d seq=%u)", on, snap.sequence);
    CHECK(st.rx_messages == msgs_before + 1, "message count advanced (%u -> %u)", msgs_before, st.rx_messages);
    CHECK(st.rx_duplicates == dups_before, "NOT counted as a duplicate");

    /* ---------- control: a backwards seq WITHIN the window must still be dropped */
    printf("\n[C] Backwards sequence inside the window is still rejected\n");
    g_ms += 5;
    /* current baseline is 0; send 60000 (i.e. -5536 mod 65536, a "backwards" seq) */
    C2C_GetStats(0, &st);
    uint32_t m0 = st.rx_messages, d0 = st.rx_duplicates;
    make_group(60000, payload, frames);
    feed(frames);
    C2C_GetStats(0, &st);
    on = C2C_GetSnapshot(0, &snap, g_ms);
    CHECK(snap.sequence == 0, "baseline untouched (still 0), online=%d", on);
    CHECK(st.rx_messages == m0, "no new message accepted (%u)", st.rx_messages);
    CHECK(st.rx_duplicates > d0, "counted as duplicate (%u -> %u)", d0, st.rx_duplicates);

    /* ---------- control: exact replay within the window is a duplicate --------- */
    printf("\n[D] Exact replay inside the window is rejected\n");
    g_ms += 5;
    make_group(0, payload, frames);
    feed(frames);
    C2C_GetStats(0, &st);
    CHECK(st.rx_messages == m0, "replay did not add a message (%u)", st.rx_messages);

    printf("\n==== %s (%d failure(s)) ====\n", g_fail ? "FAILED" : "ALL PASS", g_fail);
    return g_fail ? 1 : 0;
}
