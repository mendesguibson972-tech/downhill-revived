/* What the Rust library gives the other platforms and the Switch's first version goes without:
   online races (dhd_net, dhd_disc) and Discord (dhd_presence). The texture packs' PNGs come from
   png_nx.c, which is next to this file. */
#include "dhd_disc.h"
#include "dhd_presence.h"
#include "dhd_render.h"
#include "../../net/ws.h"
#include <stdio.h>

int dhd_disc_check(const char *iso, const char *cache, uint8_t digest[32], char *note, size_t size,
                   const int *stop, uint32_t pause_us)
{
    (void)iso; (void)cache; (void)digest; (void)stop; (void)pause_us;
    snprintf(note, size, "online is not in the Switch build yet");
    return -1;
}
int dhd_presence_start(const char *setting, DhdPresenceLog log) { (void)setting; (void)log; return 0; }
void dhd_presence_set(int kind, const char *track, int place, int riders, const char *room, int members, int max_members)
{
    (void)kind; (void)track; (void)place; (void)riders; (void)room; (void)members; (void)max_members;
}
void dhd_presence_stop(void) {}
WsConn *ws_start(const char *url, const WsHandler *h) { (void)url; (void)h; return NULL; }
void ws_send(WsConn *ws, int binary, const void *data, size_t n) { (void)ws; (void)binary; (void)data; (void)n; }
void ws_stop(WsConn *ws) { (void)ws; }
int ws_race_rtt_ms(WsConn *ws) { (void)ws; return -1; }
void ws_test_cut(int ms) { (void)ms; }
int http_get(const char *url, char *out, size_t cap) { (void)url; (void)out; (void)cap; return -1; }
