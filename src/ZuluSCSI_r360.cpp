/**
 * Replay360 Wi-Fi transfers for ZuluSCSI Blaster - see ZuluSCSI_r360.h
 *
 * ZuluSCSI(TM) firmware is licensed under the GPL version 3 or any later version.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */
#ifdef ZULUSCSI_R360_WIFI

#include "ZuluSCSI_r360.h"
#include <SdFat.h>
#include <minIni.h>
#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>
#include "ZuluSCSI_config.h"
#include "ZuluSCSI_log.h"
#include "ZuluSCSI_platform.h"
#include "ZuluSCSI_platform_network.h"
#include <scsi.h>

extern "C" {
#include <cyw43.h>
#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "lwip/dhcp.h"
#include "lwip/tcp.h"
#include "lwip/timeouts.h"
#include "lwip/pbuf.h"
#include "lwip/igmp.h"
#include "netif/ethernet.h"
#include "lwip/apps/mdns.h"
}

extern SdFs SD;

#define R360_SECTION     "WiFiTransfer"
#define R360_PATCH       "/R360PTCH.BIN"
#define R360_PATCH_TMP   "/R360PTCH.TMP"
#define R360_PATCH_REJ   "/R360PTCH.REJ"
#define R360_RESULT      "/R360RSLT.TXT"
#define R360_MAGIC       "R360PAT1"
#define R360_HDR_SIZE    56
#define R360_MAX_RUNS    256
#define R360_MAX_READ    128          // sectors per GET /r360/read
#define R360_HTTP_PORT   80

static uint8_t g_buf[4096];           // streaming buffer (patch copy, HTTP reads)
static uint8_t g_win[4096];           // image window cache while verifying a patch
static uint8_t g_sec[512];

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

static uint32_t g_crc_table[256];
static void crc_init()
{
    if (g_crc_table[1]) return;
    for (uint32_t i = 0; i < 256; i++)
    {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        g_crc_table[i] = c;
    }
}
// same as zlib.crc32(): start with crc = 0
static uint32_t crc32_update(uint32_t crc, const uint8_t *p, size_t n)
{
    crc = ~crc;
    while (n--) crc = g_crc_table[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

static uint32_t be32(const uint8_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }
static uint64_t be64(const uint8_t *p) { return ((uint64_t)be32(p) << 32) | be32(p + 4); }

static char g_image[64];
static void load_image_name()
{
    char name[48];
    ini_gets(R360_SECTION, "Image", "HD1_512.hda", name, sizeof(name), CONFIGFILE);
    snprintf(g_image, sizeof(g_image), "/%s", name);
}

static void write_result(const char *text)
{
    FsFile f = SD.open(R360_RESULT, O_WRONLY | O_CREAT | O_TRUNC);
    if (f.isOpen())
    {
        f.write(text, strlen(text));
        f.write("\n", 1);
        f.close();
    }
}

static bool bus_idle()
{
    return scsiDev.phase == BUS_FREE;
}

extern "C" bool r360_enabled()
{
    return ini_getl(R360_SECTION, "Enable", 0, CONFIGFILE) != 0;
}

// ---------------------------------------------------------------------------
// patch apply (power-on, before the image is opened for SCSI)
// ---------------------------------------------------------------------------

struct r360_run { uint32_t sector, count, offset; };
static r360_run g_runs[R360_MAX_RUNS];       // sorted copy, for "is this sector being written?"

static bool patch_read(FsFile &f, uint64_t pos, void *dst, size_t n)
{
    return f.seekSet(pos) && f.read(dst, n) == (int)n;
}

// CRC of the new contents of `sector` if the patch writes it; false if not written
static bool new_sector_crc(FsFile &patch, uint32_t nruns, uint32_t sector, uint32_t *crc)
{
    int lo = 0, hi = (int)nruns - 1;
    while (lo <= hi)
    {
        int mid = (lo + hi) / 2;
        const r360_run &r = g_runs[mid];
        if (sector < r.sector) hi = mid - 1;
        else if (sector >= r.sector + r.count) lo = mid + 1;
        else
        {
            if (!patch_read(patch, (uint64_t)r.offset + (uint64_t)(sector - r.sector) * 512, g_sec, 512)) return false;
            *crc = crc32_update(0, g_sec, 512);
            return true;
        }
    }
    return false;
}

static void reject(FsFile &patch, const char *why)
{
    char msg[160];
    snprintf(msg, sizeof(msg), "rejected: %s", why);
    logmsg("Replay360: patch ", msg, " - nothing was written");
    patch.close();
    SD.remove(R360_PATCH_REJ);
    SD.rename(R360_PATCH, R360_PATCH_REJ);
    write_result(msg);
}

extern "C" void r360_apply_pending_patch()
{
    if (!SD.exists(R360_PATCH)) return;
    crc_init();
    load_image_name();
    uint32_t t0 = millis();
    logmsg("Replay360: found a pending Wi-Fi patch, checking it");

    FsFile patch = SD.open(R360_PATCH, O_RDONLY);
    if (!patch.isOpen()) { logmsg("Replay360: cannot open ", R360_PATCH); return; }
    uint64_t psize = patch.size();
    char why[200];

    // 1. whole-file CRC
    if (psize < R360_HDR_SIZE + 4) { reject(patch, "file too short"); return; }
    uint32_t crc = 0;
    patch.seekSet(0);
    for (uint64_t pos = 0; pos < psize - 4; )
    {
        size_t n = (size_t)((psize - 4 - pos) < sizeof(g_buf) ? (psize - 4 - pos) : sizeof(g_buf));
        if (patch.read(g_buf, n) != (int)n) { reject(patch, "read error"); return; }
        crc = crc32_update(crc, g_buf, n);
        pos += n;
    }
    uint8_t tail[4];
    if (!patch_read(patch, psize - 4, tail, 4) || be32(tail) != crc) { reject(patch, "checksum mismatch (incomplete upload?)"); return; }

    // 2. header
    uint8_t hdr[R360_HDR_SIZE];
    patch_read(patch, 0, hdr, sizeof(hdr));
    if (memcmp(hdr, R360_MAGIC, 8) != 0) { reject(patch, "not a Replay360 patch"); return; }
    char name[33]; memcpy(name, hdr + 8, 32); name[32] = 0;
    if (strchr(name, '/') || strcasecmp(name, g_image + 1) != 0)
    {
        snprintf(why, sizeof(why), "patch is for '%s', configured image is '%s'", name, g_image + 1);
        reject(patch, why); return;
    }
    uint64_t imgsize = be64(hdr + 40);
    uint32_t nexpect = be32(hdr + 48), nruns = be32(hdr + 52);
    if (nruns > R360_MAX_RUNS) { reject(patch, "too many write runs"); return; }

    FsFile img = SD.open(g_image, O_RDWR);
    if (!img.isOpen()) { reject(patch, "image file not found"); return; }
    if (img.size() != imgsize) { img.close(); reject(patch, "image size differs"); return; }

    // 3. index the write runs (file order kept separately for applying)
    uint64_t pos = R360_HDR_SIZE + (uint64_t)nexpect * 8;
    for (uint32_t i = 0; i < nruns; i++)
    {
        uint8_t rh[8];
        if (!patch_read(patch, pos, rh, 8)) { img.close(); reject(patch, "truncated run"); return; }
        g_runs[i].sector = be32(rh); g_runs[i].count = be32(rh + 4); g_runs[i].offset = (uint32_t)(pos + 8);
        uint64_t end = (uint64_t)(g_runs[i].sector + g_runs[i].count) * 512;
        if (g_runs[i].count == 0 || end > imgsize) { img.close(); reject(patch, "run outside the image"); return; }
        pos += 8 + (uint64_t)g_runs[i].count * 512;
    }
    if (pos != psize - 4) { img.close(); reject(patch, "bad layout"); return; }
    for (uint32_t i = 1; i < nruns; i++)        // insertion sort by sector (applying re-reads in file order)
    {
        r360_run r = g_runs[i]; int j = (int)i - 1;
        while (j >= 0 && g_runs[j].sector > r.sector) { g_runs[j + 1] = g_runs[j]; j--; }
        g_runs[j + 1] = r;
    }

    // 4. every expected sector must hold what the PC saw (or what the patch will write,
    //    if a previous apply was interrupted by a power loss)
    int64_t win_first = -1;
    for (uint32_t i = 0; i < nexpect; i++)
    {
        uint8_t e[8];
        if (!patch_read(patch, R360_HDR_SIZE + (uint64_t)i * 8, e, 8)) { img.close(); reject(patch, "truncated expect list"); return; }
        uint32_t sector = be32(e), want = be32(e + 4);
        uint32_t first = sector & ~7u;
        if (win_first != (int64_t)first)
        {
            if (!img.seekSet((uint64_t)first * 512)) { img.close(); reject(patch, "image seek failed"); return; }
            img.read(g_win, sizeof(g_win));
            win_first = first;
        }
        uint32_t have = crc32_update(0, g_win + (sector - first) * 512, 512);
        if (have == want) continue;
        uint32_t newcrc;
        if (new_sector_crc(patch, nruns, sector, &newcrc) && have == newcrc) continue;
        snprintf(why, sizeof(why), "sector 0x%lx changed on the 360 since the PC read it", (unsigned long)sector);
        img.close(); reject(patch, why); return;
    }

    // 5. apply, in file order
    uint64_t written = 0;
    pos = R360_HDR_SIZE + (uint64_t)nexpect * 8;
    for (uint32_t i = 0; i < nruns; i++)
    {
        uint8_t rh[8];
        patch_read(patch, pos, rh, 8);
        uint32_t sector = be32(rh), count = be32(rh + 4);
        uint64_t src = pos + 8, left = (uint64_t)count * 512;
        img.seekSet((uint64_t)sector * 512);
        while (left)
        {
            size_t n = left < sizeof(g_buf) ? (size_t)left : sizeof(g_buf);
            if (!patch_read(patch, src, g_buf, n) || img.write(g_buf, n) != n)
            {
                img.close(); patch.close();
                logmsg("Replay360: WRITE ERROR while applying; the patch is kept and will be retried at next power-on");
                write_result("error: write failed while applying, will retry at next power-on");
                return;
            }
            src += n; left -= n; written += n;
        }
        pos = src;
    }
    img.sync();
    img.close();
    patch.close();

    char msg[120];
    snprintf(msg, sizeof(msg), "applied: %lu sectors in %lu runs, %lu ms",
             (unsigned long)(written / 512), (unsigned long)nruns, (unsigned long)(millis() - t0));
    write_result(msg);
    SD.remove(R360_PATCH);
    logmsg("Replay360: patch ", msg);
}

// ---------------------------------------------------------------------------
// network interface: lwIP on top of the CYW43 raw Ethernet frames
// ---------------------------------------------------------------------------

static struct netif g_netif;
static bool g_started = false;
static char g_hostname[33];
static char g_key[65];

static err_t r360_linkoutput(struct netif *n, struct pbuf *p)
{
    static uint8_t frame[1600];
    (void)n;
    if (p->tot_len > sizeof(frame)) return ERR_BUF;
    pbuf_copy_partial(p, frame, p->tot_len, 0);
    return cyw43_send_ethernet(&cyw43_state, CYW43_ITF_STA, p->tot_len, frame, false) == 0 ? ERR_OK : ERR_IF;
}

static err_t r360_netif_init(struct netif *n)
{
    n->name[0] = 'w'; n->name[1] = 'r';
    n->output = etharp_output;
    n->linkoutput = r360_linkoutput;
    n->mtu = 1500;
    n->hwaddr_len = 6;
    memcpy(n->hwaddr, cyw43_state.mac, 6);
    n->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP;
    netif_set_hostname(n, g_hostname);
    return ERR_OK;
}

static void r360_status_cb(struct netif *n)
{
    if (!ip4_addr_isany_val(*netif_ip4_addr(n)))
    {
        char ip[20];
        ip4addr_ntoa_r(netif_ip4_addr(n), ip, sizeof(ip));
        logmsg("Replay360: Wi-Fi transfers ready at http://", ip, "/ (also http://", g_hostname, ".local/)");
#if LWIP_MDNS_RESPONDER
        mdns_resp_announce(n);
#endif
    }
}

static void mdns_txt(struct mdns_service *service, void *userdata)
{
    (void)userdata;
    mdns_resp_add_service_txtitem(service, "path=/r360/info", 15);
}

extern "C" bool r360_handle_rx(const uint8_t *buf, size_t len)
{
    if (!g_started) return false;
    struct pbuf *p = pbuf_alloc(PBUF_RAW, (u16_t)len, PBUF_POOL);
    if (!p) return true;                     // out of buffers: drop, TCP resends
    pbuf_take(p, buf, (u16_t)len);
    if (g_netif.input(p, &g_netif) != ERR_OK) pbuf_free(p);
    return true;
}

extern "C" void r360_link(bool up)
{
    if (!g_started) return;
    if (up) netif_set_link_up(&g_netif); else netif_set_link_down(&g_netif);
}

// ---------------------------------------------------------------------------
// HTTP server (one connection at a time)
// ---------------------------------------------------------------------------

enum conn_state { C_FREE, C_HDR, C_BODY, C_SEND, C_CLOSING };
static struct
{
    conn_state st;
    struct tcp_pcb *pcb;
    char hdr[1024];
    int hlen;
    // request
    bool put_patch;
    uint32_t content_len, received, crc;
    uint8_t tail[4];
    FsFile file;
    // GET /r360/read streaming
    uint32_t next_sector, remaining;
} c;

static void conn_reset()
{
    if (c.file.isOpen()) c.file.close();
    if (c.st == C_BODY) SD.remove(R360_PATCH_TMP);
    c.st = C_FREE; c.pcb = NULL; c.hlen = 0; c.put_patch = false;
    c.content_len = c.received = c.crc = 0; c.remaining = 0;
}

static void conn_close()
{
    struct tcp_pcb *pcb = c.pcb;
    conn_reset();
    if (!pcb) return;
    tcp_arg(pcb, NULL); tcp_recv(pcb, NULL); tcp_sent(pcb, NULL); tcp_err(pcb, NULL); tcp_poll(pcb, NULL, 0);
    if (tcp_close(pcb) != ERR_OK) tcp_abort(pcb);
}

static void send_text(int code, const char *ctype, const char *body)
{
    char head[192];
    const char *reason = code == 200 ? "OK" : code == 400 ? "Bad Request" : code == 401 ? "Unauthorized"
                       : code == 404 ? "Not Found" : code == 409 ? "Conflict" : "Error";
    int bl = (int)strlen(body);
    int hl = snprintf(head, sizeof(head), "HTTP/1.0 %d %s\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
                      "Connection: close\r\nCache-Control: no-store\r\n\r\n", code, reason, ctype, bl);
    tcp_write(c.pcb, head, hl, TCP_WRITE_FLAG_COPY | TCP_WRITE_FLAG_MORE);
    tcp_write(c.pcb, body, bl, TCP_WRITE_FLAG_COPY);
    tcp_output(c.pcb);
    c.st = C_CLOSING;
}

static void send_json_status(int code, const char *status, const char *detail)
{
    char body[256];
    snprintf(body, sizeof(body), "{\"status\":\"%s\",\"detail\":\"%s\"}", status, detail ? detail : "");
    send_text(code, "application/json", body);
}

static void json_escape(char *dst, size_t n, const char *src)
{
    size_t o = 0;
    for (; *src && o + 2 < n; src++)
    {
        char ch = *src;
        if (ch == '\r' || ch == '\n') continue;
        if (ch == '"' || ch == '\\') dst[o++] = '\\';
        dst[o++] = (ch >= 32 && ch < 127) ? ch : '?';
    }
    dst[o] = 0;
}

static void handle_info()
{
    char result[160] = "", esc[200], body[480];
    FsFile f = SD.open(R360_RESULT, O_RDONLY);
    if (f.isOpen()) { int n = f.read(result, sizeof(result) - 1); result[n > 0 ? n : 0] = 0; f.close(); }
    json_escape(esc, sizeof(esc), result);
    uint64_t size = 0;
    FsFile img = SD.open(g_image, O_RDONLY);
    if (img.isOpen()) { size = img.size(); img.close(); }
    snprintf(body, sizeof(body),
             "{\"app\":\"ZuluSCSI Replay360\",\"firmware\":\"%s\",\"image\":\"%s\",\"size\":%llu,"
             "\"pending\":%s,\"last_result\":\"%s\",\"max_read\":%d}",
             g_log_short_firmwareversion, g_image + 1, (unsigned long long)size,
             SD.exists(R360_PATCH) ? "true" : "false", esc, R360_MAX_READ);
    send_text(200, "application/json", body);
}

static void pump_read()
{
    if (c.st != C_SEND || !c.pcb) return;
    while (c.remaining && bus_idle())
    {
        uint32_t room = tcp_sndbuf(c.pcb) / 512;
        if (room == 0 || tcp_sndqueuelen(c.pcb) >= TCP_SND_QUEUELEN - 2) break;
        uint32_t n = c.remaining;
        if (n > room) n = room;
        if (n > sizeof(g_buf) / 512) n = sizeof(g_buf) / 512;
        if (!c.file.seekSet((uint64_t)c.next_sector * 512) || c.file.read(g_buf, n * 512) != (int)(n * 512))
        {
            conn_close(); return;              // can't send an error once the 200 header is out
        }
        if (tcp_write(c.pcb, g_buf, (u16_t)(n * 512), TCP_WRITE_FLAG_COPY) != ERR_OK) break;
        c.next_sector += n; c.remaining -= n;
    }
    tcp_output(c.pcb);
    if (!c.remaining) { c.file.close(); c.st = C_CLOSING; }
}

static bool query_u32(const char *q, const char *key, uint32_t *out)
{
    size_t kl = strlen(key);
    for (const char *p = q; p && *p; p = strchr(p, '&'))
    {
        if (*p == '&') p++;
        if (strncmp(p, key, kl) == 0 && p[kl] == '=') { *out = strtoul(p + kl + 1, NULL, 0); return true; }
    }
    return false;
}

static void handle_read(const char *query)
{
    uint32_t s = 0, n = 0;
    if (!query_u32(query, "s", &s) || !query_u32(query, "n", &n) || n == 0 || n > R360_MAX_READ)
    { send_json_status(400, "error", "need s=<sector>&n=<1..128>"); return; }
    c.file = SD.open(g_image, O_RDONLY);
    if (!c.file.isOpen()) { send_json_status(404, "error", "image not found"); return; }
    if ((uint64_t)(s + n) * 512 > c.file.size()) { c.file.close(); send_json_status(400, "error", "beyond end of image"); return; }
    char head[160];
    int hl = snprintf(head, sizeof(head), "HTTP/1.0 200 OK\r\nContent-Type: application/octet-stream\r\n"
                      "Content-Length: %lu\r\nConnection: close\r\n\r\n", (unsigned long)n * 512);
    tcp_write(c.pcb, head, hl, TCP_WRITE_FLAG_COPY);
    c.next_sector = s; c.remaining = n; c.st = C_SEND;
    pump_read();
}

static void body_bytes(const uint8_t *p, uint32_t n)
{
    // all bytes go to the file; all but the last 4 go into the CRC; the last 4 are the stored CRC
    if (c.file.write(p, n) != n) { c.file.close(); SD.remove(R360_PATCH_TMP); send_json_status(500, "error", "SD write failed"); return; }
    uint32_t crc_end = c.content_len - 4;                       // bytes [0, crc_end) are checksummed
    uint32_t in_crc = c.received < crc_end ? crc_end - c.received : 0;
    if (in_crc > n) in_crc = n;
    c.crc = crc32_update(c.crc, p, in_crc);
    for (uint32_t i = in_crc; i < n; i++) c.tail[c.received + i - crc_end] = p[i];
    c.received += n;
    if (c.received < c.content_len) return;
    c.file.close();
    if (be32(c.tail) != c.crc)
    {
        SD.remove(R360_PATCH_TMP);
        c.st = C_HDR;    // not in BODY any more (conn_reset would delete again)
        send_json_status(400, "error", "checksum mismatch, upload again");
        return;
    }
    SD.remove(R360_PATCH);
    SD.rename(R360_PATCH_TMP, R360_PATCH);
    SD.remove(R360_RESULT);
    c.st = C_HDR;
    logmsg("Replay360: patch received over Wi-Fi (", (int)c.content_len, " bytes), it will be applied at next power-on");
    send_json_status(200, "pending", "power-cycle the 360 to apply");
}

static bool header_value(const char *hdr, const char *name, char *out, size_t n)
{
    size_t nl = strlen(name);
    for (const char *p = strstr(hdr, "\r\n"); p; p = strstr(p + 2, "\r\n"))
    {
        if (strncasecmp(p + 2, name, nl) == 0 && p[2 + nl] == ':')
        {
            const char *v = p + 3 + nl;
            while (*v == ' ') v++;
            size_t i = 0;
            while (v[i] && v[i] != '\r' && i + 1 < n) { out[i] = v[i]; i++; }
            out[i] = 0;
            return true;
        }
    }
    return false;
}

// parse a complete header; returns false if the connection was answered/closed
static bool handle_request()
{
    char method[8] = "", target[160] = "";
    sscanf(c.hdr, "%7s %159s", method, target);
    if (g_key[0])
    {
        char key[70] = "";
        header_value(c.hdr, "X-R360-Key", key, sizeof(key));
        if (strcmp(key, g_key) != 0) { send_json_status(401, "error", "wrong or missing X-R360-Key"); return false; }
    }
    char *query = strchr(target, '?');
    if (query) *query++ = 0;

    if (!strcmp(method, "GET") && !strcmp(target, "/r360/info")) { handle_info(); return false; }
    if (!strcmp(method, "GET") && !strcmp(target, "/r360/read")) { handle_read(query); return false; }
    if (!strcmp(method, "DELETE") && !strcmp(target, "/r360/patch"))
    {
        bool had = SD.exists(R360_PATCH);
        SD.remove(R360_PATCH);
        send_json_status(200, had ? "cancelled" : "none", "");
        return false;
    }
    if (!strcmp(method, "PUT") && !strcmp(target, "/r360/patch"))
    {
        char cl[16] = "";
        if (!header_value(c.hdr, "Content-Length", cl, sizeof(cl)) || atol(cl) < R360_HDR_SIZE + 4)
        { send_json_status(400, "error", "Content-Length required"); return false; }
        c.content_len = (uint32_t)atol(cl);
        c.file = SD.open(R360_PATCH_TMP, O_WRONLY | O_CREAT | O_TRUNC);
        if (!c.file.isOpen()) { send_json_status(500, "error", "cannot create file on SD card"); return false; }
        c.received = 0; c.crc = 0;
        c.st = C_BODY;
        return true;
    }
    send_json_status(404, "error", "unknown request");
    return false;
}

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t len)
{
    (void)arg; (void)len; (void)pcb;
    if (c.st == C_SEND) pump_read();
    if (c.st == C_CLOSING && c.pcb && tcp_sndqueuelen(c.pcb) == 0) conn_close();
    return ERR_OK;
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    (void)arg; (void)err;
    if (!p) { conn_close(); return ERR_OK; }              // client closed
    if (!bus_idle()) return ERR_MEM;                     // SCSI busy: lwIP redelivers later
    if (c.st == C_CLOSING || c.st == C_SEND) { tcp_recved(pcb, p->tot_len); pbuf_free(p); return ERR_OK; }

    for (struct pbuf *q = p; q; q = q->next)
    {
        const uint8_t *d = (const uint8_t *)q->payload;
        uint32_t n = q->len;
        if (c.st == C_HDR)
        {
            uint32_t take = 0;
            while (take < n && c.st == C_HDR)
            {
                if (c.hlen >= (int)sizeof(c.hdr) - 1) { send_json_status(400, "error", "header too long"); break; }
                c.hdr[c.hlen++] = (char)d[take++];
                c.hdr[c.hlen] = 0;
                if (c.hlen >= 4 && !memcmp(c.hdr + c.hlen - 4, "\r\n\r\n", 4))
                {
                    if (!handle_request()) break;
                }
            }
            d += take; n -= take;
        }
        if (c.st == C_BODY && n)
        {
            uint32_t want = c.content_len - c.received;
            body_bytes(d, n < want ? n : want);
        }
    }
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    if (c.st == C_CLOSING && c.pcb && tcp_sndqueuelen(c.pcb) == 0) conn_close();
    return ERR_OK;
}

static void on_err(void *arg, err_t err)
{
    (void)arg; (void)err;
    c.pcb = NULL;           // already freed by lwIP
    conn_reset();
}

static err_t on_poll(void *arg, struct tcp_pcb *pcb)
{
    (void)arg; (void)pcb;
    if (c.st == C_SEND) pump_read();
    return ERR_OK;
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err)
{
    (void)arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    if (c.st != C_FREE) { tcp_abort(pcb); return ERR_ABRT; }   // one transfer at a time
    conn_reset();
    c.st = C_HDR; c.pcb = pcb;
    tcp_arg(pcb, NULL);
    tcp_recv(pcb, on_recv);
    tcp_sent(pcb, on_sent);
    tcp_err(pcb, on_err);
    tcp_poll(pcb, on_poll, 1);
    return ERR_OK;
}

extern "C" void r360_wifi_start()
{
    if (g_started) return;
    crc_init();
    load_image_name();
    ini_gets(R360_SECTION, "Hostname", "replay360", g_hostname, sizeof(g_hostname), CONFIGFILE);
    ini_gets(R360_SECTION, "TransferKey", "", g_key, sizeof(g_key), CONFIGFILE);

    lwip_init();
    char ip[20] = "", mask[20] = "", gw[20] = "";
    ini_gets(R360_SECTION, "StaticIP", "", ip, sizeof(ip), CONFIGFILE);
    ini_gets(R360_SECTION, "Netmask", "255.255.255.0", mask, sizeof(mask), CONFIGFILE);
    ini_gets(R360_SECTION, "Gateway", "", gw, sizeof(gw), CONFIGFILE);
    ip4_addr_t a, m, g;
    ip4_addr_set_zero(&a); ip4_addr_set_zero(&m); ip4_addr_set_zero(&g);
    bool is_static = ip[0] && ip4addr_aton(ip, &a);
    if (is_static) { ip4addr_aton(mask, &m); if (gw[0]) ip4addr_aton(gw, &g); }

    netif_add(&g_netif, &a, &m, &g, NULL, r360_netif_init, ethernet_input);
    netif_set_status_callback(&g_netif, r360_status_cb);
    netif_set_default(&g_netif);
    netif_set_up(&g_netif);
    if (cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_UP) netif_set_link_up(&g_netif);
    if (!is_static) dhcp_start(&g_netif);
    else r360_status_cb(&g_netif);

#if LWIP_MDNS_RESPONDER
    uint8_t mdns_mac[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb };
    platform_network_add_multicast_address(mdns_mac);
    mdns_resp_init();
    mdns_resp_add_netif(&g_netif, g_hostname);
    mdns_resp_add_service(&g_netif, "Replay360", "_http", DNSSD_PROTO_TCP, R360_HTTP_PORT, mdns_txt, NULL);
#endif

    struct tcp_pcb *l = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (!l || tcp_bind(l, IP4_ADDR_ANY, R360_HTTP_PORT) != ERR_OK)
    {
        logmsg("Replay360: cannot open port ", (int)R360_HTTP_PORT);
        return;
    }
    l = tcp_listen_with_backlog(l, 1);
    tcp_accept(l, on_accept);
    g_started = true;
    logmsg("Replay360: Wi-Fi transfer server started for image ", g_image + 1,
           g_key[0] ? " (TransferKey required)" : " (no TransferKey set - anyone on this network can send patches)");
}

extern "C" void r360_poll()
{
    if (!g_started) return;
    sys_check_timeouts();
    if (c.st == C_SEND) pump_read();
}

#endif // ZULUSCSI_R360_WIFI
