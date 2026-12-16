// SPDX-License-Identifier: GPL-2.0+
/*
 * httpd - minimal lwIP HTTP server for board web updates
 *
 * Serves a built-in web UI (GET /) plus a few endpoints for MTD
 * partition upload and ethaddr management:
 *
 *   GET  /               the web UI (cmd/lwip/httpd_ui.h)
 *   GET  /api/state      JSON: ethaddr, ipaddr, MTD partition list
 *   POST /upload/<name>  raw body, streamed into partition <name>;
 *                   ?erase=full|part (default full): full erases the
 *                   WHOLE partition -- the blocks past the uploaded
 *                   file too -- which a re-flashed UBI partition
 *                   requires (leftover old PEBs break the new image's
 *                   attach); part erases only the blocks the file
 *                   covers and leaves the partition tail untouched
 *   POST /api/apply      raw body (new MAC): env_set + saveenv + reboot
 *
 * Uploads stream: the erase-block staging buffer is erased+written to
 * the flash as the file arrives, so the browser's upload progress is
 * also the flash progress and the server needs no big RAM window (the
 * malloc pool cannot stage a 32 MiB kernel anyway).  In full-erase
 * mode the blocks past the file's end are erased right after the
 * body lands, so the whole partition is erased exactly once either
 * way (covered blocks erase+write, tail blocks erase).
 *
 * The server runs inside the U-Boot command loop and pumps lwIP with
 * net_lwip_rx() like the other lwIP commands (tftpboot etc.).  It
 * handles one real connection at a time (the UI serialises its
 * requests); a second connection while an upload runs is served as a
 * read-only /api/state probe (live upload progress) and closed right
 * away, anything else is refused with a RST.
 *
 * Limitations (by design):
 *   - bad blocks abort the upload with an error (no remapping); the
 *     full-erase tail skips them with a warning (they hold no data
 *     and UBI tolerates them natively);
 *   - uploading to "whole"/"boot" overwrites the bootloader region
 *     (bricking risk) - the UI badges those partitions DANGER;
 *   - no auth, no TLS: this is a recovery/update tool for a wired LAN.
 */

#include <command.h>
#include <console.h>
#include <cpu_func.h>
#include <dm/device.h>
#include <dm/uclass.h>
#include <env.h>
#include <linux/ctype.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <malloc.h>
#include <mtd.h>
#include <linux/mtd/mtd.h>
#include <net.h>
#include <time.h>

#include <lwip/err.h>
#include <lwip/netif.h>
#include <lwip/pbuf.h>
#include <lwip/tcp.h>

#include "httpd_ui.h"

#define HTTPD_PORT		80
#define HTTPD_HDR_MAX		2048	/* request-header block cap */
#define HTTPD_URI_MAX		96
#define HTTPD_NAME_MAX		32	/* partition-name cap */
#define HTTPD_IDLE_MS		120000	/* drop a connection with no traffic */
#define HTTPD_REBOOT_DELAY_MS	1500	/* let the browser finish before reset */
#define HTTPD_SEND_TIMEOUT_MS	10000	/* give up on a stuck TCP send */
#define HTTPD_PROGRESS_STEP	(8 << 20)	/* serial progress line granularity */

enum httpd_stage {
	HTTPD_ST_IDLE,		/* nothing (accepted pcb not yet bound) */
	HTTPD_ST_HEADERS,	/* accumulating the request header block */
	HTTPD_ST_BODY,		/* body: upload staging or apply MAC */
	HTTPD_ST_DRAIN,		/* reply decided, body still incoming */
	HTTPD_ST_DONE,		/* body complete, waiting for the main loop */
};

enum httpd_action {
	HTTPD_ACT_NONE,
	HTTPD_ACT_UPLOAD,
	HTTPD_ACT_APPLY,
};

/* per-connection state; one connection at a time */
struct httpd_conn {
	struct tcp_pcb *pcb;
	enum httpd_stage stage;
	enum httpd_action action;
	bool dead;		/* err callback fired: the pcb is gone */

	char hdrbuf[HTTPD_HDR_MAX];
	int hdrlen;
	char method[8];
	char uri[HTTPD_URI_MAX];	/* request path (query stripped) */
	char query[192];		/* query string (path stripped) */
	u64 clen;		/* Content-Length */
	u64 received;		/* body bytes consumed so far */

	/* upload (HTTPD_ACT_UPLOAD) */
	struct mtd_info *mtd;
	u64 part_off;		/* next write offset, partition-relative */
	u64 flashed;		/* bytes erased+written so far */
	char *buf;		/* erase-block staging buffer */
	u32 buflen;		/* bytes currently staged */
	bool do_reboot;		/* ?reboot=1: reset once the upload is done */
	bool full_erase;	/* ?erase= (default): erase the WHOLE partition,
				 * not just the blocks the file covers */
	char new_mac[24];	/* ?ethaddr=: apply+save before rebooting */

	/* apply (HTTPD_ACT_APPLY): the new MAC text */
	char macbuf[24];
	u32 maclen;

	ulong last_rx;		/* get_timer() timestamp, idle timeout */
};

/* the reply to send; survives the pcb (a peer RST must not lose it) */
struct httpd_resp {
	bool set;		/* a reply has been decided */
	bool ready;		/* safe to send (body drained if one was pending) */
	bool sent;		/* handed to the TCP stack */
	bool reboot_after;	/* reset once the reply is out */
	int code;
	const char *ctype;
	const char *body;
	u32 bodylen;
};

struct httpd_srv {
	struct udevice *udev;
	struct netif *netif;
	struct tcp_pcb *listen_pcb;
	bool quit;
	ulong start;
	ulong timeout_s;
};

static struct httpd_srv srv;
static struct httpd_conn conn;
static struct httpd_resp resp;

/*
 * JSON scratch for the API replies (small, fixed shapes).  The main
 * connection uses this for its upload / apply / state / error replies.
 * A progress probe runs on its own connection and is served from
 * net_lwip_rx at any time - including in the window between an upload
 * reply being staged into httpd_json and httpd_finish_response()
 * sending it.  If the probe built its state into the same buffer it
 * would clobber the staged reply: the browser would then get the
 * upload's Content-Length paired with a truncated state JSON,
 * JSON.parse() would fail, and a successful flash + reboot would show
 * up as "failed (HTTP 200)".  The probe therefore gets its own scratch.
 */
static char httpd_json[768];
static char httpd_probe_json[768];

static const char *httpd_status_text(int code)
{
	switch (code) {
	case 200: return "OK";
	case 400: return "Bad Request";
	case 404: return "Not Found";
	case 405: return "Method Not Allowed";
	case 413: return "Payload Too Large";
	default:  return "Internal Server Error";
	}
}

static void httpd_reset_resp(void)
{
	memset(&resp, 0, sizeof(resp));
}

static void httpd_cleanup_conn(void)
{
	if (conn.buf) {
		free(conn.buf);
		conn.buf = NULL;
	}
	if (conn.mtd) {
		put_mtd_device(conn.mtd);
		conn.mtd = NULL;
	}
	conn.pcb = NULL;
	conn.dead = false;
	conn.stage = HTTPD_ST_IDLE;
	conn.action = HTTPD_ACT_NONE;
	conn.hdrlen = 0;
	conn.method[0] = '\0';
	conn.uri[0] = '\0';
	conn.query[0] = '\0';
	conn.clen = 0;
	conn.received = 0;
	conn.part_off = 0;
	conn.flashed = 0;
	conn.buflen = 0;
	conn.do_reboot = false;
	conn.full_erase = true;
	conn.new_mac[0] = '\0';
	conn.maclen = 0;
}

/*
 * Decide the reply for the current request.  When the request still
 * has body bytes coming in (a rejected upload, say), the reply is
 * held back until they are drained (stage DRAIN), so the peer gets a
 * clean response instead of a RST.
 */
static void httpd_set_resp(int code, const char *ctype, const char *body,
			   u32 bodylen)
{
	resp.code = code;
	resp.ctype = ctype;
	resp.body = body;
	resp.bodylen = bodylen;
	resp.set = true;
	resp.ready = (conn.received >= conn.clen);
	if (!resp.ready)
		conn.stage = HTTPD_ST_DRAIN;
}

static void httpd_json_error(int code, const char *msg)
{
	snprintf(httpd_json, sizeof(httpd_json),
		 "{\"ok\":false,\"error\":\"%s\"}", msg);
	httpd_set_resp(code, "application/json", httpd_json,
		       strlen(httpd_json));
}

/* ------------------------------------------------------------------ */
/* TCP send helper                                                     */

/*
 * Send a buffer through the pcb, pumping the stack while the send
 * buffer is full.  Never re-enters the receive path in a way that can
 * recurse into a send (recv_cb never sends; replies are deferred to
 * the main loop).
 */
static int httpd_send(struct tcp_pcb *pcb, const char *data, u32 len)
{
	u32 sent = 0;

	while (sent < len) {
		u32 chunk = len - sent;
		ulong t0;

		if (chunk > TCP_SND_BUF)
			chunk = TCP_SND_BUF;

		t0 = get_timer(0);
		for (;;) {
			err_t err;

			/*
			 * The pump at the bottom of this loop can process
			 * a peer RST; the err callback then frees the pcb,
			 * so never call into it again once that happened.
			 */
			if (conn.dead)
				return -1;

			err = tcp_write(pcb, data + sent, chunk,
					TCP_WRITE_FLAG_COPY);

			if (err == ERR_OK)
				break;
			if (err != ERR_MEM || conn.dead || ctrlc() ||
			    get_timer(t0) > HTTPD_SEND_TIMEOUT_MS) {
				if (ctrlc())
					srv.quit = true;
				return -1;
			}
			tcp_output(pcb);
			net_lwip_rx(srv.udev, srv.netif);
		}

		sent += chunk;
		tcp_output(pcb);
	}

	return 0;
}

/* ------------------------------------------------------------------ */
/* MTD helpers                                                         */

/* Erase+write the staged block.  Offsets are partition-relative. */
static int httpd_flush_block(void)
{
	struct erase_info ei = {
		.mtd = conn.mtd,
		.addr = conn.part_off,
		.len = conn.mtd->erasesize,
	};
	size_t wlen;
	u64 before;
	int ret;

	if (!conn.buflen)
		return 0;

	before = conn.flashed;

	if (mtd_block_isbad(conn.mtd, conn.part_off))
		return -EIO;		/* no remapping by design */

	ret = mtd_erase(conn.mtd, &ei);
	if (ret)
		return ret;

	ret = mtd_write(conn.mtd, conn.part_off, conn.buflen, &wlen,
			(const u_char *)conn.buf);
	if (ret)
		return ret;
	if (wlen != conn.buflen)
		return -EIO;

	conn.flashed += conn.buflen;
	conn.part_off += conn.buflen;
	conn.buflen = 0;

	if ((before & ~(u64)(HTTPD_PROGRESS_STEP - 1)) !=
	    (conn.flashed & ~(u64)(HTTPD_PROGRESS_STEP - 1)))
		printf("httpd: '%s' %llu MiB flashed\n", conn.uri + 8,
		       conn.flashed >> 20);

	return 0;
}

static bool httpd_name_valid(const char *name)
{
	size_t len = strlen(name);
	size_t i;

	if (!len || len > HTTPD_NAME_MAX - 1)
		return false;
	for (i = 0; i < len; i++) {
		if (!isalnum(name[i]) && name[i] != '_' && name[i] != '-' &&
		    name[i] != '.')
			return false;
	}

	return true;
}

/*
 * Erase the blocks of the partition the uploaded file does NOT cover
 * (?erase=full mode): the staged flush above already erased+written
 * every block the file's bytes touch, so erasing from the first block
 * boundary past the file's end to the partition end leaves the whole
 * partition erased exactly once.  A re-flashed UBI partition requires
 * this - leftover old PEBs (with their image_seq counters) break the
 * attach of the newly flashed image.
 *
 * Bad blocks in the tail are skipped with a warning: they hold no
 * data (the file's blocks are what matter) and UBI tolerates them
 * natively, so they must not fail an upload whose file already landed.
 */
static int httpd_erase_remainder(void)
{
	struct erase_info ei = {
		.mtd = conn.mtd,
		.len = conn.mtd->erasesize,
	};
	u64 es = conn.mtd->erasesize;
	u64 off = (conn.part_off + es - 1) & ~(es - 1);	/* align up */
	u64 milestone = HTTPD_PROGRESS_STEP;

	for (; off < conn.mtd->size; off += es) {
		if (mtd_block_isbad(conn.mtd, off)) {
			printf("httpd: '%s': bad block at 0x%llx, skipped\n",
			       conn.uri + 8, off);
			continue;
		}

		ei.addr = off;
		if (mtd_erase(conn.mtd, &ei))
			return -EIO;

		if (off >= milestone) {
			printf("httpd: '%s' %llu MiB erased (full erase)\n",
			       conn.uri + 8, off >> 20);
			milestone += HTTPD_PROGRESS_STEP;
		}
	}

	return 0;
}

/* strict "xx:xx:xx:xx:xx:xx" form check */
static bool httpd_mac_valid(const char *s)
{
	int i;

	if (strlen(s) != 17)
		return false;
	for (i = 0; i < 17; i++) {
		if (i % 3 == 2) {
			if (s[i] != ':')
				return false;
			continue;
		}
		if (!isxdigit(s[i]))
			return false;
	}

	return true;
}

/* Fetch one key from a query string into out (percent-decoded).
 * Returns true when the key was present. */
static int httpd_hex_nibble(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;

	return -1;
}

static bool httpd_query_get(const char *query, const char *key,
			    char *out, size_t outlen)
{
	size_t klen = strlen(key);
	const char *p = query;

	while (p && *p) {
		const char *amp = strchr(p, '&');
		size_t seglen = amp ? (size_t)(amp - p) : strlen(p);
		size_t oi = 0;

		if (seglen > klen && !strncmp(p, key, klen) && p[klen] == '=') {
			const char *val = p + klen + 1;
			size_t vlen = seglen - klen - 1;

			for (size_t vi = 0; vi < vlen && oi + 1 < outlen; vi++) {
				if (val[vi] == '%' && vi + 2 < vlen) {
					int hi = httpd_hex_nibble(val[vi + 1]);
					int lo = httpd_hex_nibble(val[vi + 2]);

					if (hi >= 0 && lo >= 0) {
						out[oi++] = (hi << 4) | lo;
						vi += 2;
						continue;
					}
				}
				out[oi++] = (val[vi] == '+') ? ' ' : val[vi];
			}
			out[oi] = '\0';

			return true;
		}
		p = amp ? amp + 1 : NULL;
	}

	return false;
}

/* Apply a new ethaddr: setenv -f (ethaddr is write-protected against plain
 * overwrites, the CLI force path is the sanctioned bypass) + saveenv.
 * Returns 0 on success. */
static int httpd_apply_ethaddr(const char *mac)
{
	char cmd[80];

	if (!httpd_mac_valid(mac))
		return -EINVAL;

	printf("httpd: ethaddr %s -> %s\n", env_get("ethaddr") ?: "(unset)", mac);
	snprintf(cmd, sizeof(cmd), "setenv -f ethaddr %s", mac);
	if (run_command(cmd, 0))
		return -EIO;
	if (run_command("saveenv", 0))
		return -EIO;

	return 0;
}

/* POST /upload/<name>: validate the target, open the staging buffer */
static void httpd_upload_start(const char *name)
{
	struct mtd_info *mtd;

	if (!httpd_name_valid(name)) {
		httpd_json_error(400, "invalid partition name");
		return;
	}
	if (!conn.clen) {
		httpd_json_error(400, "empty upload");
		return;
	}

	mtd = get_mtd_device_nm(name);
	if (IS_ERR_OR_NULL(mtd) || !mtd_is_partition(mtd)) {
		httpd_json_error(404, "no such partition");
		return;
	}
	if (conn.clen > mtd->size) {
		put_mtd_device(mtd);
		httpd_json_error(413, "file larger than partition");
		return;
	}
	if (!(mtd->flags & MTD_WRITEABLE)) {
		put_mtd_device(mtd);
		httpd_json_error(500, "partition not writable");
		return;
	}

	/* the UI's single "Upload & Reboot": ?reboot=1 resets once the
	 * file is written, ?ethaddr= applies a new MAC first.  A malformed
	 * MAC is rejected here, before the buffer is allocated and before
	 * any byte is written, so a bad MAC can never cost a partition
	 * overwrite (the reply path used to validate only after the whole
	 * file had been flashed).
	 *
	 * ?erase=full|part picks the erase scope; full (also the default
	 * when the parameter is absent, and what the UI checks) erases
	 * the whole partition -- the blocks past the file too -- which a
	 * re-flashed UBI partition requires.  An unknown value is
	 * rejected here, before any byte is written. */
	{
		char val[8];

		if (httpd_query_get(conn.query, "reboot", val, sizeof(val)) &&
		    val[0] == '1')
			conn.do_reboot = true;
		conn.full_erase = true;
		if (httpd_query_get(conn.query, "erase", val, sizeof(val))) {
			if (!strcmp(val, "full")) {
				conn.full_erase = true;
			} else if (!strcmp(val, "part")) {
				conn.full_erase = false;
			} else {
				put_mtd_device(mtd);
				httpd_json_error(400, "invalid erase mode");
				return;
			}
		}
		httpd_query_get(conn.query, "ethaddr", conn.new_mac,
				sizeof(conn.new_mac));
		if (conn.new_mac[0] && !httpd_mac_valid(conn.new_mac)) {
			put_mtd_device(mtd);
			httpd_json_error(400, "invalid MAC address");
			return;
		}
	}

	conn.mtd = mtd;
	conn.action = HTTPD_ACT_UPLOAD;
	conn.part_off = 0;
	conn.flashed = 0;
	conn.buflen = 0;
	conn.buf = malloc(conn.mtd->erasesize);
	if (!conn.buf) {
		put_mtd_device(mtd);
		conn.mtd = NULL;
		httpd_json_error(500, "out of memory");
		return;
	}

	printf("httpd: uploading '%s' (%llu bytes) to partition '%s' (%s erase)\n",
	       conn.uri + 8, conn.clen, name,
	       conn.full_erase ? "full" : "partial");
	conn.stage = HTTPD_ST_BODY;
}

/* POST /api/apply body complete: set the MAC, save, schedule a reboot */
static void httpd_apply_finish(void)
{
	char *mac = conn.macbuf;
	int ret;

	mac[conn.maclen] = '\0';

	ret = httpd_apply_ethaddr(mac);
	if (ret == -EINVAL) {
		httpd_json_error(400, "invalid MAC address");
		return;
	}
	if (ret) {
		httpd_json_error(500, "failed to apply ethaddr");
		return;
	}

	httpd_set_resp(200, "application/json",
		       "{\"ok\":true,\"reboot\":true}",
		       strlen("{\"ok\":true,\"reboot\":true}"));
	resp.reboot_after = true;
	conn.stage = HTTPD_ST_DONE;
}

/* Build the /api/state JSON: ethaddr + ipaddr + the partition list.
 * While an upload is running the live progress is appended too
 * ({"upload":{"name":..,"flashed":..,"total":..}}), so the UI can poll
 * it from a probe connection to show board-side progress. */
static u32 httpd_state_build(char *buf, u32 size)
{
	static const char open[] =
		"{\"ethaddr\":\"%s\",\"ipaddr\":\"%s\",\"partitions\":[";
	struct mtd_info *mtd;
	char *p = buf;
	char *end = buf + size;
	bool first = true;
	int n;

	n = snprintf(p, end - p, open, env_get("ethaddr") ?: "",
		     env_get("ipaddr") ?: "");
	if (n < 0 || (u32)n >= end - p)
		return 0;
	p += n;

	mtd_for_each_device(mtd) {
		if (!mtd_is_partition(mtd))
			continue;
		n = snprintf(p, end - p,
			     "%s{\"name\":\"%s\",\"size\":%llu,\"offset\":%llu,\"erasesize\":%llu}",
			     first ? "" : ",", mtd->name, mtd->size,
			     mtd->offset, (u64)mtd->erasesize);
		if (n < 0 || (u32)n >= end - p)
			break;		/* buffer full: stop listing */
		p += n;
		first = false;
	}

	n = snprintf(p, end - p, "]");
	if (n > 0 && (u32)n < end - p)
		p += n;

	/* the upload progress is a top-level field, AFTER the array */
	if (conn.action == HTTPD_ACT_UPLOAD &&
	    (conn.stage == HTTPD_ST_BODY || conn.stage == HTTPD_ST_DRAIN)) {
		n = snprintf(p, end - p,
			     ",\"upload\":{\"name\":\"%s\",\"flashed\":%llu,\"total\":%llu}",
			     conn.uri + 8, conn.flashed, (u64)conn.clen);
		if (n > 0 && (u32)n < end - p)
			p += n;
	}

	n = snprintf(p, end - p, "}");
	if (n < 0 || (u32)n >= end - p)
		return 0;

	return p + n - buf;
}

/* GET /api/state: ethaddr + ipaddr + the partition list */
static void httpd_state_json(void)
{
	u32 len = httpd_state_build(httpd_json, sizeof(httpd_json));

	httpd_set_resp(200, "application/json", httpd_json, len);
}

/* ------------------------------------------------------------------ */
/* HTTP request handling                                               */

static bool httpd_case_prefix(const char *str, const char *prefix)
{
	while (*prefix) {
		if (tolower(*str) != tolower(*prefix))
			return false;
		str++;
		prefix++;
	}

	return true;
}

static void httpd_parse_request(void)
{
	char *line = conn.hdrbuf;
	char *nl;
	char *q;
	u64 clen = 0;

	/* request line: METHOD URI HTTP/x.y */
	if (sscanf(line, "%7s %95s", conn.method, conn.uri) != 2) {
		httpd_json_error(400, "malformed request line");
		return;
	}

	/* split the target into path (kept in conn.uri) + query string */
	q = strchr(conn.uri, '?');
	if (q) {
		*q = '\0';
		snprintf(conn.query, sizeof(conn.query), "%s", q + 1);
	}

	/* header lines: find Content-Length */
	nl = strchr(line, '\n');
	if (nl) {
		nl++;
		while (*nl && nl < conn.hdrbuf + conn.hdrlen) {
			if (httpd_case_prefix(nl, "content-length:")) {
				const char *p = nl + 15;

				/* simple_strtoull does not skip leading
				 * whitespace (unlike libc strtoull) - the
				 * header value always starts with a space.
				 */
				while (*p == ' ' || *p == '\t')
					p++;
				clen = simple_strtoull(p, NULL, 10);
				break;
			}
			nl = strchr(nl, '\n');
			if (!nl)
				break;
			nl++;
		}
	}
	conn.clen = clen;

	if (!strcmp(conn.method, "GET") && !strcmp(conn.uri, "/")) {
		httpd_set_resp(200, "text/html; charset=utf-8",
			       httpd_ui_html, sizeof(httpd_ui_html) - 1);
	} else if (!strcmp(conn.method, "GET") && !strcmp(conn.uri, "/api/state")) {
		httpd_state_json();
	} else if (!strcmp(conn.method, "POST") &&
		   !strncmp(conn.uri, "/upload/", 8)) {
		httpd_upload_start(conn.uri + 8);
	} else if (!strcmp(conn.method, "POST") && !strcmp(conn.uri, "/api/apply")) {
		if (!clen || clen >= sizeof(conn.macbuf)) {
			httpd_json_error(400, "invalid apply request");
			return;
		}
		conn.action = HTTPD_ACT_APPLY;
		conn.stage = HTTPD_ST_BODY;
	} else {
		httpd_json_error(404, "unknown endpoint");
	}

	/* a reply decided with no body pending: the main loop sends it */
	if (resp.set && resp.ready)
		conn.stage = HTTPD_ST_DONE;
}

/*
 * Feed received header bytes; parse + route once the block is complete.
 * Bytes after the "\r\n\r\n" terminator in the same chunk belong to the
 * body and are fed on immediately (a small POST, e.g. /api/apply,
 * commonly arrives as one segment holding header and body together).
 */
static void httpd_body_feed(const char *src, u32 len);

static void httpd_hdr_feed(const char *src, u32 len)
{
	u32 base = conn.hdrlen;
	u32 space = HTTPD_HDR_MAX - 1 - base;
	u32 take = min(len, space);
	u32 hdr_total;
	char *end;

	memcpy(conn.hdrbuf + base, src, take);
	conn.hdrlen = base + take;
	conn.hdrbuf[conn.hdrlen] = '\0';

	end = strstr(conn.hdrbuf, "\r\n\r\n");
	if (!end) {
		if (conn.hdrlen >= HTTPD_HDR_MAX - 1)
			httpd_json_error(400, "header block too large");
		return;
	}

	hdr_total = (u32)(end - conn.hdrbuf) + 4;	/* header incl. terminator */
	*end = '\0';
	httpd_parse_request();

	/* hand any trailing bytes of this chunk to the body stage */
	if (take > hdr_total - base &&
	    (conn.stage == HTTPD_ST_BODY || conn.stage == HTTPD_ST_DRAIN)) {
		u32 rest = take - (hdr_total - base);

		if (conn.stage == HTTPD_ST_BODY) {
			httpd_body_feed(src + hdr_total - base, rest);
		} else {
			u32 cap = min(rest, (u32)(conn.clen - conn.received));

			conn.received += cap;
			if (conn.received >= conn.clen)
				resp.ready = true;
		}
	}
}

/*
 * Body bytes for the current action.  Errors route through
 * httpd_json_error(), whose httpd_set_resp() flips the stage to DRAIN
 * when body bytes are still pending.
 */
static void httpd_body_feed(const char *src, u32 len)
{
	u32 remaining = conn.clen - conn.received;

	if (conn.action == HTTPD_ACT_APPLY) {
		u32 take = min(len, remaining);

		if (conn.maclen + take >= sizeof(conn.macbuf)) {
			httpd_json_error(400, "MAC address too long");
			return;
		}
		memcpy(conn.macbuf + conn.maclen, src, take);
		conn.maclen += take;
		conn.received += take;
		if (conn.received == conn.clen)
			httpd_apply_finish();

		return;
	}

	/* upload: stage into the erase-block buffer */
	while (len) {
		u32 space = conn.mtd->erasesize - conn.buflen;
		u32 take = min(min(len, space), remaining);
		int ret;

		memcpy(conn.buf + conn.buflen, src, take);
		conn.buflen += take;
		conn.received += take;
		src += take;
		len -= take;

		if (conn.buflen == conn.mtd->erasesize) {
			ret = httpd_flush_block();
			if (ret) {
				httpd_json_error(500,
						 "flash erase/write failed");
				return;
			}
		}

		if (conn.received == conn.clen) {
			ret = httpd_flush_block();
			if (ret) {
				httpd_json_error(500,
						 "flash erase/write failed");
				return;
			}

			/* full-erase mode: the file has landed; erase the
			 * partition blocks past its end before answering */
			if (conn.full_erase) {
				ret = httpd_erase_remainder();
				if (ret) {
					httpd_json_error(500,
							 "full-erase remainder failed");
					return;
				}
			}

			printf("httpd: '%s' done: %llu bytes written\n",
			       conn.uri + 8, conn.flashed);

			/* the UI's single "Upload & Reboot": apply the new
			 * MAC (if any), then answer + reset */
			if (conn.do_reboot && conn.new_mac[0]) {
				ret = httpd_apply_ethaddr(conn.new_mac);
				if (ret) {
					httpd_json_error(500,
							 "failed to apply ethaddr");
					return;
				}
			}

			if (conn.do_reboot) {
				snprintf(httpd_json, sizeof(httpd_json),
					 "{\"ok\":true,\"partition\":\"%s\","
					 "\"written\":%llu,\"reboot\":true}",
					 conn.uri + 8, conn.flashed);
				resp.reboot_after = true;
			} else {
				snprintf(httpd_json, sizeof(httpd_json),
					 "{\"ok\":true,\"partition\":\"%s\","
					 "\"written\":%llu}",
					 conn.uri + 8, conn.flashed);
			}
			httpd_set_resp(200, "application/json", httpd_json,
				       strlen(httpd_json));
			conn.stage = HTTPD_ST_DONE;
			return;
		}
	}
}

/* ------------------------------------------------------------------ */
/* lwIP callbacks                                                      */

static err_t httpd_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p,
			err_t err)
{
	struct pbuf *q;

	if (err != ERR_OK) {
		conn.dead = true;
		if (p)
			pbuf_free(p);
		return err;
	}

	for (q = p; q; q = q->next) {
		conn.last_rx = get_timer(0);

		if (conn.stage == HTTPD_ST_HEADERS) {
			httpd_hdr_feed(q->payload, q->len);
		} else if (conn.stage == HTTPD_ST_BODY) {
			httpd_body_feed(q->payload, q->len);
		} else if (conn.stage == HTTPD_ST_DRAIN) {
			/* count (capped) so the pending reply can go out */
			u32 cap = min((u32)q->len,
				      (u32)(conn.clen - conn.received));

			conn.received += cap;
			if (conn.received >= conn.clen)
				resp.ready = true;
		}
		/* DONE: consumed and discarded */

		tcp_recved(pcb, q->len);
	}

	if (p)
		pbuf_free(p);

	/* a drain finished with the reply pending: make it sendable */
	if (conn.stage == HTTPD_ST_DRAIN && conn.received >= conn.clen)
		resp.ready = true;

	return ERR_OK;
}

static void httpd_err(void *arg, err_t err)
{
	conn.dead = true;
	conn.pcb = NULL;
	httpd_cleanup_conn();
}

static err_t httpd_poll(void *arg, struct tcp_pcb *pcb)
{
	if (get_timer(conn.last_rx) > HTTPD_IDLE_MS) {
		tcp_abort(pcb);
		return ERR_OK;
	}

	/*
	 * A body that goes silent mid-upload means the peer stalled it
	 * (seen in the field: browser uploads whose body never leaves
	 * the client while their GETs on the same browser flow fine).
	 * Abort after 20 s without a single byte so the UI shows an
	 * error and the user can retry, instead of hanging forever on
	 * a frozen progress bar.  Healthy slow paths still update
	 * last_rx between bursts, so they are unaffected.
	 */
	if ((conn.stage == HTTPD_ST_BODY || conn.stage == HTTPD_ST_DRAIN) &&
	    conn.received < conn.clen &&
	    get_timer(conn.last_rx) > 20000) {
		printf("httpd: upload stalled (no bytes for 20 s), aborting\n");
		tcp_abort(pcb);
		return ERR_OK;
	}

	/*
	 * The raw API does not report a peer FIN to the recv callback;
	 * the pcb simply sits in CLOSE_WAIT.  Detect it here.
	 */
	if (pcb->state == CLOSE_WAIT) {
		if (resp.sent)
			return ERR_OK;	/* peer closing after our reply */
		if (resp.set) {
			resp.ready = true;
			return ERR_OK;
		}
		tcp_abort(pcb);
	}

	return ERR_OK;
}

/*
 * Progress probe.  While an upload runs the main connection is busy and
 * the UI cannot poll it, so the board-side progress would be invisible.
 * A second incoming connection is therefore accepted as a read-only
 * probe instead of being refused: it may only ask for /api/state, which
 * is answered with the live upload progress appended and then the
 * connection is closed.  It has its own tiny state and never touches
 * the main connection.
 */
struct httpd_probe {
	struct tcp_pcb *pcb;
	char hdr[512];
	int hdrlen;
	ulong last_rx;
	bool dead;
};

static struct httpd_probe probe;

static int httpd_probe_send(const char *data, u32 len)
{
	u32 sent = 0;

	while (sent < len && !probe.dead) {
		u32 chunk = min(len - sent, (u32)TCP_SND_BUF);
		ulong t0 = get_timer(0);

		for (;;) {
			err_t err;

			if (probe.dead || ctrlc() ||
			    get_timer(t0) > HTTPD_SEND_TIMEOUT_MS)
				return -1;

			err = tcp_write(probe.pcb, data + sent, chunk,
					TCP_WRITE_FLAG_COPY);
			if (err == ERR_OK)
				break;
			if (err != ERR_MEM)
				return -1;

			tcp_output(probe.pcb);
			net_lwip_rx(srv.udev, srv.netif);
		}

		sent += chunk;
		tcp_output(probe.pcb);
	}

	return probe.dead ? -1 : 0;
}

static void httpd_probe_err(void *arg, err_t err)
{
	probe.dead = true;
	probe.pcb = NULL;
}

static err_t httpd_probe_poll(void *arg, struct tcp_pcb *pcb)
{
	if (!probe.pcb)
		return ERR_OK;

	/*
	 * Browsers preconnect: they open the TCP connection for a fetch
	 * before (or without ever) sending the request.  A probe parked
	 * on such a connection would hold the single probe slot until the
	 * full idle timeout, RST-ing every real poll in between - abort
	 * probes that have not seen a single header byte after 3 s.  A
	 * probe that did get a header is answered (and closed) right
	 * away, so it never lingers.
	 */
	if (probe.hdrlen == 0) {
		if (get_timer(probe.last_rx) > 3000)
			tcp_abort(pcb);
	} else if (get_timer(probe.last_rx) > HTTPD_IDLE_MS) {
		tcp_abort(pcb);
	}

	return ERR_OK;
}

static void httpd_probe_close(void)
{
	if (probe.pcb)
		tcp_close(probe.pcb);
	probe.pcb = NULL;
	probe.dead = true;
}

static err_t httpd_probe_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p,
			      err_t err)
{
	struct pbuf *q;
	bool complete = false;

	if (err != ERR_OK) {
		if (p)
			pbuf_free(p);
		probe.dead = true;
		return err;
	}

	for (q = p; q && !complete; q = q->next) {
		u32 take;

		probe.last_rx = get_timer(0);

		if (probe.hdrlen < (int)sizeof(probe.hdr) - 1) {
			take = min((u32)q->len,
				   (u32)(sizeof(probe.hdr) - 1 - probe.hdrlen));
			memcpy(probe.hdr + probe.hdrlen, q->payload, take);
			probe.hdrlen += take;
			probe.hdr[probe.hdrlen] = '\0';
			if (strstr(probe.hdr, "\r\n\r\n") ||
			    probe.hdrlen >= (int)sizeof(probe.hdr) - 1)
				complete = true;
		}

		tcp_recved(pcb, q->len);
	}

	if (p)
		pbuf_free(p);

	if (!complete || probe.dead || !probe.pcb)
		return ERR_OK;

	if (httpd_case_prefix(probe.hdr, "GET /api/state")) {
		char head[128];
		u32 len = httpd_state_build(httpd_probe_json,
					   sizeof(httpd_probe_json));

		snprintf(head, sizeof(head),
			 "HTTP/1.1 200 OK\r\n"
			 "Content-Type: application/json\r\n"
			 "Content-Length: %u\r\n"
			 "Connection: close\r\n\r\n", len);
		httpd_probe_send(head, strlen(head));
		httpd_probe_send(httpd_probe_json, len);
	} else {
		static const char no[] =
			"HTTP/1.1 405 Method Not Allowed\r\n"
			"Connection: close\r\n\r\n";

		httpd_probe_send(no, strlen(no));
	}

	httpd_probe_close();
	return ERR_OK;
}

static err_t httpd_probe_accept(struct tcp_pcb *newpcb)
{
	if (probe.pcb)
		return ERR_MEM;		/* one probe at a time */

	memset(&probe, 0, sizeof(probe));
	probe.pcb = newpcb;
	probe.last_rx = get_timer(0);

	tcp_arg(newpcb, NULL);
	tcp_recv(newpcb, httpd_probe_recv);
	tcp_err(newpcb, httpd_probe_err);
	tcp_poll(newpcb, httpd_probe_poll, 2);

	return ERR_OK;
}

static err_t httpd_accept(void *arg, struct tcp_pcb *newpcb, err_t err)
{
	/*
	 * One connection at a time for real work.  A second connection
	 * while an upload runs becomes a progress probe (see above);
	 * anything else is refused by returning an error and letting
	 * lwIP clean the new pcb up itself (tcp_input() aborts it right
	 * after the callback returns) - never call tcp_abort() here: on
	 * the tcp_alloc-failure path newpcb is NULL, and calling
	 * tcp_abort() from inside the callback steps on lwIP's own
	 * lifecycle handling.
	 */
	if (err != ERR_OK || !newpcb)
		return ERR_MEM;

	if (conn.pcb)
		return httpd_probe_accept(newpcb);

	httpd_cleanup_conn();
	httpd_reset_resp();

	conn.pcb = newpcb;
	conn.stage = HTTPD_ST_HEADERS;
	conn.last_rx = get_timer(0);

	tcp_arg(newpcb, NULL);
	tcp_recv(newpcb, httpd_recv);
	tcp_err(newpcb, httpd_err);
	tcp_poll(newpcb, httpd_poll, 2);

	return ERR_OK;
}

/* ------------------------------------------------------------------ */
/* reply transmission + command loop                                   */

static void httpd_pump(ulong ms)
{
	ulong t0 = get_timer(0);

	while (!srv.quit && get_timer(t0) < ms) {
		net_lwip_rx(srv.udev, srv.netif);
		if (ctrlc())
			srv.quit = true;
	}
}

static void httpd_finish_response(void)
{
	struct tcp_pcb *pcb = conn.pcb;
	bool reboot = resp.reboot_after;
	char hdr[256];
	int hlen;

	resp.sent = true;

	if (pcb && !conn.dead) {
		hlen = snprintf(hdr, sizeof(hdr),
				"HTTP/1.1 %d %s\r\n"
				"Content-Type: %s\r\n"
				"Content-Length: %u\r\n"
				"Connection: close\r\n"
				"\r\n",
				resp.code, httpd_status_text(resp.code),
				resp.ctype, resp.bodylen);
		if (hlen > 0) {
			httpd_send(pcb, hdr, hlen);
			if (resp.bodylen)
				httpd_send(pcb, resp.body, resp.bodylen);
		}

		/*
		 * Reboot path: deliver the reply before tearing the
		 * connection down.  Pump with the pcb still open so the
		 * browser receives and ACKs the complete response (the XHR
		 * fires onload on Content-Length), so the UI reaches the
		 * "rebooting" page carrying the flash result.  Closing
		 * first would work in the common case too, but holding the
		 * connection open across the pump guarantees the reply has
		 * landed before the board resets, whatever the close
		 * handshake then does.
		 */
		if (reboot) {
			printf("httpd: reply sent, holding the connection "
			       "%d ms before reset\n", HTTPD_REBOOT_DELAY_MS);
			httpd_pump(HTTPD_REBOOT_DELAY_MS);
		}

		/*
		 * Detach every callback, then close.  tcp_close() flushes
		 * the queued reply and the FIN synchronously (its internal
		 * tcp_output), so the peer still receives the full response
		 * and - with "Connection: close" - reads it and closes on
		 * its own.  Detaching first is what frees the
		 * single-connection slot immediately: the closing pcb can
		 * no longer run a callback into the connection state, so a
		 * browser that fetches the page and then the state API
		 * back-to-back is accepted instead of being refused during
		 * a grace window.  sys_check_timeouts() (run by every
		 * net_lwip_rx) reaps the pcb once the close handshake and
		 * its TIME_WAIT are done.  httpd_send() may have seen the
		 * peer go away (conn.dead) and lwIP already freed the pcb,
		 * so re-check before touching it.
		 */
		if (!conn.dead) {
			tcp_arg(pcb, NULL);
			tcp_recv(pcb, NULL);
			tcp_err(pcb, NULL);
			tcp_poll(pcb, NULL, 0);
			tcp_close(pcb);
		}
	}

	httpd_reset_resp();
	httpd_cleanup_conn();

	if (reboot) {
		/*
		 * Reset with a direct reset_cpu() call.  Going through
		 * run_command("reset") while the httpd command is still
		 * running (i.e. nested inside run_command("httpd"))
		 * wedges the board: do_reset prints its "resetting ..."
		 * line and then never completes, and the board does not
		 * reboot until a power cycle.  A direct reset_cpu() from
		 * here resets cleanly (board-verified for both the
		 * upload and the ethaddr-apply paths).  Interrupts are
		 * already masked in the U-Boot command loop and the HTTP
		 * reply has already been flushed to the wire (and given
		 * HTTPD_REBOOT_DELAY_MS above to reach the browser), so
		 * skipping do_reset()'s flush / disable_interrupts /
		 * reset_misc is safe.
		 */
		reset_cpu();
	}
}

static int do_httpd(struct cmd_tbl *cmdtp, int flag, int argc,
		    char *const argv[])
{
	struct tcp_pcb *pcb;
	err_t err;
	const char *ipaddr;

	if (argc > 2)
		return CMD_RET_USAGE;
	if (argc == 2)
		srv.timeout_s = simple_strtoul(argv[1], NULL, 10);

	/* the srv struct is static: clear the previous run's exit state */
	srv.quit = false;

	ipaddr = env_get("ipaddr");
	if (!ipaddr || !*ipaddr) {
		log_err("error: ipaddr has to be set\n");
		return CMD_RET_FAILURE;
	}

	if (net_lwip_eth_start() < 0)
		return CMD_RET_FAILURE;

	srv.udev = eth_get_dev();
	if (!srv.udev) {
		log_err("error: no active ethernet device (set ethact)\n");
		net_lwip_eth_stop();
		return CMD_RET_FAILURE;
	}

	/* make sure the MTD table (and its partitions) is populated */
	mtd_probe_devices();

	srv.netif = net_lwip_new_netif(srv.udev);
	if (!srv.netif) {
		net_lwip_eth_stop();
		return CMD_RET_FAILURE;
	}

	pcb = tcp_new();
	if (!pcb) {
		log_err("httpd: tcp_new failed\n");
		goto out_netif;
	}

	/*
	 * SO_REUSEADDR: the server closes accepted connections actively
	 * (the reply is flushed and the FIN sent right away so the single
	 * connection slot is free for the next request), which leaves the
	 * local port in TIME_WAIT on our side.  Without REUSEADDR, lwIP's
	 * tcp_bind() scans the TIME_WAIT list too and a restarted httpd
	 * fails with ERR_USE while those pcbs are still queued.  With the
	 * option set the TIME_WAIT list is skipped, which is the standard
	 * server idiom (and what lwIP's own apps/httpd comment asks for).
	 * Needs SO_REUSE=1 in the lwIP config for the option to be
	 * honoured (lib/lwip/u-boot/lwipopts.h).
	 */
	ip_set_option(pcb, SOF_REUSEADDR);

	err = tcp_bind(pcb, IP_ADDR_ANY, HTTPD_PORT);
	if (err != ERR_OK) {
		log_err("httpd: tcp_bind port %d failed (%d)\n", HTTPD_PORT, err);
		tcp_close(pcb);
		goto out_netif;
	}

	srv.listen_pcb = tcp_listen_with_backlog(pcb, 1);
	if (!srv.listen_pcb) {
		log_err("httpd: tcp_listen failed\n");
		goto out_netif;
	}
	tcp_accept(srv.listen_pcb, httpd_accept);

	printf("Using %s device\n", srv.udev->name);
	printf("httpd: listening on http://%s/ (Ctrl+C to stop%s)\n", ipaddr,
	       srv.timeout_s ? ", or timeout" : "");

	srv.start = get_timer(0);
	while (!srv.quit) {
		net_lwip_rx(srv.udev, srv.netif);

		if (resp.set && resp.ready && !resp.sent)
			httpd_finish_response();

		if (ctrlc()) {
			printf("\nhttpd: abort\n");
			srv.quit = true;
			break;
		}

		if (srv.timeout_s &&
		    get_timer(srv.start) >= srv.timeout_s * 1000)
			break;
	}

	if (conn.pcb && !conn.dead)
		tcp_abort(conn.pcb);
	httpd_cleanup_conn();
	tcp_close(srv.listen_pcb);
	srv.listen_pcb = NULL;

out_netif:
	net_lwip_remove_netif(srv.netif);
	/*
	 * Release the eth start counter (net_lwip_eth_start/stop are a
	 * refcount pair).  Without the stop the counter stays at 1 and
	 * every later net command's net_lwip_eth_start() early-returns,
	 * skipping eth_set_current() — so 'ethact' changes made after an
	 * httpd run are silently ignored and the command keeps using the
	 * device httpd picked.
	 */
	net_lwip_eth_stop();

	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(httpd, 2, 1, do_httpd,
	   "minimal HTTP server for board web updates",
	   "[timeout_s] - serve the web UI on TCP port 80 until Ctrl+C\n"
	   "    or timeout_s seconds elapse (0/omitted: no timeout)");