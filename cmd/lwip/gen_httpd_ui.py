#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0+
"""Generate cmd/lwip/httpd_ui.h from the HTML UI source (httpd_ui.html).

Usage (from the U-Boot tree root):

    python3 cmd/lwip/gen_httpd_ui.py cmd/lwip/httpd_ui.html \
        cmd/lwip/httpd_ui.h

The header holds one C string (httpd_ui_html[]) built from the HTML, one
string-literal per source line so git diffs of the UI stay readable.  Do
not edit httpd_ui.h by hand - edit httpd_ui.html and regenerate.
"""
import sys

if len(sys.argv) != 3:
    sys.exit(f"usage: {sys.argv[0]} <source.html> <dest.h>")

src_html, dst_hdr = sys.argv[1], sys.argv[2]

with open(src_html, "r", encoding="utf-8") as f:
    html = f.read()

lines = html.split("\n")
# keep the trailing newline semantics: split("\n") of a file ending in \n
# yields a trailing "" element; drop it, we re-add \n per line.
if lines and lines[-1] == "":
    lines.pop()

out = []
out.append("/* SPDX-License-Identifier: GPL-2.0+ */")
out.append("/*")
out.append(" * Built-in web UI for the \"httpd\" command (cmd/lwip/httpd.c).")
out.append(" *")
out.append(" * GENERATED FILE - do not edit by hand.  The source is httpd_ui.html")
out.append(" * next to this file; regenerate with:")
out.append(" *")
out.append(" *     python3 cmd/lwip/gen_httpd_ui.py cmd/lwip/httpd_ui.html \\")
out.append(" *         cmd/lwip/httpd_ui.h")
out.append(" *")
out.append(" * One C string, one literal per source line, so UI diffs stay")
out.append(" * readable.")
out.append(" *")
out.append(" * The page flashes every selected partition in turn (whole, boot,")
out.append(" * kernel, dtb, ubi) and reboots the board exactly once, after the")
out.append(" * last one; a failed partition stops the run without resetting, so")
out.append(" * the board stays on its old image and the user can retry.")
out.append(" *")
out.append(" * Each partition row carries a \"full erase\" checkbox that")
out.append(" * switches on automatically once its file is picked: with it on the")
out.append(" * whole partition is erased (the blocks past the uploaded file too)")
out.append(" * - a re-flashed UBI partition requires this.  Unchecked erases only")
out.append(" * the blocks the file covers.")
out.append(" * A × button beside each file picker removes the chosen file again.")
out.append(" *")
out.append(" * Endpoints (see cmd/lwip/httpd.c):")
out.append(" *")
out.append(" *   GET  /api/state        -> JSON {ethaddr, ipaddr, partitions:[...]}")
out.append(" *   POST /upload/<part>?reboot=1[&ethaddr=<mac>][&erase=full|part]")
out.append(" *                           -> raw file body, streamed to the partition;")
out.append(" *                              erase=full (the default) erases the")
out.append(" *                              whole partition, erase=part only the")
out.append(" *                              file's blocks; with reboot=1 the board")
out.append(" *                              applies the (optional) new MAC, saves")
out.append(" *                              the env and resets once the file is")
out.append(" *                              fully written")
out.append(" *   POST /api/apply        -> raw MAC body; saves env and reboots")
out.append(" *                              (the no-file \"apply MAC only\" path)")
out.append(" */")
out.append("")
out.append("#ifndef HTTPD_UI_H")
out.append("#define HTTPD_UI_H")
out.append("")
out.append("static const char httpd_ui_html[] =")

for line in lines:
    esc = (line.replace("\\", "\\\\")
               .replace("\"", "\\\"")
               .replace("\t", "\\t"))
    out.append("\"" + esc + "\\n\"")

out.append(";")
out.append("")
out.append("#endif /* HTTPD_UI_H */")
out.append("")

with open(dst_hdr, "w", encoding="utf-8") as f:
    f.write("\n".join(out))

print(f"wrote {dst_hdr}: {len(lines)} HTML lines -> {len(out)} header lines")
