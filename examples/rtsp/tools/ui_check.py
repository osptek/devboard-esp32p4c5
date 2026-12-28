#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Stephen Cox
# SPDX-License-Identifier: Apache-2.0
"""Smoke-test the web UI in headless Chromium.

usage: ui_check.py <camera-ip> [outdir]
Needs: pip install playwright && python -m playwright install --with-deps chromium

Opens each view (#/, #/csi, #/usb) at desktop and phone width, reports
console/page errors, which /api/ endpoints each view polls, and horizontal
overflow on the phone layout; screenshots go to outdir (default: .).
Exits 1 on any error.
"""
import asyncio, collections, os, sys
from playwright.async_api import async_playwright

HOST = sys.argv[1] if len(sys.argv) > 1 else sys.exit(__doc__)
OUT = sys.argv[2] if len(sys.argv) > 2 else "."
VIEWS = [("overview", "#/"), ("csi", "#/csi"), ("usb", "#/usb")]


async def main():
    errors, reqs, view = [], collections.Counter(), {"name": "load"}
    async with async_playwright() as p:
        br = await p.chromium.launch()
        for width, height in ((1280, 900), (390, 844)):
            pg = await br.new_page(viewport={"width": width, "height": height})
            pg.on("console", lambda m: m.type == "error" and errors.append(f"console: {m.text}"))
            pg.on("pageerror", lambda e: errors.append(f"page: {e}"))
            pg.on("request", lambda r: "/api/" in r.url and
                  reqs.update([(view["name"], r.url.split("/api/")[1].split("?")[0])]))
            await pg.goto(f"http://{HOST}/")
            for name, h in VIEWS:
                view["name"] = f"{name}@{width}"
                await pg.evaluate(f"location.hash = '{h}'")
                await pg.wait_for_timeout(5000)
                shown = await pg.evaluate("[...document.querySelectorAll('.page')].filter(p => !p.hidden).map(p => p.id)")
                if shown != [f"page-{name}"]:
                    errors.append(f"{name}@{width}: visible views {shown}")
                if await pg.evaluate("document.documentElement.scrollWidth > window.innerWidth"):
                    errors.append(f"{name}@{width}: horizontal overflow")
                await pg.screenshot(path=os.path.join(OUT, f"{name}-{width}.png"), full_page=True)
            await pg.close()
        await br.close()
    for (v, ep), n in sorted(reqs.items()):
        print(f"  {v:16s} {ep:12s} {n}")
    print("errors:", *errors, sep="\n  ") if errors else print("no errors")
    return 1 if errors else 0

sys.exit(asyncio.run(main()))
